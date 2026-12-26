// PrintObject::generate_3d_support_mesh()
// -----------------------------------------------------------------------------
// Per-Region (Per-Part) 3D mesh-based DMLS support pipeline:
//   1. Rebuild each PrintRegion's part mesh in the exact slice coordinate frame,
//      building a per-part MeshBVH (with neighbor_bvhs for multi-part clearance
//      and part-to-part landing).
//   2. Run SupportPreviewEngine per region using that region's resolved SlmConfig
//      (isolating support_type, support_pillar_spacing, support_hatch_spacing, etc.).
//   3. Co-slice each part's 3D support mesh across layer mid-planes and store
//      support contours, hatches, and micro-tips strictly on that part's own
//      LayerRegion (preserving partId end-to-end with zero cross-part bleed!).
//   4. Optionally export combined visualization STL(s) to OutPut/.
// -----------------------------------------------------------------------------

#include "../Print.hpp"
#include "../ClipperUtils.hpp"
#include "../TransformationMatrix.hpp"
#include "MeshBVH.hpp"
#include "SupportPreviewEngine.hpp"
#include "SupportScanStrategy.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <iostream>
#include <queue>

namespace Slic3r {

namespace {

void clear_3d_support_data(LayerRegion* layerm) {
    if (!layerm) return;
    layerm->support_surfaces.clear();
    layerm->hatches.erase(
        std::remove_if(layerm->hatches.begin(), layerm->hatches.end(),
                       [](const SlmHatch& h) { return (h.surface_type & stSupport) != 0; }),
        layerm->hatches.end());
    layerm->support_contour_polylines.clear();
    layerm->support_point_exposures.clear();
    layerm->support_3d_generated = false;
}

} // namespace

void PrintObject::generate_3d_support_mesh()
{
    using namespace SupportMesh;
    const auto t_start = std::chrono::steady_clock::now();

    this->support_mesh_3d = TriangleMesh();
    if (this->_print != nullptr) {
        this->_print->support_exported_stl_path.clear();
        this->_print->support_exported_part_stl_path.clear();
    }
    if (this->layers.empty() || this->_model_object == nullptr ||
        this->_model_object->instances.empty() || this->_print == nullptr) {
        return;
    }

    for (Layer* layer : this->layers) {
        for (LayerRegion* layerm : layer->regions) {
            clear_3d_support_data(layerm);
        }
    }

    const SlmConfig& obj_cfg = this->jconfig;
    ModelObject& object = *this->_model_object;

    // ---------------------------------------------------------------------
    // 1. Elevation & slice-frame transform matching PrintObject::_slice_region()
    // ---------------------------------------------------------------------
    double z_elevation = 0.0;
    double z_shift = 0.0;
    if (obj_cfg.explicit_world_z) {
        z_elevation = std::max(0.0, static_cast<double>(object.bounding_box().min.z));
        z_shift = 0.0;
    } else {
        const Layer* top_layer = this->layers.back();
        z_elevation = top_layer->print_z - 0.5 * top_layer->height - top_layer->slice_z;
        if (!std::isfinite(z_elevation) || z_elevation < 1e-6) z_elevation = 0.0;
        z_shift = -object.bounding_box().min.z + z_elevation;
    }

    TransformationMatrix trafo = object.instances[0]->get_trafo_matrix(true);
    trafo.applyLeft(TransformationMatrix::mat_translation(
        -unscale(this->_copies_shift.x),
        -unscale(this->_copies_shift.y),
        z_shift
    ));

    // ---------------------------------------------------------------------
    // 2. Build per-region part meshes & spatial BVHs
    // ---------------------------------------------------------------------
    const size_t num_regions = this->_print->regions.size();
    std::vector<TriangleMesh> region_meshes(num_regions);
    std::vector<MeshBVH>      region_bvhs(num_regions);
    TriangleMesh combined_part_mesh;

    for (size_t region_id = 0; region_id < num_regions; ++region_id) {
        auto it = this->region_volumes.find(region_id);
        if (it == this->region_volumes.end()) continue;

        for (int vol_idx : it->second) {
            if (vol_idx < 0 || static_cast<size_t>(vol_idx) >= object.volumes.size()) continue;
            const ModelVolume* volume = object.volumes[static_cast<size_t>(vol_idx)];
            if (volume == nullptr || volume->modifier || volume->is_support_mesh()) continue;
            region_meshes[region_id].merge(volume->get_transformed_mesh(trafo));
        }

        if (region_meshes[region_id].facets_count() > 0) {
            region_meshes[region_id].repair();
            region_bvhs[region_id].build(region_meshes[region_id]);
            combined_part_mesh.merge(region_meshes[region_id]);
        }
    }

    if (combined_part_mesh.facets_count() == 0) {
        std::cerr << "[3D Support] No part geometry found; skipping support generation." << std::endl;
        return;
    }

    // Prepare monotonically non-decreasing layer mid-plane Z heights
    std::vector<float> z_slices;
    z_slices.reserve(this->layers.size());
    for (const Layer* layer : this->layers) {
        z_slices.push_back(static_cast<float>(layer->print_z - 0.5 * layer->height));
    }
    if (!std::is_sorted(z_slices.begin(), z_slices.end())) {
        std::cerr << "[3D Support] Layer Z values are not monotonic; aborting support co-slicing." << std::endl;
        return;
    }

    // ---------------------------------------------------------------------
    // 3. Per-region 3D support generation & co-slicing onto each part's LayerRegion
    // ---------------------------------------------------------------------
    TriangleMesh combined_support_mesh;
    TriangleMesh combined_viz_lowres_mesh;
    std::string  primary_generator_name = "pillar";
    size_t total_pillars = 0;

    for (size_t region_id = 0; region_id < num_regions; ++region_id) {
        if (region_meshes[region_id].facets_count() == 0) continue;

        const PrintRegion* preg = this->_print->get_region(region_id);
        const SlmConfig& rcfg   = (preg != nullptr) ? preg->jconfig : obj_cfg;
        if (!rcfg.support_material || !rcfg.support_3d_mesh_enabled) {
            continue;
        }

        std::vector<const MeshBVH*> neighbor_bvhs;
        neighbor_bvhs.reserve(num_regions > 1 ? num_regions - 1 : 0);
        for (size_t j = 0; j < num_regions; ++j) {
            if (j != region_id && !region_bvhs[j].empty()) {
                neighbor_bvhs.push_back(&region_bvhs[j]);
            }
        }

        const double region_z_elev = obj_cfg.explicit_world_z
            ? std::max(0.0, static_cast<double>(region_meshes[region_id].bounding_box().min.z))
            : z_elevation;

        SupportPreviewOptions opts;
        opts.use_low_res_facets      = false;
        opts.pack_flat_mesh_buffers  = false;
        opts.build_triangle_mesh     = true;
        opts.export_stl_to_disk      = false;
        opts.export_part_stl_to_disk = false;

        SupportPreviewOutput preview = SupportPreviewEngine::generate(
            region_meshes[region_id], region_bvhs[region_id], neighbor_bvhs, rcfg, region_z_elev, opts);

        if (!preview.generator_name.empty()) {
            primary_generator_name = preview.generator_name;
        }

        const OverhangDetectionResult& detection = preview.detection;
        const SupportMeshStats& stats = preview.stats;

        std::cout << "[3D Support] Region " << region_id
                  << " (part_id=" << (preg ? preg->part_id : 0) << ") generator '"
                  << preview.generator_name << "': "
                  << detection.patches.size() << " overhang patches, "
                  << detection.sharp_edges.size() << " sharp edges, "
                  << detection.local_minima.size() << " local minima, "
                  << stats.total_sites << " anchor sites -> "
                  << stats.pillars_generated << " pillars. "
                  << "Part elevation: " << region_z_elev << " mm" << std::endl;

        if (preview.support_mesh.facets_count() == 0) {
            continue;
        }
        total_pillars += stats.pillars_generated;

        // Optional low-res visualization mesh for fast combined STL export
        if (obj_cfg.support_export_mesh && obj_cfg.support_export_low_res &&
            rcfg.support_export_circle_facets < rcfg.support_circle_facets) {
            SupportPreviewOptions viz_opts;
            viz_opts.use_low_res_facets     = true;
            viz_opts.pack_flat_mesh_buffers = false;
            viz_opts.build_triangle_mesh    = true;
            SupportPreviewOutput viz_out = SupportPreviewEngine::generate(
                region_meshes[region_id], region_bvhs[region_id], neighbor_bvhs, rcfg, region_z_elev, viz_opts);
            if (viz_out.support_mesh.facets_count() > 0) {
                combined_viz_lowres_mesh.merge(viz_out.support_mesh);
            } else {
                combined_viz_lowres_mesh.merge(preview.support_mesh);
            }
        }

        // Co-slice this part's support mesh across all layers
        std::vector<ExPolygons> raw_support_slices;
        TriangleMeshSlicer<Z>(&preview.support_mesh).slice(z_slices, &raw_support_slices);
        combined_support_mesh.merge(preview.support_mesh);

        if (raw_support_slices.size() != this->layers.size()) {
            std::cerr << "[3D Support] Unexpected support slice count on region " << region_id << std::endl;
            continue;
        }

        // Run dedicated SupportScanStrategy using THIS region's SlmConfig onto THIS region's LayerRegion
        const SupportScanStrategy strategy(rcfg);
        std::queue<size_t> layer_queue;
        for (size_t i = 0; i < this->layers.size(); ++i) layer_queue.push(i);

        parallelize<size_t>(
            layer_queue,
            [this, region_id, &strategy, &raw_support_slices](size_t i) {
                Layer* layer = this->layers[i];
                if (layer == nullptr || region_id >= layer->regions.size() || raw_support_slices[i].empty()) return;
                LayerRegion* layerm = layer->regions[region_id];
                if (layerm == nullptr) return;

                // Trim against combined layer->slices so supports never penetrate self or neighbor parts
                const ExPolygons trimmed = strategy.trim_against_part(raw_support_slices[i],
                                                                      layer->slices.expolygons);
                if (trimmed.empty()) return;

                SupportMesh::SupportLayerScanResult res = strategy.build_layer(trimmed, layer->id());
                layerm->support_surfaces.set(res.islands, stSupport);
                for (Lines& group : res.hatch_groups) {
                    if (!group.empty()) layerm->hatches.emplace_back(std::move(group), stSupport);
                }
                layerm->support_contour_polylines = std::move(res.contours);
                layerm->support_point_exposures   = std::move(res.point_exposures);
                layerm->support_3d_generated      = true;
            },
            std::max(1, rcfg.threads)
        );
    }

    if (combined_support_mesh.facets_count() == 0) {
        std::cout << "[3D Support] No support required for this build (" << total_pillars << " pillars)." << std::endl;
        return;
    }

    this->support_mesh_3d = std::move(combined_support_mesh);
    std::cout << "[3D Support] Combined support mesh: " << this->support_mesh_3d.facets_count()
              << " facets across " << num_regions << " region(s)." << std::endl;

    // Attach combined 3D support mesh onto ModelObject with VolumeRole::SupportMesh
    for (int v_idx = static_cast<int>(object.volumes.size()) - 1; v_idx >= 0; --v_idx) {
        if (object.volumes[v_idx] != nullptr && object.volumes[v_idx]->is_support_mesh()) {
            object.delete_volume(static_cast<size_t>(v_idx));
        }
    }
    {
        TriangleMesh world_support_mesh = this->support_mesh_3d;
        world_support_mesh.translate(static_cast<float>(unscale(this->_copies_shift.x)),
                                     static_cast<float>(unscale(this->_copies_shift.y)),
                                     0.0f);
        ModelVolume* sup_vol = object.add_volume(world_support_mesh);
        if (sup_vol != nullptr) {
            sup_vol->name     = "DMLS_3D_Support_Mesh";
            sup_vol->modifier = false;
            sup_vol->role     = VolumeRole::SupportMesh;
        }
    }

    // ---------------------------------------------------------------------
    // 4. Optional finalized STL export in physical build-plate coordinates
    // ---------------------------------------------------------------------
    if (obj_cfg.support_export_mesh && !this->_print->support_export_dir.empty()) {
        const std::string model_name = this->_print->support_model_name.empty()
            ? std::string("Model") : this->_print->support_model_name;
        const std::filesystem::path out_dir(this->_print->support_export_dir);
        const std::filesystem::path out_path =
            out_dir / (model_name + "_Supports_" + primary_generator_name + ".stl");
        const Pointf world_shift(unscale(this->_copies_shift.x), unscale(this->_copies_shift.y));

        const TriangleMesh& mesh_to_export = (combined_viz_lowres_mesh.facets_count() > 0)
            ? combined_viz_lowres_mesh
            : this->support_mesh_3d;

        if (SupportMeshBuilder::export_mesh_to_file(mesh_to_export, world_shift, out_path)) {
            this->_print->support_exported_stl_path = out_path.string();
        }
        if (obj_cfg.support_export_part_mesh) {
            const std::filesystem::path part_out_path =
                out_dir / (model_name + "_Part_Elevated.stl");
            if (SupportMeshBuilder::export_mesh_to_file(combined_part_mesh, world_shift, part_out_path)) {
                this->_print->support_exported_part_stl_path = part_out_path.string();
            }
        }
    }

    size_t layers_with_support = 0;
    for (const Layer* layer : this->layers) {
        bool any_sup = false;
        for (const LayerRegion* lr : layer->regions) {
            if (lr != nullptr && lr->support_3d_generated) { any_sup = true; break; }
        }
        if (any_sup) ++layers_with_support;
    }

    const double elapsed_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t_start).count();
    std::cout << "[3D Support] Co-sliced supports on " << layers_with_support << " / "
              << this->layers.size() << " layers in " << elapsed_ms << " ms" << std::endl;
}

} // namespace Slic3r
