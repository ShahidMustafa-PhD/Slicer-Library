// PrintObject::generate_3d_support_mesh()
// -----------------------------------------------------------------------------
// 3D mesh-based DMLS support pipeline, isolated from the part slicing code:
//   1. Rebuild the part mesh in the exact slice coordinate frame, elevated by the
//      user-configured anchor height (derived from the actual layer stack, never hard-coded).
//   2. MeshBVH + OverhangDetector  -> 3D anchor sites (downskins, sharp edges, local minima).
//   3. PillarSupportGenerator      -> watertight 2-manifold support TriangleMesh.
//   4. Optional STL export         -> OutPut/[model]_Supports.stl (build-plate coordinates).
//   5. TriangleMeshSlicer<Z>       -> co-slice support mesh at every layer mid-plane.
//   6. SupportScanStrategy         -> trimmed islands, support contours, support hatches,
//                                     micro-tip exposures stored on region 0 of each layer.
// Part slices, perimeters and part hatches are never modified by this pipeline.
// -----------------------------------------------------------------------------

#include "../Print.hpp"
#include "../ClipperUtils.hpp"
#include "../TransformationMatrix.hpp"
#include "MeshBVH.hpp"
#include "OverhangDetector.hpp"
#include "ISupportMeshGenerator.hpp"
#include "SupportMeshBuilder.hpp"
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
        this->_model_object->instances.empty()) {
        return;
    }

    for (Layer* layer : this->layers)
        for (LayerRegion* layerm : layer->regions)
            clear_3d_support_data(layerm);

    const SlmConfig& cfg = this->jconfig;

    // ---------------------------------------------------------------------
    // 1. Elevation of the part above the build plate, derived from the real
    //    layer stack produced by add_anchor_layers() (user-defined "anchors").
    //    For any part layer: print_z = hi + offset, slice_z = (lo + hi) / 2
    //    => offset = print_z - 0.5 * height - slice_z.
    // ---------------------------------------------------------------------
    const Layer* top_layer = this->layers.back();
    double z_elevation = top_layer->print_z - 0.5 * top_layer->height - top_layer->slice_z;
    if (!std::isfinite(z_elevation) || z_elevation < 1e-6) z_elevation = 0.0;

    // ---------------------------------------------------------------------
    // 2. Part mesh in the exact slice frame used by _slice_region()
    // ---------------------------------------------------------------------
    ModelObject& object = *this->_model_object;
    TransformationMatrix trafo = object.instances[0]->get_trafo_matrix(true);
    trafo.applyLeft(TransformationMatrix::mat_translation(
        -unscale(this->_copies_shift.x),
        -unscale(this->_copies_shift.y),
        -object.bounding_box().min.z + z_elevation
    ));

    TriangleMesh part_mesh;
    for (const ModelVolume* volume : object.volumes) {
        if (volume == nullptr || volume->modifier || volume->is_support_mesh()) continue;
        part_mesh.merge(volume->get_transformed_mesh(trafo));
    }
    if (part_mesh.facets_count() == 0) {
        std::cerr << "[3D Support] No part geometry found; skipping support generation." << std::endl;
        return;
    }
    part_mesh.repair();

    // ---------------------------------------------------------------------
    // 3. Detection + mesh synthesis
    // ---------------------------------------------------------------------
    MeshBVH bvh(part_mesh);
    OverhangDetector detector;
    const OverhangDetectionResult detection = detector.detect_and_sample(part_mesh, bvh, cfg);

    SupportBuildContext ctx{part_mesh, bvh, cfg, z_elevation};
    std::unique_ptr<ISupportMeshGenerator> generator = SupportGeneratorFactory::create(cfg.support_type);
    SupportMeshBuilder builder;
    SupportMeshStats stats = generator->generate(ctx, detection, builder);

    std::cout << "[3D Support] Generator '" << generator->name() << "': "
              << detection.patches.size() << " overhang patches, "
              << detection.sharp_edges.size() << " sharp edges, "
              << detection.local_minima.size() << " local minima, "
              << stats.total_sites << " anchor sites -> "
              << stats.pillars_generated << " pillars ("
              << stats.buildplate_pillars << " build-plate, "
              << stats.part_to_part_pillars << " part-to-part, "
              << stats.wall_adjusted_pillars << " wall-adjusted, "
              << stats.skipped_short_gaps << " skipped short gaps). "
              << "Part elevation: " << z_elevation << " mm" << std::endl;

    if (builder.empty()) {
        std::cout << "[3D Support] No support required for this build." << std::endl;
        return;
    }

    bool manifold = false;
    float volume_mm3 = 0.0f;
    this->support_mesh_3d = builder.build_triangle_mesh(&manifold, &volume_mm3);
    std::cout << "[3D Support] Support mesh: " << this->support_mesh_3d.facets_count()
              << " facets, volume " << volume_mm3 << " mm^3, "
              << (manifold ? "watertight 2-manifold" : "WARNING: repaired / non-manifold")
              << std::endl;

    // Attach the 3D support mesh onto the build-plate ModelObject with VolumeRole::SupportMesh
    // (removing any stale generated support volume first) so 3D previews / callers can inspect it
    // without affecting part bounding boxes or part PrintRegions.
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
            sup_vol->name = "DMLS_3D_Support_Mesh";
            sup_vol->modifier = false;
            sup_vol->role = VolumeRole::SupportMesh;
        }
    }

    // ---------------------------------------------------------------------
    // 4. Optional STL export in physical build-plate coordinates
    //    Supports lightweight low-resolution visualization export (support_export_low_res)
    //    while preserving full-resolution support_mesh_3d for accurate layer co-slicing.
    // ---------------------------------------------------------------------
    if (cfg.support_export_mesh && this->_print != nullptr && !this->_print->support_export_dir.empty()) {
        const std::string model_name = this->_print->support_model_name.empty()
            ? std::string("Model") : this->_print->support_model_name;
        const std::filesystem::path out_dir(this->_print->support_export_dir);
        const std::filesystem::path out_path =
            out_dir / (model_name + "_Supports_" + generator->name() + ".stl");
        const Pointf world_shift(unscale(this->_copies_shift.x), unscale(this->_copies_shift.y));

        const TriangleMesh* mesh_to_export = &this->support_mesh_3d;
        TriangleMesh low_res_mesh;
        if (cfg.support_export_low_res &&
            cfg.support_export_circle_facets < cfg.support_circle_facets) {
            SlmConfig viz_cfg = cfg;
            viz_cfg.support_circle_facets = cfg.support_export_circle_facets;
            SupportBuildContext viz_ctx{part_mesh, bvh, viz_cfg, z_elevation};
            SupportMeshBuilder viz_builder;
            generator->generate(viz_ctx, detection, viz_builder);
            if (!viz_builder.empty()) {
                low_res_mesh = viz_builder.build_triangle_mesh();
                if (low_res_mesh.facets_count() > 0) {
                    mesh_to_export = &low_res_mesh;
                }
            }
        }

        if (SupportMeshBuilder::export_mesh_to_file(*mesh_to_export, world_shift, out_path)) {
            this->_print->support_exported_stl_path = out_path.string();
            std::cout << "[3D Support] Visualization support mesh (" << mesh_to_export->facets_count()
                      << " facets" << (mesh_to_export == &low_res_mesh ? ", low-res" : ", full-res")
                      << ") exported: " << out_path.string() << std::endl;
        } else {
            std::cerr << "[3D Support] Failed to export support mesh: " << out_path.string() << std::endl;
        }

        if (cfg.support_export_part_mesh) {
            const std::filesystem::path part_out_path =
                out_dir / (model_name + "_Part_Elevated.stl");
            if (SupportMeshBuilder::export_mesh_to_file(part_mesh, world_shift, part_out_path)) {
                this->_print->support_exported_part_stl_path = part_out_path.string();
                std::cout << "[3D Support] Elevated part mesh exported: "
                          << part_out_path.string() << std::endl;
            }
        }
    }

    // ---------------------------------------------------------------------
    // 5. Co-slice the support mesh at the exact mid-plane of every layer
    // ---------------------------------------------------------------------
    std::vector<float> z_slices;
    z_slices.reserve(this->layers.size());
    for (const Layer* layer : this->layers) {
        z_slices.push_back(static_cast<float>(layer->print_z - 0.5 * layer->height));
    }
    // TriangleMeshSlicer requires monotonically non-decreasing Z values
    if (!std::is_sorted(z_slices.begin(), z_slices.end())) {
        std::cerr << "[3D Support] Layer Z values are not monotonic; aborting support co-slicing." << std::endl;
        return;
    }

    std::vector<ExPolygons> raw_support_slices;
    TriangleMeshSlicer<Z>(&this->support_mesh_3d).slice(z_slices, &raw_support_slices);
    if (raw_support_slices.size() != this->layers.size()) {
        std::cerr << "[3D Support] Unexpected support slice count; aborting." << std::endl;
        return;
    }

    // ---------------------------------------------------------------------
    // 6. Dedicated support scan strategy per layer (parallel, disjoint writes)
    // ---------------------------------------------------------------------
    const SupportScanStrategy strategy(cfg);
    std::queue<size_t> layer_queue;
    for (size_t i = 0; i < this->layers.size(); ++i) layer_queue.push(i);

    parallelize<size_t>(
        layer_queue,
        [this, &strategy, &raw_support_slices](size_t i) {
            Layer* layer = this->layers[i];
            if (layer == nullptr || layer->regions.empty() || raw_support_slices[i].empty()) return;
            LayerRegion* layerm = layer->regions.front();
            if (layerm == nullptr) return;

            const ExPolygons trimmed = strategy.trim_against_part(raw_support_slices[i],
                                                                  layer->slices.expolygons);
            if (trimmed.empty()) return;

            SupportMesh::SupportLayerScanResult res = strategy.build_layer(trimmed, layer->id());
            layerm->support_surfaces.set(res.islands, stSupport);
            for (Lines& group : res.hatch_groups) {
                if (!group.empty()) layerm->hatches.emplace_back(std::move(group), stSupport);
            }
            layerm->support_contour_polylines = std::move(res.contours);
            layerm->support_point_exposures = std::move(res.point_exposures);
            layerm->support_3d_generated = true;
        },
        std::max(1, cfg.threads)
    );

    size_t layers_with_support = 0;
    for (const Layer* layer : this->layers)
        if (!layer->regions.empty() && layer->regions.front()->support_3d_generated) ++layers_with_support;

    const double elapsed_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t_start).count();
    std::cout << "[3D Support] Co-sliced supports on " << layers_with_support << " / "
              << this->layers.size() << " layers in " << elapsed_ms << " ms" << std::endl;
}

} // namespace Slic3r
