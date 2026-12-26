#include "SupportPreviewEngine.hpp"
#include "OverhangDetector.hpp"
#include "ISupportMeshGenerator.hpp"
#include <algorithm>
#include <cmath>

namespace Slic3r {
namespace SupportMesh {

SupportPreviewOutput SupportPreviewEngine::generate(
    const TriangleMesh& part_mesh,
    const MeshBVH& part_bvh,
    const std::vector<const MeshBVH*>& neighbor_bvhs,
    const SlmConfig& raw_cfg,
    double z_elevation,
    const SupportPreviewOptions& opts,
    const std::atomic<bool>* cancel_flag,
    const ProgressFn& progress_cb) {

    SupportPreviewOutput out;
    if (is_support_cancelled(cancel_flag)) {
        out.cancelled = true;
        return out;
    }

    SlmConfig cfg = raw_cfg;
    cfg.validate_and_clamp_support_params();

    if (part_mesh.facets_count() == 0 || !cfg.support_material) {
        return out;
    }

    if (progress_cb) {
        progress_cb("Detecting 3D overhanging surfaces...", 35);
    }

    OverhangDetector detector;
    out.detection = detector.detect_and_sample(part_mesh, part_bvh, cfg, cancel_flag);
    if (is_support_cancelled(cancel_flag)) {
        out.cancelled = true;
        return out;
    }

    double total_overhang_area = 0.0;
    for (const OverhangPatch& p : out.detection.patches) {
        total_overhang_area += p.area_3d;
    }
    out.overhang_area_mm2 = total_overhang_area;

    std::unique_ptr<ISupportMeshGenerator> generator = SupportGeneratorFactory::create(cfg.support_type);
    out.generator_name = generator->name();

    if (progress_cb) {
        progress_cb("Synthesizing 3D support geometry...", 65);
    }

    SlmConfig gen_cfg = cfg;
    if (opts.use_low_res_facets && cfg.support_export_low_res) {
        gen_cfg.support_circle_facets = std::min(cfg.support_circle_facets, cfg.support_export_circle_facets);
    }

    SupportBuildContext ctx{part_mesh, part_bvh, gen_cfg, z_elevation, neighbor_bvhs, cancel_flag};
    SupportMeshBuilder builder;
    out.stats = generator->generate(ctx, out.detection, builder);
    if (is_support_cancelled(cancel_flag)) {
        out.cancelled = true;
        return out;
    }

    if (builder.empty()) {
        if (progress_cb) {
            progress_cb("No 3D supports required.", 100);
        }
        return out;
    }

    // Fast O(V + F) volume and Z-bounds calculation directly from indexed builder arrays
    builder.compute_fast_metrics(out.support_volume_mm3, out.bounds_min_z_mm, out.bounds_max_z_mm);

    if (opts.pack_flat_mesh_buffers) {
        const Pointf3s& verts = builder.vertices();
        const Point3s&  tris  = builder.facets();

        out.vertex_count = static_cast<uint32_t>(verts.size());
        out.vertices.resize(static_cast<size_t>(out.vertex_count) * 3u);
        const float shift_x = static_cast<float>(opts.world_xy_shift.x);
        const float shift_y = static_cast<float>(opts.world_xy_shift.y);
        for (size_t i = 0; i < verts.size(); ++i) {
            out.vertices[3u * i + 0u] = static_cast<float>(verts[i].x) + shift_x;
            out.vertices[3u * i + 1u] = static_cast<float>(verts[i].y) + shift_y;
            out.vertices[3u * i + 2u] = static_cast<float>(verts[i].z);
        }

        out.triangle_count = static_cast<uint32_t>(tris.size());
        out.indices.resize(static_cast<size_t>(out.triangle_count) * 3u);
        for (size_t i = 0; i < tris.size(); ++i) {
            out.indices[3u * i + 0u] = static_cast<uint32_t>(tris[i].x);
            out.indices[3u * i + 1u] = static_cast<uint32_t>(tris[i].y);
            out.indices[3u * i + 2u] = static_cast<uint32_t>(tris[i].z);
        }
    }

    if (opts.build_triangle_mesh) {
        if (progress_cb) {
            progress_cb("Verifying watertight 3D support topology...", 85);
        }
        bool manifold = true;
        float vol_mm3 = 0.0f;
        out.support_mesh = builder.build_triangle_mesh(&manifold, &vol_mm3);
        out.stats.is_manifold = manifold;
        out.stats.volume_mm3  = vol_mm3;
        if (vol_mm3 > 0.0f) {
            out.support_volume_mm3 = static_cast<double>(vol_mm3);
        }
    }

    if (opts.export_stl_to_disk && !opts.export_dir.empty()) {
        const std::string safe_name = opts.model_name.empty() ? std::string("Model") : opts.model_name;
        const std::filesystem::path out_path =
            opts.export_dir / (safe_name + "_Supports_" + out.generator_name + ".stl");

        TriangleMesh low_res_mesh;
        const TriangleMesh* mesh_to_export = nullptr;

        if (!opts.use_low_res_facets && cfg.support_export_low_res &&
            cfg.support_export_circle_facets < cfg.support_circle_facets) {
            SlmConfig viz_cfg = cfg;
            viz_cfg.support_circle_facets = cfg.support_export_circle_facets;
            SupportBuildContext viz_ctx{part_mesh, part_bvh, viz_cfg, z_elevation, neighbor_bvhs, cancel_flag};
            SupportMeshBuilder viz_builder;
            generator->generate(viz_ctx, out.detection, viz_builder);
            if (!viz_builder.empty() && !is_support_cancelled(cancel_flag)) {
                low_res_mesh = viz_builder.build_triangle_mesh();
                if (low_res_mesh.facets_count() > 0) {
                    mesh_to_export = &low_res_mesh;
                }
            }
        }

        TriangleMesh built_for_export;
        if (mesh_to_export == nullptr) {
            if (out.support_mesh.facets_count() > 0) {
                mesh_to_export = &out.support_mesh;
            } else {
                built_for_export = builder.build_triangle_mesh();
                mesh_to_export = &built_for_export;
            }
        }

        if (mesh_to_export != nullptr && mesh_to_export->facets_count() > 0) {
            if (SupportMeshBuilder::export_mesh_to_file(*mesh_to_export, opts.world_xy_shift, out_path)) {
                out.exported_support_stl_path = out_path.string();
            }
        }

        if (opts.export_part_stl_to_disk) {
            const std::filesystem::path part_out_path =
                opts.export_dir / (safe_name + "_Part_Elevated.stl");
            if (SupportMeshBuilder::export_mesh_to_file(part_mesh, opts.world_xy_shift, part_out_path)) {
                out.exported_part_stl_path = part_out_path.string();
            }
        }
    }

    if (progress_cb) {
        progress_cb("3D support generation complete.", 100);
    }
    return out;
}

} // namespace SupportMesh
} // namespace Slic3r
