#ifndef slic3r_SupportMesh_SupportPreviewEngine_hpp_
#define slic3r_SupportMesh_SupportPreviewEngine_hpp_

#include "SupportTypes.hpp"
#include "MeshBVH.hpp"
#include "SupportMeshBuilder.hpp"
#include <atomic>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

namespace Slic3r {
namespace SupportMesh {

struct SupportPreviewOptions {
    bool use_low_res_facets      = true;  // Use support_export_circle_facets for fast preview
    bool pack_flat_mesh_buffers  = true;  // Populate flat float vertices + uint32 indices
    bool build_triangle_mesh     = false; // Build admesh-repaired TriangleMesh (for slicing / STL export)
    bool export_stl_to_disk      = false; // Write STL to disk (skipped during real-time preview)
    bool export_part_stl_to_disk = false; // Write elevated part STL to disk (skipped during preview)
    Pointf world_xy_shift{0.0, 0.0};      // Shift applied when exporting slice-space mesh to world STL
    std::filesystem::path export_dir;
    std::string model_name = "Model";
};

struct SupportPreviewOutput {
    bool cancelled                = false;
    std::string generator_name;
    OverhangDetectionResult detection;
    SupportMeshStats stats;

    // Populated when build_triangle_mesh == true
    TriangleMesh support_mesh;

    // Populated when pack_flat_mesh_buffers == true (world-aligned if input mesh is world-aligned)
    std::vector<float>    vertices; // 3 * vertex_count packed [x, y, z] floats in mm
    uint32_t              vertex_count   = 0;
    std::vector<uint32_t> indices;  // 3 * triangle_count uint32 indices
    uint32_t              triangle_count = 0;

    // Diagnostic metrics
    double overhang_area_mm2      = 0.0;
    double support_volume_mm3     = 0.0;
    double bounds_min_z_mm        = 0.0;
    double bounds_max_z_mm        = 0.0;

    // Populated only when export_stl_to_disk / export_part_stl_to_disk == true
    std::string exported_support_stl_path;
    std::string exported_part_stl_path;
};

/// Stateless, reusable 3D support generation engine shared between:
///   1. Real-time GUI 3D support preview (zero layer slicing, zero disk I/O), and
///   2. Full DMLS slicing / co-slicing (PrintObject::generate_3d_support_mesh).
class SupportPreviewEngine {
public:
    using ProgressFn = std::function<void(const char* message, int percent)>;

    static SupportPreviewOutput generate(const TriangleMesh& part_mesh,
                                         const MeshBVH& part_bvh,
                                         const std::vector<const MeshBVH*>& neighbor_bvhs,
                                         const SlmConfig& cfg,
                                         double z_elevation,
                                         const SupportPreviewOptions& opts,
                                         const std::atomic<bool>* cancel_flag = nullptr,
                                         const ProgressFn& progress_cb = nullptr);
};

} // namespace SupportMesh
} // namespace Slic3r

#endif
