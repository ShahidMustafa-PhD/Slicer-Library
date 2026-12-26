#ifndef slic3r_SupportMesh_SupportTypes_hpp_
#define slic3r_SupportMesh_SupportTypes_hpp_

#include "../libslic3r.h"
#include "../Point.hpp"
#include "../BoundingBox.hpp"
#include "../TriangleMesh.hpp"
#include "../SlmConfig.hpp"
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdint>
#include <string>
#include <vector>

namespace Slic3r {
namespace SupportMesh {

class MeshBVH;

enum class AnchorTarget : uint8_t {
    BuildPlate = 0,
    PartUpskin = 1
};

enum class PillarShape : uint8_t {
    Cylinder = 0,
    Square   = 1,
    Cross    = 2
};

inline PillarShape parse_pillar_shape(const std::string& raw) noexcept {
    std::string s = raw;
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (s == "square" || s == "box" || s == "rect") return PillarShape::Square;
    if (s == "cross" || s == "cruciform" || s == "plus") return PillarShape::Cross;
    return PillarShape::Cylinder;
}

struct SupportRayHit {
    bool hit = false;
    float z = 0.0f;
    float distance = 0.0f;
    int facet_idx = -1;
    Pointf3 normal{0.0, 0.0, 1.0};
};

struct SupportAnchorSite {
    Pointf3 top_point{0.0, 0.0, 0.0};
    Pointf3 top_normal{0.0, 0.0, -1.0};
    int patch_id = -1;
    int source_facet_idx = -1;
    bool is_local_minimum = false;
    bool is_boundary_edge = false;
    double local_patch_area = 0.0;
};

struct OverhangPatch {
    int id = 0;
    std::vector<int> facet_indices;
    double area_3d = 0.0;
    double area_xy = 0.0;
    BoundingBoxf3 bbox;
};

struct OverhangEdgeSegment {
    Pointf3 a;
    Pointf3 b;
    Pointf3 avg_normal{0.0, 0.0, -1.0};
    int facet_a = -1;
};

struct LocalMinimumSite {
    Pointf3 point;
    Pointf3 avg_normal{0.0, 0.0, -1.0};
    int representative_facet = -1;
};

struct OverhangDetectionResult {
    std::vector<OverhangPatch> patches;
    std::vector<OverhangEdgeSegment> sharp_edges;
    std::vector<LocalMinimumSite> local_minima;
    std::vector<SupportAnchorSite> anchor_sites;
};

inline bool is_support_cancelled(const std::atomic<bool>* flag) noexcept {
    return flag != nullptr && flag->load(std::memory_order_relaxed);
}

struct SupportBuildContext {
    const TriangleMesh& elevated_part_mesh;
    const MeshBVH& part_bvh;
    const SlmConfig& config;
    double z_elevation = 0.0;
    std::vector<const MeshBVH*> neighbor_bvhs{};
    const std::atomic<bool>* cancel_flag = nullptr;

    bool is_cancelled() const noexcept {
        return is_support_cancelled(cancel_flag);
    }

    bool raycast_down_all(double x, double y, double z_start,
                          SupportRayHit& out_hit,
                          int ignore_self_facet_idx = -1,
                          double min_t = 1e-3,
                          const MeshBVH** out_hit_bvh = nullptr) const noexcept;

    double min_lateral_distance_sq_all(double x, double y,
                                       double z_min, double z_max,
                                       double search_radius,
                                       Pointf* out_closest_xy = nullptr) const noexcept;
};

struct SupportMeshStats {
    size_t total_sites = 0;
    size_t pillars_generated = 0;
    size_t buildplate_pillars = 0;
    size_t part_to_part_pillars = 0;
    size_t skipped_short_gaps = 0;
    size_t wall_adjusted_pillars = 0;
    size_t facets_count = 0;
    bool is_manifold = true;
    float volume_mm3 = 0.0f;
};

} // namespace SupportMesh
} // namespace Slic3r

#endif
