#ifndef slic3r_SupportMesh_MeshBVH_hpp_
#define slic3r_SupportMesh_MeshBVH_hpp_

#include "SupportTypes.hpp"
#include <vector>

namespace Slic3r {
namespace SupportMesh {

struct BVHTriangle {
    Pointf3 v0, v1, v2;
    Pointf3 normal;
    Pointf3 centroid;
    BoundingBoxf3 bbox;
    int facet_idx = -1;
};

class MeshBVH {
public:
    MeshBVH() = default;
    explicit MeshBVH(const TriangleMesh& mesh) { build(mesh); }

    /// Build a static SAH-partitioned AABB tree over all facets in mesh.
    /// Thread-safe for concurrent const queries once built.
    void build(const TriangleMesh& mesh);

    bool empty() const noexcept { return triangles_.empty(); }
    size_t triangle_count() const noexcept { return triangles_.size(); }
    const BoundingBoxf3& bounds() const noexcept { return root_bounds_; }
    const BVHTriangle& triangle(size_t idx) const { return triangles_[idx]; }

    /// Cast a vertical downward ray (0, 0, -1) starting strictly below z_start.
    /// Returns the highest intersection at (x, y) with z < z_start - min_t.
    bool raycast_down(double x, double y, double z_start,
                      SupportRayHit& out_hit,
                      int ignore_facet_idx = -1,
                      double min_t = 1e-3) const noexcept;

    /// Cast a vertical upward ray (0, 0, +1) starting above z_start up to z_max.
    /// Returns the lowest intersection at (x, y) with z_start + min_t < z <= z_max.
    bool raycast_up(double x, double y, double z_start, double z_max,
                    SupportRayHit& out_hit,
                    int ignore_facet_idx = -1,
                    double min_t = 1e-3) const noexcept;

    /// Find the closest vertical intersection to z_ref within [z_ref - z_tol, z_ref + z_tol]
    /// preferring downward-facing (normal_z_sign < 0) or upward-facing (normal_z_sign > 0) facets.
    bool probe_surface_near_z(double x, double y, double z_ref, double z_tol,
                              int normal_z_sign, SupportRayHit& out_hit) const noexcept;

    /// Compute the exact minimum squared XY horizontal distance from vertical segment
    /// {(x, y, z) : z in [z_min, z_max]} to any mesh triangle within search_radius.
    /// If no triangle lies within search_radius, returns search_radius * search_radius + 1.0.
    double min_lateral_distance_sq(double x, double y,
                                   double z_min, double z_max,
                                   double search_radius,
                                   Pointf* out_closest_xy = nullptr) const noexcept;

private:
    struct Node {
        BoundingBoxf3 bbox;
        int left_or_first = 0;
        int right = -1;
        int count = 0; // > 0 for leaf, 0 for internal node
    };

    std::vector<BVHTriangle> triangles_;
    std::vector<int> tri_indices_;
    std::vector<Node> nodes_;
    BoundingBoxf3 root_bounds_;

    int build_recursive(int first, int count, int depth);
};

} // namespace SupportMesh
} // namespace Slic3r

#endif
