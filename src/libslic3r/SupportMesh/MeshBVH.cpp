#include "MeshBVH.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace Slic3r {
namespace SupportMesh {

namespace {

inline Pointf3 compute_unit_normal(const Pointf3& a, const Pointf3& b, const Pointf3& c) noexcept {
    const double ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
    const double vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
    const double nx = uy * vz - uz * vy;
    const double ny = uz * vx - ux * vz;
    const double nz = ux * vy - uy * vx;
    const double len = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (len <= 1e-15) return Pointf3(0.0, 0.0, 0.0);
    return Pointf3(nx / len, ny / len, nz / len);
}

inline double bbox_surface_area(const BoundingBoxf3& bb) noexcept {
    if (!bb.defined) return 0.0;
    const double dx = std::max(0.0, bb.max.x - bb.min.x);
    const double dy = std::max(0.0, bb.max.y - bb.min.y);
    const double dz = std::max(0.0, bb.max.z - bb.min.z);
    return 2.0 * (dx * dy + dy * dz + dz * dx);
}

/// Watertight 2D XY barycentric test & Z interpolation for vertical ray at (x, y).
inline bool intersect_vertical_ray_triangle(double x, double y,
                                            const BVHTriangle& tri,
                                            double& out_z) noexcept {
    const double x0 = tri.v0.x, y0 = tri.v0.y, z0 = tri.v0.z;
    const double x1 = tri.v1.x, y1 = tri.v1.y, z1 = tri.v1.z;
    const double x2 = tri.v2.x, y2 = tri.v2.y, z2 = tri.v2.z;

    // 2D signed area * 2 of triangle in XY
    const double det = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
    if (std::fabs(det) <= 1e-12) {
        // Nearly vertical triangle in XY: skip for vertical point-in-triangle raycast
        return false;
    }

    const double inv_det = 1.0 / det;
    const double w1 = ((x - x0) * (y2 - y0) - (x2 - x0) * (y - y0)) * inv_det;
    const double w2 = ((x1 - x0) * (y - y0) - (x - x0) * (y1 - y0)) * inv_det;
    const double w0 = 1.0 - w1 - w2;

    // Small negative tolerance guarantees zero ray leaks on shared mesh edges/vertices
    constexpr double kBaryEps = -1e-6;
    if (w0 < kBaryEps || w1 < kBaryEps || w2 < kBaryEps) {
        return false;
    }

    out_z = w0 * z0 + w1 * z1 + w2 * z2;
    return true;
}

/// Clip a 3D polygon against z >= z_plane (if keep_above) or z <= z_plane (if !keep_above).
inline int clip_poly_z(const Pointf3* in_pts, int in_count,
                       double z_plane, bool keep_above,
                       Pointf3* out_pts) noexcept {
    if (in_count <= 0) return 0;
    int out_count = 0;

    auto inside = [z_plane, keep_above](const Pointf3& p) noexcept -> bool {
        return keep_above ? (p.z >= z_plane - 1e-9) : (p.z <= z_plane + 1e-9);
    };

    Pointf3 prev = in_pts[in_count - 1];
    bool prev_in = inside(prev);

    for (int i = 0; i < in_count; ++i) {
        const Pointf3 curr = in_pts[i];
        const bool curr_in = inside(curr);

        if (curr_in != prev_in) {
            const double dz = curr.z - prev.z;
            double t = (std::fabs(dz) > 1e-12) ? ((z_plane - prev.z) / dz) : 0.0;
            t = std::clamp(t, 0.0, 1.0);
            out_pts[out_count++] = Pointf3(
                prev.x + t * (curr.x - prev.x),
                prev.y + t * (curr.y - prev.y),
                z_plane
            );
        }
        if (curr_in) {
            out_pts[out_count++] = curr;
        }
        prev = curr;
        prev_in = curr_in;
    }
    return out_count;
}

/// Exact 2D squared distance from point (px, py) to 2D convex polygon poly[0..n-1].
inline double point_to_convex_poly_xy_dist_sq(double px, double py,
                                              const Pointf3* poly, int n,
                                              Pointf& out_closest) noexcept {
    if (n == 1) {
        out_closest = Pointf(poly[0].x, poly[0].y);
        const double dx = px - poly[0].x;
        const double dy = py - poly[0].y;
        return dx * dx + dy * dy;
    }
    if (n == 2) {
        const double ax = poly[0].x, ay = poly[0].y;
        const double bx = poly[1].x, by = poly[1].y;
        const double vx = bx - ax, vy = by - ay;
        const double len_sq = vx * vx + vy * vy;
        double t = (len_sq > 1e-15) ? (((px - ax) * vx + (py - ay) * vy) / len_sq) : 0.0;
        t = std::clamp(t, 0.0, 1.0);
        out_closest = Pointf(ax + t * vx, ay + t * vy);
        const double dx = px - out_closest.x;
        const double dy = py - out_closest.y;
        return dx * dx + dy * dy;
    }

    // Check if (px, py) lies strictly inside the 2D convex polygon (consistent cross-product signs)
    bool has_pos = false, has_neg = false;
    double best_dist_sq = std::numeric_limits<double>::max();
    Pointf best_pt(poly[0].x, poly[0].y);

    for (int i = 0; i < n; ++i) {
        const Pointf3& a = poly[i];
        const Pointf3& b = poly[(i + 1) % n];
        const double vx = b.x - a.x;
        const double vy = b.y - a.y;
        const double wx = px - a.x;
        const double wy = py - a.y;

        const double cross = vx * wy - vy * wx;
        if (cross > 1e-11) has_pos = true;
        else if (cross < -1e-11) has_neg = true;

        const double len_sq = vx * vx + vy * vy;
        double t = (len_sq > 1e-15) ? ((wx * vx + wy * vy) / len_sq) : 0.0;
        t = std::clamp(t, 0.0, 1.0);
        const double cx = a.x + t * vx;
        const double cy = a.y + t * vy;
        const double d2 = (px - cx) * (px - cx) + (py - cy) * (py - cy);
        if (d2 < best_dist_sq) {
            best_dist_sq = d2;
            best_pt = Pointf(cx, cy);
        }
    }

    // Only treat as interior (distance 0) if polygon has non-degenerate 2D area
    if (!(has_pos && has_neg) && (has_pos || has_neg)) {
        out_closest = Pointf(px, py);
        return 0.0;
    }

    out_closest = best_pt;
    return best_dist_sq;
}

} // namespace

void MeshBVH::build(const TriangleMesh& mesh) {
    triangles_.clear();
    tri_indices_.clear();
    nodes_.clear();
    root_bounds_ = BoundingBoxf3();

    const int n_facets = mesh.stl.stats.number_of_facets;
    if (n_facets <= 0 || mesh.stl.facet_start == nullptr) {
        return;
    }

    triangles_.reserve(static_cast<size_t>(n_facets));
    for (int i = 0; i < n_facets; ++i) {
        const stl_facet& f = mesh.stl.facet_start[i];
        BVHTriangle tri;
        tri.v0 = Pointf3(f.vertex[0].x, f.vertex[0].y, f.vertex[0].z);
        tri.v1 = Pointf3(f.vertex[1].x, f.vertex[1].y, f.vertex[1].z);
        tri.v2 = Pointf3(f.vertex[2].x, f.vertex[2].y, f.vertex[2].z);
        tri.normal = compute_unit_normal(tri.v0, tri.v1, tri.v2);
        if (tri.normal.x == 0.0 && tri.normal.y == 0.0 && tri.normal.z == 0.0) {
            continue; // Skip degenerate zero-area triangles
        }
        tri.centroid = Pointf3(
            (tri.v0.x + tri.v1.x + tri.v2.x) / 3.0,
            (tri.v0.y + tri.v1.y + tri.v2.y) / 3.0,
            (tri.v0.z + tri.v1.z + tri.v2.z) / 3.0
        );
        tri.bbox.merge(tri.v0);
        tri.bbox.merge(tri.v1);
        tri.bbox.merge(tri.v2);
        tri.facet_idx = i;

        root_bounds_.merge(tri.bbox);
        triangles_.push_back(tri);
    }

    if (triangles_.empty()) {
        return;
    }

    tri_indices_.resize(triangles_.size());
    for (size_t i = 0; i < triangles_.size(); ++i) {
        tri_indices_[i] = static_cast<int>(i);
    }

    nodes_.reserve(triangles_.size() * 2);
    build_recursive(0, static_cast<int>(triangles_.size()), 0);
}

int MeshBVH::build_recursive(int first, int count, int depth) {
    const int node_idx = static_cast<int>(nodes_.size());
    nodes_.emplace_back();

    BoundingBoxf3 node_bb;
    BoundingBoxf3 centroid_bb;
    for (int i = 0; i < count; ++i) {
        const BVHTriangle& t = triangles_[tri_indices_[first + i]];
        node_bb.merge(t.bbox);
        centroid_bb.merge(t.centroid);
    }
    nodes_[node_idx].bbox = node_bb;

    constexpr int kMaxLeafSize = 6;
    constexpr int kMaxDepth = 36;
    if (count <= kMaxLeafSize || depth >= kMaxDepth) {
        nodes_[node_idx].left_or_first = first;
        nodes_[node_idx].count = count;
        return node_idx;
    }

    // Choose split axis by largest centroid extent
    const double ex = centroid_bb.max.x - centroid_bb.min.x;
    const double ey = centroid_bb.max.y - centroid_bb.min.y;
    const double ez = centroid_bb.max.z - centroid_bb.min.z;

    int axis = 0;
    double extent = ex;
    if (ey > extent) { axis = 1; extent = ey; }
    if (ez > extent) { axis = 2; extent = ez; }

    auto get_coord = [axis](const Pointf3& p) noexcept -> double {
        return (axis == 0) ? p.x : ((axis == 1) ? p.y : p.z);
    };

    if (extent <= 1e-7) {
        nodes_[node_idx].left_or_first = first;
        nodes_[node_idx].count = count;
        return node_idx;
    }

    // 8-bin SAH partitioning
    constexpr int kBins = 8;
    struct Bin {
        BoundingBoxf3 bb;
        int count = 0;
    };
    std::array<Bin, kBins> bins;
    const double min_c = get_coord(centroid_bb.min);
    const double scale = static_cast<double>(kBins) / extent;

    for (int i = 0; i < count; ++i) {
        const BVHTriangle& t = triangles_[tri_indices_[first + i]];
        int b = static_cast<int>((get_coord(t.centroid) - min_c) * scale);
        b = std::clamp(b, 0, kBins - 1);
        bins[b].count++;
        bins[b].bb.merge(t.bbox);
    }

    std::array<double, kBins - 1> left_area{};
    std::array<int, kBins - 1> left_count{};
    BoundingBoxf3 accum_left;
    int accum_cnt = 0;
    for (int i = 0; i < kBins - 1; ++i) {
        accum_cnt += bins[i].count;
        if (bins[i].count > 0) accum_left.merge(bins[i].bb);
        left_count[i] = accum_cnt;
        left_area[i] = bbox_surface_area(accum_left);
    }

    BoundingBoxf3 accum_right;
    accum_cnt = 0;
    double best_cost = std::numeric_limits<double>::max();
    int best_split_bin = -1;
    for (int i = kBins - 1; i >= 1; --i) {
        accum_cnt += bins[i].count;
        if (bins[i].count > 0) accum_right.merge(bins[i].bb);
        if (left_count[i - 1] == 0 || accum_cnt == 0) continue;
        const double cost = left_count[i - 1] * left_area[i - 1] +
                            accum_cnt * bbox_surface_area(accum_right);
        if (cost < best_cost) {
            best_cost = cost;
            best_split_bin = i;
        }
    }

    int mid = first + count / 2;
    if (best_split_bin > 0) {
        const double split_pos = min_c + best_split_bin / scale;
        auto it = std::partition(
            tri_indices_.begin() + first,
            tri_indices_.begin() + first + count,
            [this, get_coord, split_pos](int idx) {
                return get_coord(triangles_[idx].centroid) < split_pos;
            }
        );
        mid = static_cast<int>(it - tri_indices_.begin());
    }

    if (mid <= first || mid >= first + count) {
        mid = first + count / 2;
        std::nth_element(
            tri_indices_.begin() + first,
            tri_indices_.begin() + mid,
            tri_indices_.begin() + first + count,
            [this, get_coord](int a, int b) {
                return get_coord(triangles_[a].centroid) < get_coord(triangles_[b].centroid);
            }
        );
    }

    const int left_child = build_recursive(first, mid - first, depth + 1);
    const int right_child = build_recursive(mid, first + count - mid, depth + 1);
    nodes_[node_idx].left_or_first = left_child;
    nodes_[node_idx].right = right_child;
    nodes_[node_idx].count = 0;
    return node_idx;
}

bool MeshBVH::raycast_down(double x, double y, double z_start,
                           SupportRayHit& out_hit,
                           int ignore_facet_idx,
                           double min_t) const noexcept {
    out_hit = SupportRayHit{};
    if (nodes_.empty()) return false;

    const double max_allowed_z = z_start - min_t;
    double best_z = -std::numeric_limits<double>::max();
    constexpr double kXYEps = 1e-5;

    std::array<int, 64> stack{};
    int sp = 0;
    stack[sp++] = 0;

    while (sp > 0) {
        const Node& node = nodes_[stack[--sp]];
        if (x < node.bbox.min.x - kXYEps || x > node.bbox.max.x + kXYEps ||
            y < node.bbox.min.y - kXYEps || y > node.bbox.max.y + kXYEps ||
            node.bbox.min.z > max_allowed_z + kXYEps ||
            node.bbox.max.z < best_z - kXYEps) {
            continue;
        }

        if (node.count > 0) {
            for (int i = 0; i < node.count; ++i) {
                const BVHTriangle& tri = triangles_[tri_indices_[node.left_or_first + i]];
                if (tri.facet_idx == ignore_facet_idx) continue;
                if (x < tri.bbox.min.x - kXYEps || x > tri.bbox.max.x + kXYEps ||
                    y < tri.bbox.min.y - kXYEps || y > tri.bbox.max.y + kXYEps ||
                    tri.bbox.max.z < best_z - kXYEps) {
                    continue;
                }
                double hit_z = 0.0;
                if (intersect_vertical_ray_triangle(x, y, tri, hit_z)) {
                    // Guard against grazing adjacent downskin facets right at the ray origin
                    if (tri.normal.z < -0.1 && (z_start - hit_z) < 0.03) {
                        continue;
                    }
                    if (hit_z <= max_allowed_z && hit_z > best_z) {
                        best_z = hit_z;
                        out_hit.hit = true;
                        out_hit.z = static_cast<float>(hit_z);
                        out_hit.distance = static_cast<float>(z_start - hit_z);
                        out_hit.facet_idx = tri.facet_idx;
                        out_hit.normal = tri.normal;
                    }
                }
            }
        } else {
            const Node& left = nodes_[node.left_or_first];
            const Node& right = nodes_[node.right];
            // Visit higher Z child first to tighten best_z pruning faster
            if (left.bbox.max.z < right.bbox.max.z) {
                if (sp < 62) { stack[sp++] = node.left_or_first; stack[sp++] = node.right; }
            } else {
                if (sp < 62) { stack[sp++] = node.right; stack[sp++] = node.left_or_first; }
            }
        }
    }
    return out_hit.hit;
}

bool MeshBVH::raycast_up(double x, double y, double z_start, double z_max,
                         SupportRayHit& out_hit,
                         int ignore_facet_idx,
                         double min_t) const noexcept {
    out_hit = SupportRayHit{};
    if (nodes_.empty()) return false;

    const double min_allowed_z = z_start + min_t;
    double best_z = z_max;
    bool found = false;
    constexpr double kXYEps = 1e-5;

    std::array<int, 64> stack{};
    int sp = 0;
    stack[sp++] = 0;

    while (sp > 0) {
        const Node& node = nodes_[stack[--sp]];
        if (x < node.bbox.min.x - kXYEps || x > node.bbox.max.x + kXYEps ||
            y < node.bbox.min.y - kXYEps || y > node.bbox.max.y + kXYEps ||
            node.bbox.max.z < min_allowed_z - kXYEps ||
            node.bbox.min.z > best_z + kXYEps) {
            continue;
        }

        if (node.count > 0) {
            for (int i = 0; i < node.count; ++i) {
                const BVHTriangle& tri = triangles_[tri_indices_[node.left_or_first + i]];
                if (tri.facet_idx == ignore_facet_idx) continue;
                if (x < tri.bbox.min.x - kXYEps || x > tri.bbox.max.x + kXYEps ||
                    y < tri.bbox.min.y - kXYEps || y > tri.bbox.max.y + kXYEps ||
                    tri.bbox.min.z > best_z + kXYEps) {
                    continue;
                }
                double hit_z = 0.0;
                if (intersect_vertical_ray_triangle(x, y, tri, hit_z)) {
                    if (hit_z >= min_allowed_z && hit_z <= best_z) {
                        best_z = hit_z;
                        found = true;
                        out_hit.hit = true;
                        out_hit.z = static_cast<float>(hit_z);
                        out_hit.distance = static_cast<float>(hit_z - z_start);
                        out_hit.facet_idx = tri.facet_idx;
                        out_hit.normal = tri.normal;
                    }
                }
            }
        } else {
            const Node& left = nodes_[node.left_or_first];
            const Node& right = nodes_[node.right];
            if (left.bbox.min.z > right.bbox.min.z) {
                if (sp < 62) { stack[sp++] = node.left_or_first; stack[sp++] = node.right; }
            } else {
                if (sp < 62) { stack[sp++] = node.right; stack[sp++] = node.left_or_first; }
            }
        }
    }
    return found;
}

bool MeshBVH::probe_surface_near_z(double x, double y, double z_ref, double z_tol,
                                   int normal_z_sign, SupportRayHit& out_hit) const noexcept {
    out_hit = SupportRayHit{};
    if (nodes_.empty()) return false;

    const double z_lo = z_ref - z_tol;
    const double z_hi = z_ref + z_tol;
    double best_abs_dz = z_tol + 1.0;
    constexpr double kXYEps = 1e-5;

    std::array<int, 64> stack{};
    int sp = 0;
    stack[sp++] = 0;

    while (sp > 0) {
        const Node& node = nodes_[stack[--sp]];
        if (x < node.bbox.min.x - kXYEps || x > node.bbox.max.x + kXYEps ||
            y < node.bbox.min.y - kXYEps || y > node.bbox.max.y + kXYEps ||
            node.bbox.max.z < z_lo || node.bbox.min.z > z_hi) {
            continue;
        }

        if (node.count > 0) {
            for (int i = 0; i < node.count; ++i) {
                const BVHTriangle& tri = triangles_[tri_indices_[node.left_or_first + i]];
                if (normal_z_sign < 0 && tri.normal.z >= -1e-4) continue;
                if (normal_z_sign > 0 && tri.normal.z <= +1e-4) continue;
                if (x < tri.bbox.min.x - kXYEps || x > tri.bbox.max.x + kXYEps ||
                    y < tri.bbox.min.y - kXYEps || y > tri.bbox.max.y + kXYEps ||
                    tri.bbox.max.z < z_lo || tri.bbox.min.z > z_hi) {
                    continue;
                }
                double hit_z = 0.0;
                if (intersect_vertical_ray_triangle(x, y, tri, hit_z)) {
                    const double abs_dz = std::fabs(hit_z - z_ref);
                    if (hit_z >= z_lo && hit_z <= z_hi && abs_dz < best_abs_dz) {
                        best_abs_dz = abs_dz;
                        out_hit.hit = true;
                        out_hit.z = static_cast<float>(hit_z);
                        out_hit.distance = static_cast<float>(abs_dz);
                        out_hit.facet_idx = tri.facet_idx;
                        out_hit.normal = tri.normal;
                    }
                }
            }
        } else {
            if (sp < 62) {
                stack[sp++] = node.left_or_first;
                stack[sp++] = node.right;
            }
        }
    }
    return out_hit.hit;
}

double MeshBVH::min_lateral_distance_sq(double x, double y,
                                        double z_min, double z_max,
                                        double search_radius,
                                        Pointf* out_closest_xy) const noexcept {
    const double max_d2 = search_radius * search_radius;
    double best_d2 = max_d2 + 1.0;
    Pointf best_pt(x, y);

    if (nodes_.empty() || z_max <= z_min || search_radius <= 0.0) {
        if (out_closest_xy) *out_closest_xy = best_pt;
        return best_d2;
    }

    std::array<int, 64> stack{};
    int sp = 0;
    stack[sp++] = 0;

    while (sp > 0) {
        const Node& node = nodes_[stack[--sp]];
        if (node.bbox.max.z < z_min || node.bbox.min.z > z_max) {
            continue;
        }

        // Exact lower bound on 2D XY squared distance from (x, y) to node.bbox
        const double dx = (x < node.bbox.min.x) ? (node.bbox.min.x - x)
                        : ((x > node.bbox.max.x) ? (x - node.bbox.max.x) : 0.0);
        const double dy = (y < node.bbox.min.y) ? (node.bbox.min.y - y)
                        : ((y > node.bbox.max.y) ? (y - node.bbox.max.y) : 0.0);
        const double box_d2 = dx * dx + dy * dy;
        if (box_d2 > max_d2 || box_d2 >= best_d2) {
            continue;
        }

        if (node.count > 0) {
            for (int i = 0; i < node.count; ++i) {
                const BVHTriangle& tri = triangles_[tri_indices_[node.left_or_first + i]];
                if (tri.bbox.max.z < z_min || tri.bbox.min.z > z_max) continue;

                const double tdx = (x < tri.bbox.min.x) ? (tri.bbox.min.x - x)
                                 : ((x > tri.bbox.max.x) ? (x - tri.bbox.max.x) : 0.0);
                const double tdy = (y < tri.bbox.min.y) ? (tri.bbox.min.y - y)
                                 : ((y > tri.bbox.max.y) ? (y - tri.bbox.max.y) : 0.0);
                if (tdx * tdx + tdy * tdy >= best_d2) continue;

                // Clip triangle against Z-slab [z_min, z_max]
                Pointf3 buf0[3] = {tri.v0, tri.v1, tri.v2};
                Pointf3 buf1[6];
                Pointf3 buf2[8];
                const int n1 = clip_poly_z(buf0, 3, z_min, true, buf1);
                if (n1 == 0) continue;
                const int n2 = clip_poly_z(buf1, n1, z_max, false, buf2);
                if (n2 == 0) continue;

                Pointf cand_pt;
                const double d2 = point_to_convex_poly_xy_dist_sq(x, y, buf2, n2, cand_pt);
                if (d2 <= max_d2 && d2 < best_d2) {
                    best_d2 = d2;
                    best_pt = cand_pt;
                    if (best_d2 <= 1e-12) {
                        if (out_closest_xy) *out_closest_xy = best_pt;
                        return 0.0;
                    }
                }
            }
        } else {
            if (sp < 62) {
                stack[sp++] = node.left_or_first;
                stack[sp++] = node.right;
            }
        }
    }

    if (out_closest_xy) *out_closest_xy = best_pt;
    return best_d2;
}

bool SupportBuildContext::raycast_down_all(double x, double y, double z_start,
                                           SupportRayHit& out_hit,
                                           int ignore_self_facet_idx,
                                           double min_t,
                                           const MeshBVH** out_hit_bvh) const noexcept {
    out_hit = SupportRayHit{};
    if (out_hit_bvh) *out_hit_bvh = nullptr;

    SupportRayHit best_hit;
    bool any_hit = part_bvh.raycast_down(x, y, z_start, best_hit, ignore_self_facet_idx, min_t);
    const MeshBVH* best_bvh = any_hit ? &part_bvh : nullptr;

    constexpr double kXYEps = 1e-5;
    for (const MeshBVH* nb : neighbor_bvhs) {
        if (nb == nullptr || nb == &part_bvh || nb->empty()) continue;
        const BoundingBoxf3& bb = nb->bounds();
        if (x < bb.min.x - kXYEps || x > bb.max.x + kXYEps ||
            y < bb.min.y - kXYEps || y > bb.max.y + kXYEps ||
            bb.min.z >= z_start - min_t + kXYEps) {
            continue;
        }
        if (any_hit && bb.max.z <= best_hit.z) continue;

        SupportRayHit cand;
        if (nb->raycast_down(x, y, z_start, cand, -1, min_t)) {
            if (!any_hit || cand.z > best_hit.z) {
                best_hit = cand;
                best_bvh = nb;
                any_hit = true;
            }
        }
    }

    if (any_hit) {
        out_hit = best_hit;
        if (out_hit_bvh) *out_hit_bvh = best_bvh;
    }
    return any_hit;
}

double SupportBuildContext::min_lateral_distance_sq_all(double x, double y,
                                                        double z_min, double z_max,
                                                        double search_radius,
                                                        Pointf* out_closest_xy) const noexcept {
    Pointf best_pt(x, y);
    double best_d2 = part_bvh.min_lateral_distance_sq(x, y, z_min, z_max, search_radius, &best_pt);
    if (best_d2 <= 1e-12) {
        if (out_closest_xy) *out_closest_xy = best_pt;
        return 0.0;
    }

    for (const MeshBVH* nb : neighbor_bvhs) {
        if (nb == nullptr || nb == &part_bvh || nb->empty()) continue;
        const BoundingBoxf3& bb = nb->bounds();
        if (bb.max.z < z_min || bb.min.z > z_max) continue;
        if (x < bb.min.x - search_radius || x > bb.max.x + search_radius ||
            y < bb.min.y - search_radius || y > bb.max.y + search_radius) {
            continue;
        }

        Pointf cand_pt(x, y);
        const double cand_d2 = nb->min_lateral_distance_sq(x, y, z_min, z_max, search_radius, &cand_pt);
        if (cand_d2 < best_d2) {
            best_d2 = cand_d2;
            best_pt = cand_pt;
            if (best_d2 <= 1e-12) break;
        }
    }

    if (out_closest_xy) *out_closest_xy = best_pt;
    return best_d2;
}

} // namespace SupportMesh
} // namespace Slic3r
