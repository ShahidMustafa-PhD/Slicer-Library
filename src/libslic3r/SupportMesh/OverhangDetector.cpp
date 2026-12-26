#include "OverhangDetector.hpp"
#include "../ClipperUtils.hpp"
#include "../ExPolygon.hpp"
#include "../Polygon.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <queue>
#include <unordered_map>
#include <utility>

namespace Slic3r {
namespace SupportMesh {

namespace {

struct FacetInfo {
    Pointf3 v0, v1, v2;
    Pointf3 normal;
    Pointf3 centroid;
    double area_3d = 0.0;
    double area_xy = 0.0;
    float min_z = 0.0f;
    float max_z = 0.0f;
    bool valid = false;
};

inline FacetInfo analyze_facet(const stl_facet& f) noexcept {
    FacetInfo info;
    info.v0 = Pointf3(f.vertex[0].x, f.vertex[0].y, f.vertex[0].z);
    info.v1 = Pointf3(f.vertex[1].x, f.vertex[1].y, f.vertex[1].z);
    info.v2 = Pointf3(f.vertex[2].x, f.vertex[2].y, f.vertex[2].z);

    const double ux = info.v1.x - info.v0.x;
    const double uy = info.v1.y - info.v0.y;
    const double uz = info.v1.z - info.v0.z;
    const double vx = info.v2.x - info.v0.x;
    const double vy = info.v2.y - info.v0.y;
    const double vz = info.v2.z - info.v0.z;

    const double cx = uy * vz - uz * vy;
    const double cy = uz * vx - ux * vz;
    const double cz = ux * vy - uy * vx;
    const double norm = std::sqrt(cx * cx + cy * cy + cz * cz);
    if (norm <= 1e-12) {
        return info;
    }

    info.valid = true;
    info.area_3d = 0.5 * norm;
    info.area_xy = 0.5 * std::fabs(cz);
    info.normal = Pointf3(cx / norm, cy / norm, cz / norm);
    info.centroid = Pointf3(
        (info.v0.x + info.v1.x + info.v2.x) / 3.0,
        (info.v0.y + info.v1.y + info.v2.y) / 3.0,
        (info.v0.z + info.v1.z + info.v2.z) / 3.0
    );
    info.min_z = std::min({f.vertex[0].z, f.vertex[1].z, f.vertex[2].z});
    info.max_z = std::max({f.vertex[0].z, f.vertex[1].z, f.vertex[2].z});
    return info;
}

inline bool lift_xy_to_patch(double x, double y,
                             const OverhangPatch& patch,
                             const std::vector<FacetInfo>& facets,
                             Pointf3& out_pt,
                             Pointf3& out_normal,
                             int& out_facet_idx) noexcept {
    bool found_bary = false;
    double lowest_z = 1e30;

    for (int f_idx : patch.facet_indices) {
        const FacetInfo& f = facets[f_idx];
        const double x0 = f.v0.x, y0 = f.v0.y, z0 = f.v0.z;
        const double x1 = f.v1.x, y1 = f.v1.y, z1 = f.v1.z;
        const double x2 = f.v2.x, y2 = f.v2.y, z2 = f.v2.z;

        const double det = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
        if (std::fabs(det) <= 1e-12) continue;

        const double inv_det = 1.0 / det;
        const double w1 = ((x - x0) * (y2 - y0) - (x2 - x0) * (y - y0)) * inv_det;
        const double w2 = ((x1 - x0) * (y - y0) - (x - x0) * (y1 - y0)) * inv_det;
        const double w0 = 1.0 - w1 - w2;
        if (w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4) {
            const double z = w0 * z0 + w1 * z1 + w2 * z2;
            if (z < lowest_z) {
                lowest_z = z;
                out_pt = Pointf3(x, y, z);
                out_normal = f.normal;
                out_facet_idx = f_idx;
                found_bary = true;
            }
        }
    }
    if (found_bary) return true;

    // Nearest facet centroid fallback for points right on Clipper-offset boundary
    double best_d2 = 1e30;
    for (int f_idx : patch.facet_indices) {
        const FacetInfo& f = facets[f_idx];
        const double dx = x - f.centroid.x;
        const double dy = y - f.centroid.y;
        const double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
            best_d2 = d2;
            // Project onto facet plane near centroid
            double z = f.centroid.z;
            if (std::fabs(f.normal.z) > 0.15) {
                z = f.centroid.z - (f.normal.x * dx + f.normal.y * dy) / f.normal.z;
                z = std::clamp(z, static_cast<double>(f.min_z), static_cast<double>(f.max_z));
            }
            out_pt = Pointf3(x, y, z);
            out_normal = f.normal;
            out_facet_idx = f_idx;
        }
    }
    return best_d2 < 1e20;
}

inline void sample_polygon_perimeter(const Polygon& poly,
                                     double pitch_mm,
                                     std::vector<Pointf>& out_xy) {
    if (poly.points.size() < 2 || pitch_mm <= 0.05) return;
    const size_t n = poly.points.size();
    double carry = 0.0;

    for (size_t i = 0; i < n; ++i) {
        const Point& a = poly.points[i];
        const Point& b = poly.points[(i + 1) % n];
        const double ax = unscale(a.x), ay = unscale(a.y);
        const double bx = unscale(b.x), by = unscale(b.y);
        const double seg_len = std::hypot(bx - ax, by - ay);
        if (seg_len <= 1e-6) continue;

        double dist = carry;
        while (dist <= seg_len) {
            const double t = dist / seg_len;
            out_xy.emplace_back(ax + t * (bx - ax), ay + t * (by - ay));
            dist += pitch_mm;
        }
        carry = dist - seg_len;
    }
}

inline bool is_too_close_xy_z(const Pointf3& cand,
                              const std::vector<SupportAnchorSite>& sites,
                              double min_xy_dist,
                              double max_z_group = 3.0) noexcept {
    const double min_d2 = min_xy_dist * min_xy_dist;
    for (const SupportAnchorSite& s : sites) {
        if (std::fabs(cand.z - s.top_point.z) > max_z_group) continue;
        const double dx = cand.x - s.top_point.x;
        const double dy = cand.y - s.top_point.y;
        if (dx * dx + dy * dy < min_d2) {
            return true;
        }
    }
    return false;
}

} // namespace

OverhangDetectionResult OverhangDetector::detect_and_sample(
    const TriangleMesh& elevated_part_mesh,
    const MeshBVH& /*bvh*/,
    const SlmConfig& cfg,
    const std::atomic<bool>* cancel_flag) const {

    OverhangDetectionResult result;
    if (is_support_cancelled(cancel_flag)) return result;
    const int n_facets = elevated_part_mesh.stl.stats.number_of_facets;
    if (n_facets <= 0 || elevated_part_mesh.stl.facet_start == nullptr) {
        return result;
    }

    // Ensure shared vertices & neighbor topology exist on a working copy if needed
    const TriangleMesh* mesh_ptr = &elevated_part_mesh;
    TriangleMesh repaired_copy;
    if (!elevated_part_mesh.repaired ||
        elevated_part_mesh.stl.v_shared == nullptr ||
        elevated_part_mesh.stl.v_indices == nullptr ||
        elevated_part_mesh.stl.neighbors_start == nullptr) {
        repaired_copy = elevated_part_mesh;
        repaired_copy.require_shared_vertices();
        mesh_ptr = &repaired_copy;
    }

    const stl_file& stl = mesh_ptr->stl;
    const int facet_count = stl.stats.number_of_facets;
    std::vector<FacetInfo> facets(static_cast<size_t>(facet_count));
    for (int i = 0; i < facet_count; ++i) {
        facets[i] = analyze_facet(stl.facet_start[i]);
    }

    // Facets resting directly on build plate Z = 0 need no under-supports
    const double z_ground_eps = std::max(0.05, 0.25 * cfg.first_layer_thickness);

    // Angle convention: support_overhang_angle is measured from the horizontal XY build plate
    // (0 deg = flat downward ceiling with n.z = -1.0; 45 deg => n.z = -cos(45 deg) = -0.7071).
    const double crit_rad = cfg.support_overhang_angle * (M_PI / 180.0);
    const double nz_threshold = -std::cos(crit_rad) + 1e-4;

    std::vector<int> facet_patch_id(static_cast<size_t>(facet_count), -1);
    std::vector<uint8_t> is_overhang_facet(static_cast<size_t>(facet_count), 0);

    for (int i = 0; i < facet_count; ++i) {
        if (!facets[i].valid) continue;
        if (facets[i].max_z <= z_ground_eps) continue;
        if (facets[i].normal.z < nz_threshold) {
            is_overhang_facet[i] = 1;
        }
    }

    // =========================================================================
    // 1. Cluster connected 2D overhanging facets into OverhangPatches via BFS
    // =========================================================================
    int next_patch_id = 0;
    for (int seed = 0; seed < facet_count; ++seed) {
        if (!is_overhang_facet[seed] || facet_patch_id[seed] != -1) continue;

        OverhangPatch patch;
        patch.id = next_patch_id++;
        std::queue<int> q;
        q.push(seed);
        facet_patch_id[seed] = patch.id;

        while (!q.empty()) {
            const int cur = q.front();
            q.pop();
            patch.facet_indices.push_back(cur);
            patch.area_3d += facets[cur].area_3d;
            patch.area_xy += facets[cur].area_xy;
            patch.bbox.merge(facets[cur].v0);
            patch.bbox.merge(facets[cur].v1);
            patch.bbox.merge(facets[cur].v2);

            if (stl.neighbors_start != nullptr) {
                for (int e = 0; e < 3; ++e) {
                    const int nb = stl.neighbors_start[cur].neighbor[e];
                    if (nb >= 0 && nb < facet_count &&
                        is_overhang_facet[nb] && facet_patch_id[nb] == -1) {
                        // Keep vertically separated shelves in distinct patches if Z jumps sharply
                        facet_patch_id[nb] = patch.id;
                        q.push(nb);
                    }
                }
            }
        }
        result.patches.push_back(std::move(patch));
    }

    // =========================================================================
    // 2. Sample boundary-first + staggered hexagonal interior anchors per patch
    // =========================================================================
    const double base_spacing = cfg.support_pillar_spacing;
    const double rim_spacing = std::max(cfg.support_pillar_diameter * 1.10, 0.85 * base_spacing);

    for (const OverhangPatch& patch : result.patches) {
        if (is_support_cancelled(cancel_flag)) return result;
        if (patch.facet_indices.empty()) continue;

        // Small overhang patch fallback: single anchor at area-weighted 3D centroid
        if (patch.area_xy < cfg.support_min_island_area) {
            if (patch.area_3d >= 0.01) {
                double wx = 0.0, wy = 0.0, wz = 0.0, nx = 0.0, ny = 0.0, nz = 0.0, wsum = 0.0;
                int best_f = patch.facet_indices.front();
                for (int f_idx : patch.facet_indices) {
                    const FacetInfo& fi = facets[f_idx];
                    const double w = std::max(1e-6, fi.area_3d);
                    wx += w * fi.centroid.x;
                    wy += w * fi.centroid.y;
                    wz += w * fi.centroid.z;
                    nx += w * fi.normal.x;
                    ny += w * fi.normal.y;
                    nz += w * fi.normal.z;
                    wsum += w;
                }
                if (wsum > 0.0) {
                    Pointf3 c(wx / wsum, wy / wsum, wz / wsum);
                    const double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
                    Pointf3 n = (nlen > 1e-9) ? Pointf3(nx / nlen, ny / nlen, nz / nlen)
                                              : Pointf3(0.0, 0.0, -1.0);
                    Pointf3 lifted_pt = c;
                    Pointf3 lifted_n = n;
                    lift_xy_to_patch(c.x, c.y, patch, facets, lifted_pt, lifted_n, best_f);
                    if (lifted_pt.z > z_ground_eps &&
                        !is_too_close_xy_z(lifted_pt, result.anchor_sites, 0.55 * base_spacing)) {
                        SupportAnchorSite site;
                        site.top_point = lifted_pt;
                        site.top_normal = lifted_n;
                        site.patch_id = patch.id;
                        site.source_facet_idx = best_f;
                        site.local_patch_area = patch.area_xy;
                        result.anchor_sites.push_back(site);
                    }
                }
            }
            continue;
        }

        // Build 2D Clipper union of the patch's XY projection
        Polygons raw_polys;
        raw_polys.reserve(patch.facet_indices.size());
        for (int f_idx : patch.facet_indices) {
            const FacetInfo& fi = facets[f_idx];
            if (fi.area_xy <= 1e-8) continue;
            Polygon p;
            p.points.reserve(3);
            p.points.emplace_back(scale_(fi.v0.x), scale_(fi.v0.y));
            p.points.emplace_back(scale_(fi.v1.x), scale_(fi.v1.y));
            p.points.emplace_back(scale_(fi.v2.x), scale_(fi.v2.y));
            p.make_counter_clockwise();
            raw_polys.push_back(std::move(p));
        }

        ExPolygons patch_2d = offset2_ex(raw_polys, +scale_(0.02), -scale_(0.02));
        if (patch_2d.empty()) {
            patch_2d = union_ex(raw_polys, true);
        }

        // Offset inward from overhang rim so breakaway tips don't protrude outside part contour
        const double edge_margin = std::max(0.5 * cfg.support_tip_diameter, cfg.support_edge_offset);
        ExPolygons sample_domain = offset_ex(patch_2d, -static_cast<float>(scale_(edge_margin)));
        if (sample_domain.empty()) {
            // Narrow overhanging rib/strip: shrink margin gently so centerline still gets pillars
            sample_domain = offset_ex(patch_2d, -static_cast<float>(scale_(0.25 * cfg.support_tip_diameter)));
            if (sample_domain.empty()) {
                sample_domain = patch_2d;
            }
        }

        std::vector<SupportAnchorSite> patch_sites;

        // 2a. Boundary rim anchor sampling (resists free-edge thermal curling)
        std::vector<Pointf> rim_candidates;
        for (const ExPolygon& ex : sample_domain) {
            sample_polygon_perimeter(ex.contour, rim_spacing, rim_candidates);
            for (const Polygon& hole : ex.holes) {
                sample_polygon_perimeter(hole, rim_spacing, rim_candidates);
            }
            if (rim_candidates.empty() && !ex.contour.points.empty()) {
                const Point c = ex.contour.centroid();
                rim_candidates.emplace_back(unscale(c.x), unscale(c.y));
            }
        }

        for (const Pointf& xy : rim_candidates) {
            Pointf3 pt3;
            Pointf3 n3;
            int f_idx = -1;
            if (!lift_xy_to_patch(xy.x, xy.y, patch, facets, pt3, n3, f_idx)) continue;
            if (pt3.z <= z_ground_eps) continue;
            if (is_too_close_xy_z(pt3, patch_sites, 0.72 * rim_spacing, 4.0) ||
                is_too_close_xy_z(pt3, result.anchor_sites, 0.60 * rim_spacing, 2.0)) {
                continue;
            }
            SupportAnchorSite site;
            site.top_point = pt3;
            site.top_normal = n3;
            site.patch_id = patch.id;
            site.source_facet_idx = f_idx;
            site.is_boundary_edge = true;
            site.local_patch_area = patch.area_xy;
            patch_sites.push_back(site);
        }

        // 2b. Staggered hexagonal (triangular) interior lattice
        // Avoids straight X/Y rows aligned with recoater blade travel
        const double row_dy = base_spacing * 0.8660254037844386; // sqrt(3)/2
        for (const ExPolygon& ex : sample_domain) {
            const BoundingBox bb = ex.contour.bounding_box();
            const double min_x = unscale(bb.min.x);
            const double max_x = unscale(bb.max.x);
            const double min_y = unscale(bb.min.y);
            const double max_y = unscale(bb.max.y);

            int row = 0;
            for (double y = min_y + 0.25 * row_dy; y <= max_y + 1e-6; y += row_dy, ++row) {
                const double x_offset = (row % 2 != 0) ? (0.5 * base_spacing) : 0.0;
                for (double x = min_x + x_offset; x <= max_x + 1e-6; x += base_spacing) {
                    const Point scaled_pt(scale_(x), scale_(y));
                    if (!ex.contains(scaled_pt)) continue;

                    Pointf3 pt3;
                    Pointf3 n3;
                    int f_idx = -1;
                    if (!lift_xy_to_patch(x, y, patch, facets, pt3, n3, f_idx)) continue;
                    if (pt3.z <= z_ground_eps) continue;
                    if (is_too_close_xy_z(pt3, patch_sites, 0.65 * base_spacing, 4.0) ||
                        is_too_close_xy_z(pt3, result.anchor_sites, 0.60 * base_spacing, 2.0)) {
                        continue;
                    }

                    SupportAnchorSite site;
                    site.top_point = pt3;
                    site.top_normal = n3;
                    site.patch_id = patch.id;
                    site.source_facet_idx = f_idx;
                    site.local_patch_area = patch.area_xy;
                    patch_sites.push_back(site);
                }
            }

            // Guarantee at least 1 anchor per ExPolygon island
            if (patch_sites.empty() && !ex.contour.points.empty()) {
                const Point c = ex.contour.centroid();
                Pointf3 pt3;
                Pointf3 n3;
                int f_idx = -1;
                if (lift_xy_to_patch(unscale(c.x), unscale(c.y), patch, facets, pt3, n3, f_idx) &&
                    pt3.z > z_ground_eps) {
                    SupportAnchorSite site;
                    site.top_point = pt3;
                    site.top_normal = n3;
                    site.patch_id = patch.id;
                    site.source_facet_idx = f_idx;
                    site.local_patch_area = patch.area_xy;
                    patch_sites.push_back(site);
                }
            }
        }

        result.anchor_sites.insert(result.anchor_sites.end(), patch_sites.begin(), patch_sites.end());
    }

    // =========================================================================
    // 3. 1D Sharp Overhanging Crease / Ridge Edge Detection
    // =========================================================================
    if (cfg.support_detect_sharp_edges && stl.v_shared != nullptr && stl.v_indices != nullptr) {
        struct EdgeRef {
            int f1 = -1;
            int opp1 = -1;
            int f2 = -1;
            int opp2 = -1;
        };
        std::map<std::pair<int, int>, EdgeRef> edge_map;

        for (int f_idx = 0; f_idx < facet_count; ++f_idx) {
            if (!facets[f_idx].valid) continue;
            const int iv[3] = {
                stl.v_indices[f_idx].vertex[0],
                stl.v_indices[f_idx].vertex[1],
                stl.v_indices[f_idx].vertex[2]
            };
            for (int e = 0; e < 3; ++e) {
                int a = iv[e];
                int b = iv[(e + 1) % 3];
                const int opp = iv[(e + 2) % 3];
                if (a == b) continue;
                if (a > b) std::swap(a, b);
                EdgeRef& ref = edge_map[{a, b}];
                if (ref.f1 == -1) {
                    ref.f1 = f_idx;
                    ref.opp1 = opp;
                } else if (ref.f2 == -1) {
                    ref.f2 = f_idx;
                    ref.opp2 = opp;
                }
            }
        }

        const double max_edge_tan = std::tan(crit_rad);
        for (const auto& kv : edge_map) {
            if (is_support_cancelled(cancel_flag)) return result;
            const EdgeRef& ref = kv.second;
            if (ref.f1 < 0 || ref.f2 < 0) continue;
            // Skip if either adjacent facet was already covered by an area overhang patch
            if (is_overhang_facet[ref.f1] || is_overhang_facet[ref.f2]) continue;

            const FacetInfo& fi1 = facets[ref.f1];
            const FacetInfo& fi2 = facets[ref.f2];
            if (fi1.normal.z > -0.05 || fi2.normal.z > -0.05) continue;

            const stl_vertex& va = stl.v_shared[kv.first.first];
            const stl_vertex& vb = stl.v_shared[kv.first.second];
            if (std::max(va.z, vb.z) <= z_ground_eps) continue;

            const stl_vertex& vo1 = stl.v_shared[ref.opp1];
            const stl_vertex& vo2 = stl.v_shared[ref.opp2];
            const double edge_max_z = std::max(va.z, vb.z);
            const double edge_mid_z = 0.5 * (va.z + vb.z);
            if (vo1.z <= edge_mid_z + 1e-3 || vo2.z <= edge_mid_z + 1e-3) continue;
            if (vo1.z < edge_max_z - 1e-3 && vo2.z < edge_max_z - 1e-3) continue;

            const double len_xy = std::hypot(vb.x - va.x, vb.y - va.y);
            if (len_xy <= 0.15) continue;
            const double slope = std::fabs(vb.z - va.z) / len_xy;
            if (slope > max_edge_tan) continue;

            OverhangEdgeSegment seg;
            seg.a = Pointf3(va.x, va.y, va.z);
            seg.b = Pointf3(vb.x, vb.y, vb.z);
            Pointf3 avg_n(fi1.normal.x + fi2.normal.x,
                          fi1.normal.y + fi2.normal.y,
                          fi1.normal.z + fi2.normal.z);
            const double nlen = std::sqrt(avg_n.x * avg_n.x + avg_n.y * avg_n.y + avg_n.z * avg_n.z);
            seg.avg_normal = (nlen > 1e-9) ? Pointf3(avg_n.x / nlen, avg_n.y / nlen, avg_n.z / nlen)
                                           : Pointf3(0.0, 0.0, -1.0);
            seg.facet_a = ref.f1;
            result.sharp_edges.push_back(seg);

            // Sample anchors along this unsupported downward knife-edge
            const double len_3d = std::sqrt(len_xy * len_xy + (vb.z - va.z) * (vb.z - va.z));
            const int n_steps = std::max(1, static_cast<int>(std::floor(len_3d / rim_spacing)));
            for (int s = 0; s <= n_steps; ++s) {
                const double t = (n_steps == 0) ? 0.5 : (static_cast<double>(s) / n_steps);
                Pointf3 pt(va.x + t * (vb.x - va.x),
                           va.y + t * (vb.y - va.y),
                           va.z + t * (vb.z - va.z));
                if (pt.z <= z_ground_eps) continue;
                if (is_too_close_xy_z(pt, result.anchor_sites, 0.60 * base_spacing, 2.0)) continue;

                SupportAnchorSite site;
                site.top_point = pt;
                site.top_normal = seg.avg_normal;
                site.source_facet_idx = ref.f1;
                site.is_boundary_edge = true;
                site.local_patch_area = cfg.support_min_island_area;
                result.anchor_sites.push_back(site);
            }
        }
    }

    // =========================================================================
    // 4. 0D Isolated Local Minima (Floating Islands / Inverted Cone Apexes)
    // =========================================================================
    if (cfg.support_detect_local_minima &&
        stl.v_shared != nullptr && stl.v_indices != nullptr &&
        stl.stats.shared_vertices > 0) {

        const int n_verts = stl.stats.shared_vertices;
        std::vector<std::vector<int>> adj(static_cast<size_t>(n_verts));
        std::vector<int> vert_rep_facet(static_cast<size_t>(n_verts), -1);

        for (int f_idx = 0; f_idx < facet_count; ++f_idx) {
            if (!facets[f_idx].valid) continue;
            const int iv[3] = {
                stl.v_indices[f_idx].vertex[0],
                stl.v_indices[f_idx].vertex[1],
                stl.v_indices[f_idx].vertex[2]
            };
            for (int k = 0; k < 3; ++k) {
                const int u = iv[k];
                const int v = iv[(k + 1) % 3];
                if (u < 0 || u >= n_verts || v < 0 || v >= n_verts || u == v) continue;
                adj[u].push_back(v);
                adj[v].push_back(u);
                if (vert_rep_facet[u] == -1 || facets[f_idx].normal.z < facets[vert_rep_facet[u]].normal.z) {
                    vert_rep_facet[u] = f_idx;
                }
            }
        }

        // Plateau-aware connected-component minimum test so flat tiny island bases are caught too
        constexpr float kZEqTol = 1e-4f;
        std::vector<uint8_t> visited(static_cast<size_t>(n_verts), 0);

        for (int v0 = 0; v0 < n_verts; ++v0) {
            if ((v0 & 511) == 0 && is_support_cancelled(cancel_flag)) return result;
            if (visited[v0] || adj[v0].empty()) continue;
            const float z0 = stl.v_shared[v0].z;
            if (z0 <= z_ground_eps) {
                visited[v0] = 1;
                continue;
            }

            std::vector<int> plateau;
            std::queue<int> q;
            q.push(v0);
            visited[v0] = 1;
            bool is_strict_minimum = true;

            while (!q.empty()) {
                const int u = q.front();
                q.pop();
                plateau.push_back(u);

                for (int nb : adj[u]) {
                    const float z_nb = stl.v_shared[nb].z;
                    if (std::fabs(z_nb - z0) <= kZEqTol) {
                        if (!visited[nb]) {
                            visited[nb] = 1;
                            q.push(nb);
                        }
                    } else if (z_nb < z0 - kZEqTol) {
                        is_strict_minimum = false;
                    }
                }
            }

            if (!is_strict_minimum || plateau.empty()) continue;

            // Compute plateau centroid
            double sx = 0.0, sy = 0.0, sz = 0.0;
            for (int u : plateau) {
                sx += stl.v_shared[u].x;
                sy += stl.v_shared[u].y;
                sz += stl.v_shared[u].z;
            }
            const double inv_n = 1.0 / static_cast<double>(plateau.size());
            Pointf3 min_pt(sx * inv_n, sy * inv_n, sz * inv_n);
            const int rep_f = vert_rep_facet[plateau.front()];

            LocalMinimumSite lms;
            lms.point = min_pt;
            lms.representative_facet = rep_f;
            if (rep_f >= 0) lms.avg_normal = facets[rep_f].normal;
            result.local_minima.push_back(lms);

            // Mandatory pin anchor if no existing anchor covers this floating minimum
            if (!is_too_close_xy_z(min_pt, result.anchor_sites, 0.55 * base_spacing, 1.5)) {
                SupportAnchorSite site;
                site.top_point = min_pt;
                site.top_normal = Pointf3(0.0, 0.0, -1.0); // Keep tip vertical on 0D apexes
                site.source_facet_idx = rep_f;
                site.is_local_minimum = true;
                site.local_patch_area = 0.0;
                result.anchor_sites.push_back(site);
            }
        }
    }

    return result;
}

} // namespace SupportMesh
} // namespace Slic3r
