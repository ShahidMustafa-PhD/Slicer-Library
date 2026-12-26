#include "SupportMeshBuilder.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace Slic3r {
namespace SupportMesh {

void SupportMeshBuilder::build_unit_profile(PillarShape shape,
                                            int circle_facets,
                                            std::vector<Pointf>& out_unit_ccw) {
    out_unit_ccw.clear();

    if (shape == PillarShape::Square) {
        // Equal-area square half-width w = R * sqrt(pi) / 2 ~= 0.886227 * R
        constexpr double w = 0.886226925452758;
        out_unit_ccw.emplace_back(+w, -w);
        out_unit_ccw.emplace_back(+w, +w);
        out_unit_ccw.emplace_back(-w, +w);
        out_unit_ccw.emplace_back(-w, -w);
        return;
    }

    if (shape == PillarShape::Cross) {
        // 12-vertex star-convex cruciform ('+') profile; (0,0) lies strictly in kernel
        constexpr double r = 1.05;
        constexpr double t = 0.38;
        out_unit_ccw.emplace_back(+r, -t);
        out_unit_ccw.emplace_back(+r, +t);
        out_unit_ccw.emplace_back(+t, +t);
        out_unit_ccw.emplace_back(+t, +r);
        out_unit_ccw.emplace_back(-t, +r);
        out_unit_ccw.emplace_back(-t, +t);
        out_unit_ccw.emplace_back(-r, +t);
        out_unit_ccw.emplace_back(-r, -t);
        out_unit_ccw.emplace_back(-t, -t);
        out_unit_ccw.emplace_back(-t, -r);
        out_unit_ccw.emplace_back(+t, -r);
        out_unit_ccw.emplace_back(+t, -t);
        return;
    }

    // Default: Cylinder (CCW regular M-gon; supports low-res 4..64 facets cleanly)
    const int m = std::clamp(circle_facets, 4, 64);
    out_unit_ccw.reserve(static_cast<size_t>(m));
    const double dphi = (2.0 * M_PI) / static_cast<double>(m);
    for (int j = 0; j < m; ++j) {
        const double phi = dphi * static_cast<double>(j);
        out_unit_ccw.emplace_back(std::cos(phi), std::sin(phi));
    }
}

void SupportMeshBuilder::add_frustum_stack(const Pointf& center_xy,
                                           const std::vector<RingSpec>& rings,
                                           PillarShape shape,
                                           int circle_facets) {
    if (rings.size() < 2) return;
    std::vector<ObliqueRingSpec> ob_rings;
    ob_rings.reserve(rings.size());
    for (const RingSpec& r : rings) {
        ob_rings.push_back(ObliqueRingSpec{
            center_xy.x, center_xy.y, r.z_center, r.radius, r.slope_gx, r.slope_gy
        });
    }
    add_oblique_frustum_stack(ob_rings, shape, circle_facets);
}

void SupportMeshBuilder::add_oblique_frustum_stack(const std::vector<ObliqueRingSpec>& rings,
                                                   PillarShape shape,
                                                   int circle_facets) {
    if (rings.size() < 2) return;

    std::vector<Pointf> unit_ccw;
    build_unit_profile(shape, circle_facets, unit_ccw);
    const int m = static_cast<int>(unit_ccw.size());
    if (m < 3) return;

    const size_t k = rings.size();
    std::vector<std::vector<Pointf3>> ring_pts(k, std::vector<Pointf3>(static_cast<size_t>(m)));

    constexpr double kMinRingDz = 2.0e-4; // 0.2 um minimum axial separation
    constexpr double kMinRadius = 0.04;   // 40 um minimum positive radius

    for (size_t r = 0; r < k; ++r) {
        const double rad = std::max(kMinRadius, rings[r].radius);
        const double gx = rings[r].slope_gx;
        const double gy = rings[r].slope_gy;
        const double zc = rings[r].z_center;
        const double cx = rings[r].cx;
        const double cy = rings[r].cy;

        for (int j = 0; j < m; ++j) {
            const double dx = rad * unit_ccw[j].x;
            const double dy = rad * unit_ccw[j].y;
            double z = zc + gx * dx + gy * dy;
            if (r > 0) {
                z = std::max(z, ring_pts[r - 1][j].z + kMinRingDz);
            }
            ring_pts[r][j] = Pointf3(cx + dx, cy + dy, z);
        }
    }

    // Compute exact coplanar centers for bottom and top caps
    double bot_x = 0.0, bot_y = 0.0, bot_z = 0.0;
    double top_x = 0.0, top_y = 0.0, top_z = 0.0;
    for (int j = 0; j < m; ++j) {
        bot_x += ring_pts.front()[j].x;
        bot_y += ring_pts.front()[j].y;
        bot_z += ring_pts.front()[j].z;
        top_x += ring_pts.back()[j].x;
        top_y += ring_pts.back()[j].y;
        top_z += ring_pts.back()[j].z;
    }
    const double inv_m = 1.0 / static_cast<double>(m);
    const Pointf3 bot_center(bot_x * inv_m, bot_y * inv_m, bot_z * inv_m);
    const Pointf3 top_center(top_x * inv_m, top_y * inv_m, top_z * inv_m);

    const int base_idx = static_cast<int>(vertices_.size());
    const int bot_center_id = base_idx;
    vertices_.push_back(bot_center);

    for (size_t r = 0; r < k; ++r) {
        for (int j = 0; j < m; ++j) {
            vertices_.push_back(ring_pts[r][j]);
        }
    }

    const int top_center_id = static_cast<int>(vertices_.size());
    vertices_.push_back(top_center);

    auto ring_vid = [base_idx, m](size_t r, int j) noexcept -> int {
        return base_idx + 1 + static_cast<int>(r) * m + j;
    };

    // 1. Bottom cap triangles (outward normal along -Z)
    for (int j = 0; j < m; ++j) {
        const int j_next = (j + 1) % m;
        facets_.emplace_back(bot_center_id, ring_vid(0, j_next), ring_vid(0, j));
    }

    // 2. Lateral quad strips (2 outward-oriented CCW triangles per sector)
    for (size_t r = 0; r + 1 < k; ++r) {
        for (int j = 0; j < m; ++j) {
            const int j_next = (j + 1) % m;
            const int v00 = ring_vid(r,     j);
            const int v01 = ring_vid(r,     j_next);
            const int v11 = ring_vid(r + 1, j_next);
            const int v10 = ring_vid(r + 1, j);

            facets_.emplace_back(v00, v01, v11);
            facets_.emplace_back(v00, v11, v10);
        }
    }

    // 3. Top cap triangles (outward normal along +Z)
    const size_t top_r = k - 1;
    for (int j = 0; j < m; ++j) {
        const int j_next = (j + 1) % m;
        facets_.emplace_back(top_center_id, ring_vid(top_r, j), ring_vid(top_r, j_next));
    }
}

void SupportMeshBuilder::add_wall_panel(const Pointf& p0,
                                        const Pointf& p1,
                                        double wall_thickness,
                                        double tip_thickness,
                                        double z_bot0,
                                        double z_bot1,
                                        double z_top0,
                                        double z_top1,
                                        double top_taper_height,
                                        double bot_taper_height,
                                        double base_flare_thickness,
                                        double base_flare_height) {
    const double dx = p1.x - p0.x;
    const double dy = p1.y - p0.y;
    const double len = std::hypot(dx, dy);
    if (len < 0.08) return;

    const double h0 = z_top0 - z_bot0;
    const double h1 = z_top1 - z_bot1;
    if (h0 < 0.15 && h1 < 0.15) return;

    // Unit tangent t = (tx, ty) along p0->p1 and left normal n = (-ty, tx)
    // CCW rectangle in XY around segment:
    //   j=0: p0 - hw*n  (right of p0)
    //   j=1: p1 - hw*n  (right of p1)
    //   j=2: p1 + hw*n  (left  of p1)
    //   j=3: p0 + hw*n  (left  of p0)
    const double tx = dx / len;
    const double ty = dy / len;
    const double nx = -ty;
    const double ny = tx;

    const double hw_main = std::max(0.08, 0.5 * wall_thickness);
    const double hw_tip  = std::clamp(0.5 * tip_thickness, 0.06, hw_main);

    struct WallLevel {
        double hw;
        double z0;
        double z1;
    };
    std::vector<WallLevel> levels;
    levels.reserve(4);

    const double min_h = std::max(0.15, std::min(h0, h1));
    if (base_flare_height > 0.05 && base_flare_thickness > wall_thickness &&
        std::fabs(z_bot0) < 1e-3 && std::fabs(z_bot1) < 1e-3 &&
        min_h > base_flare_height + top_taper_height + 0.25) {
        levels.push_back(WallLevel{0.5 * base_flare_thickness, 0.0, 0.0});
        levels.push_back(WallLevel{hw_main, base_flare_height, base_flare_height});
    } else if (bot_taper_height > 0.05 && min_h > bot_taper_height + top_taper_height + 0.25) {
        levels.push_back(WallLevel{hw_tip, z_bot0, z_bot1});
        levels.push_back(WallLevel{hw_main, z_bot0 + bot_taper_height, z_bot1 + bot_taper_height});
    } else {
        levels.push_back(WallLevel{hw_main, z_bot0, z_bot1});
    }

    if (top_taper_height > 0.05 && min_h > top_taper_height + 0.25) {
        const double zs0 = std::max(levels.back().z0 + 1e-3, z_top0 - top_taper_height);
        const double zs1 = std::max(levels.back().z1 + 1e-3, z_top1 - top_taper_height);
        levels.push_back(WallLevel{hw_main, zs0, zs1});
        levels.push_back(WallLevel{hw_tip, z_top0, z_top1});
    } else {
        levels.push_back(WallLevel{hw_tip, z_top0, z_top1});
    }

    const size_t k = levels.size();
    constexpr int m = 4;
    constexpr double kMinDz = 2.0e-4;
    std::vector<std::vector<Pointf3>> ring_pts(k, std::vector<Pointf3>(m));

    for (size_t r = 0; r < k; ++r) {
        const double hw = levels[r].hw;
        const double z0 = levels[r].z0;
        const double z1 = levels[r].z1;

        Pointf3 cand[4] = {
            Pointf3(p0.x - hw * nx, p0.y - hw * ny, z0),
            Pointf3(p1.x - hw * nx, p1.y - hw * ny, z1),
            Pointf3(p1.x + hw * nx, p1.y + hw * ny, z1),
            Pointf3(p0.x + hw * nx, p0.y + hw * ny, z0)
        };
        for (int j = 0; j < m; ++j) {
            if (r > 0) {
                cand[j].z = std::max(cand[j].z, ring_pts[r - 1][j].z + kMinDz);
            }
            ring_pts[r][j] = cand[j];
        }
    }

    const int base_idx = static_cast<int>(vertices_.size());
    for (size_t r = 0; r < k; ++r) {
        for (int j = 0; j < m; ++j) {
            vertices_.push_back(ring_pts[r][j]);
        }
    }

    auto vid = [base_idx](size_t r, int j) noexcept -> int {
        return base_idx + static_cast<int>(r) * 4 + j;
    };

    // Bottom quad (outward normal -Z): (0, 3, 2) and (0, 2, 1)
    facets_.emplace_back(vid(0, 0), vid(0, 3), vid(0, 2));
    facets_.emplace_back(vid(0, 0), vid(0, 2), vid(0, 1));

    // Lateral walls (CCW outward)
    for (size_t r = 0; r + 1 < k; ++r) {
        for (int j = 0; j < m; ++j) {
            const int j_next = (j + 1) % m;
            facets_.emplace_back(vid(r, j), vid(r, j_next), vid(r + 1, j_next));
            facets_.emplace_back(vid(r, j), vid(r + 1, j_next), vid(r + 1, j));
        }
    }

    // Top quad (outward normal +Z): (0, 1, 2) and (0, 2, 3)
    const size_t tr = k - 1;
    facets_.emplace_back(vid(tr, 0), vid(tr, 1), vid(tr, 2));
    facets_.emplace_back(vid(tr, 0), vid(tr, 2), vid(tr, 3));
}

void SupportMeshBuilder::compute_fast_metrics(double& out_volume_mm3,
                                              double& out_min_z_mm,
                                              double& out_max_z_mm) const noexcept {
    out_volume_mm3 = 0.0;
    out_min_z_mm   = 0.0;
    out_max_z_mm   = 0.0;
    if (vertices_.empty() || facets_.empty()) {
        return;
    }

    double min_z =  1.0e30;
    double max_z = -1.0e30;
    for (const Pointf3& v : vertices_) {
        if (v.z < min_z) min_z = v.z;
        if (v.z > max_z) max_z = v.z;
    }
    out_min_z_mm = min_z;
    out_max_z_mm = max_z;

    double signed_vol_6 = 0.0;
    const size_t n_verts = vertices_.size();
    for (const Point3& f : facets_) {
        if (f.x < 0 || f.y < 0 || f.z < 0) continue;
        const size_t i0 = static_cast<size_t>(f.x);
        const size_t i1 = static_cast<size_t>(f.y);
        const size_t i2 = static_cast<size_t>(f.z);
        if (i0 >= n_verts || i1 >= n_verts || i2 >= n_verts) continue;

        const Pointf3& v0 = vertices_[i0];
        const Pointf3& v1 = vertices_[i1];
        const Pointf3& v2 = vertices_[i2];

        // Signed 6 * tetrahedron volume from origin: v0 . (v1 x v2)
        signed_vol_6 += v0.x * (v1.y * v2.z - v1.z * v2.y)
                      + v0.y * (v1.z * v2.x - v1.x * v2.z)
                      + v0.z * (v1.x * v2.y - v1.y * v2.x);
    }
    out_volume_mm3 = std::fabs(signed_vol_6) / 6.0;
}

TriangleMesh SupportMeshBuilder::build_triangle_mesh(bool* out_is_manifold,
                                                     float* out_volume_mm3) const {
    if (vertices_.empty() || facets_.empty()) {
        if (out_is_manifold) *out_is_manifold = true;
        if (out_volume_mm3)  *out_volume_mm3  = 0.0f;
        return TriangleMesh();
    }

    TriangleMesh mesh(vertices_, facets_);

    // admesh repair runs the exact edge-connectivity check, computes normals,
    // neighbors and volume. On a correctly built closed ring-stack 2-manifold it
    // performs zero fixes, so needed_repair() == false certifies watertightness.
    mesh.repair();
    const float vol = mesh.volume();
    const bool clean = mesh.is_manifold() && !mesh.needed_repair();

    if (out_is_manifold) *out_is_manifold = clean;
    if (out_volume_mm3)  *out_volume_mm3  = vol;
    return mesh;
}

bool SupportMeshBuilder::export_mesh_to_file(const TriangleMesh& mesh_slice_space,
                                             const Pointf& world_xy_shift,
                                             const std::filesystem::path& output_path) {
    if (mesh_slice_space.facets_count() == 0) {
        return false;
    }

    try {
        std::error_code ec;
        if (output_path.has_parent_path()) {
            std::filesystem::create_directories(output_path.parent_path(), ec);
        }

        TriangleMesh exported = mesh_slice_space;
        if (std::fabs(world_xy_shift.x) > 1e-7 || std::fabs(world_xy_shift.y) > 1e-7) {
            exported.translate(static_cast<float>(world_xy_shift.x),
                               static_cast<float>(world_xy_shift.y),
                               0.0f);
        }

        std::string ext = output_path.extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (ext == ".obj") {
            exported.WriteOBJFile(output_path.string());
        } else {
            exported.write_binary(output_path.string());
        }
        return std::filesystem::exists(output_path, ec);
    } catch (const std::exception& e) {
        std::cerr << "SupportMeshBuilder: failed to export support mesh to '"
                  << output_path.string() << "': " << e.what() << std::endl;
        return false;
    }
}

} // namespace SupportMesh
} // namespace Slic3r
