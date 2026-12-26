#include "PillarSupportGenerator.hpp"
#include "TreeSupportGenerator.hpp"
#include "BlockSupportGenerator.hpp"
#include "ContourSupportGenerator.hpp"
#include "GussetSupportGenerator.hpp"
#include "MeshBVH.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>

namespace Slic3r {
namespace SupportMesh {

namespace {

/// Estimate local surface tangent plane slopes (dz/dx, dz/dy) around (x, y, z_center)
/// via 4-point cardinal BVH probing with analytic normal fallback and 65-deg slope clamp.
inline void estimate_surface_slope(const MeshBVH& bvh,
                                   double x, double y, double z_center,
                                   const Pointf3& fallback_normal,
                                   double probe_radius,
                                   int normal_z_sign,
                                   double& out_gx,
                                   double& out_gy) noexcept {
    constexpr double kMaxSlope = 2.1445069; // tan(65 deg) safety cap

    double gx = 0.0;
    double gy = 0.0;
    if (std::fabs(fallback_normal.z) > 0.25) {
        gx = -fallback_normal.x / fallback_normal.z;
        gy = -fallback_normal.y / fallback_normal.z;
    }

    if (probe_radius > 0.03) {
        const double z_tol = std::max(0.4, 2.5 * probe_radius);
        SupportRayHit hx_pos, hx_neg, hy_pos, hy_neg;
        const bool ok_xp = bvh.probe_surface_near_z(x + probe_radius, y, z_center, z_tol, normal_z_sign, hx_pos);
        const bool ok_xn = bvh.probe_surface_near_z(x - probe_radius, y, z_center, z_tol, normal_z_sign, hx_neg);
        const bool ok_yp = bvh.probe_surface_near_z(x, y + probe_radius, z_center, z_tol, normal_z_sign, hy_pos);
        const bool ok_yn = bvh.probe_surface_near_z(x, y - probe_radius, z_center, z_tol, normal_z_sign, hy_neg);

        if (ok_xp && ok_xn) {
            gx = (static_cast<double>(hx_pos.z) - static_cast<double>(hx_neg.z)) / (2.0 * probe_radius);
        }
        if (ok_yp && ok_yn) {
            gy = (static_cast<double>(hy_pos.z) - static_cast<double>(hy_neg.z)) / (2.0 * probe_radius);
        }
    }

    const double mag = std::hypot(gx, gy);
    if (mag > kMaxSlope && mag > 1e-9) {
        const double scale = kMaxSlope / mag;
        gx *= scale;
        gy *= scale;
    }
    out_gx = gx;
    out_gy = gy;
}

} // namespace

std::unique_ptr<ISupportMeshGenerator> SupportGeneratorFactory::create(const std::string& support_type) {
    std::string key = support_type;
    std::transform(key.begin(), key.end(), key.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (key == "tree" || key == "cone" || key == "branch" || key == "bouquet") {
        return std::make_unique<TreeSupportGenerator>();
    }
    if (key == "block" || key == "grid" || key == "hatch") {
        return std::make_unique<BlockSupportGenerator>();
    }
    if (key == "contour" || key == "line" || key == "perimeter") {
        return std::make_unique<ContourSupportGenerator>();
    }
    if (key == "gusset" || key == "fin" || key == "web") {
        return std::make_unique<GussetSupportGenerator>();
    }
    return std::make_unique<PillarSupportGenerator>();
}

SupportMeshStats PillarSupportGenerator::generate(const SupportBuildContext& ctx,
                                                  const OverhangDetectionResult& detection,
                                                  SupportMeshBuilder& builder) const {
    SupportMeshStats stats;
    stats.total_sites = detection.anchor_sites.size();
    if (detection.anchor_sites.empty()) {
        return stats;
    }

    const SlmConfig& cfg = ctx.config;
    const MeshBVH& bvh = ctx.part_bvh;
    const PillarShape shape = parse_pillar_shape(cfg.support_pillar_shape);
    const int circle_facets = cfg.support_circle_facets;

    const double r_shaft_nom = 0.5 * cfg.support_pillar_diameter;
    const double r_shaft_min = 0.5 * cfg.support_min_pillar_diameter;
    const double r_tip_nom   = 0.5 * cfg.support_tip_diameter;
    const double r_base_nom  = 0.5 * cfg.support_base_diameter;
    const double tip_h_nom   = cfg.support_tip_height;
    const double base_h_nom  = cfg.support_base_height;
    const double pen_z       = cfg.support_tooth_penetration;
    const double xy_clear    = cfg.support_xy_clearance;
    const double min_gap_h   = std::max(0.30, 1.5 * cfg.layer_thickness);

    builder.reserve_pillars(detection.anchor_sites.size(), circle_facets);

    for (const SupportAnchorSite& site : detection.anchor_sites) {
        if (ctx.is_cancelled()) return stats;
        double px = site.top_point.x;
        double py = site.top_point.y;
        double z_top = site.top_point.z;
        Pointf3 top_normal = site.top_normal;
        int src_facet = site.source_facet_idx;

        if (z_top <= min_gap_h) {
            stats.skipped_short_gaps++;
            continue;
        }

        // 1. Downward raycast from top contact point to BuildPlate (Z=0) or lower PartUpskin
        SupportRayHit down_hit;
        AnchorTarget target = AnchorTarget::BuildPlate;
        double z_bot = 0.0;
        Pointf3 bot_normal(0.0, 0.0, 1.0);
        const MeshBVH* hit_bot_bvh = &bvh;

        if (ctx.raycast_down_all(px, py, z_top, down_hit, src_facet, 2.0e-3, &hit_bot_bvh)) {
            if (cfg.support_buildplate_only) {
                continue; // User disabled part-to-part supports
            }
            target = AnchorTarget::PartUpskin;
            z_bot = std::max(0.0, static_cast<double>(down_hit.z));
            bot_normal = down_hit.normal;
        }

        double gap_h = z_top - z_bot;
        if (gap_h < min_gap_h) {
            stats.skipped_short_gaps++;
            continue;
        }

        // Choose nominal shaft radius (slimmer for isolated 0D pin apexes / tiny islands)
        double r_shaft = r_shaft_nom;
        if (site.is_local_minimum || (site.local_patch_area > 0.0 && site.local_patch_area < M_PI * r_shaft_nom * r_shaft_nom)) {
            r_shaft = std::max(r_shaft_min, std::min(r_shaft_nom, 0.75 * r_shaft_nom));
        }

        // 2. Lateral XY wall clearance check along the middle shaft interval
        const double end_guard = std::min(0.35 * gap_h, std::max(0.4, tip_h_nom));
        const double z_check_lo = z_bot + ((target == AnchorTarget::PartUpskin) ? end_guard : 0.05);
        const double z_check_hi = z_top - end_guard;

        if (z_check_hi > z_check_lo + 0.05) {
            const double req_clear = r_shaft + xy_clear;
            Pointf wall_xy;
            double d2 = ctx.min_lateral_distance_sq_all(px, py, z_check_lo, z_check_hi, req_clear, &wall_xy);
            if (d2 < req_clear * req_clear) {
                bool adjusted = false;
                const double dist = std::sqrt(std::max(0.0, d2));
                double ux = px - wall_xy.x;
                double uy = py - wall_xy.y;
                const double ulen = std::hypot(ux, uy);

                // 2a. Attempt radial outward XY nudge away from adjacent part wall
                if (ulen > 1e-5 && !site.is_local_minimum) {
                    ux /= ulen;
                    uy /= ulen;
                    const double needed_shift = std::min(req_clear - dist, 0.65 * r_shaft);
                    const double cand_x = px + needed_shift * ux;
                    const double cand_y = py + needed_shift * uy;

                    SupportRayHit top_probe;
                    if (bvh.probe_surface_near_z(cand_x, cand_y, z_top, 0.8 * r_shaft_nom, -1, top_probe)) {
                        SupportRayHit bot_probe;
                        AnchorTarget cand_target = AnchorTarget::BuildPlate;
                        double cand_z_bot = 0.0;
                        Pointf3 cand_bot_n(0.0, 0.0, 1.0);
                        bool valid_target = true;

                        const MeshBVH* cand_bot_bvh = &bvh;
                        if (ctx.raycast_down_all(cand_x, cand_y, top_probe.z, bot_probe, top_probe.facet_idx, 2.0e-3, &cand_bot_bvh)) {
                            if (cfg.support_buildplate_only) {
                                valid_target = false;
                            } else {
                                cand_target = AnchorTarget::PartUpskin;
                                cand_z_bot = std::max(0.0, static_cast<double>(bot_probe.z));
                                cand_bot_n = bot_probe.normal;
                            }
                        }

                        if (valid_target && (top_probe.z - cand_z_bot) >= min_gap_h) {
                            const double cand_lo = cand_z_bot + ((cand_target == AnchorTarget::PartUpskin) ? end_guard : 0.05);
                            const double cand_hi = top_probe.z - end_guard;
                            const double cand_d2 = (cand_hi > cand_lo + 0.05)
                                ? ctx.min_lateral_distance_sq_all(cand_x, cand_y, cand_lo, cand_hi, req_clear)
                                : (req_clear * req_clear);
                            if (cand_d2 > d2) {
                                px = cand_x;
                                py = cand_y;
                                z_top = top_probe.z;
                                top_normal = top_probe.normal;
                                target = cand_target;
                                z_bot = cand_z_bot;
                                bot_normal = cand_bot_n;
                                hit_bot_bvh = cand_bot_bvh;
                                gap_h = z_top - z_bot;
                                d2 = cand_d2;
                                adjusted = true;
                            }
                        }
                    }
                }

                // 2b. Slim shaft radius toward support_min_pillar_diameter if still close to wall
                if (d2 < req_clear * req_clear) {
                    const double new_dist = std::sqrt(std::max(0.0, d2));
                    if (new_dist <= 0.5 * r_tip_nom) {
                        // Centerline is inside or grazing a vertical wall: skip to prevent wall weld
                        continue;
                    }
                    const double slim_r = std::clamp(new_dist - 0.5 * xy_clear, r_shaft_min, r_shaft);
                    if (slim_r < r_shaft) {
                        r_shaft = slim_r;
                        adjusted = true;
                    }
                }

                if (adjusted) {
                    stats.wall_adjusted_pillars++;
                }
            }
        }

        const double r_tip = std::min(r_tip_nom, r_shaft);

        // 3. Multi-ray local slope fit for conforming sloped top & bottom breakaway caps
        double top_gx = 0.0, top_gy = 0.0;
        if (!site.is_local_minimum) {
            estimate_surface_slope(bvh, px, py, z_top, top_normal, 0.85 * r_tip, -1, top_gx, top_gy);
        }
        // Extra uphill Z reach guarantees 100% of the sloped tip perimeter fuses into downskin
        const double top_slope_reach = 0.45 * r_tip * std::hypot(top_gx, top_gy);
        const double z_top_cap = z_top + pen_z + top_slope_reach;

        double bot_gx = 0.0, bot_gy = 0.0;
        double z_bot_cap = 0.0;
        if (target == AnchorTarget::PartUpskin) {
            const MeshBVH& bot_bvh_ref = (hit_bot_bvh != nullptr) ? *hit_bot_bvh : bvh;
            estimate_surface_slope(bot_bvh_ref, px, py, z_bot, bot_normal, 0.85 * r_tip, +1, bot_gx, bot_gy);
            const double bot_slope_reach = 0.45 * r_tip * std::hypot(bot_gx, bot_gy);
            z_bot_cap = std::max(0.001, z_bot - pen_z - bot_slope_reach);
        }

        // 4. Construct watertight ring stack (5-zone full pillar or 3-ring short-gap hourglass)
        std::vector<RingSpec> rings;
        rings.reserve(4);

        const double want_bot_h = (target == AnchorTarget::BuildPlate)
            ? base_h_nom
            : (cfg.support_bottom_teeth_enabled ? tip_h_nom : 0.0);
        const double want_top_h = tip_h_nom;

        if (gap_h >= want_bot_h + want_top_h + 0.25) {
            // Standard full-height DMLS pillar
            if (target == AnchorTarget::BuildPlate) {
                const double r_foot = (base_h_nom > 0.05) ? std::max(r_shaft, r_base_nom) : r_shaft;
                rings.push_back(RingSpec{0.0, r_foot, 0.0, 0.0});
                if (base_h_nom > 0.05) {
                    rings.push_back(RingSpec{base_h_nom, r_shaft, 0.0, 0.0});
                }
            } else {
                // Part-to-part bottom interface
                const double r_bot_contact = cfg.support_bottom_teeth_enabled ? r_tip : r_shaft;
                rings.push_back(RingSpec{z_bot_cap, r_bot_contact, bot_gx, bot_gy});
                if (cfg.support_bottom_teeth_enabled && want_bot_h > 0.05) {
                    rings.push_back(RingSpec{z_bot + want_bot_h, r_shaft, 0.0, 0.0});
                }
            }

            // Upper shaft neck & conforming sloped breakaway tip
            rings.push_back(RingSpec{z_top - want_top_h, r_shaft, 0.0, 0.0});
            rings.push_back(RingSpec{z_top_cap, r_tip, top_gx, top_gy});
        } else {
            // Shallow internal cavity / low overhang: smooth 3-ring hourglass/tapered pin
            const double z_mid = 0.5 * (z_bot + z_top);
            const double r_mid = std::min(r_shaft, r_tip + 0.30 * gap_h);
            if (target == AnchorTarget::BuildPlate) {
                rings.push_back(RingSpec{0.0, std::max(r_mid, std::min(r_base_nom, r_shaft)), 0.0, 0.0});
            } else {
                const double r_bot_contact = cfg.support_bottom_teeth_enabled ? r_tip : r_mid;
                rings.push_back(RingSpec{z_bot_cap, r_bot_contact, bot_gx, bot_gy});
            }
            rings.push_back(RingSpec{z_mid, r_mid, 0.0, 0.0});
            rings.push_back(RingSpec{z_top_cap, r_tip, top_gx, top_gy});
        }

        builder.add_frustum_stack(Pointf(px, py), rings, shape, circle_facets);
        stats.pillars_generated++;
        if (target == AnchorTarget::BuildPlate) {
            stats.buildplate_pillars++;
        } else {
            stats.part_to_part_pillars++;
        }
    }

    stats.facets_count = builder.facet_count();
    return stats;
}

} // namespace SupportMesh
} // namespace Slic3r
