#include "GussetSupportGenerator.hpp"
#include "PillarSupportGenerator.hpp"
#include "MeshBVH.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace Slic3r {
namespace SupportMesh {

SupportMeshStats GussetSupportGenerator::generate(const SupportBuildContext& ctx,
                                                  const OverhangDetectionResult& detection,
                                                  SupportMeshBuilder& builder) const {
    SupportMeshStats stats;
    stats.total_sites = detection.anchor_sites.size();
    if (detection.anchor_sites.empty()) return stats;

    const SlmConfig& cfg = ctx.config;
    const MeshBVH& bvh = ctx.part_bvh;

    const double fin_thick = std::max(0.32, 0.55 * cfg.support_pillar_diameter);
    const double tip_thick = std::clamp(0.75 * cfg.support_tip_diameter, 0.18, fin_thick);
    const double pen_z     = cfg.support_tooth_penetration;
    const double tip_h     = std::max(0.5, 0.75 * cfg.support_tip_height);
    const double min_gap   = std::max(0.35, 1.5 * cfg.layer_thickness);

    OverhangDetectionResult fallback_pillar_sites;

    for (const SupportAnchorSite& site : detection.anchor_sites) {
        if (ctx.is_cancelled()) return stats;
        const double px = site.top_point.x;
        const double py = site.top_point.y;
        const double z_top = site.top_point.z;

        if (z_top <= min_gap) {
            stats.skipped_short_gaps++;
            continue;
        }

        // Check vertical clearance below this site (including neighboring parts)
        SupportRayHit down_hit;
        double z_floor = 0.0;
        if (ctx.raycast_down_all(px, py, z_top, down_hit, site.source_facet_idx, 2.0e-3)) {
            z_floor = std::max(0.0, static_cast<double>(down_hit.z));
        }
        const double avail_drop = z_top - z_floor;
        if (avail_drop < min_gap) {
            stats.skipped_short_gaps++;
            continue;
        }

        // Search laterally for an adjacent vertical part wall within gusset reach
        const double max_reach = std::min(6.5, 0.80 * avail_drop);
        bool gusset_built = false;

        if (!site.is_local_minimum && max_reach >= 0.65 && avail_drop >= tip_h + 1.0) {
            Pointf wall_xy;
            const double search_z_lo = std::max(z_floor + 0.3, z_top - 1.15 * max_reach);
            const double search_z_hi = z_top - 0.45;

            if (search_z_hi > search_z_lo + 0.3) {
                const double d2 = bvh.min_lateral_distance_sq(px, py, search_z_lo, search_z_hi, max_reach, &wall_xy);
                const double dist = std::sqrt(std::max(0.0, d2));

                if (dist >= 0.40 && dist <= max_reach) {
                    // Verify the vertical wall still exists at the bottom root of the 48-deg gusset fin
                    const double fin_drop = std::min(avail_drop - 0.25, std::max(1.2, 1.15 * dist + tip_h));
                    const double z_root_bot = z_top - fin_drop;
                    const double root_d2 = bvh.min_lateral_distance_sq(
                        wall_xy.x, wall_xy.y, z_root_bot, z_root_bot + 0.40, 0.45);

                    if (root_d2 <= 0.45 * 0.45) {
                        // Unit vector from overhang point toward wall
                        const double ux = (wall_xy.x - px) / dist;
                        const double uy = (wall_xy.y - py) / dist;
                        // Penetrate slightly (0.08 mm) into vertical wall for metallurgical anchor
                        const Pointf p_wall(wall_xy.x + 0.08 * ux, wall_xy.y + 0.08 * uy);
                        const Pointf p_tip(px, py);

                        // Probe overhang Z near the wall end so the top edge conforms cleanly
                        double z_top_wall = z_top;
                        SupportRayHit w_top_hit;
                        if (bvh.probe_surface_near_z(wall_xy.x - 0.15 * ux, wall_xy.y - 0.15 * uy,
                                                     z_top, 1.5, -1, w_top_hit)) {
                            z_top_wall = w_top_hit.z;
                        }

                        // Build 45+ deg triangular buttress gusset fin:
                        //   At p_wall: spans [z_root_bot, z_top_wall + pen_z]
                        //   At p_tip : spans [z_top - tip_h, z_top + pen_z]
                        builder.add_wall_panel(
                            p_wall, p_tip,
                            fin_thick, tip_thick,
                            z_root_bot, z_top - tip_h,
                            z_top_wall + pen_z, z_top + pen_z,
                            0.65 * tip_h
                        );

                        gusset_built = true;
                        stats.pillars_generated++;
                        stats.part_to_part_pillars++;
                    }
                }
            }
        }

        if (!gusset_built) {
            fallback_pillar_sites.anchor_sites.push_back(site);
        }
    }

    // Fallback to vertical pillars for overhangs far from vertical walls (e.g., open elevated base)
    if (!fallback_pillar_sites.anchor_sites.empty()) {
        PillarSupportGenerator pillar_gen;
        const SupportMeshStats p_stats = pillar_gen.generate(ctx, fallback_pillar_sites, builder);
        stats.pillars_generated     += p_stats.pillars_generated;
        stats.buildplate_pillars    += p_stats.buildplate_pillars;
        stats.part_to_part_pillars  += p_stats.part_to_part_pillars;
        stats.wall_adjusted_pillars += p_stats.wall_adjusted_pillars;
        stats.skipped_short_gaps    += p_stats.skipped_short_gaps;
    }

    stats.facets_count = builder.facet_count();
    return stats;
}

} // namespace SupportMesh
} // namespace Slic3r
