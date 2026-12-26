#include "BlockSupportGenerator.hpp"
#include "PillarSupportGenerator.hpp"
#include "MeshBVH.hpp"
#include "../ClipperUtils.hpp"
#include "../ExPolygon.hpp"
#include "../Line.hpp"
#include "../Polygon.hpp"
#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <vector>

namespace Slic3r {
namespace SupportMesh {

namespace {

bool resolve_panel_column(const SupportBuildContext& ctx,
                          double x, double y, double z_hint,
                          double wall_half_w,
                          AnchorTarget& out_target,
                          double& out_z_top,
                          double& out_z_bot) noexcept {
    const MeshBVH& bvh = ctx.part_bvh;
    const SlmConfig& cfg = ctx.config;
    SupportRayHit top_hit;
    if (!bvh.probe_surface_near_z(x, y, z_hint, 3.0, -1, top_hit)) {
        return false;
    }
    out_z_top = top_hit.z;

    SupportRayHit bot_hit;
    out_target = AnchorTarget::BuildPlate;
    out_z_bot = 0.0;
    if (ctx.raycast_down_all(x, y, out_z_top, bot_hit, top_hit.facet_idx, 2.0e-3)) {
        if (cfg.support_buildplate_only) return false;
        out_target = AnchorTarget::PartUpskin;
        out_z_bot = std::max(0.0, static_cast<double>(bot_hit.z));
    }

    const double gap = out_z_top - out_z_bot;
    if (gap < std::max(0.35, 1.5 * cfg.layer_thickness)) return false;

    const double guard = std::min(0.35 * gap, std::max(0.4, cfg.support_tip_height));
    const double zlo = out_z_bot + ((out_target == AnchorTarget::PartUpskin) ? guard : 0.05);
    const double zhi = out_z_top - guard;
    if (zhi > zlo + 0.05) {
        const double req = wall_half_w + 0.65 * cfg.support_xy_clearance;
        if (ctx.min_lateral_distance_sq_all(x, y, zlo, zhi, req) < req * req) {
            return false;
        }
    }
    return true;
}

} // namespace

SupportMeshStats BlockSupportGenerator::generate(const SupportBuildContext& ctx,
                                                 const OverhangDetectionResult& detection,
                                                 SupportMeshBuilder& builder) const {
    SupportMeshStats stats;
    stats.total_sites = detection.anchor_sites.size();

    const SlmConfig& cfg = ctx.config;
    const stl_file& stl = ctx.elevated_part_mesh.stl;

    const double wall_thick  = std::max(0.32, 3.5 * cfg.beam_diameter);
    const double tip_thick   = std::clamp(0.55 * wall_thick, 0.16, wall_thick);
    const double flare_thick = std::max(wall_thick * 2.2, 0.85);
    const double flare_h     = std::min(cfg.support_base_height, 0.8);
    const double tip_h       = std::min(cfg.support_tip_height, 1.0);
    const double pen_z       = cfg.support_tooth_penetration;
    const double grid_pitch  = std::max(1.8, 1.15 * cfg.support_pillar_spacing);

    // Perforated block wall rhythm: 2.2 mm solid tooth-topped panel + 0.45 mm powder/stress slot
    constexpr double kPanelLen = 2.20;
    constexpr double kSlotGap  = 0.45;

    std::unordered_set<int> gridded_patches;

    for (const OverhangPatch& patch : detection.patches) {
        if (ctx.is_cancelled()) return stats;
        if (patch.area_xy < std::max(cfg.support_min_island_area, 1.2) ||
            patch.facet_indices.empty() || stl.facet_start == nullptr) {
            continue;
        }

        Polygons raw_polys;
        raw_polys.reserve(patch.facet_indices.size());
        double z_sum = 0.0;
        int z_cnt = 0;
        for (int f_idx : patch.facet_indices) {
            if (f_idx < 0 || f_idx >= stl.stats.number_of_facets) continue;
            const stl_facet& f = stl.facet_start[f_idx];
            Polygon p;
            p.points.emplace_back(scale_(f.vertex[0].x), scale_(f.vertex[0].y));
            p.points.emplace_back(scale_(f.vertex[1].x), scale_(f.vertex[1].y));
            p.points.emplace_back(scale_(f.vertex[2].x), scale_(f.vertex[2].y));
            p.make_counter_clockwise();
            if (std::fabs(p.area()) > 10.0) {
                raw_polys.push_back(std::move(p));
                z_sum += (f.vertex[0].z + f.vertex[1].z + f.vertex[2].z) / 3.0;
                z_cnt++;
            }
        }
        if (raw_polys.empty() || z_cnt == 0) continue;
        const double z_patch_avg = z_sum / static_cast<double>(z_cnt);

        ExPolygons patch_2d = offset2_ex(raw_polys, +scale_(0.02), -scale_(0.02));
        if (patch_2d.empty()) patch_2d = union_ex(raw_polys, true);

        const double margin = std::max(0.5 * wall_thick, cfg.support_edge_offset);
        ExPolygons domain = offset_ex(patch_2d, -static_cast<float>(scale_(margin)));
        if (domain.empty()) continue;

        BoundingBox bb;
        for (const ExPolygon& ex : domain) bb.merge(ex.contour.bounding_box());
        if (!bb.defined) continue;

        const coord_t pitch_sc = scale_(grid_pitch);
        Lines raw_grid;
        for (coord_t x = bb.min.x + pitch_sc / 3; x <= bb.max.x; x += pitch_sc) {
            raw_grid.emplace_back(Point(x, bb.min.y - pitch_sc), Point(x, bb.max.y + pitch_sc));
        }
        for (coord_t y = bb.min.y + pitch_sc / 3; y <= bb.max.y; y += pitch_sc) {
            raw_grid.emplace_back(Point(bb.min.x - pitch_sc, y), Point(bb.max.x + pitch_sc, y));
        }

        const Lines clipped = intersection_ln(raw_grid, to_polygons(domain));
        size_t patch_panels = 0;

        for (const Line& ln : clipped) {
            if (ctx.is_cancelled()) return stats;
            const double x0 = unscale(ln.a.x), y0 = unscale(ln.a.y);
            const double x1 = unscale(ln.b.x), y1 = unscale(ln.b.y);
            const double total_len = std::hypot(x1 - x0, y1 - y0);
            if (total_len < 0.45) continue;

            const double ux = (x1 - x0) / total_len;
            const double uy = (y1 - y0) / total_len;

            for (double s = 0.0; s + 0.35 < total_len; s += (kPanelLen + kSlotGap)) {
                const double s_end = std::min(total_len, s + kPanelLen);
                if (s_end - s < 0.35) break;

                const Pointf pa(x0 + s * ux, y0 + s * uy);
                const Pointf pb(x0 + s_end * ux, y0 + s_end * uy);

                AnchorTarget ta, tb;
                double zta = 0.0, zba = 0.0, ztb = 0.0, zbb = 0.0;
                if (!resolve_panel_column(ctx, pa.x, pa.y, z_patch_avg, 0.5 * wall_thick, ta, zta, zba)) continue;
                if (!resolve_panel_column(ctx, pb.x, pb.y, zta, 0.5 * wall_thick, tb, ztb, zbb)) continue;
                if (ta != tb || std::fabs(zba - zbb) > 1.5) continue;

                const double bot_pen = (ta == AnchorTarget::PartUpskin) ? pen_z : 0.0;
                const double bot_tap = (ta == AnchorTarget::PartUpskin && cfg.support_bottom_teeth_enabled) ? tip_h : 0.0;

                builder.add_wall_panel(
                    pa, pb,
                    wall_thick, tip_thick,
                    std::max(0.0, zba - bot_pen), std::max(0.0, zbb - bot_pen),
                    zta + pen_z, ztb + pen_z,
                    tip_h, bot_tap,
                    (ta == AnchorTarget::BuildPlate) ? flare_thick : 0.0,
                    (ta == AnchorTarget::BuildPlate) ? flare_h : 0.0
                );

                patch_panels++;
                stats.pillars_generated++;
                if (ta == AnchorTarget::BuildPlate) stats.buildplate_pillars++;
                else stats.part_to_part_pillars++;
            }
        }

        if (patch_panels > 0) {
            gridded_patches.insert(patch.id);
        }
    }

    // Auxiliary pins for tiny islands, sharp edges, and 0D local minima not covered by grid walls
    OverhangDetectionResult pin_sites;
    for (const SupportAnchorSite& s : detection.anchor_sites) {
        if (s.patch_id < 0 || gridded_patches.find(s.patch_id) == gridded_patches.end()) {
            pin_sites.anchor_sites.push_back(s);
        }
    }
    if (!pin_sites.anchor_sites.empty()) {
        PillarSupportGenerator pillar_gen;
        const SupportMeshStats p_stats = pillar_gen.generate(ctx, pin_sites, builder);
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
