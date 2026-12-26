#include "ContourSupportGenerator.hpp"
#include "PillarSupportGenerator.hpp"
#include "MeshBVH.hpp"
#include "../ClipperUtils.hpp"
#include "../ExPolygon.hpp"
#include "../Polygon.hpp"
#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <vector>

namespace Slic3r {
namespace SupportMesh {

namespace {

bool resolve_contour_column(const SupportBuildContext& ctx,
                            double x, double y, double z_hint,
                            double wall_half_w,
                            AnchorTarget& out_target,
                            double& out_z_top,
                            double& out_z_bot) noexcept {
    const MeshBVH& bvh = ctx.part_bvh;
    const SlmConfig& cfg = ctx.config;
    SupportRayHit top_hit;
    if (!bvh.probe_surface_near_z(x, y, z_hint, 3.0, -1, top_hit)) {
        out_z_top = z_hint;
    } else {
        out_z_top = top_hit.z;
    }

    SupportRayHit bot_hit;
    out_target = AnchorTarget::BuildPlate;
    out_z_bot = 0.0;
    if (ctx.raycast_down_all(x, y, out_z_top, bot_hit, top_hit.hit ? top_hit.facet_idx : -1, 2.0e-3)) {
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
        const double req = wall_half_w + 0.60 * cfg.support_xy_clearance;
        if (ctx.min_lateral_distance_sq_all(x, y, zlo, zhi, req) < req * req) {
            return false;
        }
    }
    return true;
}

void emit_contour_loop_panels(const Polygon& poly,
                              double z_hint,
                              const SupportBuildContext& ctx,
                              double wall_thick,
                              double tip_thick,
                              double flare_thick,
                              double flare_h,
                              double tip_h,
                              SupportMeshBuilder& builder,
                              SupportMeshStats& stats,
                              size_t& emitted_count) {
    if (poly.points.size() < 2) return;
    constexpr double kPanelLen = 2.00;
    constexpr double kSlotGap  = 0.40;
    const SlmConfig& cfg = ctx.config;
    const double pen_z = cfg.support_tooth_penetration;
    const size_t n = poly.points.size();
    double gap_debt = 0.0;

    for (size_t i = 0; i < n; ++i) {
        if (ctx.is_cancelled()) return;
        const double x0 = unscale(poly.points[i].x);
        const double y0 = unscale(poly.points[i].y);
        const double x1 = unscale(poly.points[(i + 1) % n].x);
        const double y1 = unscale(poly.points[(i + 1) % n].y);
        const double seg_len = std::hypot(x1 - x0, y1 - y0);
        if (seg_len < 0.25) continue;

        if (gap_debt >= seg_len) {
            gap_debt -= seg_len;
            continue;
        }

        const double ux = (x1 - x0) / seg_len;
        const double uy = (y1 - y0) / seg_len;

        double s = gap_debt;
        gap_debt = 0.0;
        while (s + 0.30 < seg_len) {
            const double s_end = std::min(seg_len, s + kPanelLen);
            if (s_end - s >= 0.30) {
                const Pointf pa(x0 + s * ux, y0 + s * uy);
                const Pointf pb(x0 + s_end * ux, y0 + s_end * uy);
                AnchorTarget ta, tb;
                double zta = 0.0, zba = 0.0, ztb = 0.0, zbb = 0.0;
                if (resolve_contour_column(ctx, pa.x, pa.y, z_hint, 0.5 * wall_thick, ta, zta, zba) &&
                    resolve_contour_column(ctx, pb.x, pb.y, zta, 0.5 * wall_thick, tb, ztb, zbb) &&
                    ta == tb && std::fabs(zba - zbb) <= 1.5) {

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
                    emitted_count++;
                    stats.pillars_generated++;
                    if (ta == AnchorTarget::BuildPlate) stats.buildplate_pillars++;
                    else stats.part_to_part_pillars++;
                }
            }
            s += kPanelLen + kSlotGap;
        }
        if (s > seg_len) {
            gap_debt = std::min(kSlotGap, s - seg_len);
        }
    }
}

} // namespace

SupportMeshStats ContourSupportGenerator::generate(const SupportBuildContext& ctx,
                                                   const OverhangDetectionResult& detection,
                                                   SupportMeshBuilder& builder) const {
    SupportMeshStats stats;
    stats.total_sites = detection.anchor_sites.size();

    const SlmConfig& cfg = ctx.config;
    const stl_file& stl = ctx.elevated_part_mesh.stl;

    const double wall_thick   = std::max(0.32, 3.5 * cfg.beam_diameter);
    const double tip_thick    = std::clamp(0.55 * wall_thick, 0.16, wall_thick);
    const double flare_thick  = std::max(wall_thick * 2.2, 0.85);
    const double flare_h      = std::min(cfg.support_base_height, 0.8);
    const double tip_h        = std::min(cfg.support_tip_height, 1.0);
    const double ring_spacing = std::max(2.0, 1.25 * cfg.support_pillar_spacing);

    std::unordered_set<int> contoured_patches;

    // 1. Concentric perimeter ribbon walls on overhanging area patches
    for (const OverhangPatch& patch : detection.patches) {
        if (ctx.is_cancelled()) return stats;
        if (patch.area_xy < std::max(cfg.support_min_island_area, 0.8) ||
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
        ExPolygons rings = offset_ex(patch_2d, -static_cast<float>(scale_(margin)));
        size_t patch_panels = 0;

        for (int depth = 0; depth < 16 && !rings.empty(); ++depth) {
            if (ctx.is_cancelled()) return stats;
            for (const ExPolygon& ex : rings) {
                emit_contour_loop_panels(ex.contour, z_patch_avg, ctx,
                                         wall_thick, tip_thick, flare_thick, flare_h, tip_h,
                                         builder, stats, patch_panels);
                for (const Polygon& hole : ex.holes) {
                    emit_contour_loop_panels(hole, z_patch_avg, ctx,
                                             wall_thick, tip_thick, flare_thick, flare_h, tip_h,
                                             builder, stats, patch_panels);
                }
            }
            rings = offset_ex(rings, -static_cast<float>(scale_(ring_spacing)));
        }

        if (patch_panels > 0) {
            contoured_patches.insert(patch.id);
        }
    }

    // 2. Thin line-support walls along 1D sharp downward crease edges
    const double pen_z = cfg.support_tooth_penetration;
    for (const OverhangEdgeSegment& seg : detection.sharp_edges) {
        if (ctx.is_cancelled()) return stats;
        const double len_xy = std::hypot(seg.b.x - seg.a.x, seg.b.y - seg.a.y);
        if (len_xy < 0.70) continue;

        AnchorTarget ta, tb;
        double zta = 0.0, zba = 0.0, ztb = 0.0, zbb = 0.0;
        if (!resolve_contour_column(ctx, seg.a.x, seg.a.y, seg.a.z, 0.5 * wall_thick, ta, zta, zba)) continue;
        if (!resolve_contour_column(ctx, seg.b.x, seg.b.y, seg.b.z, 0.5 * wall_thick, tb, ztb, zbb)) continue;
        if (ta != tb || std::fabs(zba - zbb) > 1.5) continue;

        const double bot_pen = (ta == AnchorTarget::PartUpskin) ? pen_z : 0.0;
        const double bot_tap = (ta == AnchorTarget::PartUpskin && cfg.support_bottom_teeth_enabled) ? tip_h : 0.0;

        builder.add_wall_panel(
            Pointf(seg.a.x, seg.a.y), Pointf(seg.b.x, seg.b.y),
            wall_thick, tip_thick,
            std::max(0.0, zba - bot_pen), std::max(0.0, zbb - bot_pen),
            seg.a.z + pen_z, seg.b.z + pen_z,
            tip_h, bot_tap,
            (ta == AnchorTarget::BuildPlate) ? flare_thick : 0.0,
            (ta == AnchorTarget::BuildPlate) ? flare_h : 0.0
        );
        stats.pillars_generated++;
        if (ta == AnchorTarget::BuildPlate) stats.buildplate_pillars++;
        else stats.part_to_part_pillars++;
    }

    // 3. Pin supports for 0D local-minima apexes and tiny uncontoured islands
    OverhangDetectionResult pin_sites;
    for (const SupportAnchorSite& s : detection.anchor_sites) {
        if (s.is_local_minimum || (s.patch_id >= 0 && contoured_patches.find(s.patch_id) == contoured_patches.end())) {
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
