#include "TreeSupportGenerator.hpp"
#include "PillarSupportGenerator.hpp"
#include "MeshBVH.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace Slic3r {
namespace SupportMesh {

namespace {

struct ValidatedSite {
    SupportAnchorSite site;
    AnchorTarget target = AnchorTarget::BuildPlate;
    double z_bot = 0.0;
    Pointf3 bot_normal{0.0, 0.0, 1.0};
};

inline void estimate_local_slope(const MeshBVH& bvh,
                                 double x, double y, double zc,
                                 const Pointf3& fallback_n,
                                 double r_probe, int nz_sign,
                                 double& gx, double& gy) noexcept {
    constexpr double kMaxSlope = 2.0; // ~63.4 deg clamp
    gx = 0.0; gy = 0.0;
    if (std::fabs(fallback_n.z) > 0.25) {
        gx = -fallback_n.x / fallback_n.z;
        gy = -fallback_n.y / fallback_n.z;
    }
    if (r_probe > 0.03) {
        const double z_tol = std::max(0.4, 2.5 * r_probe);
        SupportRayHit xp, xn, yp, yn;
        if (bvh.probe_surface_near_z(x + r_probe, y, zc, z_tol, nz_sign, xp) &&
            bvh.probe_surface_near_z(x - r_probe, y, zc, z_tol, nz_sign, xn)) {
            gx = (static_cast<double>(xp.z) - static_cast<double>(xn.z)) / (2.0 * r_probe);
        }
        if (bvh.probe_surface_near_z(x, y + r_probe, zc, z_tol, nz_sign, yp) &&
            bvh.probe_surface_near_z(x, y - r_probe, zc, z_tol, nz_sign, yn)) {
            gy = (static_cast<double>(yp.z) - static_cast<double>(yn.z)) / (2.0 * r_probe);
        }
    }
    const double mag = std::hypot(gx, gy);
    if (mag > kMaxSlope && mag > 1e-9) {
        gx *= kMaxSlope / mag;
        gy *= kMaxSlope / mag;
    }
}

} // namespace

SupportMeshStats TreeSupportGenerator::generate(const SupportBuildContext& ctx,
                                                const OverhangDetectionResult& detection,
                                                SupportMeshBuilder& builder) const {
    SupportMeshStats stats;
    stats.total_sites = detection.anchor_sites.size();
    if (detection.anchor_sites.empty()) return stats;

    const SlmConfig& cfg = ctx.config;
    const MeshBVH& bvh = ctx.part_bvh;
    const int facets = cfg.support_circle_facets;

    const double r_branch = 0.45 * cfg.support_pillar_diameter;
    const double r_shaft  = 0.50 * cfg.support_pillar_diameter;
    const double r_tip    = std::min(0.5 * cfg.support_tip_diameter, r_branch);
    const double r_base   = 0.50 * cfg.support_base_diameter;
    const double tip_h    = cfg.support_tip_height;
    const double base_h   = cfg.support_base_height;
    const double pen_z    = cfg.support_tooth_penetration;
    const double xy_clear = cfg.support_xy_clearance;
    const double min_gap  = std::max(0.35, 1.5 * cfg.layer_thickness);

    // 1. Pre-raycast all anchor sites to classify targets and heights
    std::vector<ValidatedSite> valid;
    valid.reserve(detection.anchor_sites.size());

    for (const SupportAnchorSite& s : detection.anchor_sites) {
        if (ctx.is_cancelled()) return stats;
        if (s.top_point.z <= min_gap) {
            stats.skipped_short_gaps++;
            continue;
        }
        SupportRayHit hit;
        ValidatedSite vs;
        vs.site = s;
        if (ctx.raycast_down_all(s.top_point.x, s.top_point.y, s.top_point.z, hit, s.source_facet_idx, 2.0e-3)) {
            if (cfg.support_buildplate_only) continue;
            vs.target = AnchorTarget::PartUpskin;
            vs.z_bot = std::max(0.0, static_cast<double>(hit.z));
            vs.bot_normal = hit.normal;
        }
        if ((s.top_point.z - vs.z_bot) < min_gap) {
            stats.skipped_short_gaps++;
            continue;
        }
        valid.push_back(vs);
    }

    if (valid.empty()) return stats;

    // 2. Greedy spatial bouquet clustering (up to 6 branches within cluster_radius)
    const double cluster_radius = std::clamp(2.3 * cfg.support_pillar_spacing, 3.0, 9.0);
    const double cluster_r2 = cluster_radius * cluster_radius;
    constexpr int kMaxBranchesPerTree = 6;
    constexpr double kBranchSlope = 1.12; // >= 48.2 deg from horizontal (strictly self-supporting)

    std::vector<uint8_t> assigned(valid.size(), 0);
    OverhangDetectionResult fallback_single_sites;

    for (size_t i = 0; i < valid.size(); ++i) {
        if (ctx.is_cancelled()) return stats;
        if (assigned[i]) continue;
        const ValidatedSite& seed = valid[i];
        const double seed_gap = seed.site.top_point.z - seed.z_bot;

        // Short gaps (< 3.5 mm) cannot form an angled tree trunk+branch: delegate to single pillar
        if (seed_gap < tip_h + base_h + 2.2) {
            assigned[i] = 1;
            fallback_single_sites.anchor_sites.push_back(seed.site);
            continue;
        }

        std::vector<size_t> members;
        members.push_back(i);
        assigned[i] = 1;

        for (size_t j = i + 1; j < valid.size() && static_cast<int>(members.size()) < kMaxBranchesPerTree; ++j) {
            if (assigned[j]) continue;
            if (valid[j].target != seed.target) continue;
            if (std::fabs(valid[j].z_bot - seed.z_bot) > 1.8) continue;
            if (std::fabs(valid[j].site.top_point.z - seed.site.top_point.z) > 6.0) continue;

            const double dx = valid[j].site.top_point.x - seed.site.top_point.x;
            const double dy = valid[j].site.top_point.y - seed.site.top_point.y;
            if (dx * dx + dy * dy <= cluster_r2) {
                members.push_back(j);
                assigned[j] = 1;
            }
        }

        if (members.size() == 1) {
            fallback_single_sites.anchor_sites.push_back(seed.site);
            continue;
        }

        // Compute trunk XY centroid
        double tx = 0.0, ty = 0.0;
        for (size_t idx : members) {
            tx += valid[idx].site.top_point.x;
            ty += valid[idx].site.top_point.y;
        }
        tx /= static_cast<double>(members.size());
        ty /= static_cast<double>(members.size());

        // Verify trunk downward target & height clearance
        double max_member_z = 0.0;
        double min_neck_z = 1e30;
        for (size_t idx : members) {
            max_member_z = std::max<double>(max_member_z, valid[idx].site.top_point.z);
        }

        SupportRayHit trunk_hit;
        AnchorTarget trunk_target = AnchorTarget::BuildPlate;
        double trunk_z_bot = 0.0;
        Pointf3 trunk_bot_n(0.0, 0.0, 1.0);
        const MeshBVH* trunk_bot_bvh = &bvh;
        if (ctx.raycast_down_all(tx, ty, min_neck_z < 1e20 ? min_neck_z : max_member_z - 0.2, trunk_hit, -1, 2.0e-3, &trunk_bot_bvh)) {
            if (cfg.support_buildplate_only) {
                for (size_t idx : members) fallback_single_sites.anchor_sites.push_back(valid[idx].site);
                continue;
            }
            trunk_target = AnchorTarget::PartUpskin;
            trunk_z_bot = std::max(0.0, static_cast<double>(trunk_hit.z));
            trunk_bot_n = trunk_hit.normal;
        }

        // Compute highest self-supporting branch junction height z_junc
        double z_junc = 1e30;
        for (size_t idx : members) {
            const Pointf3& tp = valid[idx].site.top_point;
            const double d_horiz = std::hypot(tp.x - tx, tp.y - ty);
            const double z_neck = tp.z - tip_h;
            z_junc = std::min(z_junc, z_neck - kBranchSlope * d_horiz);
        }

        const double r_trunk = r_shaft * std::min(1.80, std::sqrt(0.60 + 0.32 * static_cast<double>(members.size())));
        const double min_trunk_top = trunk_z_bot + ((trunk_target == AnchorTarget::BuildPlate) ? base_h : tip_h) + 0.8;

        // Check trunk lateral clearance from part walls
        bool trunk_clear = (z_junc >= min_trunk_top);
        if (trunk_clear) {
            const double d2 = ctx.min_lateral_distance_sq_all(
                tx, ty, trunk_z_bot + 0.3, z_junc, r_trunk + xy_clear);
            if (d2 < (r_trunk + 0.5 * xy_clear) * (r_trunk + 0.5 * xy_clear)) {
                trunk_clear = false;
            }
        }

        if (!trunk_clear) {
            // Unsafe or too-low junction: emit individual pillars cleanly
            for (size_t idx : members) fallback_single_sites.anchor_sites.push_back(valid[idx].site);
            continue;
        }

        // 3a. Emit shared vertical trunk (watertight closed column capped cleanly inside junction)
        std::vector<RingSpec> trunk_rings;
        if (trunk_target == AnchorTarget::BuildPlate) {
            const double r_foot = std::max(r_trunk * 1.25, r_base * 1.20);
            trunk_rings.push_back(RingSpec{0.0, (base_h > 0.05) ? r_foot : r_trunk, 0.0, 0.0});
            if (base_h > 0.05) {
                trunk_rings.push_back(RingSpec{base_h, r_trunk, 0.0, 0.0});
            }
        } else {
            double bgx = 0.0, bgy = 0.0;
            const MeshBVH& bot_bvh_ref = (trunk_bot_bvh != nullptr) ? *trunk_bot_bvh : bvh;
            estimate_local_slope(bot_bvh_ref, tx, ty, trunk_z_bot, trunk_bot_n, 0.85 * r_tip, +1, bgx, bgy);
            const double z_bcap = std::max(0.001, trunk_z_bot - pen_z - 0.45 * r_tip * std::hypot(bgx, bgy));
            const double r_bc = cfg.support_bottom_teeth_enabled ? std::min(r_trunk, 1.3 * r_tip) : r_trunk;
            trunk_rings.push_back(RingSpec{z_bcap, r_bc, bgx, bgy});
            if (cfg.support_bottom_teeth_enabled) {
                trunk_rings.push_back(RingSpec{trunk_z_bot + tip_h, r_trunk, 0.0, 0.0});
            }
        }
        trunk_rings.push_back(RingSpec{z_junc, r_trunk, 0.0, 0.0});
        trunk_rings.push_back(RingSpec{z_junc + 0.35 * r_trunk, 0.65 * r_trunk, 0.0, 0.0});
        builder.add_frustum_stack(Pointf(tx, ty), trunk_rings, PillarShape::Cylinder, facets);

        if (trunk_target == AnchorTarget::BuildPlate) stats.buildplate_pillars++;
        else stats.part_to_part_pillars++;

        // 3b. Emit angled branches from trunk junction out to each sloped breakaway tooth
        for (size_t idx : members) {
            const SupportAnchorSite& bs = valid[idx].site;
            double tgx = 0.0, tgy = 0.0;
            if (!bs.is_local_minimum) {
                estimate_local_slope(bvh, bs.top_point.x, bs.top_point.y, bs.top_point.z,
                                     bs.top_normal, 0.85 * r_tip, -1, tgx, tgy);
            }
            const double z_tcap = bs.top_point.z + pen_z + 0.45 * r_tip * std::hypot(tgx, tgy);
            const double z_b_start = std::max(trunk_z_bot + 0.2, z_junc - 0.20 * r_trunk);
            const double z_b_neck  = std::max(z_junc + 0.25, bs.top_point.z - tip_h);

            std::vector<ObliqueRingSpec> br;
            br.reserve(4);
            br.push_back(ObliqueRingSpec{tx, ty, z_b_start, 0.92 * r_branch, 0.0, 0.0});
            br.push_back(ObliqueRingSpec{
                0.5 * (tx + bs.top_point.x),
                0.5 * (ty + bs.top_point.y),
                0.5 * (z_junc + z_b_neck),
                0.85 * r_branch, 0.0, 0.0
            });
            br.push_back(ObliqueRingSpec{bs.top_point.x, bs.top_point.y, z_b_neck, 0.80 * r_branch, 0.0, 0.0});
            br.push_back(ObliqueRingSpec{bs.top_point.x, bs.top_point.y, z_tcap, r_tip, tgx, tgy});

            builder.add_oblique_frustum_stack(br, PillarShape::Cylinder, facets);
            stats.pillars_generated++;
        }
    }

    // 4. Delegate unclustered / short-gap sites to PillarSupportGenerator
    if (!fallback_single_sites.anchor_sites.empty()) {
        PillarSupportGenerator pillar_gen;
        const SupportMeshStats p_stats = pillar_gen.generate(ctx, fallback_single_sites, builder);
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
