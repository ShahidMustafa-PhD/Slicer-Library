#include "StripeScanStrategy.hpp"
#include "ScanGeometryUtils.hpp"
#include <algorithm>
#include <cmath>

namespace Slic3r {
namespace ScanPattern {

ScanPathSet StripeScanStrategy::generate(const ExPolygons& regions,
                                         const ScanLayerContext& ctx) const {
    ScanPathSet result;
    if (regions.empty()) return result;

    const ScanStrategyConfig& cfg = ctx.config;
    const coord_t spacing   = std::max<coord_t>(1, scale_(cfg.hatch_spacing_mm));
    const coord_t min_len   = std::max<coord_t>(0, scale_(cfg.min_vector_length_mm));
    const coord_t c_overlap = std::max<coord_t>(0, scale_(cfg.contour_hatch_overlap_mm));

    ExPolygons domain = ScanGeometryUtils::apply_contour_overlap(regions, c_overlap);
    if (domain.empty()) return result;

    const double theta = ctx.layer_angle_rad();
    ExPolygons rotated = ScanGeometryUtils::rotate_expolygons_exact(domain, -theta, ctx.rotation_origin);

    BoundingBox rot_bb;
    for (const ExPolygon& ex : rotated) {
        rot_bb.merge(ex.contour.bounding_box());
    }
    if (!rot_bb.defined) return result;

    const std::vector<ScanRow> horiz_rows = ScanGeometryUtils::build_axis_scan_rows(
        rotated, spacing, /*horizontal=*/true, ctx.rotation_origin.y);
    if (horiz_rows.empty()) return result;

    const coord_t stripe_pitch = std::max<coord_t>(spacing * 2, scale_(cfg.stripe_width_mm));
    const coord_t half_ov      = std::max<coord_t>(0, scale_(0.5 * cfg.stripe_overlap_mm));

    // Golden-ratio phase shift staggers stripe seam lines layer-to-layer
    const double shift_mm = std::fmod(
        static_cast<double>(ctx.layer_index) * 0.38196601125 * cfg.stripe_width_mm,
        cfg.stripe_width_mm);
    const coord_t origin_x = ctx.rotation_origin.x + scale_(shift_mm);

    const int band_min = static_cast<int>(std::floor(static_cast<double>(rot_bb.min.x - origin_x) /
                                                     static_cast<double>(stripe_pitch)));
    const int band_max = static_cast<int>(std::floor(static_cast<double>(rot_bb.max.x - origin_x) /
                                                     static_cast<double>(stripe_pitch)));

    result.hatch_groups.reserve(static_cast<size_t>(std::max(1, band_max - band_min + 1)));
    const Pointf gas_dir = ctx.gas_flow_unit_vector();
    size_t filtered_micro = 0;

    for (int ib = band_min; ib <= band_max; ++ib) {
        const coord_t x0 = origin_x + static_cast<coord_t>(ib) * stripe_pitch;
        const coord_t x1 = x0 + stripe_pitch;
        if (x0 >= rot_bb.max.x || x1 <= rot_bb.min.x) continue;
        BoundingBox band_win(Point(x0 - half_ov, rot_bb.min.y - spacing),
                             Point(x1 + half_ov, rot_bb.max.y + spacing));

        Lines band_lines = ScanGeometryUtils::extract_window_vectors(
            horiz_rows, /*horizontal=*/true, band_win, min_len, cfg.bidirectional, filtered_micro);
        if (band_lines.empty()) continue;

        ScanGeometryUtils::rotate_lines_in_place(band_lines, +theta, ctx.rotation_origin);
        if (!cfg.bidirectional) {
            ScanGeometryUtils::orient_vectors_counter_gas_flow(band_lines, gas_dir);
        }

        ScanVectorGroup grp;
        grp.centroid     = ScanGeometryUtils::compute_group_centroid(band_lines);
        grp.vectors      = std::move(band_lines);
        grp.surface_type = ctx.surface_type;
        grp.grid_ix      = ib;
        grp.grid_iy      = 0;
        result.hatch_groups.push_back(std::move(grp));
    }

    ScanGeometryUtils::sequence_vector_groups(
        result.hatch_groups, cfg.island_order_mode, gas_dir, ctx.layer_index);
    result.metrics = ScanGeometryUtils::compute_metrics(
        result.hatch_groups, result.closed_contours, filtered_micro);
    return result;
}

} // namespace ScanPattern
} // namespace Slic3r
