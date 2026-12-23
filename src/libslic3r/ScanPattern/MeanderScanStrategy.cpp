#include "MeanderScanStrategy.hpp"
#include "ScanGeometryUtils.hpp"
#include <algorithm>

namespace Slic3r {
namespace ScanPattern {

ScanPathSet MeanderScanStrategy::generate(const ExPolygons& regions,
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

    // Process each disconnected ExPolygon island independently so meander jumps stay local
    size_t filtered_micro = 0;
    result.hatch_groups.reserve(domain.size());

    for (size_t idx = 0; idx < domain.size(); ++idx) {
        ExPolygons single_rot = ScanGeometryUtils::rotate_expolygons_exact(
            ExPolygons{domain[idx]}, -theta, ctx.rotation_origin);
        if (single_rot.empty()) continue;

        BoundingBox bb = single_rot.front().contour.bounding_box();
        if (!bb.defined) continue;
        BoundingBox full_win(Point(bb.min.x - spacing, bb.min.y - spacing),
                             Point(bb.max.x + spacing, bb.max.y + spacing));

        const std::vector<ScanRow> rows = ScanGeometryUtils::build_axis_scan_rows(
            single_rot, spacing, /*horizontal=*/true, ctx.rotation_origin.y);
        Lines lines = ScanGeometryUtils::extract_window_vectors(
            rows, /*horizontal=*/true, full_win, min_len, /*bidirectional=*/true, filtered_micro);
        if (lines.empty()) continue;

        ScanGeometryUtils::rotate_lines_in_place(lines, +theta, ctx.rotation_origin);

        ScanVectorGroup grp;
        grp.centroid     = ScanGeometryUtils::compute_group_centroid(lines);
        grp.vectors      = std::move(lines);
        grp.surface_type = ctx.surface_type;
        grp.grid_ix      = static_cast<int>(idx);
        grp.grid_iy      = 0;
        result.hatch_groups.push_back(std::move(grp));
    }

    ScanGeometryUtils::sequence_vector_groups(
        result.hatch_groups, IslandOrderMode::GasFlow, ctx.gas_flow_unit_vector(), ctx.layer_index);
    result.metrics = ScanGeometryUtils::compute_metrics(
        result.hatch_groups, result.closed_contours, filtered_micro);
    return result;
}

} // namespace ScanPattern
} // namespace Slic3r
