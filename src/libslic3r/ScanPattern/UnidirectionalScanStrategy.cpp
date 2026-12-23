#include "UnidirectionalScanStrategy.hpp"
#include "ScanGeometryUtils.hpp"
#include <algorithm>

namespace Slic3r {
namespace ScanPattern {

ScanPathSet UnidirectionalScanStrategy::generate(const ExPolygons& regions,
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
    const Pointf gas_dir = ctx.gas_flow_unit_vector();
    size_t filtered_micro = 0;

    ExPolygons rotated = ScanGeometryUtils::rotate_expolygons_exact(domain, -theta, ctx.rotation_origin);
    BoundingBox rot_bb;
    for (const ExPolygon& ex : rotated) {
        rot_bb.merge(ex.contour.bounding_box());
    }
    if (!rot_bb.defined) return result;

    BoundingBox full_win(Point(rot_bb.min.x - spacing, rot_bb.min.y - spacing),
                         Point(rot_bb.max.x + spacing, rot_bb.max.y + spacing));

    const std::vector<ScanRow> rows = ScanGeometryUtils::build_axis_scan_rows(
        rotated, spacing, /*horizontal=*/true, ctx.rotation_origin.y);
    Lines lines = ScanGeometryUtils::extract_window_vectors(
        rows, /*horizontal=*/true, full_win, min_len, /*bidirectional=*/false, filtered_micro);

    if (!lines.empty()) {
        ScanGeometryUtils::rotate_lines_in_place(lines, +theta, ctx.rotation_origin);
        ScanGeometryUtils::orient_vectors_counter_gas_flow(lines, gas_dir);
        ScanGeometryUtils::sort_vectors_downstream_to_upstream(lines, gas_dir);

        ScanVectorGroup grp;
        grp.centroid     = ScanGeometryUtils::compute_group_centroid(lines);
        grp.vectors      = std::move(lines);
        grp.surface_type = ctx.surface_type;
        result.hatch_groups.push_back(std::move(grp));
    }

    result.metrics = ScanGeometryUtils::compute_metrics(
        result.hatch_groups, result.closed_contours, filtered_micro);
    return result;
}

} // namespace ScanPattern
} // namespace Slic3r
