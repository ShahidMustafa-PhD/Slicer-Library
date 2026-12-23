#include "CheckerboardScanStrategy.hpp"
#include "ScanGeometryUtils.hpp"
#include <algorithm>
#include <cmath>

namespace Slic3r {
namespace ScanPattern {

ScanPathSet CheckerboardScanStrategy::generate(const ExPolygons& regions,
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

    // Precompute hole-safe scanline rows in local 0-deg (horizontal) and 90-deg (vertical) directions
    const std::vector<ScanRow> horiz_rows = ScanGeometryUtils::build_axis_scan_rows(
        rotated, spacing, /*horizontal=*/true, ctx.rotation_origin.y);
    const std::vector<ScanRow> vert_rows = cfg.island_alternate_90
        ? ScanGeometryUtils::build_axis_scan_rows(rotated, spacing, /*horizontal=*/false, ctx.rotation_origin.x)
        : std::vector<ScanRow>{};

    if (horiz_rows.empty() && vert_rows.empty()) return result;

    const coord_t pitch_x = std::max<coord_t>(spacing * 2, scale_(cfg.island_width_mm));
    const coord_t pitch_y = std::max<coord_t>(spacing * 2, scale_(cfg.island_height_mm));
    const coord_t half_ov = std::max<coord_t>(0, scale_(0.5 * cfg.island_overlap_mm));

    // Per-layer XY grid origin shift breaks up vertical seam alignment across layers
    const double shift_x_mm = std::fmod(static_cast<double>(ctx.layer_index) * cfg.island_shift_x_mm,
                                        cfg.island_width_mm);
    const double shift_y_mm = std::fmod(static_cast<double>(ctx.layer_index) * cfg.island_shift_y_mm,
                                        cfg.island_height_mm);
    const coord_t origin_x = ctx.rotation_origin.x + scale_(shift_x_mm);
    const coord_t origin_y = ctx.rotation_origin.y + scale_(shift_y_mm);

    const int ix_min = static_cast<int>(std::floor(static_cast<double>(rot_bb.min.x - origin_x) /
                                                   static_cast<double>(pitch_x)));
    const int ix_max = static_cast<int>(std::floor(static_cast<double>(rot_bb.max.x - origin_x) /
                                                   static_cast<double>(pitch_x)));
    const int iy_min = static_cast<int>(std::floor(static_cast<double>(rot_bb.min.y - origin_y) /
                                                   static_cast<double>(pitch_y)));
    const int iy_max = static_cast<int>(std::floor(static_cast<double>(rot_bb.max.y - origin_y) /
                                                   static_cast<double>(pitch_y)));

    const size_t est_cells = static_cast<size_t>(std::max(1, ix_max - ix_min + 1)) *
                             static_cast<size_t>(std::max(1, iy_max - iy_min + 1));
    result.hatch_groups.reserve(std::min<size_t>(est_cells, 4096));

    const Pointf gas_dir = ctx.gas_flow_unit_vector();
    size_t filtered_micro = 0;

    for (int iy = iy_min; iy <= iy_max; ++iy) {
        const coord_t y0 = origin_y + static_cast<coord_t>(iy) * pitch_y;
        const coord_t y1 = y0 + pitch_y;
        if (y0 >= rot_bb.max.y || y1 <= rot_bb.min.y) continue;

        for (int ix = ix_min; ix <= ix_max; ++ix) {
            const coord_t x0 = origin_x + static_cast<coord_t>(ix) * pitch_x;
            const coord_t x1 = x0 + pitch_x;
            if (x0 >= rot_bb.max.x || x1 <= rot_bb.min.x) continue;

            // Expand parallel-to-vector ends by +half_ov, and expand perpendicular-to-vector
            // seam margins by max(half_ov, spacing/2) when 90-deg alternation is active so at
            // least one orthogonal stitch track always overlaps adjacent cell vector endpoints.
            const bool use_horizontal = !cfg.island_alternate_90 || (((ix + iy) & 1) == 0);
            const coord_t cross_ov = (cfg.island_alternate_90 && half_ov > 0)
                                     ? std::max(half_ov, spacing / 2)
                                     : half_ov;
            const coord_t ox = use_horizontal ? half_ov  : cross_ov;
            const coord_t oy = use_horizontal ? cross_ov : half_ov;
            BoundingBox cell_win(Point(x0 - ox, y0 - oy),
                                 Point(x1 + ox, y1 + oy));

            Lines cell_lines = ScanGeometryUtils::extract_window_vectors(
                use_horizontal ? horiz_rows : vert_rows,
                use_horizontal,
                cell_win,
                min_len,
                cfg.bidirectional,
                filtered_micro);

            if (cell_lines.empty()) continue;

            // Transform cell vectors back to physical slice coordinates
            ScanGeometryUtils::rotate_lines_in_place(cell_lines, +theta, ctx.rotation_origin);
            if (!cfg.bidirectional) {
                ScanGeometryUtils::orient_vectors_counter_gas_flow(cell_lines, gas_dir);
            }

            ScanVectorGroup grp;
            grp.centroid     = ScanGeometryUtils::compute_group_centroid(cell_lines);
            grp.vectors      = std::move(cell_lines);
            grp.surface_type = ctx.surface_type;
            grp.grid_ix      = ix;
            grp.grid_iy      = iy;
            result.hatch_groups.push_back(std::move(grp));
        }
    }

    ScanGeometryUtils::sequence_vector_groups(
        result.hatch_groups, cfg.island_order_mode, gas_dir, ctx.layer_index);
    result.metrics = ScanGeometryUtils::compute_metrics(
        result.hatch_groups, result.closed_contours, filtered_micro);
    return result;
}

} // namespace ScanPattern
} // namespace Slic3r
