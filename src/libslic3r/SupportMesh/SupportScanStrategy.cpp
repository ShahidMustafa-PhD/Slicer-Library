#include "SupportScanStrategy.hpp"
#include "../ClipperUtils.hpp"
#include "../Polygon.hpp"
#include "../ScanPattern/ScanGeometryUtils.hpp"
#include <algorithm>
#include <cmath>

namespace Slic3r {
namespace SupportMesh {

ExPolygons SupportScanStrategy::trim_against_part(const ExPolygons& raw_support,
                                                  const ExPolygons& part_slices) const {
    if (raw_support.empty()) return ExPolygons();

    const double beam = std::max(0.02, cfg_.beam_diameter);
    const double min_area_scaled =
        static_cast<double>(scale_(0.4 * beam)) * static_cast<double>(scale_(0.4 * beam));

    ExPolygons out;
    if (part_slices.empty()) {
        out = raw_support;
    } else {
        const Polygons part_polys = to_polygons(part_slices);
        const Polygons clip = (cfg_.support_xy_overlap > 1e-6)
            ? offset(part_polys, -static_cast<float>(scale_(cfg_.support_xy_overlap)))
            : part_polys;
        out = clip.empty() ? raw_support : diff_ex(to_polygons(raw_support), clip, false);
    }

    out.erase(std::remove_if(out.begin(), out.end(),
                             [min_area_scaled](const ExPolygon& ex) {
                                 return std::fabs(ex.area()) < min_area_scaled;
                             }),
              out.end());
    return out;
}

Line SupportScanStrategy::centered_chord(const Point& center, double length_mm, double angle_deg) const {
    const double a = angle_deg * M_PI / 180.0;
    const double half = 0.5 * std::max(length_mm, 0.01);
    const double dx = std::cos(a) * half;
    const double dy = std::sin(a) * half;
    return Line(Point(center.x - scale_(dx), center.y - scale_(dy)),
                Point(center.x + scale_(dx), center.y + scale_(dy)));
}

Lines SupportScanStrategy::generate_hatch_lines(const BoundingBox& bbox, double angle_deg) const {
    Lines result;
    if (!bbox.defined) return result;

    const coord_t spacing = scale_(cfg_.effective_support_hatch_spacing());
    if (spacing <= 0) return result;

    const double a = angle_deg * M_PI / 180.0;
    const double dir_x = std::cos(a), dir_y = std::sin(a);
    const double nrm_x = -dir_y, nrm_y = dir_x;

    const double dx = static_cast<double>(bbox.max.x - bbox.min.x);
    const double dy = static_cast<double>(bbox.max.y - bbox.min.y);
    const double half_len = 0.5 * std::hypot(dx, dy) + static_cast<double>(spacing);
    const double cx = 0.5 * (static_cast<double>(bbox.min.x) + static_cast<double>(bbox.max.x));
    const double cy = 0.5 * (static_cast<double>(bbox.min.y) + static_cast<double>(bbox.max.y));

    const long steps = static_cast<long>(std::ceil(half_len / static_cast<double>(spacing)));
    result.reserve(static_cast<size_t>(2 * steps + 1));
    for (long s = -steps; s <= steps; ++s) {
        const double off = static_cast<double>(s) * static_cast<double>(spacing);
        const double ox = cx + nrm_x * off;
        const double oy = cy + nrm_y * off;
        result.emplace_back(
            Point(static_cast<coord_t>(std::llround(ox - dir_x * half_len)),
                  static_cast<coord_t>(std::llround(oy - dir_y * half_len))),
            Point(static_cast<coord_t>(std::llround(ox + dir_x * half_len)),
                  static_cast<coord_t>(std::llround(oy + dir_y * half_len))));
    }
    return result;
}

void SupportScanStrategy::segment_into_islands(const Lines& lines, const BoundingBox& bbox,
                                               std::vector<Lines>& out_groups) const {
    if (lines.empty()) return;

    const coord_t cell_w = scale_(std::max(0.5, cfg_.island_width));
    const coord_t cell_h = scale_(std::max(0.5, cfg_.island_height));

    // Most pillar cross-sections fit in one DMLS island cell: emit as a single group
    if ((bbox.max.x - bbox.min.x) <= cell_w && (bbox.max.y - bbox.min.y) <= cell_h) {
        out_groups.push_back(lines);
        return;
    }

    for (coord_t y = bbox.min.y; y < bbox.max.y; y += cell_h) {
        for (coord_t x = bbox.min.x; x < bbox.max.x; x += cell_w) {
            Polygon cell;
            cell.points.reserve(4);
            cell.points.emplace_back(x, y);
            cell.points.emplace_back(x + cell_w, y);
            cell.points.emplace_back(x + cell_w, y + cell_h);
            cell.points.emplace_back(x, y + cell_h);
            Lines clipped = intersection_ln(lines, Polygons{cell});
            if (!clipped.empty()) {
                out_groups.push_back(std::move(clipped));
            }
        }
    }
}

SupportLayerScanResult SupportScanStrategy::build_layer(const ExPolygons& trimmed_support,
                                                        size_t layer_idx) const {
    SupportLayerScanResult res;
    if (trimmed_support.empty()) return res;

    res.islands = trimmed_support;
    const double beam = std::max(0.02, cfg_.beam_diameter);
    const double angle = std::fmod(cfg_.support_hatch_angle +
                                   static_cast<double>(layer_idx) * cfg_.support_hatch_rotation, 360.0);
    const float half_beam = static_cast<float>(scale_(0.5 * beam));
    const double scale_sq = SCALING_FACTOR * SCALING_FACTOR;

    for (const ExPolygon& island : trimmed_support) {
        const double area_mm2 = std::fabs(island.area()) * scale_sq;
        if (area_mm2 <= 0.0) continue;
        const double d_eq = 2.0 * std::sqrt(area_mm2 / M_PI);
        const Point center = island.contour.centroid();

        // 1. Micro-tip: too small for any contour track -> single short exposure
        if (d_eq <= 1.8 * beam) {
            res.point_exposures.push_back(
                centered_chord(center, std::max(0.25 * beam, d_eq - 0.5 * beam), angle));
            continue;
        }

        // Inset border loop (track center lies half a beam inside the boundary)
        ExPolygons inset = offset_ex(ExPolygons{island}, -half_beam);
        const ExPolygons& loop_src = inset.empty() ? ExPolygons{island} : inset;

        // 2. Thin tip: one single contour loop only
        if (d_eq <= 3.5 * beam) {
            for (const ExPolygon& ex : loop_src) {
                res.contours.push_back(ex.contour.split_at_first_point());
                for (const Polygon& h : ex.holes) res.contours.push_back(h.split_at_first_point());
            }
            continue;
        }

        // 3. Standard pillar / base cross-section
        ExPolygons hatch_domain;
        if (cfg_.support_contour_enabled) {
            for (const ExPolygon& ex : loop_src) {
                res.contours.push_back(ex.contour.split_at_first_point());
                for (const Polygon& h : ex.holes) res.contours.push_back(h.split_at_first_point());
            }
            hatch_domain = offset_ex(ExPolygons{island}, -2.0f * half_beam);
        } else {
            hatch_domain = ExPolygons{island};
        }

        Lines lines;
        BoundingBox bb;
        if (!hatch_domain.empty()) {
            const ExPolygons norm_dom = ScanPattern::ScanGeometryUtils::normalize_expolygons(hatch_domain);
            for (const ExPolygon& ex : norm_dom) bb.merge(ex.contour.bounding_box());
            lines = ScanPattern::ScanGeometryUtils::clip_lines_hole_safe(
                generate_hatch_lines(bb, angle), norm_dom);
            size_t dropped_micro = 0;
            lines = ScanPattern::ScanGeometryUtils::filter_micro_vectors(
                lines, scale_(0.5 * beam), dropped_micro);
        }

        if (lines.empty()) {
            // Narrow domain fallback: centre chord clipped to the island
            const Line chord = centered_chord(center, d_eq + 2.0 * beam, angle);
            lines = intersection_ln(Lines{chord}, to_polygons(ExPolygons{island}));
            bb = island.contour.bounding_box();
        }
        segment_into_islands(lines, bb, res.hatch_groups);
    }
    return res;
}

} // namespace SupportMesh
} // namespace Slic3r
