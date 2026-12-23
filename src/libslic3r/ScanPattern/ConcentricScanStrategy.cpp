#include "ConcentricScanStrategy.hpp"
#include "ScanGeometryUtils.hpp"
#include "../ClipperUtils.hpp"
#include <algorithm>
#include <cmath>

namespace Slic3r {
namespace ScanPattern {

ScanPathSet ConcentricScanStrategy::generate(const ExPolygons& regions,
                                             const ScanLayerContext& ctx) const {
    ScanPathSet result;
    if (regions.empty()) return result;

    const ScanStrategyConfig& cfg = ctx.config;
    const coord_t spacing   = std::max<coord_t>(1, scale_(cfg.hatch_spacing_mm));
    const coord_t min_len   = std::max<coord_t>(0, scale_(cfg.min_vector_length_mm));
    const coord_t c_overlap = std::max<coord_t>(0, scale_(cfg.contour_hatch_overlap_mm));

    ExPolygons current = ScanGeometryUtils::apply_contour_overlap(regions, c_overlap);
    if (current.empty()) return result;

    const double min_perim = std::max(2.0 * static_cast<double>(min_len),
                                      static_cast<double>(spacing));
    size_t filtered_micro = 0;

    // Initial half-spacing inset aligns outer concentric loop track cleanly inside fill boundary
    current = offset_ex(current, -0.5f * static_cast<float>(spacing));

    constexpr int kMaxIterations = 4096;
    for (int iter = 0; iter < kMaxIterations && !current.empty(); ++iter) {
        for (const ExPolygon& ex : current) {
            if (ex.contour.length() >= min_perim) {
                result.closed_contours.push_back(ex.contour.split_at_first_point());
            } else {
                filtered_micro++;
            }
            for (const Polygon& hole : ex.holes) {
                if (hole.length() >= min_perim) {
                    result.closed_contours.push_back(hole.split_at_first_point());
                } else {
                    filtered_micro++;
                }
            }
        }
        current = offset2_ex(to_polygons(current),
                             -1.5f * static_cast<float>(spacing),
                             +0.5f * static_cast<float>(spacing));
    }

    result.metrics = ScanGeometryUtils::compute_metrics(
        result.hatch_groups, result.closed_contours, filtered_micro);
    return result;
}

} // namespace ScanPattern
} // namespace Slic3r
