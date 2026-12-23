#ifndef slic3r_ScanPattern_ScanGeometryUtils_hpp_
#define slic3r_ScanPattern_ScanGeometryUtils_hpp_

#include "ScanTypes.hpp"
#include <vector>

namespace Slic3r {
namespace ScanPattern {

/// One horizontal (or vertical) scanline row of sorted, hole-safe clipped intervals.
struct ScanRow {
    coord_t fixed_coord = 0; ///< Y coordinate (for horizontal rows) or X coordinate (for vertical cols)
    Lines segments;          ///< Non-overlapping segments ordered monotonically along scan axis
};

/// Stateless, thread-safe computational geometry primitives shared across all DMLS scan strategies.
class ScanGeometryUtils {
public:
    ScanGeometryUtils() = delete;

    /// Enforce CCW winding on outer contours and CW winding on all internal holes,
    /// discarding degenerate < 3-point rings.
    [[nodiscard]] static ExPolygons normalize_expolygons(const ExPolygons& input);

    /// Expand fill regions radially by +overlap_scaled (or return normalized copy if <= 0)
    /// to ensure metallurgical fusion between core hatches and innermost contour loops.
    [[nodiscard]] static ExPolygons apply_contour_overlap(const ExPolygons& input,
                                                          coord_t overlap_scaled);

    /// Exact double-precision rotation around origin using std::llround (zero truncation drift).
    [[nodiscard]] static Point rotate_point_exact(const Point& p,
                                                  double cos_a,
                                                  double sin_a,
                                                  const Point& origin) noexcept;

    [[nodiscard]] static ExPolygons rotate_expolygons_exact(const ExPolygons& exps,
                                                            double angle_rad,
                                                            const Point& origin);

    static void rotate_lines_in_place(Lines& lines,
                                      double angle_rad,
                                      const Point& origin) noexcept;

    static void rotate_polylines_in_place(Polylines& polylines,
                                          double angle_rad,
                                          const Point& origin) noexcept;

    /// Arbitrary-angle hole-safe line clipping via Clipper pftEvenOdd on normalized ExPolygons.
    /// Guarantees zero laser segments ever bridge across internal holes.
    [[nodiscard]] static Lines clip_lines_hole_safe(const Lines& subject,
                                                    const ExPolygons& normalized_clip);

    /// Exact O(E + R log E) Even-Odd scanline generator in rotated local coordinates:
    ///   horizontal == true : horizontal lines y = y_k, segments sorted left-to-right in X
    ///   horizontal == false: vertical   lines x = x_k, segments sorted bottom-to-top in Y
    /// Guaranteed 100% hole-safe via half-open [min, max) Jordan parity rule.
    [[nodiscard]] static std::vector<ScanRow> build_axis_scan_rows(
        const ExPolygons& normalized_regions,
        coord_t spacing,
        bool horizontal,
        coord_t grid_origin_coord = 0);

    /// Analytically clip horizontal (or vertical) scan rows to an axis-aligned window
    /// [min_x, max_x] x [min_y, max_y], discarding segments shorter than min_len_scaled.
    /// Applies bidirectional meander ordering (if bidirectional) and tracks filtered micro-vectors.
    [[nodiscard]] static Lines extract_window_vectors(
        const std::vector<ScanRow>& rows,
        bool horizontal,
        const BoundingBox& window,
        coord_t min_len_scaled,
        bool bidirectional,
        size_t& inout_filtered_micro);

    /// Filter out vectors strictly shorter than min_len_scaled.
    [[nodiscard]] static Lines filter_micro_vectors(const Lines& input,
                                                    coord_t min_len_scaled,
                                                    size_t& inout_filtered_micro);

    /// Orient every vector strictly counter to the chamber shielding gas flow (v . gas <= 0).
    static void orient_vectors_counter_gas_flow(Lines& lines, const Pointf& gas_unit_dir) noexcept;

    /// Sort vectors downstream-to-upstream along -gas_unit_dir so spatter blows over melted metal.
    static void sort_vectors_downstream_to_upstream(Lines& lines, const Pointf& gas_unit_dir);

    /// Compute unweighted centroid of a non-empty vector group.
    [[nodiscard]] static Point compute_group_centroid(const Lines& lines) noexcept;

    /// Order island/stripe groups according to IslandOrderMode (GasFlow, Checkerboard2Pass,
    /// deterministic seeded Randomized, or Raster).
    static void sequence_vector_groups(std::vector<ScanVectorGroup>& groups,
                                       IslandOrderMode mode,
                                       const Pointf& gas_unit_dir,
                                       size_t layer_seed);

    /// Compute total laser-on and laser-off jump path metrics in physical millimeters.
    static ScanMetrics compute_metrics(const std::vector<ScanVectorGroup>& groups,
                                       const Polylines& closed_contours,
                                       size_t filtered_micro) noexcept;
};

} // namespace ScanPattern
} // namespace Slic3r

#endif
