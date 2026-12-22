#ifndef slic3r_SupportMesh_SupportScanStrategy_hpp_
#define slic3r_SupportMesh_SupportScanStrategy_hpp_

#include "SupportTypes.hpp"
#include "../ExPolygon.hpp"
#include "../Line.hpp"
#include "../Polyline.hpp"
#include <vector>

namespace Slic3r {
namespace SupportMesh {

/// Scan vectors generated for one layer of co-sliced 3D support geometry.
struct SupportLayerScanResult {
    ExPolygons islands;              ///< Trimmed support cross-sections (stored as stSupport surfaces)
    Polylines contours;              ///< Single border loop per island  -> Marc::SupportContourVolume
    std::vector<Lines> hatch_groups; ///< Island-segmented hatch groups -> Marc::SupportHatch
    Lines point_exposures;           ///< Micro-tip short exposures      -> Marc::PointSequence
};

/// Dedicated DMLS scan strategy for sliced 3D support meshes: controlled 2D overlap
/// trimming against part slices, micro-tip fallback, single support contour,
/// and coarser rotating support hatches (independent from part hatch parameters).
class SupportScanStrategy {
public:
    explicit SupportScanStrategy(const SlmConfig& cfg) : cfg_(cfg) {}

    /// S_trim = diff(S, offset(P, -support_xy_overlap)) with sliver removal.
    ExPolygons trim_against_part(const ExPolygons& raw_support,
                                 const ExPolygons& part_slices) const;

    /// Build contours, hatches and micro-tip exposures for one layer.
    SupportLayerScanResult build_layer(const ExPolygons& trimmed_support,
                                       size_t layer_idx) const;

private:
    const SlmConfig& cfg_;

    Lines generate_hatch_lines(const BoundingBox& bbox, double angle_deg) const;
    Line centered_chord(const Point& center, double length_mm, double angle_deg) const;
    void segment_into_islands(const Lines& lines, const BoundingBox& bbox,
                              std::vector<Lines>& out_groups) const;
};

} // namespace SupportMesh
} // namespace Slic3r

#endif
