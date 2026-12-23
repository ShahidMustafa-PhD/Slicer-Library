#ifndef slic3r_ScanPattern_ConcentricScanStrategy_hpp_
#define slic3r_ScanPattern_ConcentricScanStrategy_hpp_

#include "IScanStrategy.hpp"

namespace Slic3r {
namespace ScanPattern {

/// DMLS Concentric / Offset-Loop Scan Strategy:
/// Generates inward-offset closed contour loops using hole-safe Clipper offsetting,
/// eliminating erratic short transverse zigzags inside thin walls, narrow rings, and shells.
class ConcentricScanStrategy final : public IScanStrategy {
public:
    ConcentricScanStrategy() = default;
    ~ConcentricScanStrategy() override = default;

    [[nodiscard]] std::string_view name() const noexcept override { return "concentric"; }

    [[nodiscard]] ScanPathSet generate(const ExPolygons& regions,
                                       const ScanLayerContext& ctx) const override;
};

} // namespace ScanPattern
} // namespace Slic3r

#endif
