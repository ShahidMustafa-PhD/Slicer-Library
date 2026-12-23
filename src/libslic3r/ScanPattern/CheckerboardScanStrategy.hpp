#ifndef slic3r_ScanPattern_CheckerboardScanStrategy_hpp_
#define slic3r_ScanPattern_CheckerboardScanStrategy_hpp_

#include "IScanStrategy.hpp"

namespace Slic3r {
namespace ScanPattern {

/// Industrial DMLS Enhanced Checkerboard (Island) Scan Strategy:
/// - Positive metallurgical inter-island overlap (eliminating legacy -0.01 mm air gaps)
/// - 90-degree orthogonal hatch alternation between adjacent islands
/// - Per-layer XY grid origin shifting (staggering vertical island seam planes)
/// - Per-layer global rotation (default 67 degrees)
/// - Gas-flow downstream-to-upstream, 2-pass chessboard, or seeded randomized sequencing
class CheckerboardScanStrategy final : public IScanStrategy {
public:
    CheckerboardScanStrategy() = default;
    ~CheckerboardScanStrategy() override = default;

    [[nodiscard]] std::string_view name() const noexcept override { return "checkerboard"; }

    [[nodiscard]] ScanPathSet generate(const ExPolygons& regions,
                                       const ScanLayerContext& ctx) const override;
};

} // namespace ScanPattern
} // namespace Slic3r

#endif
