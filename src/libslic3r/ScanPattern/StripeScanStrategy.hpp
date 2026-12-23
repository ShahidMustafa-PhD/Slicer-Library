#ifndef slic3r_ScanPattern_StripeScanStrategy_hpp_
#define slic3r_ScanPattern_StripeScanStrategy_hpp_

#include "IScanStrategy.hpp"

namespace Slic3r {
namespace ScanPattern {

/// Industrial DMLS Stripe (Band) Scan Strategy:
/// Partitions each rotated layer into parallel bands of configurable width (e.g., 5-10 mm)
/// with controlled band overlap, per-layer seam staggering, 67-deg inter-layer rotation,
/// and shielding gas-flow downstream-to-upstream band ordering.
class StripeScanStrategy final : public IScanStrategy {
public:
    StripeScanStrategy() = default;
    ~StripeScanStrategy() override = default;

    [[nodiscard]] std::string_view name() const noexcept override { return "stripes"; }

    [[nodiscard]] ScanPathSet generate(const ExPolygons& regions,
                                       const ScanLayerContext& ctx) const override;
};

} // namespace ScanPattern
} // namespace Slic3r

#endif
