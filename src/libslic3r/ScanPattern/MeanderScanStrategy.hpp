#ifndef slic3r_ScanPattern_MeanderScanStrategy_hpp_
#define slic3r_ScanPattern_MeanderScanStrategy_hpp_

#include "IScanStrategy.hpp"

namespace Slic3r {
namespace ScanPattern {

/// DMLS Meander (Bidirectional Continuous Hatch) Scan Strategy:
/// Full-region alternating-direction parallel vectors with 67-deg inter-layer rotation,
/// hole-safe laser-off separation across voids/concavities, and micro-vector filtering.
class MeanderScanStrategy final : public IScanStrategy {
public:
    MeanderScanStrategy() = default;
    ~MeanderScanStrategy() override = default;

    [[nodiscard]] std::string_view name() const noexcept override { return "meander"; }

    [[nodiscard]] ScanPathSet generate(const ExPolygons& regions,
                                       const ScanLayerContext& ctx) const override;
};

} // namespace ScanPattern
} // namespace Slic3r

#endif
