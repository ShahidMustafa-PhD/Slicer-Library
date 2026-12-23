#ifndef slic3r_ScanPattern_UnidirectionalScanStrategy_hpp_
#define slic3r_ScanPattern_UnidirectionalScanStrategy_hpp_

#include "IScanStrategy.hpp"

namespace Slic3r {
namespace ScanPattern {

/// DMLS Unidirectional (Gas-Flow-Aligned) Scan Strategy:
/// Orients 100% of scan vectors strictly counter to chamber shielding gas flow (v . gas <= 0)
/// and orders scanlines downstream-to-upstream so the laser beam never passes through its
/// own vapor plume or ejecta spatter.
class UnidirectionalScanStrategy final : public IScanStrategy {
public:
    UnidirectionalScanStrategy() = default;
    ~UnidirectionalScanStrategy() override = default;

    [[nodiscard]] std::string_view name() const noexcept override { return "unidirectional"; }

    [[nodiscard]] ScanPathSet generate(const ExPolygons& regions,
                                       const ScanLayerContext& ctx) const override;
};

} // namespace ScanPattern
} // namespace Slic3r

#endif
