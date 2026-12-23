#ifndef slic3r_ScanPattern_IScanStrategy_hpp_
#define slic3r_ScanPattern_IScanStrategy_hpp_

#include "ScanTypes.hpp"
#include <memory>
#include <string_view>

namespace Slic3r {
namespace ScanPattern {

/// Stateless, thread-safe polymorphic interface for DMLS/LPBF laser scan-pattern generators.
/// Follows C++ Core Guidelines C.67 / C.21: virtual destructor on base, deleted copy/move
/// on base to prevent object slicing, and pure const execution for lock-free parallelism.
class IScanStrategy {
public:
    virtual ~IScanStrategy() = default;

    IScanStrategy(const IScanStrategy&)            = delete;
    IScanStrategy& operator=(const IScanStrategy&) = delete;
    IScanStrategy(IScanStrategy&&)                 = delete;
    IScanStrategy& operator=(IScanStrategy&&)      = delete;

    [[nodiscard]] virtual std::string_view name() const noexcept = 0;

    [[nodiscard]] virtual ScanPathSet generate(const ExPolygons& regions,
                                               const ScanLayerContext& ctx) const = 0;

protected:
    IScanStrategy() = default;
};

class ScanStrategyFactory {
public:
    ScanStrategyFactory() = delete;

    /// Instantiate a concrete stateless IScanStrategy by name:
    /// "checkerboard" (default), "stripes", "meander", "unidirectional", or "concentric".
    [[nodiscard]] static std::unique_ptr<IScanStrategy> create(std::string_view strategy_name);
};

} // namespace ScanPattern
} // namespace Slic3r

#endif
