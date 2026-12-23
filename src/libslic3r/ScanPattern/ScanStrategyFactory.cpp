#include "IScanStrategy.hpp"
#include "CheckerboardScanStrategy.hpp"
#include "StripeScanStrategy.hpp"
#include "MeanderScanStrategy.hpp"
#include "UnidirectionalScanStrategy.hpp"
#include "ConcentricScanStrategy.hpp"
#include <algorithm>
#include <cctype>
#include <string>

namespace Slic3r {
namespace ScanPattern {

std::unique_ptr<IScanStrategy> ScanStrategyFactory::create(std::string_view strategy_name) {
    std::string key(strategy_name);
    std::transform(key.begin(), key.end(), key.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    if (key == "stripes" || key == "stripe" || key == "band" || key == "bands") {
        return std::make_unique<StripeScanStrategy>();
    }
    if (key == "meander" || key == "zigzag" || key == "rectilinear" || key == "bidirectional") {
        return std::make_unique<MeanderScanStrategy>();
    }
    if (key == "unidirectional" || key == "uni" || key == "single_direction" || key == "gas_flow") {
        return std::make_unique<UnidirectionalScanStrategy>();
    }
    if (key == "concentric" || key == "offset" || key == "contour_loops") {
        return std::make_unique<ConcentricScanStrategy>();
    }
    // Default industrial DMLS strategy: Enhanced Checkerboard (Island)
    return std::make_unique<CheckerboardScanStrategy>();
}

} // namespace ScanPattern
} // namespace Slic3r
