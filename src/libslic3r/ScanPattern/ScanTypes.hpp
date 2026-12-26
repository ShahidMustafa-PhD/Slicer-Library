#ifndef slic3r_ScanPattern_ScanTypes_hpp_
#define slic3r_ScanPattern_ScanTypes_hpp_

#include "../libslic3r.h"
#include "../BoundingBox.hpp"
#include "../ExPolygon.hpp"
#include "../Line.hpp"
#include "../Point.hpp"
#include "../Polyline.hpp"
#include "../SlmConfig.hpp"
#include "../Surface.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace Slic3r {
namespace ScanPattern {

enum class ThermalZone : uint8_t {
    Core     = 0,
    Upskin   = 1,
    Downskin = 2,
    Support  = 3
};

enum class IslandOrderMode : uint8_t {
    GasFlow           = 0,
    Checkerboard2Pass = 1,
    Randomized        = 2,
    Raster            = 3
};

[[nodiscard]] inline IslandOrderMode parse_island_order_mode(std::string_view raw) noexcept {
    std::string s(raw);
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (s == "checkerboard_2pass" || s == "2pass" || s == "chess") {
        return IslandOrderMode::Checkerboard2Pass;
    }
    if (s == "randomized" || s == "random" || s == "shuffle") {
        return IslandOrderMode::Randomized;
    }
    if (s == "raster" || s == "sequential" || s == "row") {
        return IslandOrderMode::Raster;
    }
    return IslandOrderMode::GasFlow;
}

/// Validated, Rule-of-Zero configuration snapshot for a single scan-strategy invocation.
struct ScanStrategyConfig {
    std::string strategy_name          = "checkerboard";
    double beam_diameter_mm            = 0.09;
    double hatch_spacing_mm            = 0.10;
    double base_angle_deg              = 45.0;
    double layer_rotation_deg          = 67.0;
    double stripe_width_mm             = 5.0;
    double stripe_overlap_mm           = 0.10;
    double island_width_mm             = 5.0;
    double island_height_mm            = 5.0;
    double island_overlap_mm           = 0.10;
    double island_shift_x_mm           = 1.0;
    double island_shift_y_mm           = 1.0;
    bool island_alternate_90           = true;
    IslandOrderMode island_order_mode  = IslandOrderMode::GasFlow;
    double gas_flow_angle_deg          = 90.0;
    bool bidirectional                 = true;
    double min_vector_length_mm        = 0.10;
    double contour_hatch_overlap_mm    = 0.04;

    [[nodiscard]] static ScanStrategyConfig from_slm_config(const SlmConfig& cfg,
                                                            ThermalZone zone) {
        ScanStrategyConfig sc;
        sc.strategy_name = cfg.scan_strategy;
        if (zone == ThermalZone::Upskin && !cfg.scan_upskin_strategy.empty()) {
            sc.strategy_name = cfg.scan_upskin_strategy;
        } else if (zone == ThermalZone::Downskin && !cfg.scan_downskin_strategy.empty()) {
            sc.strategy_name = cfg.scan_downskin_strategy;
        }

        sc.beam_diameter_mm         = std::max(0.02, cfg.beam_diameter);
        if (zone == ThermalZone::Support) {
            sc.hatch_spacing_mm = std::max(0.03, cfg.effective_support_hatch_spacing());
        } else if (zone == ThermalZone::Downskin) {
            sc.hatch_spacing_mm = std::max(0.02, cfg.effective_overhang_hatch_spacing());
        } else {
            sc.hatch_spacing_mm = std::max(0.02, cfg.effective_core_hatch_spacing());
        }
        sc.base_angle_deg           = (zone == ThermalZone::Support)
                                      ? cfg.support_hatch_angle
                                      : cfg.hatch_angle;
        sc.layer_rotation_deg       = (zone == ThermalZone::Support)
                                      ? cfg.support_hatch_rotation
                                      : cfg.scan_layer_rotation;
        sc.stripe_width_mm          = std::max(0.5, cfg.scan_stripe_width);
        sc.stripe_overlap_mm        = std::clamp(cfg.scan_stripe_overlap, 0.0, 0.25 * sc.stripe_width_mm);
        sc.island_width_mm          = std::max(0.5, cfg.island_width);
        sc.island_height_mm         = std::max(0.5, cfg.island_height);
        const double min_isl        = std::min(sc.island_width_mm, sc.island_height_mm);
        sc.island_overlap_mm        = std::clamp(cfg.scan_island_overlap, 0.0, 0.25 * min_isl);
        sc.island_shift_x_mm        = std::clamp(cfg.scan_island_shift_x, 0.0, sc.island_width_mm);
        sc.island_shift_y_mm        = std::clamp(cfg.scan_island_shift_y, 0.0, sc.island_height_mm);
        sc.island_alternate_90      = cfg.scan_island_alternate_90;
        sc.island_order_mode        = parse_island_order_mode(cfg.scan_island_order);
        sc.gas_flow_angle_deg       = cfg.scan_gas_flow_angle;
        sc.bidirectional            = cfg.scan_bidirectional;
        sc.min_vector_length_mm     = std::max(0.0, cfg.scan_min_vector_length);
        sc.contour_hatch_overlap_mm = std::max(0.0, cfg.scan_contour_hatch_overlap);
        return sc;
    }
};

/// Immutable per-layer execution context passed into const IScanStrategy::generate().
struct ScanLayerContext {
    size_t layer_index       = 0;
    double z_mm              = 0.0;
    ThermalZone zone         = ThermalZone::Core;
    SurfaceType surface_type = stInternal;
    Point rotation_origin{0, 0};
    ScanStrategyConfig config{};

    [[nodiscard]] double layer_angle_deg() const noexcept {
        const double raw = config.base_angle_deg +
                           static_cast<double>(layer_index) * config.layer_rotation_deg;
        double wrapped = std::fmod(raw, 360.0);
        if (wrapped < 0.0) wrapped += 360.0;
        return wrapped;
    }

    [[nodiscard]] double layer_angle_rad() const noexcept {
        return layer_angle_deg() * (M_PI / 180.0);
    }

    [[nodiscard]] Pointf gas_flow_unit_vector() const noexcept {
        const double rad = config.gas_flow_angle_deg * (M_PI / 180.0);
        return Pointf(std::cos(rad), std::sin(rad));
    }
};

/// Rule-of-Zero group of open laser-on hatch vectors (e.g., one island or one stripe).
struct ScanVectorGroup {
    Lines vectors;
    SurfaceType surface_type = stInternal;
    Point centroid{0, 0};
    int grid_ix = 0;
    int grid_iy = 0;
};

struct ScanMetrics {
    size_t vector_count           = 0;
    size_t loop_count             = 0;
    size_t filtered_micro_vectors = 0;
    double total_laser_length_mm  = 0.0;
    double total_jump_length_mm   = 0.0;
};

/// Rule-of-Zero strategy output cleanly separating open laser-on hatch vectors
/// from closed concentric/contour polylines.
struct ScanPathSet {
    std::vector<ScanVectorGroup> hatch_groups;
    Polylines closed_contours;
    ScanMetrics metrics;
};

} // namespace ScanPattern
} // namespace Slic3r

#endif
