#ifndef slic3r_SLMCONFIG_hpp_
#define slic3r_SLMCONFIG_hpp_

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <string>

namespace Slic3r {

/// @brief Embedded laser & SCANLAB RTC galvo scanner style for one DMLS thermal segment (IDs 1..22)
struct LaserStyleConfig {
    int         id                     = 1;
    std::string name;
    std::string description;
    int         laserId                = 1;
    int         laserMode              = 0;      // 0 = CW vector, 1 = support/modulated vector, 2 = pulsed point sequence
    double      laserPower             = 200.0;  // Watts
    double      laserFocus             = 0.10;   // mm
    double      laserSpeed             = 800.0;  // mm/s (MarkSpeed)
    double      hatchSpacing           = 0.10;   // mm
    double      layerThickness         = 0.03;   // mm (locked plate-wide to global layer_thickness)
    double      pointDistance          = 0.05;   // mm
    int         pointDelay             = 1;      // us
    int         pointExposureTime      = 80;     // us
    double      jumpSpeed              = 1000.0; // mm/s (JumpSpeed)
    double      jumpDelay              = 250.0;  // us (RTC [10 us] ticks = jumpDelay / 10)
    double      markDelay              = 100.0;  // us (RTC [10 us] ticks = markDelay / 10)
    double      polygonDelay           = 50.0;   // us (RTC [10 us] ticks = polygonDelay / 10)
    double      laserOnDelay           = 0.0;    // us
    double      laserOffDelay          = 0.0;    // us
    int         skywritingMode         = 0;      // 0 = off, 1 = mode 1, 2 = mode 2
    bool        explicit_hatch_spacing = false;  // Runtime flag: true when hatchSpacing was explicitly set in buildStyles
    bool        explicit_power_speed   = false;  // Runtime flag: true when laserPower/laserSpeed was explicitly set in buildStyles
};

/// @brief Machine hardware safety envelope for pre-flight parameter validation
struct MachineLimitsConfig {
    double max_laser_power_w    = 1000.0;
    double max_scan_speed_mm_s  = 10000.0;
    double max_jump_speed_mm_s  = 20000.0;
    double min_hatch_spacing_mm = 0.01;
    double max_ved_warn_j_mm3   = 350.0;
};

struct SlmConfig {
    // =========================================================================
    // JOB METADATA & HARDWARE SAFETY ENVELOPE
    // =========================================================================
    std::string         printer_id         = "MARC-DMLS-250";
    std::string         material_id        = "Ti6Al4V";
    double              min_layer_time_sec = 0.0;
    MachineLimitsConfig machine_limits{};

    // =========================================================================
    // CORE DMLS / SLM SLICING & LAYER PARAMETERS
    // =========================================================================
    double beam_diameter = 0.1;
    double layer_thickness = 0.2;
    double first_layer_thickness = 0.3;
    double hatch_spacing = 0.1;
    double hatch_angle = 45;
    double island_width = 5;
    double island_height = 5;
    int    threads = 12;
    double z_steps_per_mm = 1000;
    double anchors = 0.0; // Legacy elevation height in mm (0 = on plate; ignored when explicit_world_z is true)
    bool   explicit_world_z = false; // Runtime flag: true when GUI supplies authoritative zpos
    int    perimeters = 3;

    double anchors_layer_thickness = 0.5;
    double xy_size_compensation = 0.1;
    double regions_overlap = 0.1;
    double overhangs_angle = 45;
    bool   external_perimeters_first = true;

    // LEGACY 2D SUPPORT SETTINGS
    double perimeter_hatch_spacing = 0.09;
    double support_material_spacing = 2.5;
    double support_material_angle = 45;
    double support_material_model_clearance = 1.5;
    double support_material_pillar_size = 1.2;
    double support_material_pillar_spacing = 3.0;

    bool   adaptive_slicing = false;
    int    fill_density = 100;
    bool   complete_objects = true;
    double duplicate_distance = 6.0;
    bool   fill_gaps = true;
    bool   extra_perimeters = true;
    bool   thin_walls = true;
    bool   infill_first = true;
    bool   overhangs = true;
    bool   support_material = true;
    bool   match_horizontal_surfaces = true;
    bool   interface_shells = true;
    int    support_material_max_layers = 10;
    int    support_material_enforce_layers = 10;
    double support_material_threshold = 45;

    // =========================================================================
    // 3D MESH-BASED DMLS SUPPORT SETTINGS
    // =========================================================================
    bool        support_3d_mesh_enabled = false;
    std::string support_type = "pillar";
    std::string support_pillar_shape = "cylinder";
    double      support_overhang_angle = 45.0;
    bool        support_buildplate_only = false;
    bool        support_detect_sharp_edges = true;
    bool        support_detect_local_minima = true;
    double      support_min_island_area = 0.15;

    double      support_pillar_diameter = 1.2;
    double      support_min_pillar_diameter = 0.6;
    double      support_pillar_spacing = 2.5;
    double      support_edge_offset = 0.35;
    double      support_xy_clearance = 0.6;
    int         support_circle_facets = 16;

    double      support_tip_diameter = 0.45;
    double      support_tip_height = 1.2;
    double      support_tooth_penetration = 0.10;
    bool        support_bottom_teeth_enabled = true;
    double      support_base_diameter = 2.2;
    double      support_base_height = 1.0;

    double      support_xy_overlap = 0.05;
    bool        support_contour_enabled = true;
    double      support_hatch_spacing = 0.18;
    double      support_hatch_angle = 45.0;
    double      support_hatch_rotation = 67.0;
    bool        support_scan_first = true;

    int         support_build_style_id = 2;
    double      support_laser_power = 140.0;
    double      support_laser_speed = 1100.0;
    bool        support_export_mesh = false;
    bool        support_export_low_res = true;
    int         support_export_circle_facets = 6;
    bool        support_export_part_mesh = false;

    // =========================================================================
    // DMLS SCAN-PATTERN ENGINE SETTINGS
    // =========================================================================
    std::string scan_strategy = "checkerboard";
    std::string scan_upskin_strategy = "";
    std::string scan_downskin_strategy = "";
    double      scan_layer_rotation = 67.0;
    double      scan_stripe_width = 5.0;
    double      scan_stripe_overlap = 0.10;
    double      scan_island_overlap = 0.10;
    double      scan_island_shift_x = 1.0;
    double      scan_island_shift_y = 1.0;
    bool        scan_island_alternate_90 = true;
    std::string scan_island_order = "gas_flow";
    double      scan_gas_flow_angle = 90.0;
    bool        scan_bidirectional = true;
    double      scan_min_vector_length = 0.10;
    double      scan_contour_hatch_overlap = 0.04;

    // =========================================================================
    // EMBEDDED 22 DMLS THERMAL-SEGMENT LASER BUILD STYLES (IDs 1..22)
    // =========================================================================
    static std::array<LaserStyleConfig, 22> make_default_laser_styles() {
        auto mk = [](int id, const char* nm, const char* desc, int mode,
                     double pwr, double foc, double spd, double hs, double lt,
                     double pdist, int pdel, int pexp, double jspd) {
            LaserStyleConfig s;
            s.id                = id;
            s.name              = nm;
            s.description       = desc;
            s.laserId           = 1;
            s.laserMode         = mode;
            s.laserPower        = pwr;
            s.laserFocus        = foc;
            s.laserSpeed        = spd;
            s.hatchSpacing      = hs;
            s.layerThickness    = lt;
            s.pointDistance     = pdist;
            s.pointDelay        = pdel;
            s.pointExposureTime = pexp;
            s.jumpSpeed         = jspd;
            s.jumpDelay         = 250.0; // 250 us -> 25 RTC [10 us] ticks
            s.markDelay         = 100.0; // 100 us -> 10 RTC [10 us] ticks
            s.polygonDelay      = 50.0;  //  50 us ->  5 RTC [10 us] ticks
            s.laserOnDelay      = 0.0;
            s.laserOffDelay     = 0.0;
            s.skywritingMode    = 0;
            return s;
        };

        return {{
            mk(1,  "CoreContour_Volume",               "core contour on volume",            0, 180.0, 0.10,  600.0, 0.090, 0.03, 0.050, 2, 100, 1500.0),
            mk(2,  "CoreContour_Overhang",             "core contour on powder",            0, 160.0, 0.12,  500.0, 0.085, 0.03, 0.040, 2, 110, 1400.0),
            mk(3,  "HollowShell1Contour_Volume",       "shell1 contour on volume",          0, 170.0, 0.10,  650.0, 0.080, 0.03, 0.050, 2,  90, 1500.0),
            mk(4,  "HollowShell1Contour_Overhang",     "shell1 contour on powder",          0, 160.0, 0.12,  550.0, 0.080, 0.03, 0.045, 2,  95, 1300.0),
            mk(5,  "HollowShell2Contour_Volume",       "shell2 contour on volume",          0, 165.0, 0.11,  620.0, 0.080, 0.03, 0.045, 2, 100, 1400.0),
            mk(6,  "HollowShell2Contour_Overhang",     "shell2 contour on powder",          0, 155.0, 0.12,  500.0, 0.075, 0.03, 0.040, 2, 105, 1300.0),
            mk(7,  "CoreOverhangHatch",                "core hatch on powder",              0, 190.0, 0.12,  900.0, 0.100, 0.03, 0.060, 1,  85, 1600.0),
            mk(8,  "CoreNormalHatch",                  "core hatch on volume",              0, 200.0, 0.15, 1000.0, 0.100, 0.03, 0.070, 1,  80, 1200.0),
            mk(9,  "CoreContourHatch",                 "core contour hatch",                0, 195.0, 0.10,  950.0, 0.100, 0.03, 0.060, 1,  90, 1400.0),
            mk(10, "HollowShell1OverhangHatch",        "shell1 hatch on powder",            0, 175.0, 0.13,  800.0, 0.090, 0.03, 0.060, 1,  85, 1300.0),
            mk(11, "HollowShell1NormalHatch",          "shell1 hatch on volume",            0, 180.0, 0.13,  850.0, 0.090, 0.03, 0.060, 1,  80, 1300.0),
            mk(12, "HollowShell1ContourHatch",         "shell1 contour hatch",              0, 170.0, 0.11,  750.0, 0.085, 0.03, 0.055, 1,  85, 1400.0),
            mk(13, "HollowShell2OverhangHatch",        "shell2 hatch on powder",            0, 165.0, 0.13,  780.0, 0.085, 0.03, 0.055, 1,  80, 1400.0),
            mk(14, "HollowShell2NormalHatch",          "shell2 hatch on volume",            0, 170.0, 0.13,  800.0, 0.085, 0.03, 0.055, 1,  80, 1400.0),
            mk(15, "HollowShell2ContourHatch",         "shell2 contour hatch",              0, 160.0, 0.11,  700.0, 0.080, 0.03, 0.050, 1,  85, 1300.0),
            mk(16, "SupportContourVolume",             "support contour",                   1, 140.0, 0.20,  600.0, 0.180, 0.05, 0.070, 1,  60, 1100.0),
            mk(17, "SupportHatch",                     "support hatch",                     1, 130.0, 0.20,  800.0, 0.180, 0.05, 0.070, 1,  60, 1000.0),
            mk(18, "PointSequence",                    "point sequence",                    2,  80.0, 0.15,    0.0, 0.000, 0.03, 0.100, 5, 150, 1000.0),
            mk(19, "ExternalSupports",                 "external supports",                 1, 125.0, 0.20,  700.0, 0.180, 0.05, 0.060, 1,  70, 1100.0),
            mk(20, "CoreContourHatchOverhang",         "core contour hatch - overhang",     0, 185.0, 0.12,  900.0, 0.090, 0.03, 0.060, 1,  95, 1400.0),
            mk(21, "HollowShell1ContourHatchOverhang", "shell1 contour hatch - overhang",   0, 170.0, 0.12,  850.0, 0.085, 0.03, 0.055, 1,  90, 1300.0),
            mk(22, "HollowShell2ContourHatchOverhang", "shell2 contour hatch - overhang",   0, 165.0, 0.12,  820.0, 0.085, 0.03, 0.055, 1,  90, 1300.0)
        }};
    }

    std::array<LaserStyleConfig, 22> build_styles = make_default_laser_styles();

    [[nodiscard]] const LaserStyleConfig& style_by_id(int style_id_1_to_22) const noexcept {
        const int idx = std::clamp(style_id_1_to_22 - 1, 0, 21);
        return build_styles[static_cast<std::size_t>(idx)];
    }

    [[nodiscard]] LaserStyleConfig& style_by_id(int style_id_1_to_22) noexcept {
        const int idx = std::clamp(style_id_1_to_22 - 1, 0, 21);
        return build_styles[static_cast<std::size_t>(idx)];
    }

    /// Find 1-based style ID (1..22) by canonical name (case-insensitive); returns 0 if not found.
    [[nodiscard]] int find_style_id_by_name(const std::string& raw_name) const noexcept {
        auto to_lower = [](std::string s) {
            std::transform(s.begin(), s.end(), s.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return s;
        };
        const std::string needle = to_lower(raw_name);
        if (needle.empty()) return 0;
        for (const auto& s : build_styles) {
            if (to_lower(s.name) == needle) {
                return s.id;
            }
        }
        return 0;
    }

    /// Effective geometric hatch spacing for Core / Upskin / Downskin / Support so Slic3r
    /// vector generation matches the exact hatchSpacing embedded in .marc v2 LaserParamRecord.
    [[nodiscard]] double effective_core_hatch_spacing() const noexcept {
        const LaserStyleConfig& s = style_by_id(8); // CoreNormalHatch
        return (s.explicit_hatch_spacing && s.hatchSpacing > 0.0) ? s.hatchSpacing : hatch_spacing;
    }

    [[nodiscard]] double effective_overhang_hatch_spacing() const noexcept {
        const LaserStyleConfig& s = style_by_id(7); // CoreOverhangHatch
        return (s.explicit_hatch_spacing && s.hatchSpacing > 0.0) ? s.hatchSpacing : effective_core_hatch_spacing();
    }

    [[nodiscard]] double effective_support_hatch_spacing() const noexcept {
        const LaserStyleConfig& s = style_by_id(17); // SupportHatch
        return (s.explicit_hatch_spacing && s.hatchSpacing > 0.0) ? s.hatchSpacing : support_hatch_spacing;
    }

    /// Lock plate-wide recoater Z step across top-level layer_thickness and all 22 thermal styles.
    void lock_all_styles_layer_thickness(double global_lt) noexcept {
        if (std::isfinite(global_lt) && global_lt > 0.0) {
            layer_thickness = global_lt;
        }
        for (auto& s : build_styles) {
            s.layerThickness = layer_thickness;
        }
    }

    /// Reconcile top-level hatch_spacing / support_hatch_spacing / support_laser_* with the
    /// 22 embedded thermal styles so geometric hatching and .marc v2 metadata never diverge.
    void reconcile_styles_and_slicing_params(bool top_hatch_set,
                                             bool top_sup_hatch_set,
                                             bool top_sup_power_set,
                                             bool top_sup_speed_set) noexcept {
        // 1. Part hatch styles (IDs 7, 8, 9) follow top-level hatch_spacing unless explicitly set in buildStyles
        if (top_hatch_set) {
            for (int id : {7, 8, 9}) {
                auto& s = style_by_id(id);
                if (!s.explicit_hatch_spacing) s.hatchSpacing = hatch_spacing;
            }
        } else if (style_by_id(8).explicit_hatch_spacing && style_by_id(8).hatchSpacing > 0.0) {
            hatch_spacing = style_by_id(8).hatchSpacing;
        } else {
            style_by_id(8).hatchSpacing = hatch_spacing;
            if (!style_by_id(7).explicit_hatch_spacing) style_by_id(7).hatchSpacing = hatch_spacing;
            if (!style_by_id(9).explicit_hatch_spacing) style_by_id(9).hatchSpacing = hatch_spacing;
        }

        // 2. Support styles (IDs 16, 17, 19) follow top-level support_hatch_spacing unless explicitly set in buildStyles
        if (top_sup_hatch_set) {
            for (int id : {16, 17, 19}) {
                auto& s = style_by_id(id);
                if (!s.explicit_hatch_spacing) s.hatchSpacing = support_hatch_spacing;
            }
        } else if (style_by_id(17).explicit_hatch_spacing && style_by_id(17).hatchSpacing > 0.0) {
            support_hatch_spacing = style_by_id(17).hatchSpacing;
        } else {
            for (int id : {16, 17, 19}) {
                auto& s = style_by_id(id);
                if (!s.explicit_hatch_spacing) s.hatchSpacing = support_hatch_spacing;
            }
        }

        // 3. Legacy support_laser_power / support_laser_speed fallback when buildStyles did not set them
        for (int id : {16, 17, 19}) {
            auto& s = style_by_id(id);
            if (!s.explicit_power_speed) {
                if (top_sup_power_set) s.laserPower = support_laser_power;
                if (top_sup_speed_set) s.laserSpeed = support_laser_speed;
            }
        }
        support_laser_power = style_by_id(17).laserPower;
        support_laser_speed = style_by_id(17).laserSpeed;

        // 4. Lock all 22 styles' layerThickness to active layer_thickness
        lock_all_styles_layer_thickness(layer_thickness);
    }

    void validate_and_clamp_scan_params() noexcept {
        const double safe_beam = std::max(0.02, beam_diameter);
        if (!std::isfinite(hatch_spacing) || hatch_spacing <= 0.0) hatch_spacing = 0.10;
        hatch_spacing               = std::clamp(hatch_spacing, 0.25 * safe_beam, 5.0);
        if (!std::isfinite(hatch_angle)) hatch_angle = 45.0;
        if (!std::isfinite(island_width)  || island_width  <= 0.2) island_width  = 5.0;
        if (!std::isfinite(island_height) || island_height <= 0.2) island_height = 5.0;
        island_width                = std::clamp(island_width, 0.5, 100.0);
        island_height               = std::clamp(island_height, 0.5, 100.0);

        if (!std::isfinite(scan_layer_rotation)) scan_layer_rotation = 67.0;
        scan_layer_rotation         = std::clamp(scan_layer_rotation, 0.0, 180.0);
        scan_stripe_width           = std::clamp(scan_stripe_width, 0.5, 50.0);
        scan_stripe_overlap         = std::clamp(scan_stripe_overlap, 0.0, 0.25 * scan_stripe_width);

        const double min_island_dim = std::min(island_width, island_height);
        scan_island_overlap         = std::clamp(scan_island_overlap, 0.0, 0.25 * min_island_dim);
        scan_island_shift_x         = std::clamp(scan_island_shift_x, 0.0, island_width);
        scan_island_shift_y         = std::clamp(scan_island_shift_y, 0.0, island_height);
        if (!std::isfinite(scan_gas_flow_angle)) scan_gas_flow_angle = 90.0;
        scan_min_vector_length      = std::clamp(scan_min_vector_length, 0.0, 2.0);
        scan_contour_hatch_overlap  = std::clamp(scan_contour_hatch_overlap, 0.0, 0.50);
    }

    void validate_and_clamp_support_params() noexcept {
        const double safe_beam = std::max(0.02, beam_diameter);
        support_overhang_angle      = std::clamp(support_overhang_angle, 0.0, 80.0);
        support_min_island_area     = std::clamp(support_min_island_area, 0.01, 25.0);
        support_pillar_diameter     = std::clamp(support_pillar_diameter, std::max(0.3, 3.0 * safe_beam), 8.0);
        support_min_pillar_diameter = std::clamp(support_min_pillar_diameter, std::max(0.25, 2.5 * safe_beam), support_pillar_diameter);
        support_pillar_spacing      = std::clamp(support_pillar_spacing, std::max(0.8, support_pillar_diameter * 1.15), 15.0);
        support_edge_offset         = std::clamp(support_edge_offset, 0.0, 3.0);
        support_xy_clearance        = std::clamp(support_xy_clearance, 0.10, 5.0);
        support_circle_facets       = std::clamp(support_circle_facets, 4, 64);
        support_export_circle_facets = std::clamp(support_export_circle_facets, 4, 32);

        support_tip_diameter        = std::clamp(support_tip_diameter, std::max(0.18, 2.0 * safe_beam), support_pillar_diameter);
        support_tip_height          = std::clamp(support_tip_height, 0.20, 6.0);
        support_tooth_penetration   = std::clamp(support_tooth_penetration, 0.0, 0.60);
        support_base_diameter       = std::clamp(support_base_diameter, support_pillar_diameter, 10.0);
        support_base_height         = std::clamp(support_base_height, 0.0, 6.0);

        support_xy_overlap          = std::clamp(support_xy_overlap, 0.0, 0.30);
        support_hatch_spacing       = std::clamp(support_hatch_spacing, std::max(0.03, 0.5 * safe_beam), 1.5);
        if (!std::isfinite(support_hatch_angle))    support_hatch_angle = 45.0;
        if (!std::isfinite(support_hatch_rotation)) support_hatch_rotation = 67.0;
        support_laser_power         = std::clamp(support_laser_power, 10.0, 2000.0);
        support_laser_speed         = std::clamp(support_laser_speed, 10.0, 10000.0);
    }
};

} // namespace Slic3r

#endif
