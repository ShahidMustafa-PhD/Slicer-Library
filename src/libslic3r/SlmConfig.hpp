#ifndef slic3r_SLMCONFIG_hpp_
#define slic3r_SLMCONFIG_hpp_

#include <algorithm>
#include <cmath>
#include <string>

namespace Slic3r {

struct SlmConfig {
    // CONSTANT
    double beam_diameter = 0.1;
    double layer_thickness = 0.2;
    double first_layer_thickness = 0.3;
    double hatch_spacing=0.1;
    double hatch_angle = 45; // 0.0 for horizontal, 90.0 for vertical
   // double meltpool_width = 0.5;  // for extrusion_width
   double island_width=5;
    double island_height=5;
    int threads = 12;
    double z_steps_per_mm=1000;
    double anchors=7; // anchors height in mm
     int perimeters = 3;
   
    double anchors_layer_thickness=0.5; // anchors layer thickness in mm
    double xy_size_compensation = 0.1; // xy size compensation in mm
    double regions_overlap = 0.1; // overlap between regions in mm
   
    double overhangs_angle = 45; // angle for overhangs in degrees
    bool external_perimeters_first = true; // print external perimeters first;
    // SUPPORT SETTINGS
   
    //double perimeter_extrusion_width = 0.09;
    double perimeter_hatch_spacing = 0.09;
    double support_material_spacing = 2.5;
    double support_material_angle = 45;
   
    double support_material_model_clearance = 1.5;
     double support_material_pillar_size = 1.2;
    double support_material_pillar_spacing = 3.0;
    //bool support_material_buildplate_only = false;
    //int support_material_interface_layers = 4;
   // double support_material_interface_spacing = 3.0;
   
   
    //double external_perimeter_extrusion_width = 0.09;
   // double top_infill_extrusion_width = 0.09;
    //double infill_extrusion_width = 0.09;
   // double solid_infill_extrusion_width = 0.09;
    //double support_material_extrusion_width = 0.09;
    //double support_material_interface_extrusion_width = 0.09;

    // DISABLED
    //bool avoid_crossing_perimeters = true;
    //bool only_retract_when_crossing_perimeters = true;
    //double extrusion_multiplier = 1.0;
    //int infill_acceleration = 1;
    //int infill_extruder = 1;
   // int solid_infill_extruder = 1;
    //double solid_infill_below_area = 10.0;
    
    // FILL SETTINGS
    
    //std::string fill_pattern = "triangular";
    //std::string bottom_infill_pattern = "gyroid";
    //std::string top_infill_pattern = "gyroid";
    //int infill_overlap = 10;
   // bool infill_only_where_needed = false;
    
    //int infill_every_layers = 1;
    //int solid_infill_every_layers = 1;
    // SHELL SETTINGS
   
    //double min_shell_thickness = 0.16;
    //double min_top_bottom_shell_thickness = 2.0;
    //int top_solid_layers = 8;
    //int bottom_solid_layers = 8;
    
    // SLICER SETTINGS
    // double nozzle_diameter = 0.2;
    
    // double beam_size = 0.2;
    // double xy_size_compensation = 0.09;
   
    // double resolution = 0.005;
    // bool adaptive_slicing = false;
    // int adaptive_slicing_quality = 75;
  
 
    //std::string support_material_pattern = "gyroid";
 
    //int support_material_interface_extruder = 1;
    //int support_material_extruder = 1;
    //double support_material_speed = 60.0;
    bool adaptive_slicing=0;
    int fill_density = 100;
    bool complete_objects = true;
    double duplicate_distance = 6.0;
    bool fill_gaps = true;
    bool extra_perimeters = true;
    bool thin_walls = true;
    bool infill_first = true;
    bool overhangs = true; // enable overhangs
    bool support_material = true;
    bool match_horizontal_surfaces = true;
    bool interface_shells = true;
    int support_material_max_layers = 10;
    int support_material_enforce_layers = 10;
     double support_material_threshold = 45;

    // =========================================================================
    // 3D MESH-BASED DMLS SUPPORT SETTINGS (Additive & 100% Backward-Compatible)
    // =========================================================================
    bool support_3d_mesh_enabled = false;       // Master toggle (false fallback when omitted in legacy JSON)
    std::string support_type = "pillar";        // "pillar", "block", "tree", "contour", "gusset"
    std::string support_pillar_shape = "cylinder"; // "cylinder", "square", "cross"
    double support_overhang_angle = 45.0;       // Critical self-supporting angle from horizontal XY plane (deg)
    bool support_buildplate_only = false;       // Suppress part-to-part supports when true
    bool support_detect_sharp_edges = true;     // Detect 1D downward crease/ridge edges
    bool support_detect_local_minima = true;    // Unconditionally anchor 0D floating island minima
    double support_min_island_area = 0.15;      // Minimum patch area for multi-pillar grid (mm^2)

    double support_pillar_diameter = 1.2;       // Main shaft diameter (mm)
    double support_min_pillar_diameter = 0.6;   // Minimum shaft diameter near walls / tiny islands (mm)
    double support_pillar_spacing = 2.5;        // Hexagonal center-to-center pitch (mm)
    double support_edge_offset = 0.35;          // Inward offset of rim pillars from overhang boundary (mm)
    double support_xy_clearance = 0.6;          // Minimum lateral clearance from adjacent part walls (mm)
    int support_circle_facets = 16;             // Tessellation facets per cylindrical ring

    double support_tip_diameter = 0.45;         // Breakaway neck diameter at part contact (mm)
    double support_tip_height = 1.2;            // Conical taper height from shaft to tip (mm)
    double support_tooth_penetration = 0.10;    // 3D axial Z-penetration into part skin (mm)
    bool support_bottom_teeth_enabled = true;   // Conical breakaway tip at lower upskin on part-to-part supports
    double support_base_diameter = 2.2;         // Flared foot diameter on build plate Z = 0 (mm)
    double support_base_height = 1.0;           // Flared foot height on build plate Z = 0 (mm)

    double support_xy_overlap = 0.05;           // Controlled 2D radial melt-pool overlap into part skin (mm)
    bool support_contour_enabled = true;        // Emit 1 single SupportContourVolume loop per support island
    double support_hatch_spacing = 0.18;        // Dedicated coarser laser hatch spacing for supports (mm)
    double support_hatch_angle = 45.0;          // Base support hatch angle on layer 0 (deg)
    double support_hatch_rotation = 67.0;       // Per-layer hatch rotation increment for supports (deg)
    bool support_scan_first = true;             // Scan support segments before part contours/hatches on each layer

    int support_build_style_id = 2;             // BuildStyle ID reference (not serialized into .marc binary)
    double support_laser_power = 140.0;         // Target laser power in W (config/runtime metadata only)
    double support_laser_speed = 1100.0;        // Target laser speed in mm/s (config/runtime metadata only)
    bool support_export_mesh = false;           // Export watertight OutPut/[model]_Supports_[type].stl before slicing
    bool support_export_low_res = true;         // Export lightweight low-resolution STL for fast 3D visualization
    int support_export_circle_facets = 6;       // Facet sides per ring in low-res exported STL (4..32)
    bool support_export_part_mesh = false;      // Optionally export OutPut/[model]_Part_Elevated.stl alongside supports

    // =========================================================================
    // DMLS SCAN-PATTERN ENGINE SETTINGS (Additive & 100% Backward-Compatible)
    // =========================================================================
    std::string scan_strategy = "checkerboard"; // "checkerboard", "stripes", "meander", "unidirectional", "concentric"
    std::string scan_upskin_strategy = "";      // Optional override for stTop Upskin ("" = inherit scan_strategy)
    std::string scan_downskin_strategy = "";    // Optional override for stBridge Downskin ("" = inherit scan_strategy)
    double scan_layer_rotation = 67.0;          // Per-layer hatch rotation increment in degrees (67.0 = DMLS default)
    double scan_stripe_width = 5.0;             // Stripe band width in mm (used by "stripes")
    double scan_stripe_overlap = 0.10;          // Positive overlap between adjacent stripes in mm
    double scan_island_overlap = 0.10;          // Positive overlap between adjacent islands in mm (replaces -0.01 gap)
    double scan_island_shift_x = 1.0;           // Per-layer island grid X origin shift in mm (breaks vertical seams)
    double scan_island_shift_y = 1.0;           // Per-layer island grid Y origin shift in mm (breaks vertical seams)
    bool scan_island_alternate_90 = true;       // Alternate adjacent checkerboard islands by 90 degrees
    std::string scan_island_order = "gas_flow"; // "gas_flow", "checkerboard_2pass", "randomized", "raster"
    double scan_gas_flow_angle = 90.0;          // Shielding gas flow angle in deg (default 90.0 = -Y -> +Y; user-selectable)
    bool scan_bidirectional = true;             // Bidirectional meander vectors within cells/stripes
    double scan_min_vector_length = 0.10;       // Minimum scan vector length in mm (filters turnaround keyhole spikes)
    double scan_contour_hatch_overlap = 0.04;   // Radial overlap of core hatches into innermost perimeter in mm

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
