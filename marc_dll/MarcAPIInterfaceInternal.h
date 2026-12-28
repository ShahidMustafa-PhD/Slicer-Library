// Internal representation of a build-plate model (supports V1 GuiData, V2 MarcModelSpecV2, and V3 MarcModelSpecV3)
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace Marc {

struct InternalModel {
    std::string path;
    std::string buildconfig;
    std::string stylesconfig;
    int         number              = 0;
    double      xpos                = 0.0;
    double      ypos                = 0.0;
    double      zpos                = 0.0;
    double      roll                = 0.0;
    double      pitch               = 0.0;
    double      yaw                 = 0.0;
    double      scale               = 1.0;
    uint32_t    flags               = 0u;
    int32_t     input_format        = 0;   // 0 = Auto (MarcMeshFormat)
    int32_t     pov_axis_mode       = 0;   // 0 = PreserveXYZ (MarcPovAxisMode)
    double      unit_scale_override = 0.0; // <= 0.0 = default unit
};

} // namespace Marc
