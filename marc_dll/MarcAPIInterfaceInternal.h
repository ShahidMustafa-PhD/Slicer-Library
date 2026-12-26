// Internal representation of a build-plate model (supports both V1 GuiData and V2 MarcModelSpecV2)
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace Marc {

struct InternalModel {
    std::string path;
    std::string buildconfig;
    std::string stylesconfig;
    int         number = 0;
    double      xpos   = 0.0;
    double      ypos   = 0.0;
    double      zpos   = 0.0;
    double      roll   = 0.0;
    double      pitch  = 0.0;
    double      yaw    = 0.0;
    double      scale  = 1.0;
    uint32_t    flags  = 0u;
};

} // namespace Marc
