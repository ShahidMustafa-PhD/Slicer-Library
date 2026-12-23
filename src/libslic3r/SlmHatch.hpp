#ifndef slic3r_SlmHatch_hpp_
#define slic3r_SlmHatch_hpp_

#include "libslic3r.h"
#include "Line.hpp"
#include "Surface.hpp"
#include <utility>

namespace Slic3r {

/// Rule-of-Zero value container representing one group/island of laser-on hatch vectors.
class SlmHatch
{
public:
    Lines hatch_lines;
    SurfaceType surface_type = stInternal;

    SlmHatch() = default;
    SlmHatch(Lines h_lines, SurfaceType s_type) noexcept
        : hatch_lines(std::move(h_lines)), surface_type(s_type) {}

    [[nodiscard]] const Lines& lines() const noexcept { return this->hatch_lines; }
};

} // namespace Slic3r

#endif
