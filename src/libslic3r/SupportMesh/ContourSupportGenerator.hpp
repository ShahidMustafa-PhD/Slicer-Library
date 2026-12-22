#ifndef slic3r_SupportMesh_ContourSupportGenerator_hpp_
#define slic3r_SupportMesh_ContourSupportGenerator_hpp_

#include "ISupportMeshGenerator.hpp"

namespace Slic3r {
namespace SupportMesh {

/// DMLS 3D Contour / Line / Point Support Generator:
/// Synthesizes watertight thin-walled serrated ribbon walls tracking inward-offset
/// overhang perimeter contours, concentric interior rings on wide patches, and 1D
/// sharp downward edges, plus single pins on isolated 0D local-minima apexes.
class ContourSupportGenerator final : public ISupportMeshGenerator {
public:
    ContourSupportGenerator() = default;
    ~ContourSupportGenerator() override = default;

    std::string name() const override { return "contour"; }

    SupportMeshStats generate(const SupportBuildContext& ctx,
                              const OverhangDetectionResult& detection,
                              SupportMeshBuilder& builder) const override;
};

} // namespace SupportMesh
} // namespace Slic3r

#endif
