#ifndef slic3r_SupportMesh_PillarSupportGenerator_hpp_
#define slic3r_SupportMesh_PillarSupportGenerator_hpp_

#include "ISupportMeshGenerator.hpp"

namespace Slic3r {
namespace SupportMesh {

/// Phase 1 DMLS 3D Pillar/Pin Support Generator:
/// - Downward MeshBVH raycasting to BuildPlate (Z = 0) or lower PartUpskin
/// - Lateral XY wall clearance enforcement (radial nudging + shaft slimming)
/// - Conforming sloped top & bottom breakaway conical tips with controlled Z-penetration
/// - Build-plate base flare for thermal peel resistance
/// - Automatic 3-ring hourglass compression for shallow internal cavities
class PillarSupportGenerator final : public ISupportMeshGenerator {
public:
    PillarSupportGenerator() = default;
    ~PillarSupportGenerator() override = default;

    std::string name() const override { return "pillar"; }

    SupportMeshStats generate(const SupportBuildContext& ctx,
                              const OverhangDetectionResult& detection,
                              SupportMeshBuilder& builder) const override;
};

} // namespace SupportMesh
} // namespace Slic3r

#endif
