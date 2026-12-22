#ifndef slic3r_SupportMesh_BlockSupportGenerator_hpp_
#define slic3r_SupportMesh_BlockSupportGenerator_hpp_

#include "ISupportMeshGenerator.hpp"

namespace Slic3r {
namespace SupportMesh {

/// DMLS 3D Block / Perforated Grid Wall Support Generator:
/// Synthesizes intersecting X/Y thin watertight walls under overhanging patches
/// with serrated chisel breakaway top/bottom teeth, drainage gaps, and thermal
/// stress-relief segmentation, supplemented by pins for isolated 0D local minima.
class BlockSupportGenerator final : public ISupportMeshGenerator {
public:
    BlockSupportGenerator() = default;
    ~BlockSupportGenerator() override = default;

    std::string name() const override { return "block"; }

    SupportMeshStats generate(const SupportBuildContext& ctx,
                              const OverhangDetectionResult& detection,
                              SupportMeshBuilder& builder) const override;
};

} // namespace SupportMesh
} // namespace Slic3r

#endif
