#ifndef slic3r_SupportMesh_GussetSupportGenerator_hpp_
#define slic3r_SupportMesh_GussetSupportGenerator_hpp_

#include "ISupportMeshGenerator.hpp"

namespace Slic3r {
namespace SupportMesh {

/// DMLS 3D Gusset / Wall-Anchored Buttress Support Generator:
/// Anchors overhangs near vertical part walls using 45-degree triangular fin
/// brackets welded laterally to the part wall (avoiding full-height drops to the
/// build plate), falling back to vertical pillars where no nearby wall exists.
class GussetSupportGenerator final : public ISupportMeshGenerator {
public:
    GussetSupportGenerator() = default;
    ~GussetSupportGenerator() override = default;

    std::string name() const override { return "gusset"; }

    SupportMeshStats generate(const SupportBuildContext& ctx,
                              const OverhangDetectionResult& detection,
                              SupportMeshBuilder& builder) const override;
};

} // namespace SupportMesh
} // namespace Slic3r

#endif
