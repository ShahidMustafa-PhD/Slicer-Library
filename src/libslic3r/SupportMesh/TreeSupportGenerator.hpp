#ifndef slic3r_SupportMesh_TreeSupportGenerator_hpp_
#define slic3r_SupportMesh_TreeSupportGenerator_hpp_

#include "ISupportMeshGenerator.hpp"

namespace Slic3r {
namespace SupportMesh {

/// DMLS 3D Branching Tree / Bouquet Support Generator:
/// Clusters nearby overhang anchor sites into multi-branch bouquets where
/// self-supporting (>= 45 deg) angled branch tubes converge onto a shared
/// thicker vertical trunk with a build-plate base flare (or part-to-part base tooth),
/// reducing build-plate footprint and powder/laser consumption.
class TreeSupportGenerator final : public ISupportMeshGenerator {
public:
    TreeSupportGenerator() = default;
    ~TreeSupportGenerator() override = default;

    std::string name() const override { return "tree"; }

    SupportMeshStats generate(const SupportBuildContext& ctx,
                              const OverhangDetectionResult& detection,
                              SupportMeshBuilder& builder) const override;
};

} // namespace SupportMesh
} // namespace Slic3r

#endif
