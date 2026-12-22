#ifndef slic3r_SupportMesh_ISupportMeshGenerator_hpp_
#define slic3r_SupportMesh_ISupportMeshGenerator_hpp_

#include "SupportTypes.hpp"
#include "SupportMeshBuilder.hpp"
#include <memory>
#include <string>

namespace Slic3r {
namespace SupportMesh {

/// Abstract strategy interface for 3D DMLS support mesh generators.
/// Phase 1 implements PillarSupportGenerator; Phase 3 extends with Block/Grid,
/// Tree/Cone, Contour/Line, and Gusset/Solid-Volume generators without touching
/// the co-slicing or scan-strategy pipeline.
class ISupportMeshGenerator {
public:
    virtual ~ISupportMeshGenerator() = default;

    virtual std::string name() const = 0;

    virtual SupportMeshStats generate(const SupportBuildContext& ctx,
                                      const OverhangDetectionResult& detection,
                                      SupportMeshBuilder& builder) const = 0;
};

class SupportGeneratorFactory {
public:
    static std::unique_ptr<ISupportMeshGenerator> create(const std::string& support_type);
};

} // namespace SupportMesh
} // namespace Slic3r

#endif
