#ifndef slic3r_SupportMesh_OverhangDetector_hpp_
#define slic3r_SupportMesh_OverhangDetector_hpp_

#include "SupportTypes.hpp"
#include "MeshBVH.hpp"

namespace Slic3r {
namespace SupportMesh {

class OverhangDetector {
public:
    OverhangDetector() = default;

    /// Detect 3D overhanging facet patches, 1D sharp downward ridge edges,
    /// and 0D floating local-minima islands on an elevated part mesh, then sample
    /// boundary-first + hexagonal interior 3D support anchor sites.
    OverhangDetectionResult detect_and_sample(const TriangleMesh& elevated_part_mesh,
                                              const MeshBVH& bvh,
                                              const SlmConfig& cfg,
                                              const std::atomic<bool>* cancel_flag = nullptr) const;
};

} // namespace SupportMesh
} // namespace Slic3r

#endif
