#ifndef slic3r_SupportMesh_SupportMeshBuilder_hpp_
#define slic3r_SupportMesh_SupportMeshBuilder_hpp_

#include "SupportTypes.hpp"
#include <filesystem>
#include <vector>

namespace Slic3r {
namespace SupportMesh {

struct RingSpec {
    double z_center = 0.0;
    double radius   = 0.5;
    double slope_gx = 0.0; // dz/dx for conforming to sloped downskin/upskin planes
    double slope_gy = 0.0; // dz/dy for conforming to sloped downskin/upskin planes
};

/// Horizontally-sheared cross-sectional ring for angled tree branches and knee struts.
/// Every ring remains parallel to XY (or locally tilted at caps) with strictly increasing Z,
/// guaranteeing outward CCW normals and genus-0 2-manifold watertightness for any XY offset.
struct ObliqueRingSpec {
    double cx       = 0.0;
    double cy       = 0.0;
    double z_center = 0.0;
    double radius   = 0.5;
    double slope_gx = 0.0;
    double slope_gy = 0.0;
};

/// Procedural builder that constructs strictly closed, outward-oriented (CCW),
/// watertight 2-manifold TriangleMesh solids (Euler characteristic V - E + F = 2 per component).
class SupportMeshBuilder {
public:
    SupportMeshBuilder() = default;

    void clear() noexcept {
        vertices_.clear();
        facets_.clear();
    }

    void reserve_pillars(size_t approx_pillars, int ring_vertices = 16) {
        const size_t v_per = static_cast<size_t>(4 * ring_vertices + 2);
        const size_t f_per = static_cast<size_t>(8 * ring_vertices);
        vertices_.reserve(vertices_.size() + approx_pillars * v_per);
        facets_.reserve(facets_.size() + approx_pillars * f_per);
    }

    bool empty() const noexcept { return facets_.empty(); }
    size_t vertex_count() const noexcept { return vertices_.size(); }
    size_t facet_count() const noexcept { return facets_.size(); }
    const Pointf3s& vertices() const noexcept { return vertices_; }
    const Point3s& facets() const noexcept { return facets_; }

    /// Compute exact signed divergence volume (mm^3) and Z bounds (mm) in O(V + F)
    /// without invoking admesh topological repair (ideal for real-time GUI preview).
    void compute_fast_metrics(double& out_volume_mm3,
                              double& out_min_z_mm,
                              double& out_max_z_mm) const noexcept;

    /// Append a closed, watertight 2-manifold vertical column defined by >= 2 coaxial rings
    /// ordered from bottom (index 0) to top (index K-1).
    void add_frustum_stack(const Pointf& center_xy,
                           const std::vector<RingSpec>& rings,
                           PillarShape shape,
                           int circle_facets);

    /// Append a closed, watertight 2-manifold angled/curved tube (e.g., tree branch + tip)
    /// defined by >= 2 horizontally-sheared rings ordered from bottom to top.
    void add_oblique_frustum_stack(const std::vector<ObliqueRingSpec>& rings,
                                   PillarShape shape,
                                   int circle_facets);

    /// Append a closed, watertight 2-manifold 3D wall panel / triangular gusset fin
    /// along 2D segment (p0 -> p1), with independent bottom/top Z heights at p0 and p1,
    /// optional base foot flare, and optional top/bottom chisel breakaway taper.
    void add_wall_panel(const Pointf& p0,
                        const Pointf& p1,
                        double wall_thickness,
                        double tip_thickness,
                        double z_bot0,
                        double z_bot1,
                        double z_top0,
                        double z_top1,
                        double top_taper_height,
                        double bot_taper_height = 0.0,
                        double base_flare_thickness = 0.0,
                        double base_flare_height = 0.0);

    /// Assemble a Slic3r::TriangleMesh, compute exact topology/volume via admesh,
    /// and optionally check 2-manifold watertightness.
    TriangleMesh build_triangle_mesh(bool* out_is_manifold = nullptr,
                                     float* out_volume_mm3 = nullptr) const;

    /// Export a TriangleMesh shifted into physical build-plate coordinates ((0,0) = plate center)
    /// as a binary STL (or OBJ if extension is .obj).
    static bool export_mesh_to_file(const TriangleMesh& mesh_slice_space,
                                    const Pointf& world_xy_shift,
                                    const std::filesystem::path& output_path);

private:
    Pointf3s vertices_;
    Point3s facets_;

    static void build_unit_profile(PillarShape shape,
                                   int circle_facets,
                                   std::vector<Pointf>& out_unit_ccw);
};

} // namespace SupportMesh
} // namespace Slic3r

#endif
