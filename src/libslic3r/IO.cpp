#include "IO.hpp"
#include "IO/MeshIO.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include <boost/nowide/cstdio.hpp>
#include <boost/nowide/fstream.hpp>

#define TINYOBJLOADER_IMPLEMENTATION
#include "tiny_obj_loader.h"

namespace Slic3r { namespace IO {

const std::map<ExportFormat, std::string> extensions{
    {STL,   "stl"},
    {OBJ,   "obj"},
    {POV,   "pov"},
    {AMF,   "amf"},
    {TMF,   "3mf"},
    {SVG,   "svg"},
    {Gcode, "gcode"},
};

const std::map<ExportFormat, bool(*)(const Model&, std::string)> write_model{
    {STL, &STL::write},
    {OBJ, &OBJ::write},
    {POV, &POV::write},
    {AMF, &AMF::write},
    {TMF, &TMF::write},
};

namespace {

inline float readLeFloat32(const uint8_t* p) noexcept {
    uint32_t u =
        static_cast<uint32_t>(p[0]) |
        (static_cast<uint32_t>(p[1]) << 8) |
        (static_cast<uint32_t>(p[2]) << 16) |
        (static_cast<uint32_t>(p[3]) << 24);
    float f = 0.0f;
    std::memcpy(&f, &u, sizeof(float));
    return f;
}

inline void writeLeFloat32(uint8_t* p, float f) noexcept {
    uint32_t u = 0u;
    std::memcpy(&u, &f, sizeof(float));
    p[0] = static_cast<uint8_t>(u & 0xFFu);
    p[1] = static_cast<uint8_t>((u >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((u >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>((u >> 24) & 0xFFu);
}

inline void computeFacetNormal(const stl_facet& f, float& nx, float& ny, float& nz) noexcept {
    const double ux = static_cast<double>(f.vertex[1].x) - static_cast<double>(f.vertex[0].x);
    const double uy = static_cast<double>(f.vertex[1].y) - static_cast<double>(f.vertex[0].y);
    const double uz = static_cast<double>(f.vertex[1].z) - static_cast<double>(f.vertex[0].z);
    const double vx = static_cast<double>(f.vertex[2].x) - static_cast<double>(f.vertex[0].x);
    const double vy = static_cast<double>(f.vertex[2].y) - static_cast<double>(f.vertex[0].y);
    const double vz = static_cast<double>(f.vertex[2].z) - static_cast<double>(f.vertex[0].z);
    const double cx = uy * vz - uz * vy;
    const double cy = uz * vx - ux * vz;
    const double cz = ux * vy - uy * vx;
    const double len = std::sqrt(cx * cx + cy * cy + cz * cz);
    if (len > 1.0e-20) {
        nx = static_cast<float>(cx / len);
        ny = static_cast<float>(cy / len);
        nz = static_cast<float>(cz / len);
    } else {
        nx = 0.0f;
        ny = 0.0f;
        nz = 0.0f;
    }
}

bool readBinaryStlIntoMesh(const std::string& utf8_path,
                           uint32_t facet_count,
                           TriangleMesh& out_mesh,
                           MeshIOContext& ctx) {
    FILE* fp = boost::nowide::fopen(utf8_path.c_str(), "rb");
    if (!fp) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Cannot open binary STL file: '" + utf8_path + "'.");
        return false;
    }

    uint8_t header_and_cnt[84];
    if (std::fread(header_and_cnt, 1, 84, fp) != 84) {
        std::fclose(fp);
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Truncated 84-byte binary STL header: '" + utf8_path + "'.");
        return false;
    }

    TriangleMesh fresh;
    stl_file& stl = fresh.stl;
    stl.error = 0;
    stl.stats.type = inmemory;
    stl.stats.number_of_facets   = static_cast<int>(facet_count);
    stl.stats.original_num_facets = stl.stats.number_of_facets;
    stl_allocate(&stl);
    if (facet_count > 0 && stl.facet_start == nullptr) {
        std::fclose(fp);
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Out of memory allocating " + std::to_string(facet_count) + " STL facets.");
        return false;
    }

    constexpr uint32_t kBatchFacets = 2048u;
    std::vector<uint8_t> batch_buf(kBatchFacets * 50u);
    uint32_t degenerate_count = 0u;

    uint32_t offset = 0u;
    while (offset < facet_count) {
        if (ctx.isCancelled()) {
            std::fclose(fp);
            return false;
        }
        const uint32_t chunk = std::min(kBatchFacets, facet_count - offset);
        const std::size_t bytes_needed = static_cast<std::size_t>(chunk) * 50u;
        if (std::fread(batch_buf.data(), 1, bytes_needed, fp) != bytes_needed) {
            std::fclose(fp);
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                                 "Unexpected EOF reading binary STL facet data in '" + utf8_path + "'.");
            return false;
        }

        for (uint32_t i = 0u; i < chunk; ++i) {
            const uint8_t* rec = batch_buf.data() + static_cast<std::size_t>(i) * 50u;
            stl_facet& f = stl.facet_start[offset + i];
            f.normal.x = readLeFloat32(rec + 0);
            f.normal.y = readLeFloat32(rec + 4);
            f.normal.z = readLeFloat32(rec + 8);
            if (!std::isfinite(f.normal.x) || !std::isfinite(f.normal.y) || !std::isfinite(f.normal.z)) {
                f.normal.x = f.normal.y = f.normal.z = 0.0f;
            }
            for (int v = 0; v < 3; ++v) {
                const uint8_t* vp = rec + 12 + v * 12;
                f.vertex[v].x = readLeFloat32(vp + 0);
                f.vertex[v].y = readLeFloat32(vp + 4);
                f.vertex[v].z = readLeFloat32(vp + 8);
                if (!std::isfinite(f.vertex[v].x) || !std::isfinite(f.vertex[v].y) || !std::isfinite(f.vertex[v].z)) {
                    std::fclose(fp);
                    ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                                         "Non-finite (NaN/Inf) vertex coordinate at facet " + std::to_string(offset + i) +
                                         " in '" + utf8_path + "'.");
                    return false;
                }
            }
            f.extra[0] = static_cast<char>(rec[48]);
            f.extra[1] = static_cast<char>(rec[49]);

            float nx = 0.0f, ny = 0.0f, nz = 0.0f;
            computeFacetNormal(f, nx, ny, nz);
            if (nx == 0.0f && ny == 0.0f && nz == 0.0f) {
                ++degenerate_count;
            }
        }

        offset += chunk;
        if ((offset & 0x7FFFu) == 0u || offset == facet_count) {
            const int32_t pct = 15 + static_cast<int32_t>((50ull * offset) / std::max<uint32_t>(1u, facet_count));
            ctx.reportProgress(IOStage::Parsing, pct, offset, facet_count, "Reading binary STL facets...");
        }
    }

    std::fclose(fp);
    stl_get_size(&stl);

    if (degenerate_count > 0u) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Warning,
            IODiagnosticCode::DegenerateTriangles,
            "Binary STL contained " + std::to_string(degenerate_count) + " zero-area/collinear triangle(s).");
    }

    out_mesh.swap(fresh);
    return true;
}

bool readAsciiStlIntoMesh(const std::string& utf8_path,
                          TriangleMesh& out_mesh,
                          MeshIOContext& ctx) {
    boost::nowide::ifstream fin(utf8_path, std::ios::in | std::ios::binary);
    if (!fin.is_open()) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Cannot open ASCII STL file: '" + utf8_path + "'.");
        return false;
    }

    std::vector<stl_facet> facets;
    facets.reserve(1024);

    stl_facet current{};
    int vertex_idx = 0;
    uint32_t line_no = 0u;
    uint32_t degenerate_count = 0u;
    std::string line;

    while (std::getline(fin, line)) {
        ++line_no;
        if ((line_no & 0x3FFFu) == 0u && ctx.isCancelled()) {
            return false;
        }

        std::string_view sv(line);
        if (line_no == 1u && sv.size() >= 3 &&
            static_cast<uint8_t>(sv[0]) == 0xEFu &&
            static_cast<uint8_t>(sv[1]) == 0xBBu &&
            static_cast<uint8_t>(sv[2]) == 0xBFu) {
            sv.remove_prefix(3);
        }
        while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.front()))) sv.remove_prefix(1);
        if (sv.empty()) continue;

        // Match leading keyword case-insensitively
        std::size_t kw_end = 0;
        while (kw_end < sv.size() && !std::isspace(static_cast<unsigned char>(sv[kw_end]))) ++kw_end;
        std::string kw;
        kw.reserve(kw_end);
        for (std::size_t i = 0; i < kw_end; ++i) {
            kw.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(sv[i]))));
        }
        std::string_view rest = sv.substr(kw_end);

        auto next_token = [](std::string_view& s) -> std::string_view {
            while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.remove_prefix(1);
            std::size_t e = 0;
            while (e < s.size() && !std::isspace(static_cast<unsigned char>(s[e]))) ++e;
            std::string_view tok = s.substr(0, e);
            s.remove_prefix(e);
            return tok;
        };

        if (kw == "facet") {
            current = stl_facet{};
            vertex_idx = 0;
            std::string_view sub = next_token(rest);
            if (!sub.empty()) {
                float nx = 0.0f, ny = 0.0f, nz = 0.0f;
                if (parseFloatInvariant(next_token(rest), nx) &&
                    parseFloatInvariant(next_token(rest), ny) &&
                    parseFloatInvariant(next_token(rest), nz)) {
                    current.normal.x = nx;
                    current.normal.y = ny;
                    current.normal.z = nz;
                }
            }
        } else if (kw == "vertex") {
            if (vertex_idx < 3) {
                float vx = 0.0f, vy = 0.0f, vz = 0.0f;
                if (!parseFloatInvariant(next_token(rest), vx) ||
                    !parseFloatInvariant(next_token(rest), vy) ||
                    !parseFloatInvariant(next_token(rest), vz)) {
                    ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                                         "Malformed ASCII STL vertex at line " + std::to_string(line_no) +
                                         " in '" + utf8_path + "'.");
                    return false;
                }
                current.vertex[vertex_idx].x = vx;
                current.vertex[vertex_idx].y = vy;
                current.vertex[vertex_idx].z = vz;
                ++vertex_idx;
            }
        } else if (kw == "endfacet") {
            if (vertex_idx == 3) {
                float nx = 0.0f, ny = 0.0f, nz = 0.0f;
                computeFacetNormal(current, nx, ny, nz);
                if (nx == 0.0f && ny == 0.0f && nz == 0.0f) {
                    ++degenerate_count;
                }
                facets.push_back(current);
            }
            vertex_idx = 0;
        }
    }

    if (facets.empty()) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "ASCII STL contains 0 valid facets: '" + utf8_path + "'.");
        return false;
    }

    TriangleMesh fresh;
    stl_file& stl = fresh.stl;
    stl.error = 0;
    stl.stats.type = inmemory;
    stl.stats.number_of_facets    = static_cast<int>(facets.size());
    stl.stats.original_num_facets = stl.stats.number_of_facets;
    stl_allocate(&stl);
    std::memcpy(stl.facet_start, facets.data(), facets.size() * sizeof(stl_facet));
    stl_get_size(&stl);

    if (degenerate_count > 0u) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Warning,
            IODiagnosticCode::DegenerateTriangles,
            "ASCII STL contained " + std::to_string(degenerate_count) + " zero-area/collinear triangle(s).");
    }

    out_mesh.swap(fresh);
    return true;
}

} // namespace

// =============================================================================
// Low-Level STL & OBJ Codecs for MeshCodecRegistry
// =============================================================================
bool readStlModel(const std::string& utf8_path,
                  Model& out_model,
                  TriangleMesh* direct_mesh,
                  MeshIOContext& ctx) {
    bool is_binary = false;
    uint32_t binary_facets = 0u;
    std::string cls_err;
    const std::filesystem::path fs_p = utf8ToPath(utf8_path);
    if (!MeshFormatSniffer::classifyStlFile(fs_p, is_binary, binary_facets, cls_err)) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry, cls_err);
        return false;
    }

    ctx.reportDiagnostic(
        IODiagnosticSeverity::Info,
        IODiagnosticCode::UnitAssumedMillimeter,
        "STL format carries no unit metadata; coordinates interpreted in millimeters.");

    TriangleMesh mesh;
    const bool ok = is_binary
        ? readBinaryStlIntoMesh(utf8_path, binary_facets, mesh, ctx)
        : readAsciiStlIntoMesh(utf8_path, mesh, ctx);
    if (!ok) return false;

    if (direct_mesh != nullptr) {
        direct_mesh->swap(mesh);
        return true;
    }

    ModelObject* object = out_model.add_object();
    object->name        = pathToUtf8(fs_p.stem());
    object->input_file  = utf8_path;
    ModelVolume* volume = object->add_volume(mesh);
    volume->name        = object->name;
    return true;
}

bool writeStlMesh(const TriangleMesh& mesh,
                  const std::string& temp_utf8_path,
                  bool binary,
                  MeshIOContext& ctx) {
    const int n_facets = mesh.stl.stats.number_of_facets;
    if (n_facets <= 0 || mesh.stl.facet_start == nullptr) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Cannot write STL: mesh has 0 facets.");
        return false;
    }

    if (binary) {
        FILE* fp = boost::nowide::fopen(temp_utf8_path.c_str(), "wb");
        if (!fp) {
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::PermissionDenied,
                                 "Unable to open output binary STL file: '" + temp_utf8_path + "'.");
            return false;
        }
        char header[80] = {};
        std::snprintf(header, sizeof(header), "MarcSLM Binary STL (unit=mm)");
        const uint32_t count = static_cast<uint32_t>(n_facets);
        uint8_t cnt_le[4] = {
            static_cast<uint8_t>(count & 0xFFu),
            static_cast<uint8_t>((count >> 8) & 0xFFu),
            static_cast<uint8_t>((count >> 16) & 0xFFu),
            static_cast<uint8_t>((count >> 24) & 0xFFu)
        };
        if (std::fwrite(header, 1, 80, fp) != 80 || std::fwrite(cnt_le, 1, 4, fp) != 4) {
            std::fclose(fp);
            return false;
        }

        constexpr int kBatch = 2048;
        std::vector<uint8_t> buf(static_cast<std::size_t>(kBatch) * 50u, 0u);
        int offset = 0;
        while (offset < n_facets) {
            if (ctx.isCancelled()) {
                std::fclose(fp);
                return false;
            }
            const int chunk = std::min(kBatch, n_facets - offset);
            for (int i = 0; i < chunk; ++i) {
                const stl_facet& f = mesh.stl.facet_start[offset + i];
                uint8_t* rec = buf.data() + static_cast<std::size_t>(i) * 50u;
                float nx = f.normal.x, ny = f.normal.y, nz = f.normal.z;
                if ((nx == 0.0f && ny == 0.0f && nz == 0.0f) ||
                    !std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz)) {
                    computeFacetNormal(f, nx, ny, nz);
                }
                writeLeFloat32(rec + 0, nx);
                writeLeFloat32(rec + 4, ny);
                writeLeFloat32(rec + 8, nz);
                for (int v = 0; v < 3; ++v) {
                    uint8_t* vp = rec + 12 + v * 12;
                    writeLeFloat32(vp + 0, f.vertex[v].x);
                    writeLeFloat32(vp + 4, f.vertex[v].y);
                    writeLeFloat32(vp + 8, f.vertex[v].z);
                }
                rec[48] = 0u;
                rec[49] = 0u;
            }
            const std::size_t bytes = static_cast<std::size_t>(chunk) * 50u;
            if (std::fwrite(buf.data(), 1, bytes, fp) != bytes) {
                std::fclose(fp);
                return false;
            }
            offset += chunk;
        }
        std::fclose(fp);
        return true;
    }

    // ASCII STL export (locale-invariant formatting)
    boost::nowide::ofstream out(temp_utf8_path, std::ios::out | std::ios::trunc | std::ios::binary);
    if (!out.is_open()) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::PermissionDenied,
                             "Unable to open output ASCII STL file: '" + temp_utf8_path + "'.");
        return false;
    }

    out << "solid MarcSLM\n";
    for (int i = 0; i < n_facets; ++i) {
        if ((i & 0x3FFF) == 0 && ctx.isCancelled()) return false;
        const stl_facet& f = mesh.stl.facet_start[i];
        float nx = f.normal.x, ny = f.normal.y, nz = f.normal.z;
        if ((nx == 0.0f && ny == 0.0f && nz == 0.0f) ||
            !std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz)) {
            computeFacetNormal(f, nx, ny, nz);
        }
        out << "  facet normal "
            << formatFloatInvariant(nx) << ' '
            << formatFloatInvariant(ny) << ' '
            << formatFloatInvariant(nz) << "\n    outer loop\n";
        for (int v = 0; v < 3; ++v) {
            out << "      vertex "
                << formatFloatInvariant(f.vertex[v].x) << ' '
                << formatFloatInvariant(f.vertex[v].y) << ' '
                << formatFloatInvariant(f.vertex[v].z) << '\n';
        }
        out << "    endloop\n  endfacet\n";
    }
    out << "endsolid MarcSLM\n";
    out.flush();
    return out.good();
}

bool readObjModel(const std::string& utf8_path,
                  Model& out_model,
                  MeshIOContext& ctx) {
    boost::nowide::ifstream ifs(utf8_path, std::ios::in | std::ios::binary);
    if (!ifs.is_open()) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Cannot open OBJ file: '" + utf8_path + "'.");
        return false;
    }

    tinyobj::attrib_t attrib;
    std::vector<tinyobj::shape_t> shapes;
    std::vector<tinyobj::material_t> materials;
    std::string err;

    // Pass nullptr for MaterialReader so missing external .mtl files never abort geometry parsing
    const bool ret = tinyobj::LoadObj(&attrib, &shapes, &materials, &err, &ifs, nullptr, true);
    if (!ret) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "OBJ parse error in '" + utf8_path + "': " + (err.empty() ? "invalid syntax" : err));
        return false;
    }

    if (attrib.vertices.empty() || (attrib.vertices.size() % 3u) != 0u) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "OBJ file contains no vertex coordinates: '" + utf8_path + "'.");
        return false;
    }

    const std::size_t total_verts = attrib.vertices.size() / 3u;
    for (std::size_t i = 0; i < attrib.vertices.size(); ++i) {
        if (!std::isfinite(attrib.vertices[i])) {
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                                 "OBJ file contains non-finite (NaN/Inf) vertex coordinate.");
            return false;
        }
    }

    if (!attrib.texcoords.empty() || !attrib.normals.empty()) {
        ctx.source_had_uvs_or_normals = true;
    }
    if (!materials.empty()) {
        ctx.source_had_materials = true;
    }

    const std::string fallback_stem = pathToUtf8(utf8ToPath(utf8_path).stem());
    std::vector<int> vert_remap(total_verts, -1);
    std::vector<int> touched_globals;
    uint32_t degenerate_tris = 0u;

    for (std::size_t s_idx = 0; s_idx < shapes.size(); ++s_idx) {
        if (ctx.isCancelled()) return false;
        const tinyobj::shape_t& shape = shapes[s_idx];
        if (shape.mesh.num_face_vertices.empty()) continue;

        Pointf3s local_points;
        std::vector<Point3> local_facets;
        local_facets.reserve(shape.mesh.num_face_vertices.size());
        touched_globals.clear();

        auto map_vertex = [&](int global_idx) -> int {
            if (global_idx < 0 || static_cast<std::size_t>(global_idx) >= total_verts) {
                return -1;
            }
            int mapped = vert_remap[static_cast<std::size_t>(global_idx)];
            if (mapped < 0) {
                mapped = static_cast<int>(local_points.size());
                vert_remap[static_cast<std::size_t>(global_idx)] = mapped;
                touched_globals.push_back(global_idx);
                const std::size_t base = static_cast<std::size_t>(global_idx) * 3u;
                local_points.emplace_back(
                    attrib.vertices[base + 0],
                    attrib.vertices[base + 1],
                    attrib.vertices[base + 2]);
            }
            return mapped;
        };

        std::size_t index_offset = 0u;
        for (std::size_t f = 0; f < shape.mesh.num_face_vertices.size(); ++f) {
            const std::size_t fv = static_cast<std::size_t>(shape.mesh.num_face_vertices[f]);
            if (index_offset + fv > shape.mesh.indices.size()) {
                for (int g : touched_globals) vert_remap[static_cast<std::size_t>(g)] = -1;
                ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                                     "OBJ index buffer overrun in shape '" + shape.name + "'.");
                return false;
            }
            if (fv >= 3u) {
                const int i0 = map_vertex(shape.mesh.indices[index_offset + 0].vertex_index);
                if (i0 < 0) {
                    for (int g : touched_globals) vert_remap[static_cast<std::size_t>(g)] = -1;
                    ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                                         "OBJ face references out-of-range vertex index.");
                    return false;
                }
                for (std::size_t k = 1; k + 1 < fv; ++k) {
                    const int i1 = map_vertex(shape.mesh.indices[index_offset + k].vertex_index);
                    const int i2 = map_vertex(shape.mesh.indices[index_offset + k + 1].vertex_index);
                    if (i1 < 0 || i2 < 0) {
                        for (int g : touched_globals) vert_remap[static_cast<std::size_t>(g)] = -1;
                        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                                             "OBJ face references out-of-range vertex index.");
                        return false;
                    }
                    if (i0 == i1 || i1 == i2 || i2 == i0) {
                        ++degenerate_tris;
                        continue;
                    }
                    local_facets.emplace_back(i0, i1, i2);
                }
            }
            index_offset += fv;
        }

        // Reset sparse remap entries in O(touched) time instead of O(total_verts)
        for (int g : touched_globals) {
            vert_remap[static_cast<std::size_t>(g)] = -1;
        }

        if (local_facets.empty()) continue;

        TriangleMesh mesh(local_points, local_facets);
        mesh.check_topology();

        ModelObject* obj = out_model.add_object();
        obj->name       = shape.name.empty() ? (fallback_stem + "_" + std::to_string(s_idx + 1)) : shape.name;
        obj->input_file = utf8_path;
        ModelVolume* vol = obj->add_volume(mesh);
        vol->name       = obj->name;
    }

    if (degenerate_tris > 0u) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Warning,
            IODiagnosticCode::DegenerateTriangles,
            "Skipped " + std::to_string(degenerate_tris) + " degenerate OBJ triangle(s) with duplicate vertex indices.");
    }

    if (out_model.objects.empty()) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "OBJ file contained 0 valid triangles: '" + utf8_path + "'.");
        return false;
    }
    return true;
}

bool writeObjModel(const Model& model,
                   const std::string& temp_utf8_path,
                   MeshIOContext& ctx) {
    boost::nowide::ofstream out(temp_utf8_path, std::ios::out | std::ios::trunc | std::ios::binary);
    if (!out.is_open()) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::PermissionDenied,
                             "Unable to open output OBJ file: '" + temp_utf8_path + "'.");
        return false;
    }

    out << "# Generated by MarcSLM (unit: millimeter)\n";
    std::size_t global_vertex_offset = 1u; // Wavefront OBJ indices are 1-based
    std::size_t total_written_tris   = 0u;

    auto write_named_mesh = [&](const std::string& group_name, const TriangleMesh& part) -> bool {
        if (part.facets_count() == 0) return true;
        std::vector<Pointf3> verts;
        std::vector<Point3> tris;
        extractIndexedMeshFast(part, verts, tris);
        if (verts.empty() || tris.empty()) {
            return false;
        }

        std::string safe_name = group_name.empty() ? "Object" : group_name;
        for (char& c : safe_name) {
            if (std::isspace(static_cast<unsigned char>(c))) c = '_';
        }
        out << "o " << safe_name << '\n';

        for (std::size_t v = 0; v < verts.size(); ++v) {
            if ((v & 0x3FFFu) == 0u && ctx.isCancelled()) return false;
            out << "v "
                << formatFloatInvariant(static_cast<float>(verts[v].x)) << ' '
                << formatFloatInvariant(static_cast<float>(verts[v].y)) << ' '
                << formatFloatInvariant(static_cast<float>(verts[v].z)) << '\n';
        }

        for (std::size_t f = 0; f < tris.size(); ++f) {
            if ((f & 0x3FFFu) == 0u && ctx.isCancelled()) return false;
            const Point3& tri = tris[f];
            out << "f "
                << (static_cast<std::size_t>(tri.x) + global_vertex_offset) << ' '
                << (static_cast<std::size_t>(tri.y) + global_vertex_offset) << ' '
                << (static_cast<std::size_t>(tri.z) + global_vertex_offset) << '\n';
        }

        global_vertex_offset += verts.size();
        total_written_tris   += tris.size();
        return true;
    };

    std::size_t obj_idx = 0u;
    for (const ModelObject* obj : model.objects) {
        if (!obj) continue;
        ++obj_idx;
        const std::string base_name = obj->name.empty() ? ("Part_" + std::to_string(obj_idx)) : obj->name;

        if (!obj->instances.empty()) {
            for (std::size_t ii = 0; ii < obj->instances.size(); ++ii) {
                const ModelInstance* inst = obj->instances[ii];
                if (!inst) continue;
                const TransformationMatrix trafo = inst->get_trafo_matrix(false);
                TriangleMesh inst_mesh;
                for (const ModelVolume* vol : obj->volumes) {
                    if (!vol || vol->modifier || vol->is_support_mesh()) continue;
                    TriangleMesh vm = vol->get_transformed_mesh(trafo);
                    if (trafo.determinante() < 0.0) vm.reverse_normals();
                    inst_mesh.merge(vm);
                }
                const std::string inst_name = obj->instances.size() > 1
                    ? (base_name + "_" + std::to_string(ii + 1))
                    : base_name;
                if (!write_named_mesh(inst_name, std::move(inst_mesh))) return false;
            }
        } else {
            TriangleMesh raw = obj->raw_mesh();
            if (!write_named_mesh(base_name, std::move(raw))) return false;
        }
    }

    if (total_written_tris == 0u) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Cannot write OBJ: model contains 0 triangles.");
        return false;
    }

    out.flush();
    return out.good();
}

// =============================================================================
// Legacy Slic3r::IO Class Wrappers (Preserved & Upgraded)
// =============================================================================
bool STL::read(std::string input_file, TriangleMesh* mesh) {
    if (!mesh) return false;
    MeshIOContext ctx;
    MeshLoadOptions opts;
    opts.format = MeshFormat::STL;
    if (!MeshCodecRegistry::readTriangleMesh(input_file, opts, *mesh, ctx)) {
        throw std::runtime_error(ctx.lastError().empty() ? "Error while reading STL file" : ctx.lastError());
    }
    return true;
}

bool STL::read(std::string input_file, Model* model) {
    if (!model) return false;
    MeshIOContext ctx;
    MeshLoadOptions opts;
    opts.format = MeshFormat::STL;
    if (!MeshCodecRegistry::readModel(input_file, opts, *model, ctx)) {
        throw std::runtime_error(ctx.lastError().empty() ? "Error while reading STL file" : ctx.lastError());
    }
    return true;
}

bool STL::write(const Model& model, std::string output_file, bool binary) {
    MeshIOContext ctx;
    MeshSaveOptions opts;
    opts.format     = MeshFormat::STL;
    opts.stl_binary = binary;
    uint64_t bytes = 0;
    std::string resolved;
    return MeshCodecRegistry::writeModel(model, output_file, opts, bytes, resolved, ctx);
}

bool STL::write(const TriangleMesh& mesh, std::string output_file, bool binary) {
    MeshIOContext ctx;
    MeshSaveOptions opts;
    opts.format     = MeshFormat::STL;
    opts.stl_binary = binary;
    uint64_t bytes = 0;
    std::string resolved;
    return MeshCodecRegistry::writeTriangleMesh(mesh, output_file, opts, bytes, resolved, ctx);
}

bool OBJ::read(std::string input_file, TriangleMesh* mesh) {
    if (!mesh) return false;
    MeshIOContext ctx;
    MeshLoadOptions opts;
    opts.format = MeshFormat::OBJ;
    if (!MeshCodecRegistry::readTriangleMesh(input_file, opts, *mesh, ctx)) {
        throw std::runtime_error(ctx.lastError().empty() ? "Error while reading OBJ file" : ctx.lastError());
    }
    return true;
}

bool OBJ::read(std::string input_file, Model* model) {
    if (!model) return false;
    MeshIOContext ctx;
    MeshLoadOptions opts;
    opts.format = MeshFormat::OBJ;
    if (!MeshCodecRegistry::readModel(input_file, opts, *model, ctx)) {
        throw std::runtime_error(ctx.lastError().empty() ? "Error while reading OBJ file" : ctx.lastError());
    }
    return true;
}

bool OBJ::write(const Model& model, std::string output_file) {
    MeshIOContext ctx;
    MeshSaveOptions opts;
    opts.format = MeshFormat::OBJ;
    uint64_t bytes = 0;
    std::string resolved;
    return MeshCodecRegistry::writeModel(model, output_file, opts, bytes, resolved, ctx);
}

bool OBJ::write(const TriangleMesh& mesh, std::string output_file) {
    MeshIOContext ctx;
    MeshSaveOptions opts;
    opts.format = MeshFormat::OBJ;
    uint64_t bytes = 0;
    std::string resolved;
    return MeshCodecRegistry::writeTriangleMesh(mesh, output_file, opts, bytes, resolved, ctx);
}

bool POV::read(std::string input_file, TriangleMesh* mesh) {
    if (!mesh) return false;
    MeshIOContext ctx;
    MeshLoadOptions opts;
    opts.format = MeshFormat::POV;
    if (!MeshCodecRegistry::readTriangleMesh(input_file, opts, *mesh, ctx)) {
        throw std::runtime_error(ctx.lastError().empty() ? "Error while reading POV file" : ctx.lastError());
    }
    return true;
}

bool POV::read(std::string input_file, Model* model) {
    if (!model) return false;
    MeshIOContext ctx;
    MeshLoadOptions opts;
    opts.format = MeshFormat::POV;
    if (!MeshCodecRegistry::readModel(input_file, opts, *model, ctx)) {
        throw std::runtime_error(ctx.lastError().empty() ? "Error while reading POV file" : ctx.lastError());
    }
    return true;
}

bool POV::write(const Model& model, std::string output_file) {
    MeshIOContext ctx;
    MeshSaveOptions opts;
    opts.format = MeshFormat::POV;
    uint64_t bytes = 0;
    std::string resolved;
    return MeshCodecRegistry::writeModel(model, output_file, opts, bytes, resolved, ctx);
}

bool POV::write(const TriangleMesh& mesh, std::string output_file) {
    MeshIOContext ctx;
    MeshSaveOptions opts;
    opts.format = MeshFormat::POV;
    uint64_t bytes = 0;
    std::string resolved;
    return MeshCodecRegistry::writeTriangleMesh(mesh, output_file, opts, bytes, resolved, ctx);
}

} } // namespace Slic3r::IO
