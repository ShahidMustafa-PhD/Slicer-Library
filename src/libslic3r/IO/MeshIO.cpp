#include "MeshIO.hpp"
#include "../miniz_extension.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <thread>
#include <unordered_map>

#include <boost/nowide/convert.hpp>
#include <boost/nowide/cstdio.hpp>
#include <boost/nowide/fstream.hpp>

#if defined(_WIN32)
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #include <windows.h>
#else
    #include <unistd.h>
#endif

namespace Slic3r { namespace IO {

namespace {

std::atomic<uint64_t> g_atomic_file_seq{1};

std::string toLowerAscii(std::string_view sv) {
    std::string out;
    out.reserve(sv.size());
    for (char c : sv) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }
    return out;
}

std::string_view trimAsciiWhitespace(std::string_view sv) noexcept {
    while (!sv.empty() && (sv.front() == ' ' || sv.front() == '\t' || sv.front() == '\r' || sv.front() == '\n')) {
        sv.remove_prefix(1);
    }
    while (!sv.empty() && (sv.back() == ' ' || sv.back() == '\t' || sv.back() == '\r' || sv.back() == '\n')) {
        sv.remove_suffix(1);
    }
    return sv;
}

MeshFormat extensionToFormat(const std::filesystem::path& p) noexcept {
    const std::string ext = toLowerAscii(pathToUtf8(p.extension()));
    if (ext == ".stl") return MeshFormat::STL;
    if (ext == ".obj") return MeshFormat::OBJ;
    if (ext == ".amf") return MeshFormat::AMF;
    if (ext == ".3mf") return MeshFormat::TMF;
    if (ext == ".pov" || ext == ".inc") return MeshFormat::POV;
    // Also check double extension ".amf.xml"
    const std::string fname = toLowerAscii(pathToUtf8(p.filename()));
    if (fname.size() > 8 && fname.substr(fname.size() - 8) == ".amf.xml") {
        return MeshFormat::AMF;
    }
    return MeshFormat::Auto;
}

void scaleModelGeometryAndTransforms(Model& model, double factor) {
    if (std::fabs(factor - 1.0) <= 1.0e-12 || factor <= 0.0) return;
    for (ModelObject* obj : model.objects) {
        if (!obj) continue;
        for (ModelVolume* vol : obj->volumes) {
            if (!vol) continue;
            vol->mesh.scale(static_cast<float>(factor));
        }
        for (ModelInstance* inst : obj->instances) {
            if (!inst) continue;
            inst->offset.x         *= factor;
            inst->offset.y         *= factor;
            inst->additional_trafo.m03 *= factor;
            inst->additional_trafo.m13 *= factor;
            inst->additional_trafo.m23 *= factor;
        }
        obj->invalidate_bounding_box();
    }
}

void emitLossyConversionWarnings(MeshFormat src, MeshFormat dst, MeshIOContext& ctx) {
    if (ctx.source_had_uvs_or_normals) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Warning,
            IODiagnosticCode::LossyMetadataDropped,
            std::string("Source ") + meshFormatName(src) +
            " contained texture UVs or custom vertex normals which are not preserved in " +
            meshFormatName(dst) + " triangle output.");
    }
    if (ctx.source_had_materials && dst != MeshFormat::AMF) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Warning,
            IODiagnosticCode::LossyMetadataDropped,
            std::string("Source ") + meshFormatName(src) +
            " material attributes were dropped when exporting to " + meshFormatName(dst) + ".");
    }
    if (ctx.source_had_custom_metadata && (dst == MeshFormat::STL || dst == MeshFormat::OBJ || dst == MeshFormat::POV)) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Warning,
            IODiagnosticCode::LossyMetadataDropped,
            std::string("Source ") + meshFormatName(src) +
            " metadata entries were dropped when exporting to " + meshFormatName(dst) + ".");
    }
    if (ctx.source_had_scene_elements) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Warning,
            IODiagnosticCode::LossyMetadataDropped,
            "POV-Ray non-mesh scene directives (camera/light/texture) were ignored; only triangle mesh geometry was retained.");
    }
}

void computeMeshSummaryCounts(const TriangleMesh& mesh,
                              uint32_t& out_vertices,
                              uint32_t& out_triangles,
                              BoundingBoxf3& out_bbox) {
    out_triangles = static_cast<uint32_t>(mesh.facets_count());
    if (out_triangles == 0u) {
        out_vertices = 0u;
        out_bbox = BoundingBoxf3();
        return;
    }
    if (mesh.stl.v_shared != nullptr && mesh.stl.stats.shared_vertices > 0) {
        out_vertices = static_cast<uint32_t>(mesh.stl.stats.shared_vertices);
    } else {
        std::vector<Pointf3> verts;
        std::vector<Point3> tris;
        extractIndexedMeshFast(mesh, verts, tris);
        out_vertices = static_cast<uint32_t>(verts.size());
    }
    out_bbox = mesh.bounding_box();
    out_bbox.defined = true;
}

bool containsPovKeywordBeforeBrace(const std::string& lower) noexcept {
    static constexpr const char* kPovBlocks[] = {"mesh2", "mesh", "triangle", "smooth_triangle", "difference", "union", "sphere", "box", "cylinder"};
    for (const char* kw : kPovBlocks) {
        const std::size_t kw_len = std::strlen(kw);
        std::size_t pos = 0u;
        while ((pos = lower.find(kw, pos)) != std::string::npos) {
            const bool boundary_before =
                (pos == 0u) ||
                (!std::isalnum(static_cast<unsigned char>(lower[pos - 1u])) && lower[pos - 1u] != '_');
            std::size_t after = pos + kw_len;
            const bool boundary_after =
                (after >= lower.size()) ||
                (!std::isalnum(static_cast<unsigned char>(lower[after])) && lower[after] != '_');
            if (boundary_before && boundary_after) {
                while (after < lower.size() && std::isspace(static_cast<unsigned char>(lower[after]))) {
                    ++after;
                }
                if (after < lower.size() && lower[after] == '{') {
                    return true;
                }
            }
            pos += kw_len;
        }
    }
    return false;
}

bool looksLikeWavefrontObjHeader(const std::string& lower) noexcept {
    return lower.rfind("v ", 0) == 0 ||
           lower.rfind("o ", 0) == 0 ||
           lower.rfind("g ", 0) == 0 ||
           lower.rfind("vt ", 0) == 0 ||
           lower.rfind("vn ", 0) == 0 ||
           lower.rfind("mtllib ", 0) == 0 ||
           lower.find("\nv ") != std::string::npos ||
           lower.find("\no ") != std::string::npos ||
           lower.find("\nf ") != std::string::npos;
}

} // namespace

// =============================================================================
// MeshIOContext
// =============================================================================
void MeshIOContext::reportDiagnostic(IODiagnosticSeverity severity,
                                     IODiagnosticCode code,
                                     std::string message) {
    if (severity == IODiagnosticSeverity::Warning) {
        ++warning_count_;
    } else if (severity == IODiagnosticSeverity::Error) {
        ++error_count_;
        last_error_ = message;
    }

    IODiagnosticEntry entry;
    entry.severity   = severity;
    entry.code       = code;
    entry.src_format = src_format_;
    entry.dst_format = dst_format_;
    entry.message    = std::move(message);

    diagnostics_.push_back(entry);
    if (diagnostic_cb_) {
        try {
            diagnostic_cb_(diagnostics_.back());
        } catch (...) {
        }
    }
}

// =============================================================================
// UTF-8 Path & Locale-Invariant Numeric Helpers
// =============================================================================
std::filesystem::path utf8ToPath(std::string_view utf8_path) {
#if defined(_WIN32)
    std::wstring w = boost::nowide::widen(std::string(utf8_path));
    if (w.size() >= 240u && w.rfind(L"\\\\?\\", 0) != 0) {
        for (wchar_t& ch : w) {
            if (ch == L'/') ch = L'\\';
        }
        std::filesystem::path p(w);
        if (p.is_relative()) {
            std::error_code ec;
            p = std::filesystem::current_path(ec) / p;
        }
        p = p.lexically_normal();
        std::wstring norm = p.wstring();
        if (norm.rfind(L"\\\\?\\", 0) != 0 && norm.size() >= 2 && norm[1] == L':') {
            norm = L"\\\\?\\" + norm;
        }
        return std::filesystem::path(norm);
    }
    return std::filesystem::path(w);
#else
    return std::filesystem::path(std::string(utf8_path));
#endif
}

std::string pathToUtf8(const std::filesystem::path& p) {
#if defined(_WIN32)
    std::wstring w = p.wstring();
    if (w.rfind(L"\\\\?\\", 0) == 0) {
        w.erase(0, 4);
    }
    return boost::nowide::narrow(w);
#else
    return p.string();
#endif
}

const char* meshFormatName(MeshFormat fmt) noexcept {
    switch (fmt) {
        case MeshFormat::STL:  return "STL";
        case MeshFormat::OBJ:  return "OBJ";
        case MeshFormat::AMF:  return "AMF";
        case MeshFormat::TMF:  return "3MF";
        case MeshFormat::POV:  return "POV";
        case MeshFormat::Auto:
        default:               return "AUTO";
    }
}

const char* meshFormatExtension(MeshFormat fmt) noexcept {
    switch (fmt) {
        case MeshFormat::STL:  return ".stl";
        case MeshFormat::OBJ:  return ".obj";
        case MeshFormat::AMF:  return ".amf";
        case MeshFormat::TMF:  return ".3mf";
        case MeshFormat::POV:  return ".pov";
        case MeshFormat::Auto:
        default:               return "";
    }
}

bool parseDoubleInvariant(std::string_view token, double& out_val) noexcept {
    token = trimAsciiWhitespace(token);
    if (token.empty()) return false;
    if (token.front() == '+') token.remove_prefix(1);
    if (token.empty()) return false;

    double v = 0.0;
    const char* first = token.data();
    const char* last  = token.data() + token.size();
    auto res = std::from_chars(first, last, v);
    if (res.ec != std::errc() || res.ptr != last || !std::isfinite(v)) {
        return false;
    }
    out_val = v;
    return true;
}

bool parseFloatInvariant(std::string_view token, float& out_val) noexcept {
    double d = 0.0;
    if (!parseDoubleInvariant(token, d)) return false;
    const float f = static_cast<float>(d);
    if (!std::isfinite(f)) return false;
    out_val = f;
    return true;
}

bool parseIntInvariant(std::string_view token, int& out_val) noexcept {
    token = trimAsciiWhitespace(token);
    if (token.empty()) return false;
    if (token.front() == '+') token.remove_prefix(1);
    if (token.empty()) return false;

    int v = 0;
    const char* first = token.data();
    const char* last  = token.data() + token.size();
    auto res = std::from_chars(first, last, v);
    if (res.ec != std::errc() || res.ptr != last) {
        return false;
    }
    out_val = v;
    return true;
}

std::string formatFloatInvariant(float v) {
    if (!std::isfinite(v) || std::fabs(v) < 1.0e-30f) return "0";
    char buf[64];
    auto res = std::to_chars(buf, buf + sizeof(buf), v, std::chars_format::general, 9);
    if (res.ec != std::errc()) return "0";
    return std::string(buf, static_cast<std::size_t>(res.ptr - buf));
}

std::string formatDoubleInvariant(double v) {
    if (!std::isfinite(v) || std::fabs(v) < 1.0e-300) return "0";
    char buf[64];
    auto res = std::to_chars(buf, buf + sizeof(buf), v, std::chars_format::general, 15);
    if (res.ec != std::errc()) return "0";
    return std::string(buf, static_cast<std::size_t>(res.ptr - buf));
}

bool unitNameToMmScale(std::string_view unit_name, double& out_scale_mm) noexcept {
    const std::string u = toLowerAscii(trimAsciiWhitespace(unit_name));
    if (u == "millimeter" || u == "millimetre" || u == "mm") {
        out_scale_mm = 1.0;
        return true;
    }
    if (u == "micron" || u == "micrometer" || u == "micrometre" || u == "um") {
        out_scale_mm = 0.001;
        return true;
    }
    if (u == "centimeter" || u == "centimetre" || u == "cm") {
        out_scale_mm = 10.0;
        return true;
    }
    if (u == "meter" || u == "metre" || u == "m") {
        out_scale_mm = 1000.0;
        return true;
    }
    if (u == "inch" || u == "inches" || u == "in") {
        out_scale_mm = 25.4;
        return true;
    }
    if (u == "foot" || u == "feet" || u == "ft") {
        out_scale_mm = 304.8;
        return true;
    }
    return false;
}

namespace {
struct QuantizedFloat3Key {
    uint32_t bx;
    uint32_t by;
    uint32_t bz;
    bool operator==(const QuantizedFloat3Key& o) const noexcept {
        return bx == o.bx && by == o.by && bz == o.bz;
    }
};

struct QuantizedFloat3Hash {
    std::size_t operator()(const QuantizedFloat3Key& k) const noexcept {
        std::size_t h = static_cast<std::size_t>(k.bx) * 73856093u;
        h ^= static_cast<std::size_t>(k.by) * 19349663u;
        h ^= static_cast<std::size_t>(k.bz) * 83492791u;
        return h;
    }
};

inline uint32_t canonicalFloatBits(float f) noexcept {
    if (f == 0.0f) f = 0.0f; // Normalize -0.0f -> +0.0f
    uint32_t u = 0u;
    std::memcpy(&u, &f, sizeof(uint32_t));
    return u;
}
} // namespace

void extractIndexedMeshFast(const TriangleMesh& mesh,
                            std::vector<Pointf3>& out_vertices,
                            std::vector<Point3>& out_triangles) {
    out_vertices.clear();
    out_triangles.clear();
    const int n_facets = mesh.stl.stats.number_of_facets;
    if (n_facets <= 0 || mesh.stl.facet_start == nullptr) return;

    if (mesh.stl.v_shared != nullptr && mesh.stl.v_indices != nullptr && mesh.stl.stats.shared_vertices > 0) {
        out_vertices.reserve(static_cast<std::size_t>(mesh.stl.stats.shared_vertices));
        for (int v = 0; v < mesh.stl.stats.shared_vertices; ++v) {
            out_vertices.emplace_back(mesh.stl.v_shared[v].x, mesh.stl.v_shared[v].y, mesh.stl.v_shared[v].z);
        }
        out_triangles.reserve(static_cast<std::size_t>(n_facets));
        for (int f = 0; f < n_facets; ++f) {
            const auto& tri = mesh.stl.v_indices[f];
            out_triangles.emplace_back(tri.vertex[0], tri.vertex[1], tri.vertex[2]);
        }
        return;
    }

    const std::size_t nf = static_cast<std::size_t>(n_facets);
    out_vertices.reserve(nf / 2u + 8u);
    out_triangles.reserve(nf);

    std::unordered_map<QuantizedFloat3Key, int, QuantizedFloat3Hash> weld_map;
    weld_map.reserve(nf + 16u);

    for (int f = 0; f < n_facets; ++f) {
        const stl_facet& fac = mesh.stl.facet_start[f];
        int idx[3] = {0, 0, 0};
        for (int k = 0; k < 3; ++k) {
            const float vx = fac.vertex[k].x;
            const float vy = fac.vertex[k].y;
            const float vz = fac.vertex[k].z;
            const QuantizedFloat3Key key{canonicalFloatBits(vx), canonicalFloatBits(vy), canonicalFloatBits(vz)};
            auto [it, inserted] = weld_map.try_emplace(key, static_cast<int>(out_vertices.size()));
            if (inserted) {
                out_vertices.emplace_back(vx, vy, vz);
            }
            idx[k] = it->second;
        }
        out_triangles.emplace_back(idx[0], idx[1], idx[2]);
    }
}

// =============================================================================
// AtomicFileWriter
// =============================================================================
AtomicFileWriter::~AtomicFileWriter() noexcept {
    rollback();
}

std::string AtomicFileWriter::tempPathUtf8() const {
#if defined(_WIN32)
    // Preserve \\?\ extended-length prefix for internal writers (miniz/nowide) on >240-char paths
    return boost::nowide::narrow(temp_path_.wstring());
#else
    return temp_path_.string();
#endif
}

bool AtomicFileWriter::prepare(const std::string& target_utf8,
                               bool overwrite_existing,
                               bool create_parent_dirs,
                               std::string& out_error) {
    rollback();
    if (trimAsciiWhitespace(target_utf8).empty()) {
        out_error = "Destination output file path is empty.";
        return false;
    }

    std::error_code ec;
    target_path_ = utf8ToPath(target_utf8);
    if (target_path_.filename().empty()) {
        out_error = "Destination output path '" + target_utf8 + "' does not contain a filename.";
        return false;
    }

    std::filesystem::path parent = target_path_.parent_path();
    if (parent.empty()) {
        parent = std::filesystem::current_path(ec);
        if (ec) {
            out_error = "Unable to resolve current directory for relative output path: " + target_utf8;
            return false;
        }
        target_path_ = parent / target_path_;
    }

    if (!std::filesystem::exists(parent, ec) || ec) {
        if (create_parent_dirs) {
            ec.clear();
            if (!std::filesystem::create_directories(parent, ec) && ec) {
                out_error = "Failed to create destination directory '" + pathToUtf8(parent) + "': " + ec.message();
                return false;
            }
        } else {
            out_error = "Destination parent directory does not exist: '" + pathToUtf8(parent) + "'.";
            return false;
        }
    } else if (!std::filesystem::is_directory(parent, ec)) {
        out_error = "Destination parent path is not a directory: '" + pathToUtf8(parent) + "'.";
        return false;
    }

    ec.clear();
    if (std::filesystem::exists(target_path_, ec) && !ec) {
        if (std::filesystem::is_directory(target_path_, ec)) {
            out_error = "Destination path refers to an existing directory: '" + target_utf8 + "'.";
            return false;
        }
        if (!overwrite_existing) {
            out_error = "Destination file already exists and overwrite is disabled: '" + target_utf8 + "'.";
            return false;
        }
        // Fail early if target is marked read-only on Windows/POSIX
        auto st = std::filesystem::status(target_path_, ec);
        if (!ec) {
            const auto writable_mask =
                std::filesystem::perms::owner_write |
                std::filesystem::perms::group_write |
                std::filesystem::perms::others_write;
            if ((st.permissions() & writable_mask) == std::filesystem::perms::none) {
                out_error = "Permission denied: destination file is read-only: '" + target_utf8 + "'.";
                return false;
            }
        }
    }

#if defined(_WIN32)
    const uint64_t pid = static_cast<uint64_t>(::GetCurrentProcessId());
#else
    const uint64_t pid = static_cast<uint64_t>(::getpid());
#endif
    const uint64_t seq = g_atomic_file_seq.fetch_add(1, std::memory_order_relaxed);
    const auto tid_hash = std::hash<std::thread::id>{}(std::this_thread::get_id());

    std::ostringstream suffix;
    suffix << ".marc_tmp." << pid << "." << (tid_hash & 0xFFFFu) << "." << seq;
    temp_path_ = parent / (pathToUtf8(target_path_.filename()) + suffix.str());

    // Probe write permission immediately by creating & closing the sibling temp file (supports Win32 >260-char \\?\ paths)
    {
#if defined(_WIN32)
        FILE* fp = ::_wfopen(temp_path_.wstring().c_str(), L"wb");
#else
        FILE* fp = boost::nowide::fopen(pathToUtf8(temp_path_).c_str(), "wb");
#endif
        if (!fp) {
            out_error = "Permission denied or invalid path when creating temporary file in '" + pathToUtf8(parent) + "'.";
            temp_path_.clear();
            return false;
        }
        std::fclose(fp);
    }

    prepared_  = true;
    committed_ = false;
    return true;
}

bool AtomicFileWriter::commit(uint64_t& out_bytes, std::string& out_error) {
    if (!prepared_ || committed_) {
        out_error = "Internal error: AtomicFileWriter::commit() called in invalid state.";
        return false;
    }

    std::error_code ec;
    if (!std::filesystem::exists(temp_path_, ec) || ec) {
        out_error = "Temporary output file was not written: '" + pathToUtf8(temp_path_) + "'.";
        return false;
    }
    out_bytes = static_cast<uint64_t>(std::filesystem::file_size(temp_path_, ec));
    if (ec) out_bytes = 0ull;

#if defined(_WIN32)
    const std::wstring wtmp = temp_path_.wstring();
    const std::wstring wdst = target_path_.wstring();
    if (!::MoveFileExW(wtmp.c_str(), wdst.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
        const DWORD err = ::GetLastError();
        out_error = "Atomic replace failed for '" + pathToUtf8(target_path_) +
                    "' (Win32 error " + std::to_string(err) + ").";
        return false;
    }
#else
    ec.clear();
    std::filesystem::rename(temp_path_, target_path_, ec);
    if (ec) {
        out_error = "Atomic rename failed for '" + pathToUtf8(target_path_) + "': " + ec.message();
        return false;
    }
#endif

    committed_ = true;
    return true;
}

void AtomicFileWriter::rollback() noexcept {
    if (prepared_ && !committed_ && !temp_path_.empty()) {
        std::error_code ec;
        std::filesystem::remove(temp_path_, ec);
    }
    prepared_ = false;
}

// =============================================================================
// MeshFormatSniffer
// =============================================================================
bool MeshFormatSniffer::classifyStlFile(const std::filesystem::path& path,
                                        bool& out_is_binary,
                                        uint32_t& out_binary_facets,
                                        std::string& out_error) {
    out_is_binary     = false;
    out_binary_facets = 0u;

    std::error_code ec;
    const auto fsize = std::filesystem::file_size(path, ec);
    if (ec || fsize < 15u) {
        out_error = "STL file is empty or smaller than minimum valid header.";
        return false;
    }

    FILE* fp = nullptr;
#if defined(_WIN32)
    fp = ::_wfopen(path.wstring().c_str(), L"rb");
#else
    fp = boost::nowide::fopen(pathToUtf8(path).c_str(), "rb");
#endif
    if (!fp) {
        out_error = "Unable to open STL file for header inspection: '" + pathToUtf8(path) + "'.";
        return false;
    }

    std::array<uint8_t, 512> buf{};
    const std::size_t nread = std::fread(buf.data(), 1, buf.size(), fp);
    std::fclose(fp);

    if (nread < 15u) {
        out_error = "Unable to read STL header bytes.";
        return false;
    }

    bool size_matches_binary = false;
    uint32_t header_facets = 0u;
    if (fsize >= 84u && nread >= 84u) {
        header_facets =
            static_cast<uint32_t>(buf[80]) |
            (static_cast<uint32_t>(buf[81]) << 8) |
            (static_cast<uint32_t>(buf[82]) << 16) |
            (static_cast<uint32_t>(buf[83]) << 24);
        const uint64_t expected_size = 84ull + static_cast<uint64_t>(header_facets) * 50ull;
        if (header_facets > 0u && expected_size == static_cast<uint64_t>(fsize)) {
            size_matches_binary = true;
        }
    }

    // Check whether header starts with ASCII "solid" + whitespace/newline AND contains "facet" + "vertex"
    std::string_view head_sv(reinterpret_cast<const char*>(buf.data()), nread);
    // Strip optional UTF-8 BOM
    if (head_sv.size() >= 3 &&
        static_cast<uint8_t>(head_sv[0]) == 0xEFu &&
        static_cast<uint8_t>(head_sv[1]) == 0xBBu &&
        static_cast<uint8_t>(head_sv[2]) == 0xBFu) {
        head_sv.remove_prefix(3);
    }
    head_sv = trimAsciiWhitespace(head_sv);

    const std::string lower_head = toLowerAscii(head_sv);
    const bool starts_with_solid =
        lower_head.size() >= 5 &&
        lower_head.compare(0, 5, "solid") == 0 &&
        (lower_head.size() == 5 || std::isspace(static_cast<unsigned char>(lower_head[5])));
    const bool has_ascii_keywords =
        starts_with_solid &&
        lower_head.find("facet") != std::string::npos &&
        (lower_head.find("normal") != std::string::npos || lower_head.find("outer") != std::string::npos);

    if (size_matches_binary && !has_ascii_keywords) {
        out_is_binary     = true;
        out_binary_facets = header_facets;
        return true;
    }
    if (has_ascii_keywords) {
        out_is_binary = false;
        return true;
    }
    if (size_matches_binary) {
        out_is_binary     = true;
        out_binary_facets = header_facets;
        return true;
    }

    out_error = "File does not match binary STL byte-size formula or ASCII STL 'solid ... facet' grammar.";
    return false;
}

bool MeshFormatSniffer::detectInputFormat(const std::string& utf8_path,
                                          MeshFormat explicit_hint,
                                          MeshFormat& out_format,
                                          bool* out_stl_is_binary,
                                          std::string& out_error) {
    if (out_stl_is_binary) *out_stl_is_binary = false;

    const std::filesystem::path fs_path = utf8ToPath(utf8_path);
    std::error_code ec;
    if (!std::filesystem::exists(fs_path, ec) || ec) {
        out_error = "Input mesh file does not exist: '" + utf8_path + "'.";
        return false;
    }
    if (std::filesystem::is_directory(fs_path, ec)) {
        out_error = "Input path is a directory, not a mesh file: '" + utf8_path + "'.";
        return false;
    }
    const auto fsize = std::filesystem::file_size(fs_path, ec);
    if (ec || fsize == 0u) {
        out_error = "Input mesh file is empty (0 bytes): '" + utf8_path + "'.";
        return false;
    }

    FILE* fp = nullptr;
#if defined(_WIN32)
    fp = ::_wfopen(fs_path.wstring().c_str(), L"rb");
#else
    fp = boost::nowide::fopen(utf8_path.c_str(), "rb");
#endif
    if (!fp) {
        out_error = "Cannot open input mesh file for reading: '" + utf8_path + "'.";
        return false;
    }
    std::array<uint8_t, 1024> header{};
    const std::size_t nread = std::fread(header.data(), 1, header.size(), fp);
    std::fclose(fp);

    if (nread < 4u) {
        out_error = "Input mesh file is too short (< 4 bytes): '" + utf8_path + "'.";
        return false;
    }

    const MeshFormat ext_fmt = extensionToFormat(fs_path);
    MeshFormat sniffed = MeshFormat::Auto;

    // 1. Check ZIP signature PK\x03\x04 (3MF OPC archive or compressed AMF)
    if (header[0] == 'P' && header[1] == 'K' && header[2] == 0x03u && header[3] == 0x04u) {
        mz_zip_archive zip;
        mz_zip_zero_struct(&zip);
        bool opened = false;
        try {
            opened = open_zip_reader(&zip, utf8_path);
        } catch (...) {
            opened = false;
        }
        if (!opened) {
            out_error = "Corrupt ZIP container in '" + utf8_path + "'.";
            return false;
        }
        const mz_uint nfiles = mz_zip_reader_get_num_files(&zip);
        bool has_3mf_entry = false;
        bool has_amf_entry = false;
        for (mz_uint i = 0; i < nfiles; ++i) {
            mz_zip_archive_file_stat st{};
            if (!mz_zip_reader_file_stat(&zip, i, &st)) continue;
            const std::string ename = toLowerAscii(st.m_filename);
            if (ename == "[content_types].xml" ||
                (ename.size() > 6 && ename.substr(ename.size() - 6) == ".model")) {
                has_3mf_entry = true;
            }
            if (ename.size() > 4 && ename.substr(ename.size() - 4) == ".amf") {
                has_amf_entry = true;
            }
        }
        close_zip_reader(&zip);

        if (has_3mf_entry && !has_amf_entry) {
            sniffed = MeshFormat::TMF;
        } else if (has_amf_entry && !has_3mf_entry) {
            sniffed = MeshFormat::AMF;
        } else if (has_3mf_entry && ext_fmt == MeshFormat::TMF) {
            sniffed = MeshFormat::TMF;
        } else if (has_amf_entry && ext_fmt == MeshFormat::AMF) {
            sniffed = MeshFormat::AMF;
        } else {
            out_error = "ZIP archive '" + utf8_path + "' contains neither a 3MF .model package nor a compressed .amf document.";
            return false;
        }
    } else {
        // Non-ZIP file: inspect text/XML/binary header
        std::string_view sv(reinterpret_cast<const char*>(header.data()), nread);
        if (sv.size() >= 3 &&
            static_cast<uint8_t>(sv[0]) == 0xEFu &&
            static_cast<uint8_t>(sv[1]) == 0xBBu &&
            static_cast<uint8_t>(sv[2]) == 0xBFu) {
            sv.remove_prefix(3);
        }
        const std::string lower = toLowerAscii(trimAsciiWhitespace(sv));

        if (lower.rfind("<?xml", 0) == 0 || lower.rfind("<amf", 0) == 0 || lower.find("<amf") != std::string::npos) {
            if (lower.find("<model") != std::string::npos && lower.find("3dmanufacturing") != std::string::npos) {
                out_error = "Uncompressed 3MF XML detected; 3MF files must be valid OPC ZIP packages.";
                return false;
            }
            sniffed = MeshFormat::AMF;
        } else {
            bool is_bin = false;
            uint32_t bfacets = 0u;
            std::string stl_err;
            const bool valid_stl = classifyStlFile(fs_path, is_bin, bfacets, stl_err);
            const bool looks_obj = looksLikeWavefrontObjHeader(lower);
            const bool looks_pov = containsPovKeywordBeforeBrace(lower) || lower.find("#declare") != std::string::npos;

            if (valid_stl && (is_bin || ext_fmt == MeshFormat::STL || (!looks_obj && !looks_pov))) {
                sniffed = MeshFormat::STL;
                if (out_stl_is_binary) *out_stl_is_binary = is_bin;
            } else if (looks_obj && (ext_fmt == MeshFormat::OBJ || !looks_pov)) {
                sniffed = MeshFormat::OBJ;
            } else if (looks_pov || ext_fmt == MeshFormat::POV) {
                sniffed = MeshFormat::POV;
            } else if (ext_fmt == MeshFormat::OBJ) {
                sniffed = MeshFormat::OBJ;
            } else if (valid_stl) {
                sniffed = MeshFormat::STL;
                if (out_stl_is_binary) *out_stl_is_binary = is_bin;
            }
        }
    }

    if (explicit_hint != MeshFormat::Auto) {
        if (sniffed != MeshFormat::Auto && sniffed != explicit_hint) {
            // Allow explicit OBJ/POV override on comment-heavy headers unless magic is clearly ZIP/XML/Binary-STL
            const bool hard_conflict =
                sniffed == MeshFormat::TMF ||
                sniffed == MeshFormat::AMF ||
                (sniffed == MeshFormat::STL && out_stl_is_binary && *out_stl_is_binary);
            if (hard_conflict) {
                out_error = std::string("Format mismatch for '") + utf8_path +
                            "': requested " + meshFormatName(explicit_hint) +
                            " but file header identifies as " + meshFormatName(sniffed) + ".";
                return false;
            }
        }
        if (explicit_hint == MeshFormat::STL) {
            bool is_bin = false;
            uint32_t bfacets = 0u;
            if (!classifyStlFile(fs_path, is_bin, bfacets, out_error)) {
                return false;
            }
            if (out_stl_is_binary) *out_stl_is_binary = is_bin;
        }
        out_format = explicit_hint;
        return true;
    }

    if (sniffed == MeshFormat::Auto) {
        out_error = "Unable to detect a supported 3D mesh format (STL, OBJ, AMF, 3MF, POV) for '" + utf8_path + "'.";
        return false;
    }

    out_format = sniffed;
    return true;
}

MeshFormat MeshFormatSniffer::detectOutputFormat(const std::string& utf8_path,
                                                 MeshFormat explicit_hint) noexcept {
    if (explicit_hint != MeshFormat::Auto) return explicit_hint;
    return extensionToFormat(utf8ToPath(utf8_path));
}

// =============================================================================
// MeshCodecRegistry
// =============================================================================
const std::vector<MeshFormatMetadata>& MeshCodecRegistry::supportedFormats() {
    static const std::vector<MeshFormatMetadata> kFormats = {
        {
            MeshFormat::STL,
            kFmtCapImport | kFmtCapExport | kFmtCapAsciiAndBin,
            "STL", ".stl", "stl",
            "STL Stereolithography (*.stl)"
        },
        {
            MeshFormat::OBJ,
            kFmtCapImport | kFmtCapExport | kFmtCapMultiObject,
            "OBJ", ".obj", "obj",
            "Wavefront OBJ (*.obj)"
        },
        {
            MeshFormat::AMF,
            kFmtCapImport | kFmtCapExport | kFmtCapMultiObject | kFmtCapUnits | kFmtCapCompressed,
            "AMF", ".amf", "amf;amf.xml",
            "Additive Manufacturing File (*.amf *.amf.xml)"
        },
        {
            MeshFormat::TMF,
            kFmtCapImport | kFmtCapExport | kFmtCapMultiObject | kFmtCapUnits | kFmtCapCompressed,
            "3MF", ".3mf", "3mf",
            "3D Manufacturing Format (*.3mf)"
        },
        {
            MeshFormat::POV,
            kFmtCapImport | kFmtCapExport,
            "POV", ".pov", "pov;inc",
            "POV-Ray Mesh (*.pov *.inc)"
        }
    };
    return kFormats;
}

std::string MeshCodecRegistry::combinedOpenDialogFilter() {
    std::string out = "All Supported 3D Models (*.stl *.obj *.amf *.amf.xml *.3mf *.pov *.inc)";
    for (const auto& f : supportedFormats()) {
        out += ";;";
        out += f.dialog_filter;
    }
    return out;
}

TriangleMesh MeshCodecRegistry::flattenModelToMesh(const Model& model) {
    TriangleMesh combined;
    for (const ModelObject* obj : model.objects) {
        if (!obj) continue;
        if (!obj->instances.empty()) {
            for (const ModelInstance* inst : obj->instances) {
                if (!inst) continue;
                const TransformationMatrix trafo = inst->get_trafo_matrix(false);
                for (const ModelVolume* vol : obj->volumes) {
                    if (!vol || vol->modifier || vol->is_support_mesh()) continue;
                    TriangleMesh part = vol->get_transformed_mesh(trafo);
                    if (trafo.determinante() < 0.0) {
                        part.reverse_normals();
                    }
                    combined.merge(part);
                }
            }
        } else {
            for (const ModelVolume* vol : obj->volumes) {
                if (!vol || vol->modifier || vol->is_support_mesh()) continue;
                combined.merge(vol->mesh);
            }
        }
    }
    return combined;
}

bool MeshCodecRegistry::readModel(const std::string& utf8_path,
                                  const MeshLoadOptions& opts,
                                  Model& out_model,
                                  MeshIOContext& ctx) {
    ctx.reportProgress(IOStage::Sniffing, 2, 0, 0, "Detecting 3D mesh format...");
    if (ctx.isCancelled()) return false;

    MeshFormat resolved = MeshFormat::Auto;
    bool stl_bin = false;
    std::string sniff_err;
    if (!MeshFormatSniffer::detectInputFormat(utf8_path, opts.format, resolved, &stl_bin, sniff_err)) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Error,
            opts.format != MeshFormat::Auto ? IODiagnosticCode::FormatMismatch : IODiagnosticCode::CorruptOrEmptyGeometry,
            sniff_err);
        return false;
    }

    ctx.setFormats(resolved, ctx.dstFormat());
    ctx.reportProgress(IOStage::Parsing, 10, 0, 0, "Parsing 3D mesh geometry...");

    out_model.clear_objects();
    out_model.clear_materials();
    out_model.metadata.clear();

    bool ok = false;
    switch (resolved) {
        case MeshFormat::STL:
            ok = readStlModel(utf8_path, out_model, nullptr, ctx);
            break;
        case MeshFormat::OBJ:
            ok = readObjModel(utf8_path, out_model, ctx);
            break;
        case MeshFormat::AMF:
            ok = readAmfModel(utf8_path, out_model, ctx);
            break;
        case MeshFormat::TMF:
            ok = readTmfModel(utf8_path, out_model, ctx);
            break;
        case MeshFormat::POV:
            ok = readPovModel(utf8_path, opts.pov_axis_mode, out_model, ctx);
            break;
        default:
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::FormatMismatch, "Unsupported input mesh format.");
            return false;
    }

    if (!ok || ctx.isCancelled()) {
        return false;
    }

    // Verify non-empty geometry
    std::size_t total_facets = 0;
    for (ModelObject* obj : out_model.objects) {
        if (!obj) continue;
        obj->input_file = utf8_path;
        for (ModelVolume* vol : obj->volumes) {
            if (vol && !vol->modifier && !vol->is_support_mesh()) {
                total_facets += vol->mesh.facets_count();
            }
        }
    }
    if (total_facets == 0) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Error,
            IODiagnosticCode::CorruptOrEmptyGeometry,
            "Parsed mesh file contains 0 printable triangles: '" + utf8_path + "'.");
        return false;
    }

    if (opts.unit_scale_override > 0.0 && std::isfinite(opts.unit_scale_override)) {
        ctx.reportProgress(IOStage::Transforming, 65, 0, total_facets, "Applying explicit unit scale override...");
        scaleModelGeometryAndTransforms(out_model, opts.unit_scale_override);
    }

    if (opts.repair_mesh) {
        ctx.reportProgress(IOStage::Validating, 80, 0, total_facets, "Validating and repairing mesh topology...");
        for (ModelObject* obj : out_model.objects) {
            if (!obj) continue;
            for (ModelVolume* vol : obj->volumes) {
                if (!vol) continue;
                vol->mesh.repair();
                if (vol->mesh.needed_repair()) {
                    ctx.reportDiagnostic(
                        IODiagnosticSeverity::Info,
                        IODiagnosticCode::MeshRepaired,
                        "Repaired non-manifold edges or normals on volume '" + vol->name + "'.");
                }
            }
        }
    }

    ctx.reportProgress(IOStage::Validating, 100, total_facets, total_facets, "Mesh loaded successfully.");
    return true;
}

bool MeshCodecRegistry::readTriangleMesh(const std::string& utf8_path,
                                         const MeshLoadOptions& opts,
                                         TriangleMesh& out_mesh,
                                         MeshIOContext& ctx) {
    ctx.reportProgress(IOStage::Sniffing, 2, 0, 0, "Detecting 3D mesh format...");
    if (ctx.isCancelled()) return false;

    MeshFormat resolved = MeshFormat::Auto;
    bool stl_bin = false;
    std::string sniff_err;
    if (!MeshFormatSniffer::detectInputFormat(utf8_path, opts.format, resolved, &stl_bin, sniff_err)) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Error,
            opts.format != MeshFormat::Auto ? IODiagnosticCode::FormatMismatch : IODiagnosticCode::CorruptOrEmptyGeometry,
            sniff_err);
        return false;
    }

    ctx.setFormats(resolved, ctx.dstFormat());

    // Zero-overhead fast path for STL: populate TriangleMesh directly without Model/ModelVolume wrapper copies!
    if (resolved == MeshFormat::STL) {
        ctx.reportProgress(IOStage::Parsing, 15, 0, 0, "Reading STL mesh directly into memory...");
        Model dummy;
        if (!readStlModel(utf8_path, dummy, &out_mesh, ctx) || ctx.isCancelled()) {
            return false;
        }
        if (out_mesh.facets_count() == 0) {
            ctx.reportDiagnostic(
                IODiagnosticSeverity::Error,
                IODiagnosticCode::CorruptOrEmptyGeometry,
                "STL mesh has 0 triangles: '" + utf8_path + "'.");
            return false;
        }
        if (opts.unit_scale_override > 0.0 && std::isfinite(opts.unit_scale_override) &&
            std::fabs(opts.unit_scale_override - 1.0) > 1.0e-12) {
            out_mesh.scale(static_cast<float>(opts.unit_scale_override));
        }
        if (opts.repair_mesh) {
            out_mesh.repair();
        }
        ctx.reportProgress(IOStage::Validating, 100, out_mesh.facets_count(), out_mesh.facets_count(), "STL loaded.");
        return true;
    }

    // All non-STL formats parse directly into Model in RAM (zero temp-STL disk writes!) and flatten into out_mesh
    Model model;
    MeshLoadOptions model_opts = opts;
    model_opts.format      = resolved;
    model_opts.repair_mesh = false; // Repair once on flattened mesh to avoid double repair pass!
    if (!readModel(utf8_path, model_opts, model, ctx) || ctx.isCancelled()) {
        return false;
    }

    // Single-object/single-volume with no instance transform: move TriangleMesh directly without merging copy!
    if (model.objects.size() == 1 &&
        model.objects[0] != nullptr &&
        model.objects[0]->instances.empty() &&
        model.objects[0]->volumes.size() == 1 &&
        model.objects[0]->volumes[0] != nullptr) {
        out_mesh = std::move(model.objects[0]->volumes[0]->mesh);
    } else {
        out_mesh = flattenModelToMesh(model);
    }

    if (out_mesh.facets_count() == 0) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Error,
            IODiagnosticCode::CorruptOrEmptyGeometry,
            "Flattened mesh contains 0 printable triangles: '" + utf8_path + "'.");
        return false;
    }

    if (opts.repair_mesh) {
        ctx.reportProgress(IOStage::Validating, 85, 0, out_mesh.facets_count(), "Repairing mesh topology...");
        out_mesh.repair();
    }
    ctx.reportProgress(IOStage::Validating, 100, out_mesh.facets_count(), out_mesh.facets_count(), "Mesh loaded.");
    return true;
}

bool MeshCodecRegistry::writeModel(const Model& model,
                                   const std::string& utf8_path,
                                   const MeshSaveOptions& opts,
                                   uint64_t& out_bytes,
                                   std::string& out_resolved_path,
                                   MeshIOContext& ctx) {
    out_bytes = 0ull;
    MeshFormat dst = MeshFormatSniffer::detectOutputFormat(utf8_path, opts.format);
    if (dst == MeshFormat::Auto) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Error,
            IODiagnosticCode::FormatMismatch,
            "Cannot determine output format from path '" + utf8_path +
            "'; specify an explicit format or use .stl, .obj, .amf, .3mf, or .pov extension.");
        return false;
    }
    ctx.setFormats(ctx.srcFormat(), dst);

    // Normalize missing extension when an explicit target format was supplied
    std::string target_utf8 = utf8_path;
    const std::filesystem::path raw_p = utf8ToPath(utf8_path);
    if (raw_p.extension().empty()) {
        target_utf8 += meshFormatExtension(dst);
    }

    // Prepare working copy if post-load geometric adjustments were requested
    const bool needs_model_transform = opts.repair_before_save || opts.center_xy || opts.drop_to_z0;
    Model adjusted;
    const Model* active_model = &model;
    if (needs_model_transform) {
        adjusted = model;
        if (adjusted.has_objects_with_no_instances()) {
            adjusted.add_default_instances();
        }
        if (opts.repair_before_save) {
            adjusted.repair();
        }
        if (opts.center_xy || opts.drop_to_z0) {
            TriangleMesh flat = flattenModelToMesh(adjusted);
            BoundingBoxf3 bb = flat.bounding_box();
            const double dx = opts.center_xy  ? -0.5 * (bb.min.x + bb.max.x) : 0.0;
            const double dy = opts.center_xy  ? -0.5 * (bb.min.y + bb.max.y) : 0.0;
            const double dz = opts.drop_to_z0 ? -bb.min.z : 0.0;
            adjusted.clear_objects();
            ModelObject* obj = adjusted.add_object();
            flat.translate(static_cast<float>(dx), static_cast<float>(dy), static_cast<float>(dz));
            obj->add_volume(flat);
        }
        active_model = &adjusted;
    }

    AtomicFileWriter atomic_writer;
    std::string prep_err;
    if (!atomic_writer.prepare(target_utf8, opts.overwrite_existing, opts.create_parent_dirs, prep_err)) {
        const bool perm = prep_err.find("Permission denied") != std::string::npos;
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Error,
            perm ? IODiagnosticCode::PermissionDenied : IODiagnosticCode::CorruptOrEmptyGeometry,
            prep_err);
        return false;
    }

    if (ctx.isCancelled()) return false;
    emitLossyConversionWarnings(ctx.srcFormat(), dst, ctx);

    ctx.reportProgress(IOStage::Serializing, 60, 0, 0, "Serializing target 3D mesh file...");
    const std::string tmp_utf8 = atomic_writer.tempPathUtf8();
    bool ok = false;

    switch (dst) {
        case MeshFormat::STL: {
            TriangleMesh flat = flattenModelToMesh(*active_model);
            if (flat.facets_count() == 0) {
                ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry, "Cannot write empty mesh (0 triangles) to STL.");
                return false;
            }
            ok = writeStlMesh(flat, tmp_utf8, opts.stl_binary, ctx);
            break;
        }
        case MeshFormat::OBJ:
            ok = writeObjModel(*active_model, tmp_utf8, ctx);
            break;
        case MeshFormat::AMF:
            ok = writeAmfModel(*active_model, tmp_utf8, opts.amf_compressed, ctx);
            break;
        case MeshFormat::TMF:
            ok = writeTmfModel(*active_model, tmp_utf8, ctx);
            break;
        case MeshFormat::POV: {
            TriangleMesh flat = flattenModelToMesh(*active_model);
            if (flat.facets_count() == 0) {
                ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry, "Cannot write empty mesh (0 triangles) to POV.");
                return false;
            }
            ok = writePovMesh(flat, tmp_utf8, opts.pov_axis_mode, opts.pov_legacy_mesh, ctx);
            break;
        }
        default:
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::FormatMismatch, "Unsupported target mesh format.");
            return false;
    }

    if (!ok || ctx.isCancelled()) {
        atomic_writer.rollback();
        return false;
    }

    ctx.reportProgress(IOStage::Finalizing, 95, 0, 0, "Committing output file atomically...");
    std::string commit_err;
    if (!atomic_writer.commit(out_bytes, commit_err)) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::PermissionDenied, commit_err);
        return false;
    }

    out_resolved_path = atomic_writer.targetPathUtf8();
    ctx.reportProgress(IOStage::Finalizing, 100, out_bytes, out_bytes, "Export complete.");
    return true;
}

bool MeshCodecRegistry::writeTriangleMesh(const TriangleMesh& mesh,
                                          const std::string& utf8_path,
                                          const MeshSaveOptions& opts,
                                          uint64_t& out_bytes,
                                          std::string& out_resolved_path,
                                          MeshIOContext& ctx) {
    if (mesh.facets_count() == 0) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Error,
            IODiagnosticCode::CorruptOrEmptyGeometry,
            "Cannot export empty TriangleMesh (0 triangles).");
        return false;
    }
    Model wrapper;
    ModelObject* obj = wrapper.add_object();
    obj->name = pathToUtf8(utf8ToPath(utf8_path).stem());
    ModelVolume* vol = obj->add_volume(mesh);
    vol->name = obj->name;
    return writeModel(wrapper, utf8_path, opts, out_bytes, out_resolved_path, ctx);
}

bool MeshCodecRegistry::convertFile(const std::string& input_utf8,
                                    const std::string& output_utf8,
                                    const MeshLoadOptions& load_opts,
                                    const MeshSaveOptions& save_opts,
                                    MeshConversionReport& out_report,
                                    MeshIOContext& ctx) {
    const auto t0 = std::chrono::steady_clock::now();
    out_report = MeshConversionReport{};

    const MeshFormat dst_fmt = MeshFormatSniffer::detectOutputFormat(output_utf8, save_opts.format);
    if (dst_fmt == MeshFormat::Auto) {
        ctx.reportDiagnostic(
            IODiagnosticSeverity::Error,
            IODiagnosticCode::FormatMismatch,
            "Cannot determine destination format for '" + output_utf8 + "'.");
        return false;
    }
    ctx.setFormats(load_opts.format, dst_fmt);

    Model model;
    ctx.setProgressRange(0, 50);
    if (!readModel(input_utf8, load_opts, model, ctx) || ctx.isCancelled()) {
        return false;
    }

    uint64_t written_bytes = 0ull;
    std::string final_path;
    MeshSaveOptions eff_save = save_opts;
    eff_save.format = dst_fmt;
    ctx.setProgressRange(50, 100);
    if (!writeModel(model, output_utf8, eff_save, written_bytes, final_path, ctx) || ctx.isCancelled()) {
        return false;
    }

    const TriangleMesh summary_mesh = flattenModelToMesh(model);
    uint32_t v_cnt = 0u, t_cnt = 0u;
    BoundingBoxf3 bb;
    computeMeshSummaryCounts(summary_mesh, v_cnt, t_cnt, bb);

    const auto t1 = std::chrono::steady_clock::now();
    out_report.resolved_src_format  = ctx.srcFormat();
    out_report.resolved_dst_format  = ctx.dstFormat();
    out_report.input_unit           = ctx.detected_input_unit;
    out_report.output_unit          = "millimeter";
    out_report.resolved_output_path = final_path;
    out_report.elapsed_ms           = std::chrono::duration<double, std::milli>(t1 - t0).count();
    out_report.vertex_count         = v_cnt;
    out_report.triangle_count       = t_cnt;
    out_report.object_count         = static_cast<uint32_t>(std::max<std::size_t>(1, model.objects.size()));
    out_report.output_bytes         = written_bytes;
    out_report.warning_count        = ctx.warningCount();
    out_report.bbox                 = bb;

    std::ostringstream oss;
    oss << "Converted " << meshFormatName(out_report.resolved_src_format)
        << " -> " << meshFormatName(out_report.resolved_dst_format)
        << " (" << out_report.triangle_count << " triangles, "
        << out_report.vertex_count << " vertices, "
        << out_report.output_bytes << " bytes)";
    if (out_report.warning_count > 0) {
        oss << " with " << out_report.warning_count << " warning(s)";
    }
    out_report.summary = oss.str();
    return true;
}

} } // namespace Slic3r::IO
