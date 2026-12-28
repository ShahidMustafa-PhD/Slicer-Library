#include "TMF.hpp"
#include "../miniz_extension.hpp"
#include "../TransformationMatrix.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <expat/expat.h>
#include <miniz/miniz.h>

namespace Slic3r { namespace IO {

namespace {

struct ExpatDeleter {
    void operator()(XML_Parser p) const noexcept {
        if (p) XML_ParserFree(p);
    }
};
using UniqueExpat = std::unique_ptr<XML_ParserStruct, ExpatDeleter>;

struct ScopedZipReader {
    mz_zip_archive archive{};
    bool           is_open = false;

    ScopedZipReader() noexcept { mz_zip_zero_struct(&archive); }
    ~ScopedZipReader() noexcept {
        if (is_open) {
            close_zip_reader(&archive);
            is_open = false;
        }
    }
    ScopedZipReader(const ScopedZipReader&)            = delete;
    ScopedZipReader& operator=(const ScopedZipReader&) = delete;
};

struct ScopedZipWriter {
    mz_zip_archive archive{};
    bool           is_open = false;

    ScopedZipWriter() noexcept { mz_zip_zero_struct(&archive); }
    ~ScopedZipWriter() noexcept {
        if (is_open) {
            close_zip_writer(&archive);
            is_open = false;
        }
    }
    ScopedZipWriter(const ScopedZipWriter&)            = delete;
    ScopedZipWriter& operator=(const ScopedZipWriter&) = delete;
};

const char* stripXmlPrefix(const char* name) noexcept {
    if (!name) return "";
    const char* sep = std::strrchr(name, ':');
    return sep ? (sep + 1) : name;
}

const char* getXmlAttr(const char** atts, const char* key) noexcept {
    if (!atts) return nullptr;
    for (std::size_t i = 0; atts[i] != nullptr && atts[i + 1] != nullptr; i += 2) {
        if (std::strcmp(stripXmlPrefix(atts[i]), key) == 0) return atts[i + 1];
    }
    return nullptr;
}

std::string escapeXmlText(std::string_view sv) {
    std::string out;
    out.reserve(sv.size() + 8);
    for (char c : sv) {
        switch (c) {
            case '&':  out += "&amp;";  break;
            case '<':  out += "&lt;";   break;
            case '>':  out += "&gt;";   break;
            case '"':  out += "&quot;"; break;
            case '\'': out += "&apos;"; break;
            default:   out.push_back(c); break;
        }
    }
    return out;
}

// Parses 3MF 12-float 3x4 affine matrix ("m00 m01 m02 m10 m11 m12 m20 m21 m22 m30 m31 m32")
// scaling translation components (m30, m31, m32) by unit_scale_mm.
bool parse3mfMatrix(std::string_view str, double unit_scale_mm, TransformationMatrix& out_trafo) noexcept {
    double vals[12] = {};
    int count = 0;
    std::size_t pos = 0;
    while (pos < str.size()) {
        while (pos < str.size() && std::isspace(static_cast<unsigned char>(str[pos]))) ++pos;
        if (pos >= str.size()) break;
        std::size_t end = pos;
        while (end < str.size() && !std::isspace(static_cast<unsigned char>(str[end]))) ++end;
        if (count >= 12) return false;
        if (!parseDoubleInvariant(str.substr(pos, end - pos), vals[count])) return false;
        ++count;
        pos = end;
    }
    if (count != 12) return false;

    // Transpose 3MF row-vector matrix into Slic3r column-vector TransformationMatrix
    out_trafo.m00 = vals[0];
    out_trafo.m10 = vals[1];
    out_trafo.m20 = vals[2];
    out_trafo.m01 = vals[3];
    out_trafo.m11 = vals[4];
    out_trafo.m21 = vals[5];
    out_trafo.m02 = vals[6];
    out_trafo.m12 = vals[7];
    out_trafo.m22 = vals[8];
    out_trafo.m03 = vals[9]  * unit_scale_mm;
    out_trafo.m13 = vals[10] * unit_scale_mm;
    out_trafo.m23 = vals[11] * unit_scale_mm;
    return true;
}

// Resolves primary 3D model path from _rels/.rels in memory (fallback: "3D/3dmodel.model")
std::string resolvePrimary3mfModelEntry(mz_zip_archive& archive, const ZipSecurityLimits& lim) {
    const int rels_idx = mz_zip_reader_locate_file(&archive, "_rels/.rels", nullptr, 0);
    if (rels_idx >= 0) {
        mz_zip_archive_file_stat st{};
        if (mz_zip_reader_file_stat(&archive, static_cast<mz_uint>(rels_idx), &st) &&
            st.m_uncomp_size > 0 && st.m_uncomp_size <= std::min<uint64_t>(lim.max_uncompressed_bytes, 1024ull * 1024ull)) {
            std::string rels_xml(static_cast<std::size_t>(st.m_uncomp_size), '\0');
            if (mz_zip_reader_extract_to_mem(&archive, static_cast<mz_uint>(rels_idx), rels_xml.data(), rels_xml.size(), 0)) {
                UniqueExpat parser(XML_ParserCreate(nullptr));
                std::string found_target;
                if (parser) {
                    XML_SetUserData(parser.get(), &found_target);
                    XML_SetElementHandler(
                        parser.get(),
                        [](void* ud, const char* name, const char** atts) {
                            auto* dst = static_cast<std::string*>(ud);
                            if (!dst->empty()) return;
                            if (std::strcmp(stripXmlPrefix(name), "Relationship") == 0) {
                                const char* type   = getXmlAttr(atts, "Type");
                                const char* target = getXmlAttr(atts, "Target");
                                if (type && target) {
                                    std::string t(type);
                                    if (t.find("3dmodel") != std::string::npos) {
                                        std::string tgt(target);
                                        while (!tgt.empty() && (tgt.front() == '/' || tgt.front() == '\\')) {
                                            tgt.erase(tgt.begin());
                                        }
                                        *dst = tgt;
                                    }
                                }
                            }
                        },
                        nullptr);
                    XML_Parse(parser.get(), rels_xml.data(), static_cast<int>(rels_xml.size()), 1);
                }
                if (!found_target.empty() && mz_zip_reader_locate_file(&archive, found_target.c_str(), nullptr, 0) >= 0) {
                    return found_target;
                }
            }
        }
    }

    if (mz_zip_reader_locate_file(&archive, "3D/3dmodel.model", nullptr, 0) >= 0) {
        return "3D/3dmodel.model";
    }
    // Scan archive for first *.model entry
    const mz_uint n = mz_zip_reader_get_num_files(&archive);
    for (mz_uint i = 0; i < n; ++i) {
        mz_zip_archive_file_stat st{};
        if (!mz_zip_reader_file_stat(&archive, i, &st)) continue;
        std::string ename = st.m_filename;
        std::string lower = ename;
        std::transform(lower.begin(), lower.end(), lower.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (lower.size() > 6 && lower.substr(lower.size() - 6) == ".model") {
            return ename;
        }
    }
    return {};
}

struct TmfComponentRef {
    std::string          object_id;
    TransformationMatrix trafo = TransformationMatrix::mat_eye();
};

struct TmfObjectResource {
    std::string                  id;
    std::string                  name;
    std::string                  type = "model";
    int                          part_number = -1;
    std::vector<float>           vertices; // 3 * N (scaled to mm)
    std::vector<int>             triangles; // 3 * M
    std::vector<TmfComponentRef> components;
};

struct TmfBuildItem {
    std::string          object_id;
    TransformationMatrix trafo = TransformationMatrix::mat_eye();
};

class TmfSaxParser {
public:
    TmfSaxParser(XML_Parser parser, Model& model, MeshIOContext& ctx)
        : parser_(parser), model_(model), ctx_(ctx) {
        path_.reserve(16);
    }

    static void XMLCALL onStart(void* ud, const char* name, const char** atts) {
        static_cast<TmfSaxParser*>(ud)->handleStart(name, atts);
    }
    static void XMLCALL onEnd(void* ud, const char* name) {
        static_cast<TmfSaxParser*>(ud)->handleEnd(name);
    }
    static void XMLCALL onChars(void* ud, const XML_Char* s, int len) {
        static_cast<TmfSaxParser*>(ud)->handleChars(s, len);
    }

    bool hasError() const noexcept { return !error_.empty(); }
    const std::string& error() const noexcept { return error_; }

    bool finalize() {
        if (hasError() || ctx_.isCancelled()) return false;
        if (resources_.empty()) {
            fail("3MF <resources> contains no <object> definitions.");
            return false;
        }

        // If <build> had no <item> tags, emit top-level non-support objects once with identity transform
        std::vector<TmfBuildItem> items = build_items_;
        if (items.empty()) {
            for (const auto& obj : resources_) {
                if (obj.type == "model" || obj.type == "solidsupport" || obj.type.empty()) {
                    TmfBuildItem bi;
                    bi.object_id = obj.id;
                    items.push_back(std::move(bi));
                }
            }
        }

        std::unordered_map<std::string, std::size_t> id_map;
        for (std::size_t i = 0; i < resources_.size(); ++i) {
            id_map[resources_[i].id] = i;
        }

        for (std::size_t bi_idx = 0; bi_idx < items.size(); ++bi_idx) {
            if (ctx_.isCancelled()) return false;
            const TmfBuildItem& item = items[bi_idx];
            auto it = id_map.find(item.object_id);
            if (it == id_map.end()) {
                fail("3MF <build><item> references unknown objectid='" + item.object_id + "'.");
                return false;
            }

            TriangleMesh assembled;
            std::unordered_set<std::string> active_stack;
            if (!collectObjectMeshRecursive(it->second, id_map, TransformationMatrix::mat_eye(),
                                            0, active_stack, assembled)) {
                return false;
            }
            if (assembled.facets_count() == 0) continue;

            const TmfObjectResource& root_res = resources_[it->second];
            ModelObject* mobj = model_.add_object();
            mobj->name = root_res.name.empty()
                ? ("3MF_Object_" + root_res.id)
                : root_res.name;
            mobj->part_number = root_res.part_number;

            ModelVolume* mvol = mobj->add_volume(assembled);
            mvol->name = mobj->name;

            ModelInstance* mi = mobj->add_instance();
            mi->rotation         = 0.0;
            mi->scaling_factor   = 1.0;
            mi->offset           = Pointf(0.0, 0.0);
            mi->additional_trafo = item.trafo;
        }

        if (degenerate_count_ > 0u) {
            ctx_.reportDiagnostic(
                IODiagnosticSeverity::Warning,
                IODiagnosticCode::DegenerateTriangles,
                "Skipped " + std::to_string(degenerate_count_) + " degenerate 3MF triangle(s).");
        }

        if (saw_unsupported_extension_) {
            ctx_.reportDiagnostic(
                IODiagnosticSeverity::Warning,
                IODiagnosticCode::LossyMetadataDropped,
                "3MF package contained non-core extension elements (materials/textures/print-ticket) which were skipped.");
        }

        if (model_.objects.empty()) {
            fail("3MF package produced 0 printable triangle meshes.");
            return false;
        }
        return true;
    }

private:
    enum class Node {
        Unknown, Model, Metadata, Resources, Object, Mesh,
        Vertices, Vertex, Triangles, Triangle,
        Components, Component, Build, Item
    };

    bool collectObjectMeshRecursive(std::size_t res_idx,
                                    const std::unordered_map<std::string, std::size_t>& id_map,
                                    const TransformationMatrix& parent_trafo,
                                    int depth,
                                    std::unordered_set<std::string>& active_stack,
                                    TriangleMesh& out_mesh) {
        if (depth > 16) {
            fail("3MF <components> hierarchy exceeds maximum nesting depth (16).");
            return false;
        }
        const TmfObjectResource& res = resources_[res_idx];
        if (!active_stack.insert(res.id).second) {
            fail("Cyclic <component> reference detected in 3MF objectid='" + res.id + "'.");
            return false;
        }

        if (!res.triangles.empty() && !res.vertices.empty()) {
            const std::size_t n_verts = res.vertices.size() / 3u;
            TriangleMesh local_mesh;
            stl_file& stl = local_mesh.stl;
            stl.error = 0;
            stl.stats.type = inmemory;
            stl.stats.number_of_facets    = static_cast<int>(res.triangles.size() / 3u);
            stl.stats.original_num_facets = stl.stats.number_of_facets;
            stl_allocate(&stl);

            for (std::size_t ti = 0; ti < res.triangles.size(); ti += 3u) {
                stl_facet& f = stl.facet_start[ti / 3u];
                f = stl_facet{};
                for (std::size_t k = 0; k < 3u; ++k) {
                    const int vidx = res.triangles[ti + k];
                    if (vidx < 0 || static_cast<std::size_t>(vidx) >= n_verts) {
                        active_stack.erase(res.id);
                        fail("3MF <triangle> index " + std::to_string(vidx) +
                             " out of bounds for object '" + res.id + "'.");
                        return false;
                    }
                    const std::size_t base = static_cast<std::size_t>(vidx) * 3u;
                    const Pointf3 pt = parent_trafo.transform(
                        Pointf3(res.vertices[base + 0], res.vertices[base + 1], res.vertices[base + 2]));
                    f.vertex[k].x = static_cast<float>(pt.x);
                    f.vertex[k].y = static_cast<float>(pt.y);
                    f.vertex[k].z = static_cast<float>(pt.z);
                }
            }
            stl_get_size(&stl);
            if (parent_trafo.determinante() < 0.0) {
                local_mesh.reverse_normals();
            }
            out_mesh.merge(local_mesh);
        }

        for (const TmfComponentRef& comp : res.components) {
            auto cit = id_map.find(comp.object_id);
            if (cit == id_map.end()) {
                active_stack.erase(res.id);
                fail("3MF <component> references unknown objectid='" + comp.object_id + "'.");
                return false;
            }
            const TransformationMatrix combined = TransformationMatrix::multiply(parent_trafo, comp.trafo);
            if (!collectObjectMeshRecursive(cit->second, id_map, combined, depth + 1, active_stack, out_mesh)) {
                active_stack.erase(res.id);
                return false;
            }
        }

        active_stack.erase(res.id);
        return true;
    }

    void fail(std::string msg) {
        if (error_.empty()) {
            error_ = "3MF line " + std::to_string(XML_GetCurrentLineNumber(parser_)) + ": " + std::move(msg);
        }
        XML_StopParser(parser_, XML_FALSE);
    }

    void handleStart(const char* raw_name, const char** atts) {
        if (ctx_.isCancelled()) {
            XML_StopParser(parser_, XML_FALSE);
            return;
        }
        const char* name = stripXmlPrefix(raw_name);
        const bool has_ns_prefix = (std::strchr(raw_name, ':') != nullptr);
        Node next = Node::Unknown;

        if (path_.empty()) {
            if (std::strcmp(name, "model") != 0) {
                fail("Root 3MF XML element must be <model>, got <" + std::string(raw_name) + ">.");
                return;
            }
            next = Node::Model;
            const char* u = getXmlAttr(atts, "unit");
            if (u && u[0] != '\0') {
                double sc = 1.0;
                if (!unitNameToMmScale(u, sc)) {
                    fail(std::string("Unsupported 3MF unit attribute '") + u + "'.");
                    return;
                }
                unit_scale_mm_ = sc;
                ctx_.detected_input_unit = u;
            } else {
                unit_scale_mm_ = 1.0;
                ctx_.detected_input_unit = "millimeter";
            }
        } else {
            const Node parent = path_.back();
            if (parent == Node::Model) {
                if (std::strcmp(name, "metadata") == 0 && !has_ns_prefix) {
                    const char* mname = getXmlAttr(atts, "name");
                    meta_name_ = mname ? mname : "";
                    meta_text_.clear();
                    ctx_.source_had_custom_metadata = true;
                    next = Node::Metadata;
                } else if (std::strcmp(name, "resources") == 0) {
                    next = Node::Resources;
                } else if (std::strcmp(name, "build") == 0) {
                    next = Node::Build;
                } else {
                    saw_unsupported_extension_ = true;
                }
            } else if (parent == Node::Resources) {
                if (std::strcmp(name, "object") == 0) {
                    const char* id = getXmlAttr(atts, "id");
                    if (!id || id[0] == '\0') {
                        fail("3MF <object> is missing required 'id' attribute.");
                        return;
                    }
                    resources_.emplace_back();
                    auto& obj = resources_.back();
                    obj.id = id;
                    const char* oname = getXmlAttr(atts, "name");
                    if (oname) obj.name = oname;
                    const char* otype = getXmlAttr(atts, "type");
                    if (otype) obj.type = otype;
                    const char* pnum = getXmlAttr(atts, "partnumber");
                    if (pnum) {
                        int pn = -1;
                        if (parseIntInvariant(pnum, pn)) obj.part_number = pn;
                    }
                    if (getXmlAttr(atts, "pid") != nullptr) {
                        ctx_.source_had_materials = true;
                        saw_unsupported_extension_ = true;
                    }
                    next = Node::Object;
                } else {
                    // e.g. <basematerials>, <m:colorgroup>, <m:texture2d>, <s:slicestack>
                    if (std::strcmp(name, "basematerials") == 0 || std::strcmp(name, "colorgroup") == 0) {
                        ctx_.source_had_materials = true;
                    }
                    saw_unsupported_extension_ = true;
                }
            } else if (parent == Node::Object) {
                if (std::strcmp(name, "mesh") == 0) {
                    next = Node::Mesh;
                } else if (std::strcmp(name, "components") == 0) {
                    next = Node::Components;
                } else if (has_ns_prefix) {
                    ctx_.source_had_custom_metadata = true;
                }
            } else if (parent == Node::Mesh) {
                if (std::strcmp(name, "vertices") == 0) {
                    next = Node::Vertices;
                } else if (std::strcmp(name, "triangles") == 0) {
                    next = Node::Triangles;
                } else {
                    saw_unsupported_extension_ = true;
                }
            } else if (parent == Node::Vertices && std::strcmp(name, "vertex") == 0) {
                const char* xs = getXmlAttr(atts, "x");
                const char* ys = getXmlAttr(atts, "y");
                const char* zs = getXmlAttr(atts, "z");
                double x = 0.0, y = 0.0, z = 0.0;
                if (!xs || !ys || !zs ||
                    !parseDoubleInvariant(xs, x) ||
                    !parseDoubleInvariant(ys, y) ||
                    !parseDoubleInvariant(zs, z)) {
                    fail("Malformed or non-finite 3MF <vertex> attributes.");
                    return;
                }
                const float fx = static_cast<float>(x * unit_scale_mm_);
                const float fy = static_cast<float>(y * unit_scale_mm_);
                const float fz = static_cast<float>(z * unit_scale_mm_);
                if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) {
                    fail("Scaled 3MF vertex overflowed float32.");
                    return;
                }
                auto& verts = resources_.back().vertices;
                verts.push_back(fx);
                verts.push_back(fy);
                verts.push_back(fz);
                next = Node::Vertex;
            } else if (parent == Node::Triangles && std::strcmp(name, "triangle") == 0) {
                const char* s1 = getXmlAttr(atts, "v1");
                const char* s2 = getXmlAttr(atts, "v2");
                const char* s3 = getXmlAttr(atts, "v3");
                int v1 = -1, v2 = -1, v3 = -1;
                if (!s1 || !s2 || !s3 ||
                    !parseIntInvariant(s1, v1) ||
                    !parseIntInvariant(s2, v2) ||
                    !parseIntInvariant(s3, v3)) {
                    fail("Malformed 3MF <triangle> vertex indices.");
                    return;
                }
                const std::size_t n_verts = resources_.back().vertices.size() / 3u;
                if (v1 < 0 || v2 < 0 || v3 < 0 ||
                    static_cast<std::size_t>(v1) >= n_verts ||
                    static_cast<std::size_t>(v2) >= n_verts ||
                    static_cast<std::size_t>(v3) >= n_verts) {
                    fail("3MF <triangle> vertex index out of bounds (vertex count = " + std::to_string(n_verts) + ").");
                    return;
                }
                if (getXmlAttr(atts, "pid") != nullptr || getXmlAttr(atts, "p1") != nullptr) {
                    ctx_.source_had_materials = true;
                }
                if (v1 == v2 || v2 == v3 || v3 == v1) {
                    ++degenerate_count_;
                } else {
                    auto& tris = resources_.back().triangles;
                    tris.push_back(v1);
                    tris.push_back(v2);
                    tris.push_back(v3);
                }
                next = Node::Triangle;
            } else if (parent == Node::Components && std::strcmp(name, "component") == 0) {
                const char* oid = getXmlAttr(atts, "objectid");
                if (!oid || oid[0] == '\0') {
                    fail("3MF <component> missing 'objectid' attribute.");
                    return;
                }
                TmfComponentRef cref;
                cref.object_id = oid;
                const char* tstr = getXmlAttr(atts, "transform");
                if (tstr && !parse3mfMatrix(tstr, unit_scale_mm_, cref.trafo)) {
                    fail("Malformed 12-element affine matrix in 3MF <component transform>.");
                    return;
                }
                resources_.back().components.push_back(std::move(cref));
                next = Node::Component;
            } else if (parent == Node::Build && std::strcmp(name, "item") == 0) {
                const char* oid = getXmlAttr(atts, "objectid");
                if (!oid || oid[0] == '\0') {
                    fail("3MF <build><item> missing 'objectid' attribute.");
                    return;
                }
                TmfBuildItem item;
                item.object_id = oid;
                const char* tstr = getXmlAttr(atts, "transform");
                if (tstr && !parse3mfMatrix(tstr, unit_scale_mm_, item.trafo)) {
                    fail("Malformed 12-element affine matrix in 3MF <item transform>.");
                    return;
                }
                build_items_.push_back(std::move(item));
                next = Node::Item;
            }
        }
        path_.push_back(next);
    }

    void handleChars(const XML_Char* s, int len) {
        if (!path_.empty() && path_.back() == Node::Metadata && len > 0) {
            meta_text_.append(s, static_cast<std::size_t>(len));
        }
    }

    void handleEnd(const char* /*raw_name*/) {
        if (path_.empty()) return;
        const Node cur = path_.back();
        path_.pop_back();
        if (cur == Node::Metadata && !meta_name_.empty()) {
            model_.metadata[meta_name_] = meta_text_;
            meta_name_.clear();
            meta_text_.clear();
        }
    }

    XML_Parser                     parser_;
    Model&                         model_;
    MeshIOContext&                 ctx_;
    std::vector<Node>              path_;
    double                         unit_scale_mm_             = 1.0;
    std::string                    meta_name_;
    std::string                    meta_text_;
    std::vector<TmfObjectResource> resources_;
    std::vector<TmfBuildItem>      build_items_;
    uint32_t                       degenerate_count_          = 0u;
    bool                           saw_unsupported_extension_ = false;
    std::string                    error_;
};

} // namespace

// =============================================================================
// Zero-Temp-File In-Memory 3MF Reader & Writer
// =============================================================================
bool readTmfModel(const std::string& utf8_path, Model& out_model, MeshIOContext& ctx) {
    ScopedZipReader zip;
    try {
        zip.is_open = open_zip_reader(&zip.archive, utf8_path);
    } catch (const std::exception& e) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             std::string("Invalid 3MF ZIP container: ") + e.what());
        return false;
    }
    if (!zip.is_open) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Cannot open 3MF archive: '" + utf8_path + "'.");
        return false;
    }

    const ZipSecurityLimits& lim = ctx.zipLimits();
    const mz_uint num_entries = mz_zip_reader_get_num_files(&zip.archive);
    if (num_entries > lim.max_archive_entries) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::ZipLimitExceeded,
                             "3MF archive entry count (" + std::to_string(num_entries) +
                             ") exceeds security limit (" + std::to_string(lim.max_archive_entries) + ").");
        return false;
    }

    const std::string model_entry = resolvePrimary3mfModelEntry(zip.archive, lim);
    if (model_entry.empty()) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "3MF package contains no 3D model part (missing 3D/3dmodel.model).");
        return false;
    }

    const int entry_idx = mz_zip_reader_locate_file(&zip.archive, model_entry.c_str(), nullptr, 0);
    mz_zip_archive_file_stat st{};
    if (entry_idx < 0 || !mz_zip_reader_file_stat(&zip.archive, static_cast<mz_uint>(entry_idx), &st) || st.m_uncomp_size == 0) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "3MF model entry '" + model_entry + "' is empty or unreadable.");
        return false;
    }

    if (st.m_uncomp_size > lim.max_uncompressed_bytes) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::ZipLimitExceeded,
                             "3MF model XML uncompressed size (" + std::to_string(st.m_uncomp_size) +
                             " bytes) exceeds maximum allowed limit.");
        return false;
    }
    if (st.m_uncomp_size > lim.ratio_check_threshold && st.m_comp_size > 0) {
        const double ratio = static_cast<double>(st.m_uncomp_size) / static_cast<double>(st.m_comp_size);
        if (ratio > lim.max_compression_ratio) {
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::ZipLimitExceeded,
                                 "3MF model archive rejected by zip-bomb compression ratio guard.");
            return false;
        }
    }

    UniqueExpat parser(XML_ParserCreate(nullptr));
    if (!parser) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Failed to allocate Expat XML parser for 3MF.");
        return false;
    }

    TmfSaxParser sax(parser.get(), out_model, ctx);
    XML_SetUserData(parser.get(), &sax);
    XML_SetElementHandler(parser.get(), TmfSaxParser::onStart, TmfSaxParser::onEnd);
    XML_SetCharacterDataHandler(parser.get(), TmfSaxParser::onChars);

    struct StreamState {
        XML_Parser     parser;
        TmfSaxParser*  sax;
        MeshIOContext* ctx;
        uint64_t       expected_total;
        uint64_t       streamed_bytes;
        uint64_t       max_bytes;
        std::string    xml_err;
    } state{parser.get(), &sax, &ctx, st.m_uncomp_size, 0ull, lim.max_uncompressed_bytes, {}};

    const mz_bool ok = mz_zip_reader_extract_to_callback(
        &zip.archive,
        static_cast<mz_uint>(entry_idx),
        [](void* opaque, mz_uint64 /*ofs*/, const void* buf, std::size_t n) -> std::size_t {
            auto* s = static_cast<StreamState*>(opaque);
            if (s->ctx->isCancelled()) return 0;
            s->streamed_bytes += static_cast<uint64_t>(n);
            if (s->streamed_bytes > s->max_bytes) {
                s->xml_err = "3MF stream exceeded maximum uncompressed byte cap.";
                return 0;
            }
            const int is_final = (s->streamed_bytes >= s->expected_total) ? 1 : 0;
            if (XML_Parse(s->parser, static_cast<const char*>(buf), static_cast<int>(n), is_final) == XML_STATUS_ERROR) {
                if (s->sax->hasError()) {
                    s->xml_err = s->sax->error();
                } else {
                    s->xml_err = std::string("3MF XML parse error at line ") +
                                 std::to_string(XML_GetCurrentLineNumber(s->parser)) + ": " +
                                 XML_ErrorString(XML_GetErrorCode(s->parser));
                }
                return 0;
            }
            return n;
        },
        &state,
        0);

    if (ctx.isCancelled()) return false;
    if (!ok || !state.xml_err.empty() || sax.hasError()) {
        const std::string err = !state.xml_err.empty()
            ? state.xml_err
            : (sax.hasError() ? sax.error() : "Failed extracting 3MF XML stream.");
        const auto code = err.find("cap") != std::string::npos
            ? IODiagnosticCode::ZipLimitExceeded
            : IODiagnosticCode::CorruptOrEmptyGeometry;
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, code, err);
        return false;
    }

    if (!sax.finalize()) {
        if (!ctx.isCancelled()) {
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                                 sax.hasError() ? sax.error() : "3MF archive produced 0 printable triangles.");
        }
        return false;
    }
    return true;
}

bool writeTmfModel(const Model& model, const std::string& temp_utf8_path, MeshIOContext& ctx) {
    static constexpr const char* kContentTypesXml =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">\n"
        "  <Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>\n"
        "  <Default Extension=\"model\" ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/>\n"
        "</Types>\n";

    static constexpr const char* kRelsXml =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n"
        "  <Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>\n"
        "</Relationships>\n";

    std::ostringstream xml;
    xml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        << "<model unit=\"millimeter\" xml:lang=\"en-US\" "
           "xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n"
        << "  <metadata name=\"Application\">MarcSLM</metadata>\n";

    for (const auto& kv : model.metadata) {
        if (kv.first == "Application") continue;
        xml << "  <metadata name=\"" << escapeXmlText(kv.first) << "\">"
            << escapeXmlText(kv.second) << "</metadata>\n";
    }

    xml << "  <resources>\n";
    std::ostringstream build_xml;
    std::size_t next_obj_id = 1u;

    for (std::size_t oi = 0; oi < model.objects.size(); ++oi) {
        const ModelObject* obj = model.objects[oi];
        if (!obj) continue;

        TriangleMesh raw = obj->raw_mesh();
        if (raw.facets_count() == 0) continue;
        std::vector<Pointf3> verts;
        std::vector<Point3> tris;
        extractIndexedMeshFast(raw, verts, tris);
        if (verts.empty() || tris.empty()) continue;

        const std::size_t id = next_obj_id++;
        const std::string obj_name = obj->name.empty() ? ("Object_" + std::to_string(id)) : obj->name;

        xml << "    <object id=\"" << id << "\" name=\"" << escapeXmlText(obj_name) << "\" type=\"model\"";
        if (obj->part_number >= 0) {
            xml << " partnumber=\"" << obj->part_number << "\"";
        }
        xml << ">\n      <mesh>\n        <vertices>\n";
        for (std::size_t v = 0; v < verts.size(); ++v) {
            if ((v & 0x3FFFu) == 0u && ctx.isCancelled()) return false;
            xml << "          <vertex x=\"" << formatFloatInvariant(static_cast<float>(verts[v].x))
                << "\" y=\"" << formatFloatInvariant(static_cast<float>(verts[v].y))
                << "\" z=\"" << formatFloatInvariant(static_cast<float>(verts[v].z)) << "\"/>\n";
        }
        xml << "        </vertices>\n        <triangles>\n";
        for (std::size_t f = 0; f < tris.size(); ++f) {
            if ((f & 0x3FFFu) == 0u && ctx.isCancelled()) return false;
            const Point3& tri = tris[f];
            xml << "          <triangle v1=\"" << tri.x
                << "\" v2=\"" << tri.y
                << "\" v3=\"" << tri.z << "\"/>\n";
        }
        xml << "        </triangles>\n      </mesh>\n    </object>\n";

        if (!obj->instances.empty()) {
            for (const ModelInstance* inst : obj->instances) {
                if (!inst) continue;
                const TransformationMatrix t = inst->get_trafo_matrix(false);
                build_xml << "    <item objectid=\"" << id << "\" transform=\""
                          << formatDoubleInvariant(t.m00) << ' ' << formatDoubleInvariant(t.m10) << ' ' << formatDoubleInvariant(t.m20) << ' '
                          << formatDoubleInvariant(t.m01) << ' ' << formatDoubleInvariant(t.m11) << ' ' << formatDoubleInvariant(t.m21) << ' '
                          << formatDoubleInvariant(t.m02) << ' ' << formatDoubleInvariant(t.m12) << ' ' << formatDoubleInvariant(t.m22) << ' '
                          << formatDoubleInvariant(t.m03) << ' ' << formatDoubleInvariant(t.m13) << ' ' << formatDoubleInvariant(t.m23)
                          << "\"/>\n";
            }
        } else {
            build_xml << "    <item objectid=\"" << id << "\"/>\n";
        }
    }

    if (next_obj_id == 1u) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Cannot write 3MF: model contains 0 printable triangles.");
        return false;
    }

    xml << "  </resources>\n  <build>\n" << build_xml.str() << "  </build>\n</model>\n";
    const std::string model_data = xml.str();

    ScopedZipWriter zip;
    zip.is_open = open_zip_writer(&zip.archive, temp_utf8_path);
    if (!zip.is_open) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::PermissionDenied,
                             "Unable to create 3MF ZIP archive: '" + temp_utf8_path + "'.");
        return false;
    }

    if (!mz_zip_writer_add_mem(&zip.archive, "[Content_Types].xml", kContentTypesXml, std::strlen(kContentTypesXml), MZ_DEFAULT_COMPRESSION) ||
        !mz_zip_writer_add_mem(&zip.archive, "_rels/.rels", kRelsXml, std::strlen(kRelsXml), MZ_DEFAULT_COMPRESSION) ||
        !mz_zip_writer_add_mem(&zip.archive, "3D/3dmodel.model", model_data.data(), model_data.size(), MZ_DEFAULT_COMPRESSION) ||
        !mz_zip_writer_finalize_archive(&zip.archive)) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Failed writing OPC entries into 3MF ZIP archive.");
        return false;
    }

    return true;
}

// =============================================================================
// Legacy Slic3r::IO::TMF Wrappers
// =============================================================================
bool TMF::read(std::string input_file, TriangleMesh* mesh) {
    if (!mesh) return false;
    MeshIOContext ctx;
    MeshLoadOptions opts;
    opts.format = MeshFormat::TMF;
    if (!MeshCodecRegistry::readTriangleMesh(input_file, opts, *mesh, ctx)) {
        throw std::runtime_error(ctx.lastError().empty() ? "Error while reading 3MF file" : ctx.lastError());
    }
    return true;
}

bool TMF::read(std::string input_file, Model* model) {
    if (!model) return false;
    MeshIOContext ctx;
    MeshLoadOptions opts;
    opts.format = MeshFormat::TMF;
    if (!MeshCodecRegistry::readModel(input_file, opts, *model, ctx)) {
        throw std::runtime_error(ctx.lastError().empty() ? "Error while reading 3MF file" : ctx.lastError());
    }
    return true;
}

bool TMF::write(const Model& model, std::string output_file) {
    MeshIOContext ctx;
    MeshSaveOptions opts;
    opts.format = MeshFormat::TMF;
    uint64_t bytes = 0;
    std::string resolved;
    return MeshCodecRegistry::writeModel(model, output_file, opts, bytes, resolved, ctx);
}

bool TMF::write(const TriangleMesh& mesh, std::string output_file) {
    MeshIOContext ctx;
    MeshSaveOptions opts;
    opts.format = MeshFormat::TMF;
    uint64_t bytes = 0;
    std::string resolved;
    return MeshCodecRegistry::writeTriangleMesh(mesh, output_file, opts, bytes, resolved, ctx);
}

} } // namespace Slic3r::IO
