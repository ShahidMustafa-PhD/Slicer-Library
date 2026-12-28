#include "../IO.hpp"
#include "MeshIO.hpp"
#include "../miniz_extension.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <boost/nowide/fstream.hpp>
#include <expat/expat.h>
#include <miniz/miniz.h>

namespace Slic3r { namespace IO {

namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

struct ExpatParserDeleter {
    void operator()(XML_Parser p) const noexcept {
        if (p) XML_ParserFree(p);
    }
};
using UniqueExpatParser = std::unique_ptr<XML_ParserStruct, ExpatParserDeleter>;

struct ZipReaderGuard {
    mz_zip_archive archive{};
    bool           is_open = false;

    ZipReaderGuard() noexcept { mz_zip_zero_struct(&archive); }
    ~ZipReaderGuard() noexcept {
        if (is_open) {
            close_zip_reader(&archive);
            is_open = false;
        }
    }
    ZipReaderGuard(const ZipReaderGuard&)            = delete;
    ZipReaderGuard& operator=(const ZipReaderGuard&) = delete;
};

struct ZipWriterGuard {
    mz_zip_archive archive{};
    bool           is_open   = false;
    bool           finalized = false;

    ZipWriterGuard() noexcept { mz_zip_zero_struct(&archive); }
    ~ZipWriterGuard() noexcept {
        if (is_open) {
            close_zip_writer(&archive);
            is_open = false;
        }
    }
    ZipWriterGuard(const ZipWriterGuard&)            = delete;
    ZipWriterGuard& operator=(const ZipWriterGuard&) = delete;
};

std::string xmlEscape(std::string_view sv) {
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

const char* localXmlName(const char* name) noexcept {
    if (!name) return "";
    const char* sep = std::strrchr(name, ':');
    return sep ? (sep + 1) : name;
}

struct AmfInstanceSpec {
    std::string object_id;
    double dx    = 0.0;
    double dy    = 0.0;
    double dz    = 0.0;
    double rx_deg = 0.0;
    double ry_deg = 0.0;
    double rz_deg = 0.0;
    double scale = 1.0;
};

struct AmfVolumeData {
    std::string      name;
    std::string      material_id;
    std::vector<int> indices; // 3 * tri_count
};

struct AmfObjectData {
    std::string                id;
    std::string                name;
    std::vector<float>         vertices; // 3 * vert_count (already scaled to mm)
    std::vector<AmfVolumeData> volumes;
};

class AmfSaxParser {
public:
    AmfSaxParser(XML_Parser parser, Model& model, MeshIOContext& ctx)
        : parser_(parser), model_(model), ctx_(ctx) {
        path_.reserve(16);
    }

    static void XMLCALL onStart(void* ud, const char* name, const char** atts) {
        static_cast<AmfSaxParser*>(ud)->handleStart(localXmlName(name), atts);
    }
    static void XMLCALL onEnd(void* ud, const char* name) {
        static_cast<AmfSaxParser*>(ud)->handleEnd(localXmlName(name));
    }
    static void XMLCALL onChars(void* ud, const XML_Char* s, int len) {
        static_cast<AmfSaxParser*>(ud)->handleChars(s, len);
    }

    bool hasError() const noexcept { return !error_.empty(); }
    const std::string& error() const noexcept { return error_; }

    bool finalize() {
        if (hasError() || ctx_.isCancelled()) return false;
        if (parsed_objects_.empty()) {
            fail("AMF document contains no <object> elements.");
            return false;
        }

        std::unordered_map<std::string, ModelObject*> obj_by_id;
        for (std::size_t oi = 0; oi < parsed_objects_.size(); ++oi) {
            const AmfObjectData& src = parsed_objects_[oi];
            const std::size_t n_verts = src.vertices.size() / 3u;
            if (n_verts == 0u || src.volumes.empty()) continue;

            ModelObject* mobj = model_.add_object();
            mobj->name = src.name.empty() ? ("AMF_Object_" + (src.id.empty() ? std::to_string(oi + 1) : src.id)) : src.name;

            for (const AmfVolumeData& vdata : src.volumes) {
                if (vdata.indices.empty() || (vdata.indices.size() % 3u) != 0u) continue;
                TriangleMesh tmesh;
                stl_file& stl = tmesh.stl;
                stl.error = 0;
                stl.stats.type = inmemory;
                stl.stats.number_of_facets    = static_cast<int>(vdata.indices.size() / 3u);
                stl.stats.original_num_facets = stl.stats.number_of_facets;
                stl_allocate(&stl);

                for (std::size_t ti = 0; ti < vdata.indices.size(); ti += 3u) {
                    stl_facet& f = stl.facet_start[ti / 3u];
                    f = stl_facet{};
                    for (std::size_t k = 0; k < 3u; ++k) {
                        const int vidx = vdata.indices[ti + k];
                        if (vidx < 0 || static_cast<std::size_t>(vidx) >= n_verts) {
                            fail("AMF <triangle> references out-of-bounds vertex index " + std::to_string(vidx) +
                                 " (vertex count = " + std::to_string(n_verts) + ").");
                            return false;
                        }
                        const std::size_t base = static_cast<std::size_t>(vidx) * 3u;
                        f.vertex[k].x = src.vertices[base + 0];
                        f.vertex[k].y = src.vertices[base + 1];
                        f.vertex[k].z = src.vertices[base + 2];
                    }
                }
                stl_get_size(&stl);
                ModelVolume* mvol = mobj->add_volume(tmesh);
                mvol->name = vdata.name.empty() ? mobj->name : vdata.name;
                if (!vdata.material_id.empty()) {
                    mvol->material_id(vdata.material_id);
                }
            }

            if (mobj->volumes.empty()) {
                model_.delete_object(model_.objects.size() - 1u);
            } else if (!src.id.empty()) {
                obj_by_id[src.id] = mobj;
            }
        }

        // Apply <constellation><instance> placements if present
        if (!constellation_instances_.empty()) {
            for (const AmfInstanceSpec& inst : constellation_instances_) {
                auto it = obj_by_id.find(inst.object_id);
                if (it == obj_by_id.end() || it->second == nullptr) {
                    ctx_.reportDiagnostic(
                        IODiagnosticSeverity::Warning,
                        IODiagnosticCode::CorruptOrEmptyGeometry,
                        "AMF <constellation> references undefined objectid='" + inst.object_id + "'.");
                    continue;
                }
                TransformationMatrix trafo = TransformationMatrix::mat_scale(inst.scale);
                if (inst.rx_deg != 0.0) {
                    trafo.applyLeft(TransformationMatrix::mat_rotation(inst.rx_deg * kDegToRad, Axis::X));
                }
                if (inst.ry_deg != 0.0) {
                    trafo.applyLeft(TransformationMatrix::mat_rotation(inst.ry_deg * kDegToRad, Axis::Y));
                }
                if (inst.rz_deg != 0.0) {
                    trafo.applyLeft(TransformationMatrix::mat_rotation(inst.rz_deg * kDegToRad, Axis::Z));
                }
                trafo.applyLeft(TransformationMatrix::mat_translation(
                    inst.dx * unit_scale_mm_,
                    inst.dy * unit_scale_mm_,
                    inst.dz * unit_scale_mm_));

                ModelInstance* mi = it->second->add_instance();
                mi->rotation        = 0.0;
                mi->scaling_factor  = 1.0;
                mi->offset          = Pointf(0.0, 0.0);
                mi->additional_trafo = trafo;
            }
        }

        if (degenerate_count_ > 0u) {
            ctx_.reportDiagnostic(
                IODiagnosticSeverity::Warning,
                IODiagnosticCode::DegenerateTriangles,
                "Skipped " + std::to_string(degenerate_count_) + " degenerate AMF triangle(s).");
        }

        return !model_.objects.empty();
    }

private:
    enum class Node {
        Unknown, Amf, Metadata, Material, Object, Mesh,
        Vertices, Vertex, Coordinates, CoordX, CoordY, CoordZ,
        Volume, Triangle, V1, V2, V3,
        Constellation, Instance, DeltaX, DeltaY, DeltaZ, Rx, Ry, Rz, Scale,
        Color
    };

    static const char* getAttr(const char** atts, const char* key) noexcept {
        if (!atts) return nullptr;
        for (std::size_t i = 0; atts[i] != nullptr && atts[i + 1] != nullptr; i += 2) {
            if (std::strcmp(atts[i], key) == 0) return atts[i + 1];
        }
        return nullptr;
    }

    void fail(std::string msg) {
        if (error_.empty()) {
            error_ = "AMF line " + std::to_string(XML_GetCurrentLineNumber(parser_)) + ": " + std::move(msg);
        }
        XML_StopParser(parser_, XML_FALSE);
    }

    void handleStart(const char* name, const char** atts) {
        if (ctx_.isCancelled()) {
            XML_StopParser(parser_, XML_FALSE);
            return;
        }

        Node next = Node::Unknown;
        const std::size_t depth = path_.size();

        if (depth == 0u) {
            if (std::strcmp(name, "amf") != 0) {
                fail("Root XML element must be <amf>, got <" + std::string(name) + ">.");
                return;
            }
            next = Node::Amf;
            const char* unit_attr = getAttr(atts, "unit");
            if (unit_attr && unit_attr[0] != '\0') {
                double sc = 1.0;
                if (!unitNameToMmScale(unit_attr, sc)) {
                    fail(std::string("Unsupported AMF unit attribute '") + unit_attr + "'.");
                    return;
                }
                unit_scale_mm_ = sc;
                ctx_.detected_input_unit = unit_attr;
            } else {
                unit_scale_mm_ = 1.0;
                ctx_.detected_input_unit = "millimeter";
                ctx_.reportDiagnostic(
                    IODiagnosticSeverity::Info,
                    IODiagnosticCode::UnitAssumedMillimeter,
                    "AMF root element omitted 'unit' attribute; defaulting to millimeter per ISO/ASTM 52915.");
            }
        } else {
            const Node parent = path_.back();
            if (std::strcmp(name, "metadata") == 0) {
                const char* t = getAttr(atts, "type");
                meta_type_ = t ? t : "";
                text_buf_.clear();
                next = Node::Metadata;
            } else if (std::strcmp(name, "color") == 0) {
                ctx_.source_had_materials = true;
                next = Node::Color;
            } else if (parent == Node::Amf) {
                if (std::strcmp(name, "object") == 0) {
                    const char* id = getAttr(atts, "id");
                    parsed_objects_.emplace_back();
                    parsed_objects_.back().id = id ? id : std::to_string(parsed_objects_.size());
                    next = Node::Object;
                } else if (std::strcmp(name, "material") == 0) {
                    ctx_.source_had_materials = true;
                    const char* id = getAttr(atts, "id");
                    cur_material_ = model_.add_material((id && id[0] != '\0') ? id : "_");
                    next = Node::Material;
                } else if (std::strcmp(name, "constellation") == 0) {
                    next = Node::Constellation;
                }
            } else if (parent == Node::Object && std::strcmp(name, "mesh") == 0) {
                next = Node::Mesh;
            } else if (parent == Node::Mesh) {
                if (std::strcmp(name, "vertices") == 0) {
                    next = Node::Vertices;
                } else if (std::strcmp(name, "volume") == 0 && !parsed_objects_.empty()) {
                    parsed_objects_.back().volumes.emplace_back();
                    const char* mid = getAttr(atts, "materialid");
                    if (mid && mid[0] != '\0') {
                        parsed_objects_.back().volumes.back().material_id = mid;
                        ctx_.source_had_materials = true;
                    }
                    next = Node::Volume;
                }
            } else if (parent == Node::Vertices && std::strcmp(name, "vertex") == 0) {
                vx_str_.clear(); vy_str_.clear(); vz_str_.clear();
                next = Node::Vertex;
            } else if (parent == Node::Vertex && std::strcmp(name, "coordinates") == 0) {
                next = Node::Coordinates;
            } else if (parent == Node::Coordinates) {
                if (std::strcmp(name, "x") == 0)      { vx_str_.clear(); next = Node::CoordX; }
                else if (std::strcmp(name, "y") == 0) { vy_str_.clear(); next = Node::CoordY; }
                else if (std::strcmp(name, "z") == 0) { vz_str_.clear(); next = Node::CoordZ; }
            } else if (parent == Node::Volume && std::strcmp(name, "triangle") == 0) {
                v1_str_.clear(); v2_str_.clear(); v3_str_.clear();
                next = Node::Triangle;
            } else if (parent == Node::Triangle) {
                if (std::strcmp(name, "v1") == 0)      { v1_str_.clear(); next = Node::V1; }
                else if (std::strcmp(name, "v2") == 0) { v2_str_.clear(); next = Node::V2; }
                else if (std::strcmp(name, "v3") == 0) { v3_str_.clear(); next = Node::V3; }
            } else if (parent == Node::Constellation && std::strcmp(name, "instance") == 0) {
                const char* oid = getAttr(atts, "objectid");
                if (!oid || oid[0] == '\0') {
                    fail("<instance> inside <constellation> is missing required 'objectid' attribute.");
                    return;
                }
                constellation_instances_.emplace_back();
                constellation_instances_.back().object_id = oid;
                next = Node::Instance;
            } else if (parent == Node::Instance) {
                text_buf_.clear();
                if (std::strcmp(name, "deltax") == 0)      next = Node::DeltaX;
                else if (std::strcmp(name, "deltay") == 0) next = Node::DeltaY;
                else if (std::strcmp(name, "deltaz") == 0) next = Node::DeltaZ;
                else if (std::strcmp(name, "rx") == 0)     next = Node::Rx;
                else if (std::strcmp(name, "ry") == 0)     next = Node::Ry;
                else if (std::strcmp(name, "rz") == 0)     next = Node::Rz;
                else if (std::strcmp(name, "scale") == 0)  next = Node::Scale;
            }
        }
        path_.push_back(next);
    }

    void handleChars(const XML_Char* s, int len) {
        if (path_.empty() || len <= 0) return;
        const std::size_t n = static_cast<std::size_t>(len);
        switch (path_.back()) {
            case Node::CoordX: vx_str_.append(s, n); break;
            case Node::CoordY: vy_str_.append(s, n); break;
            case Node::CoordZ: vz_str_.append(s, n); break;
            case Node::V1:     v1_str_.append(s, n); break;
            case Node::V2:     v2_str_.append(s, n); break;
            case Node::V3:     v3_str_.append(s, n); break;
            case Node::Metadata:
            case Node::DeltaX:
            case Node::DeltaY:
            case Node::DeltaZ:
            case Node::Rx:
            case Node::Ry:
            case Node::Rz:
            case Node::Scale:
                text_buf_.append(s, n);
                break;
            default:
                break;
        }
    }

    void handleEnd(const char* /*name*/) {
        if (path_.empty()) return;
        const Node cur = path_.back();
        path_.pop_back();
        const Node parent = path_.empty() ? Node::Unknown : path_.back();

        switch (cur) {
            case Node::Vertex: {
                if (parsed_objects_.empty()) break;
                double x = 0.0, y = 0.0, z = 0.0;
                if (!parseDoubleInvariant(vx_str_, x) ||
                    !parseDoubleInvariant(vy_str_, y) ||
                    !parseDoubleInvariant(vz_str_, z)) {
                    fail("Invalid or non-finite <vertex> coordinate values.");
                    return;
                }
                const float fx = static_cast<float>(x * unit_scale_mm_);
                const float fy = static_cast<float>(y * unit_scale_mm_);
                const float fz = static_cast<float>(z * unit_scale_mm_);
                if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) {
                    fail("Scaled AMF vertex coordinate overflowed float32.");
                    return;
                }
                auto& verts = parsed_objects_.back().vertices;
                verts.push_back(fx);
                verts.push_back(fy);
                verts.push_back(fz);
                break;
            }
            case Node::Triangle: {
                if (parsed_objects_.empty() || parsed_objects_.back().volumes.empty()) break;
                int i1 = -1, i2 = -1, i3 = -1;
                if (!parseIntInvariant(v1_str_, i1) ||
                    !parseIntInvariant(v2_str_, i2) ||
                    !parseIntInvariant(v3_str_, i3)) {
                    fail("Invalid integer vertex index in AMF <triangle>.");
                    return;
                }
                const std::size_t n_verts = parsed_objects_.back().vertices.size() / 3u;
                if (i1 < 0 || i2 < 0 || i3 < 0 ||
                    static_cast<std::size_t>(i1) >= n_verts ||
                    static_cast<std::size_t>(i2) >= n_verts ||
                    static_cast<std::size_t>(i3) >= n_verts) {
                    fail("AMF <triangle> vertex index (" + std::to_string(i1) + ", " +
                         std::to_string(i2) + ", " + std::to_string(i3) +
                         ") exceeds object vertex count (" + std::to_string(n_verts) + ").");
                    return;
                }
                if (i1 == i2 || i2 == i3 || i3 == i1) {
                    ++degenerate_count_;
                    break;
                }
                auto& idx = parsed_objects_.back().volumes.back().indices;
                idx.push_back(i1);
                idx.push_back(i2);
                idx.push_back(i3);
                break;
            }
            case Node::Metadata: {
                if (parent == Node::Object && !parsed_objects_.empty() && meta_type_ == "name") {
                    parsed_objects_.back().name = text_buf_;
                } else if (parent == Node::Volume && !parsed_objects_.empty() &&
                           !parsed_objects_.back().volumes.empty() && meta_type_ == "name") {
                    parsed_objects_.back().volumes.back().name = text_buf_;
                } else if (parent == Node::Material && cur_material_ != nullptr && !meta_type_.empty()) {
                    cur_material_->attributes[meta_type_] = text_buf_;
                    ctx_.source_had_materials = true;
                } else if (parent == Node::Amf && !meta_type_.empty()) {
                    model_.metadata[meta_type_] = text_buf_;
                    if (meta_type_ != "cad") ctx_.source_had_custom_metadata = true;
                } else if (!meta_type_.empty() && meta_type_ != "name") {
                    ctx_.source_had_custom_metadata = true;
                }
                meta_type_.clear();
                text_buf_.clear();
                break;
            }
            case Node::Material:
                cur_material_ = nullptr;
                break;
            case Node::DeltaX:
            case Node::DeltaY:
            case Node::DeltaZ:
            case Node::Rx:
            case Node::Ry:
            case Node::Rz:
            case Node::Scale: {
                if (constellation_instances_.empty()) break;
                double val = 0.0;
                if (!parseDoubleInvariant(text_buf_, val)) {
                    fail("Invalid numeric transform value in AMF <instance>.");
                    return;
                }
                auto& inst = constellation_instances_.back();
                if (cur == Node::DeltaX)      inst.dx = val;
                else if (cur == Node::DeltaY) inst.dy = val;
                else if (cur == Node::DeltaZ) inst.dz = val;
                else if (cur == Node::Rx)     inst.rx_deg = val;
                else if (cur == Node::Ry)     inst.ry_deg = val;
                else if (cur == Node::Rz)     inst.rz_deg = val;
                else if (cur == Node::Scale) {
                    if (val <= 0.0) {
                        fail("AMF <instance><scale> must be > 0.");
                        return;
                    }
                    inst.scale = val;
                }
                text_buf_.clear();
                break;
            }
            default:
                break;
        }
    }

    XML_Parser                   parser_;
    Model&                       model_;
    MeshIOContext&               ctx_;
    std::vector<Node>            path_;
    double                       unit_scale_mm_    = 1.0;
    ModelMaterial*               cur_material_     = nullptr;
    std::string                  meta_type_;
    std::string                  text_buf_;
    std::string                  vx_str_, vy_str_, vz_str_;
    std::string                  v1_str_, v2_str_, v3_str_;
    std::vector<AmfObjectData>   parsed_objects_;
    std::vector<AmfInstanceSpec> constellation_instances_;
    uint32_t                     degenerate_count_ = 0u;
    std::string                  error_;
};

bool parseAmfFromZip(const std::string& utf8_path, Model& out_model, MeshIOContext& ctx) {
    ZipReaderGuard zip;
    try {
        zip.is_open = open_zip_reader(&zip.archive, utf8_path);
    } catch (const std::exception& e) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             std::string("Failed to open compressed AMF archive: ") + e.what());
        return false;
    }
    if (!zip.is_open) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Unable to open compressed AMF archive: '" + utf8_path + "'.");
        return false;
    }

    const ZipSecurityLimits& lim = ctx.zipLimits();
    const mz_uint num_entries = mz_zip_reader_get_num_files(&zip.archive);
    if (num_entries > lim.max_archive_entries) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::ZipLimitExceeded,
                             "Compressed AMF archive entry count (" + std::to_string(num_entries) +
                             ") exceeds security limit (" + std::to_string(lim.max_archive_entries) + ").");
        return false;
    }

    int target_idx = -1;
    mz_zip_archive_file_stat target_stat{};
    for (mz_uint i = 0; i < num_entries; ++i) {
        mz_zip_archive_file_stat st{};
        if (!mz_zip_reader_file_stat(&zip.archive, i, &st)) continue;
        std::string ename = st.m_filename;
        std::transform(ename.begin(), ename.end(), ename.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (ename.size() >= 4 && ename.substr(ename.size() - 4) == ".amf") {
            target_idx  = static_cast<int>(i);
            target_stat = st;
            break;
        }
    }

    if (target_idx < 0 || target_stat.m_uncomp_size == 0) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Compressed AMF archive does not contain a non-empty .amf XML entry.");
        return false;
    }

    if (target_stat.m_uncomp_size > lim.max_uncompressed_bytes) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::ZipLimitExceeded,
                             "Compressed AMF uncompressed size (" + std::to_string(target_stat.m_uncomp_size) +
                             " bytes) exceeds maximum allowed limit.");
        return false;
    }
    if (target_stat.m_uncomp_size > lim.ratio_check_threshold && target_stat.m_comp_size > 0) {
        const double ratio = static_cast<double>(target_stat.m_uncomp_size) /
                             static_cast<double>(target_stat.m_comp_size);
        if (ratio > lim.max_compression_ratio) {
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::ZipLimitExceeded,
                                 "Compressed AMF rejected by zip-bomb compression ratio guard.");
            return false;
        }
    }

    UniqueExpatParser parser(XML_ParserCreate(nullptr));
    if (!parser) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Failed to allocate Expat XML parser for AMF.");
        return false;
    }

    AmfSaxParser sax(parser.get(), out_model, ctx);
    XML_SetUserData(parser.get(), &sax);
    XML_SetElementHandler(parser.get(), AmfSaxParser::onStart, AmfSaxParser::onEnd);
    XML_SetCharacterDataHandler(parser.get(), AmfSaxParser::onChars);

    struct StreamState {
        XML_Parser      parser;
        AmfSaxParser*   sax;
        MeshIOContext*  ctx;
        uint64_t        expected_total;
        uint64_t        streamed_bytes;
        uint64_t        max_bytes;
        std::string     xml_err;
    } state{parser.get(), &sax, &ctx, target_stat.m_uncomp_size, 0ull, lim.max_uncompressed_bytes, {}};

    const mz_bool ok = mz_zip_reader_extract_to_callback(
        &zip.archive,
        static_cast<mz_uint>(target_idx),
        [](void* opaque, mz_uint64 /*ofs*/, const void* buf, std::size_t n) -> std::size_t {
            auto* st = static_cast<StreamState*>(opaque);
            if (st->ctx->isCancelled()) return 0;
            st->streamed_bytes += static_cast<uint64_t>(n);
            if (st->streamed_bytes > st->max_bytes) {
                st->xml_err = "Compressed AMF stream exceeded maximum uncompressed byte cap.";
                return 0;
            }
            const int is_final = (st->streamed_bytes >= st->expected_total) ? 1 : 0;
            if (XML_Parse(st->parser, static_cast<const char*>(buf), static_cast<int>(n), is_final) == XML_STATUS_ERROR) {
                if (st->sax->hasError()) {
                    st->xml_err = st->sax->error();
                } else {
                    st->xml_err = std::string("AMF XML error at line ") +
                                  std::to_string(XML_GetCurrentLineNumber(st->parser)) + ": " +
                                  XML_ErrorString(XML_GetErrorCode(st->parser));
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
            : (sax.hasError() ? sax.error() : "Failed extracting compressed AMF XML stream.");
        const auto code = err.find("cap") != std::string::npos
            ? IODiagnosticCode::ZipLimitExceeded
            : IODiagnosticCode::CorruptOrEmptyGeometry;
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, code, err);
        return false;
    }

    if (!sax.finalize()) {
        if (!ctx.isCancelled()) {
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                                 sax.hasError() ? sax.error() : "AMF document produced 0 valid meshes.");
        }
        return false;
    }
    return true;
}

bool serializeAmfXmlToStream(const Model& model, std::ostream& out, MeshIOContext& ctx) {
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        << "<amf unit=\"millimeter\">\n"
        << "  <metadata type=\"cad\">MarcSLM</metadata>\n";

    for (const auto& kv : model.metadata) {
        if (kv.first == "cad") continue;
        out << "  <metadata type=\"" << xmlEscape(kv.first) << "\">"
            << xmlEscape(kv.second) << "</metadata>\n";
    }

    for (const auto& mat : model.materials) {
        if (mat.first.empty() || mat.first == "0" || mat.second == nullptr) continue;
        out << "  <material id=\"" << xmlEscape(mat.first) << "\">\n";
        for (const auto& attr : mat.second->attributes) {
            out << "    <metadata type=\"" << xmlEscape(attr.first) << "\">"
                << xmlEscape(attr.second) << "</metadata>\n";
        }
        out << "  </material>\n";
    }

    std::size_t emitted_objects = 0u;
    for (std::size_t oi = 0; oi < model.objects.size(); ++oi) {
        const ModelObject* obj = model.objects[oi];
        if (!obj) continue;

        auto emit_single_object = [&](const std::string& obj_name, const TriangleMesh& mesh) -> bool {
            if (mesh.facets_count() == 0) return true;
            std::vector<Pointf3> verts;
            std::vector<Point3> tris;
            extractIndexedMeshFast(mesh, verts, tris);
            if (verts.empty() || tris.empty()) return false;

            const std::size_t amf_obj_id = ++emitted_objects;
            out << "  <object id=\"" << amf_obj_id << "\">\n";
            if (!obj_name.empty()) {
                out << "    <metadata type=\"name\">" << xmlEscape(obj_name) << "</metadata>\n";
            }
            out << "    <mesh>\n      <vertices>\n";
            for (std::size_t v = 0; v < verts.size(); ++v) {
                if ((v & 0x3FFFu) == 0u && ctx.isCancelled()) return false;
                out << "        <vertex><coordinates><x>"
                    << formatFloatInvariant(static_cast<float>(verts[v].x)) << "</x><y>"
                    << formatFloatInvariant(static_cast<float>(verts[v].y)) << "</y><z>"
                    << formatFloatInvariant(static_cast<float>(verts[v].z)) << "</z></coordinates></vertex>\n";
            }
            out << "      </vertices>\n      <volume>\n";
            for (std::size_t f = 0; f < tris.size(); ++f) {
                if ((f & 0x3FFFu) == 0u && ctx.isCancelled()) return false;
                const Point3& tri = tris[f];
                out << "        <triangle><v1>" << tri.x
                    << "</v1><v2>" << tri.y
                    << "</v2><v3>" << tri.z << "</v3></triangle>\n";
            }
            out << "      </volume>\n    </mesh>\n  </object>\n";
            return true;
        };

        const std::string base_name = obj->name.empty() ? ("Object_" + std::to_string(oi + 1)) : obj->name;
        if (!obj->instances.empty()) {
            for (std::size_t ii = 0; ii < obj->instances.size(); ++ii) {
                const ModelInstance* inst = obj->instances[ii];
                if (!inst) continue;
                const TransformationMatrix trafo = inst->get_trafo_matrix(false);
                TriangleMesh m;
                for (const ModelVolume* vol : obj->volumes) {
                    if (!vol || vol->modifier || vol->is_support_mesh()) continue;
                    TriangleMesh vm = vol->get_transformed_mesh(trafo);
                    if (trafo.determinante() < 0.0) vm.reverse_normals();
                    m.merge(vm);
                }
                const std::string iname = obj->instances.size() > 1
                    ? (base_name + "_" + std::to_string(ii + 1))
                    : base_name;
                if (!emit_single_object(iname, std::move(m))) return false;
            }
        } else {
            if (!emit_single_object(base_name, obj->raw_mesh())) return false;
        }
    }

    if (emitted_objects == 0u) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Cannot write AMF: model has 0 printable triangles.");
        return false;
    }

    out << "</amf>\n";
    return out.good();
}

} // namespace

// =============================================================================
// Low-Level AMF Codec Entry Points
// =============================================================================
bool readAmfModel(const std::string& utf8_path, Model& out_model, MeshIOContext& ctx) {
    // Check if ZIP-compressed AMF (PK\x03\x04)
    {
        boost::nowide::ifstream probe(utf8_path, std::ios::in | std::ios::binary);
        if (!probe.is_open()) {
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                                 "Cannot open AMF file: '" + utf8_path + "'.");
            return false;
        }
        char magic[4] = {};
        probe.read(magic, 4);
        if (probe.gcount() >= 4 &&
            magic[0] == 'P' && magic[1] == 'K' &&
            static_cast<uint8_t>(magic[2]) == 0x03u &&
            static_cast<uint8_t>(magic[3]) == 0x04u) {
            probe.close();
            return parseAmfFromZip(utf8_path, out_model, ctx);
        }
    }

    boost::nowide::ifstream fin(utf8_path, std::ios::in | std::ios::binary);
    if (!fin.is_open()) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Cannot open XML AMF file: '" + utf8_path + "'.");
        return false;
    }

    UniqueExpatParser parser(XML_ParserCreate(nullptr));
    if (!parser) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Failed to allocate Expat XML parser for AMF.");
        return false;
    }

    AmfSaxParser sax(parser.get(), out_model, ctx);
    XML_SetUserData(parser.get(), &sax);
    XML_SetElementHandler(parser.get(), AmfSaxParser::onStart, AmfSaxParser::onEnd);
    XML_SetCharacterDataHandler(parser.get(), AmfSaxParser::onChars);

    char buff[16384];
    while (fin.good()) {
        if (ctx.isCancelled()) return false;
        fin.read(buff, sizeof(buff));
        const std::streamsize n = fin.gcount();
        if (fin.bad()) {
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                                 "I/O read error while streaming AMF file: '" + utf8_path + "'.");
            return false;
        }
        const int is_final = fin.eof() ? 1 : 0;
        if (XML_Parse(parser.get(), buff, static_cast<int>(n), is_final) == XML_STATUS_ERROR) {
            if (ctx.isCancelled()) return false;
            const std::string err = sax.hasError()
                ? sax.error()
                : (std::string("AMF XML parse error at line ") +
                   std::to_string(XML_GetCurrentLineNumber(parser.get())) + ": " +
                   XML_ErrorString(XML_GetErrorCode(parser.get())));
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry, err);
            return false;
        }
        if (is_final) break;
    }

    if (!sax.finalize()) {
        if (!ctx.isCancelled()) {
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                                 sax.hasError() ? sax.error() : "AMF document contains 0 valid triangles.");
        }
        return false;
    }
    return true;
}

bool writeAmfModel(const Model& model,
                   const std::string& temp_utf8_path,
                   bool compressed,
                   MeshIOContext& ctx) {
    if (!compressed) {
        boost::nowide::ofstream out(temp_utf8_path, std::ios::out | std::ios::trunc | std::ios::binary);
        if (!out.is_open()) {
            ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::PermissionDenied,
                                 "Unable to open output AMF file: '" + temp_utf8_path + "'.");
            return false;
        }
        if (!serializeAmfXmlToStream(model, out, ctx)) return false;
        out.flush();
        return out.good();
    }

    // Compressed ZIP-wrapped AMF export (zero temp files on disk beyond AtomicFileWriter's target)
    std::ostringstream xml_stream;
    if (!serializeAmfXmlToStream(model, xml_stream, ctx) || ctx.isCancelled()) {
        return false;
    }
    const std::string xml_data = xml_stream.str();

    ZipWriterGuard zip;
    zip.is_open = open_zip_writer(&zip.archive, temp_utf8_path);
    if (!zip.is_open) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::PermissionDenied,
                             "Unable to create compressed AMF archive: '" + temp_utf8_path + "'.");
        return false;
    }

    if (!mz_zip_writer_add_mem(&zip.archive, "model.amf", xml_data.data(), xml_data.size(), MZ_DEFAULT_COMPRESSION) ||
        !mz_zip_writer_finalize_archive(&zip.archive)) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Failed compressing AMF XML stream into ZIP archive.");
        return false;
    }
    return true;
}

// =============================================================================
// Legacy Slic3r::IO::AMF Wrappers
// =============================================================================
bool AMF::read(std::string input_file, TriangleMesh* mesh) {
    if (!mesh) return false;
    MeshIOContext ctx;
    MeshLoadOptions opts;
    opts.format = MeshFormat::AMF;
    if (!MeshCodecRegistry::readTriangleMesh(input_file, opts, *mesh, ctx)) {
        throw std::runtime_error(ctx.lastError().empty() ? "Error while reading AMF file" : ctx.lastError());
    }
    return true;
}

bool AMF::read(std::string input_file, Model* model) {
    if (!model) return false;
    MeshIOContext ctx;
    MeshLoadOptions opts;
    opts.format = MeshFormat::AMF;
    if (!MeshCodecRegistry::readModel(input_file, opts, *model, ctx)) {
        throw std::runtime_error(ctx.lastError().empty() ? "Error while reading AMF file" : ctx.lastError());
    }
    return true;
}

bool AMF::write(const Model& model, std::string output_file) {
    MeshIOContext ctx;
    MeshSaveOptions opts;
    opts.format = MeshFormat::AMF;
    uint64_t bytes = 0;
    std::string resolved;
    return MeshCodecRegistry::writeModel(model, output_file, opts, bytes, resolved, ctx);
}

bool AMF::write(const TriangleMesh& mesh, std::string output_file) {
    MeshIOContext ctx;
    MeshSaveOptions opts;
    opts.format = MeshFormat::AMF;
    uint64_t bytes = 0;
    std::string resolved;
    return MeshCodecRegistry::writeTriangleMesh(mesh, output_file, opts, bytes, resolved, ctx);
}

} } // namespace Slic3r::IO
