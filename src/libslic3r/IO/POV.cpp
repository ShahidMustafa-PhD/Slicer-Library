#include "../IO.hpp"
#include "MeshIO.hpp"
#include "../TransformationMatrix.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <boost/nowide/fstream.hpp>

namespace Slic3r { namespace IO {

namespace {

constexpr double kPovDegToRad = 3.14159265358979323846 / 180.0;

enum class PovTokKind {
    Eof,
    Ident,      // mesh, mesh2, #declare, etc.
    Number,     // floating-point / integer literal
    String,     // "..."
    LBrace,     // {
    RBrace,     // }
    LAngle,     // <
    RAngle,     // >
    Comma,      // ,
    Equals,     // =
    Semicolon,  // ;
    Other
};

struct PovToken {
    PovTokKind  kind = PovTokKind::Eof;
    std::string text;
    uint32_t    line = 1u;
};

class PovLexer {
public:
    explicit PovLexer(std::string src) : src_(std::move(src)) {
        if (src_.size() >= 3 &&
            static_cast<uint8_t>(src_[0]) == 0xEFu &&
            static_cast<uint8_t>(src_[1]) == 0xBBu &&
            static_cast<uint8_t>(src_[2]) == 0xBFu) {
            pos_ = 3u;
        }
    }

    const PovToken& peek() {
        if (!has_lookahead_) {
            lookahead_     = nextInternal();
            has_lookahead_ = true;
        }
        return lookahead_;
    }

    PovToken consume() {
        if (has_lookahead_) {
            has_lookahead_ = false;
            return std::move(lookahead_);
        }
        return nextInternal();
    }

    bool hasError() const noexcept { return !err_.empty(); }
    const std::string& error() const noexcept { return err_; }

private:
    PovToken nextInternal() {
        while (pos_ < src_.size()) {
            const char c = src_[pos_];
            if (c == '\n') {
                ++line_;
                ++pos_;
                continue;
            }
            if (std::isspace(static_cast<unsigned char>(c))) {
                ++pos_;
                continue;
            }
            if (c == '/' && pos_ + 1 < src_.size() && src_[pos_ + 1] == '/') {
                pos_ += 2;
                while (pos_ < src_.size() && src_[pos_] != '\n') ++pos_;
                continue;
            }
            if (c == '/' && pos_ + 1 < src_.size() && src_[pos_ + 1] == '*') {
                const uint32_t start_line = line_;
                pos_ += 2;
                bool closed = false;
                while (pos_ + 1 < src_.size()) {
                    if (src_[pos_] == '\n') ++line_;
                    if (src_[pos_] == '*' && src_[pos_ + 1] == '/') {
                        pos_ += 2;
                        closed = true;
                        break;
                    }
                    ++pos_;
                }
                if (!closed) {
                    err_ = "Unterminated /* ... */ block comment starting at line " + std::to_string(start_line) + ".";
                    pos_ = src_.size();
                    return PovToken{PovTokKind::Eof, {}, line_};
                }
                continue;
            }
            break;
        }

        if (pos_ >= src_.size()) {
            return PovToken{PovTokKind::Eof, {}, line_};
        }

        const uint32_t tok_line = line_;
        const char c = src_[pos_];

        switch (c) {
            case '{': ++pos_; return PovToken{PovTokKind::LBrace, "{", tok_line};
            case '}': ++pos_; return PovToken{PovTokKind::RBrace, "}", tok_line};
            case '<': ++pos_; return PovToken{PovTokKind::LAngle, "<", tok_line};
            case '>': ++pos_; return PovToken{PovTokKind::RAngle, ">", tok_line};
            case ',': ++pos_; return PovToken{PovTokKind::Comma,  ",", tok_line};
            case '=': ++pos_; return PovToken{PovTokKind::Equals, "=", tok_line};
            case ';': ++pos_; return PovToken{PovTokKind::Semicolon, ";", tok_line};
            case '"': {
                ++pos_;
                std::string s;
                while (pos_ < src_.size() && src_[pos_] != '"') {
                    if (src_[pos_] == '\n') ++line_;
                    if (src_[pos_] == '\\' && pos_ + 1 < src_.size()) ++pos_;
                    s.push_back(src_[pos_++]);
                }
                if (pos_ >= src_.size()) {
                    err_ = "Unterminated string literal at line " + std::to_string(tok_line) + ".";
                    return PovToken{PovTokKind::Eof, {}, line_};
                }
                ++pos_;
                return PovToken{PovTokKind::String, std::move(s), tok_line};
            }
            default:
                break;
        }

        // Number literal: [+-]?(\d+(\.\d*)?|\.\d+)([eE][+-]?\d+)?
        const bool starts_num =
            std::isdigit(static_cast<unsigned char>(c)) ||
            ((c == '+' || c == '-' || c == '.') && pos_ + 1 < src_.size() &&
             (std::isdigit(static_cast<unsigned char>(src_[pos_ + 1])) ||
              ((c == '+' || c == '-') && src_[pos_ + 1] == '.' &&
               pos_ + 2 < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_ + 2])))));

        if (starts_num) {
            const std::size_t start = pos_;
            if (src_[pos_] == '+' || src_[pos_] == '-') ++pos_;
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
            if (pos_ < src_.size() && src_[pos_] == '.') {
                ++pos_;
                while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
            }
            if (pos_ < src_.size() && (src_[pos_] == 'e' || src_[pos_] == 'E')) {
                const std::size_t exp_pos = pos_++;
                if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) ++pos_;
                std::size_t digits = 0;
                while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                    ++pos_;
                    ++digits;
                }
                if (digits == 0) pos_ = exp_pos;
            }
            return PovToken{PovTokKind::Number, src_.substr(start, pos_ - start), tok_line};
        }

        // Identifier or directive (#declare, #local, #version, mesh2, ...)
        if (c == '#' || std::isalpha(static_cast<unsigned char>(c)) || c == '_') {
            const std::size_t start = pos_++;
            while (pos_ < src_.size() &&
                   (std::isalnum(static_cast<unsigned char>(src_[pos_])) || src_[pos_] == '_')) {
                ++pos_;
            }
            return PovToken{PovTokKind::Ident, src_.substr(start, pos_ - start), tok_line};
        }

        ++pos_;
        return PovToken{PovTokKind::Other, std::string(1, c), tok_line};
    }

    std::string src_;
    std::size_t pos_           = 0u;
    uint32_t    line_          = 1u;
    bool        has_lookahead_ = false;
    PovToken    lookahead_;
    std::string err_;
};

struct RawPovMesh {
    std::string        name;
    std::vector<Pointf3> vertices;
    std::vector<Point3>  faces;
};

bool isUnsupportedPovCsgKeyword(const std::string& kw) {
    static const std::unordered_set<std::string> kUnsupported = {
        "sphere", "box", "cylinder", "cone", "torus", "plane",
        "prism", "lathe", "isosurface", "blob", "sor", "text",
        "height_field", "superellipsoid", "julia_fractal", "ovus",
        "bicubic_patch", "disc", "polygon", "quadric", "quartic", "poly",
        "difference", "intersection", "#macro", "#while", "#for"
    };
    return kUnsupported.find(kw) != kUnsupported.end();
}

bool isIgnoredPovCosmeticBlock(const std::string& kw) {
    static const std::unordered_set<std::string> kCosmetic = {
        "texture", "pigment", "finish", "normal", "material", "interior",
        "interior_texture", "bounded_by", "clipped_by", "photons", " hollow"
    };
    return kCosmetic.find(kw) != kCosmetic.end();
}

bool isIgnoredPovSceneBlock(const std::string& kw) {
    static const std::unordered_set<std::string> kScene = {
        "camera", "light_source", "background", "global_settings",
        "sky_sphere", "fog", "rainbow", "default", "#default"
    };
    return kScene.find(kw) != kScene.end();
}

class PovMeshParser {
public:
    PovMeshParser(PovLexer& lex, PovAxisMode axis_mode, MeshIOContext& ctx)
        : lex_(lex), axis_mode_(axis_mode), ctx_(ctx) {}

    bool parseScene(Model& out_model, const std::string& stem_name) {
        RawPovMesh bare_triangles;
        bare_triangles.name = stem_name;

        while (lex_.peek().kind != PovTokKind::Eof) {
            if (ctx_.isCancelled() || lex_.hasError()) break;
            const PovToken& tok = lex_.peek();

            if (tok.kind == PovTokKind::Semicolon || tok.kind == PovTokKind::Comma) {
                lex_.consume();
                continue;
            }

            if (tok.kind != PovTokKind::Ident) {
                fail(tok.line, "Unexpected token '" + tok.text + "' at top level of POV file.");
                return false;
            }

            const std::string kw = tok.text;
            const uint32_t kw_line = tok.line;

            if (kw == "mesh2") {
                lex_.consume();
                RawPovMesh m;
                m.name = stem_name + "_" + std::to_string(++mesh_counter_);
                if (!parseMesh2Block(m)) return false;
                emitMeshToModel(out_model, std::move(m));
            } else if (kw == "mesh") {
                lex_.consume();
                RawPovMesh m;
                m.name = stem_name + "_" + std::to_string(++mesh_counter_);
                if (!parseMeshBlock(m)) return false;
                emitMeshToModel(out_model, std::move(m));
            } else if (kw == "triangle" || kw == "smooth_triangle") {
                // Backward compatibility with legacy bare `triangle { ... }` output from old IO::POV::write
                const bool smooth = (kw == "smooth_triangle");
                lex_.consume();
                if (!parseSingleTriangleInto(bare_triangles, smooth)) return false;
            } else if (kw == "#declare" || kw == "#local") {
                lex_.consume();
                if (!parseDeclare()) return false;
            } else if (kw == "object") {
                lex_.consume();
                if (!parseObjectInstance(out_model)) return false;
            } else if (kw == "union" || kw == "merge") {
                lex_.consume();
                if (!parseUnionBlock(out_model, stem_name)) return false;
            } else if (kw == "#version") {
                lex_.consume();
                if (lex_.peek().kind == PovTokKind::Number) lex_.consume();
                if (lex_.peek().kind == PovTokKind::Semicolon) lex_.consume();
            } else if (isIgnoredPovSceneBlock(kw)) {
                ctx_.source_had_scene_elements = true;
                lex_.consume();
                if (!skipBalancedBracesOrStatement()) return false;
            } else if (isUnsupportedPovCsgKeyword(kw)) {
                saw_unsupported_csg_ = true;
                last_csg_keyword_    = kw;
                last_csg_line_       = kw_line;
                ctx_.reportDiagnostic(
                    IODiagnosticSeverity::Warning,
                    IODiagnosticCode::PovUnsupportedConstruct,
                    "POV line " + std::to_string(kw_line) + ": procedural CSG/script construct '" + kw +
                    "' is not an explicit triangle mesh and cannot be tessellated.");
                lex_.consume();
                if (!skipBalancedBracesOrStatement()) return false;
            } else {
                // Unknown top-level directive/identifier
                ctx_.source_had_scene_elements = true;
                lex_.consume();
                if (!skipBalancedBracesOrStatement()) return false;
            }
        }

        if (lex_.hasError()) {
            ctx_.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry, lex_.error());
            return false;
        }
        if (ctx_.isCancelled()) return false;

        if (!bare_triangles.faces.empty()) {
            emitMeshToModel(out_model, std::move(bare_triangles));
        }

        if (out_model.objects.empty()) {
            if (saw_unsupported_csg_) {
                ctx_.reportDiagnostic(
                    IODiagnosticSeverity::Error,
                    IODiagnosticCode::PovUnsupportedConstruct,
                    "POV file relies on unsupported procedural CSG primitive '" + last_csg_keyword_ +
                    "' (at line " + std::to_string(last_csg_line_) +
                    ") and contains 0 explicit mesh/mesh2 triangles.");
            } else {
                ctx_.reportDiagnostic(
                    IODiagnosticSeverity::Error,
                    IODiagnosticCode::CorruptOrEmptyGeometry,
                    "POV file contains no explicit mesh or mesh2 triangle geometry.");
            }
            return false;
        }
        return true;
    }

private:
    void fail(uint32_t line, const std::string& msg) {
        ctx_.reportDiagnostic(
            IODiagnosticSeverity::Error,
            IODiagnosticCode::CorruptOrEmptyGeometry,
            "POV line " + std::to_string(line) + ": " + msg);
    }

    bool expect(PovTokKind kind, const char* desc) {
        const PovToken tok = lex_.consume();
        if (tok.kind != kind) {
            fail(tok.line, std::string("Expected ") + desc + ", got '" + tok.text + "'.");
            return false;
        }
        return true;
    }

    void consumeOptionalComma() {
        if (lex_.peek().kind == PovTokKind::Comma) lex_.consume();
    }

    bool parseNumber(double& out_val) {
        const PovToken tok = lex_.consume();
        if (tok.kind != PovTokKind::Number || !parseDoubleInvariant(tok.text, out_val)) {
            fail(tok.line, "Expected numeric literal, got '" + tok.text + "'.");
            return false;
        }
        return true;
    }

    // Parses `<x, y, z>` or scalar `s` (promoted to `<s, s, s>` as in POV-Ray SDL!)
    bool parseVec3OrScalar(Pointf3& out_v, bool allow_scalar = true) {
        if (lex_.peek().kind == PovTokKind::Number && allow_scalar) {
            double s = 0.0;
            if (!parseNumber(s)) return false;
            out_v = Pointf3(s, s, s);
            return true;
        }
        if (!expect(PovTokKind::LAngle, "'<'")) return false;
        double x = 0.0, y = 0.0, z = 0.0;
        if (!parseNumber(x)) return false;
        consumeOptionalComma();
        if (!parseNumber(y)) return false;
        consumeOptionalComma();
        if (!parseNumber(z)) return false;
        // Ignore optional 4th/5th color components if encountered inside skipped vectors
        while (lex_.peek().kind == PovTokKind::Comma) {
            lex_.consume();
            double extra = 0.0;
            if (!parseNumber(extra)) return false;
        }
        if (!expect(PovTokKind::RAngle, "'>'")) return false;
        out_v = Pointf3(x, y, z);
        return true;
    }

    bool skipBalancedBraces() {
        if (!expect(PovTokKind::LBrace, "'{'")) return false;
        int depth = 1;
        while (depth > 0 && lex_.peek().kind != PovTokKind::Eof) {
            const PovToken t = lex_.consume();
            if (t.kind == PovTokKind::LBrace) ++depth;
            else if (t.kind == PovTokKind::RBrace) --depth;
        }
        if (depth != 0) {
            fail(lex_.peek().line, "Unclosed '{' block in POV file.");
            return false;
        }
        return true;
    }

    bool skipBalancedBracesOrStatement() {
        if (lex_.peek().kind == PovTokKind::LBrace) {
            return skipBalancedBraces();
        }
        // Skip until ';' or next top-level block brace
        while (lex_.peek().kind != PovTokKind::Eof) {
            if (lex_.peek().kind == PovTokKind::Semicolon) {
                lex_.consume();
                return true;
            }
            if (lex_.peek().kind == PovTokKind::LBrace) {
                return skipBalancedBraces();
            }
            lex_.consume();
        }
        return true;
    }

    bool parseModifierOrSkip(TransformationMatrix& accum_trafo) {
        const PovToken tok = lex_.consume();
        if (tok.kind != PovTokKind::Ident) {
            fail(tok.line, "Expected modifier keyword inside mesh/object block, got '" + tok.text + "'.");
            return false;
        }
        const std::string& kw = tok.text;
        if (kw == "translate") {
            Pointf3 t;
            if (!parseVec3OrScalar(t, true)) return false;
            accum_trafo.applyLeft(TransformationMatrix::mat_translation(t.x, t.y, t.z));
            return true;
        }
        if (kw == "scale") {
            Pointf3 s;
            if (!parseVec3OrScalar(s, true)) return false;
            if (std::fabs(s.x) < 1.0e-12 || std::fabs(s.y) < 1.0e-12 || std::fabs(s.z) < 1.0e-12) {
                fail(tok.line, "Zero scale factor in POV scale modifier.");
                return false;
            }
            accum_trafo.applyLeft(TransformationMatrix::mat_scale(s.x, s.y, s.z));
            return true;
        }
        if (kw == "rotate") {
            Pointf3 r_deg;
            if (!parseVec3OrScalar(r_deg, false)) return false;
            // POV-Ray applies X rotation, then Y rotation, then Z rotation
            if (r_deg.x != 0.0) accum_trafo.applyLeft(TransformationMatrix::mat_rotation(r_deg.x * kPovDegToRad, Axis::X));
            if (r_deg.y != 0.0) accum_trafo.applyLeft(TransformationMatrix::mat_rotation(r_deg.y * kPovDegToRad, Axis::Y));
            if (r_deg.z != 0.0) accum_trafo.applyLeft(TransformationMatrix::mat_rotation(r_deg.z * kPovDegToRad, Axis::Z));
            return true;
        }
        if (kw == "matrix") {
            if (!expect(PovTokKind::LAngle, "'<' for matrix")) return false;
            double m[12] = {};
            for (int i = 0; i < 12; ++i) {
                if (!parseNumber(m[i])) return false;
                consumeOptionalComma();
            }
            if (!expect(PovTokKind::RAngle, "'>' for matrix")) return false;
            TransformationMatrix mat(
                m[0], m[3], m[6], m[9],
                m[1], m[4], m[7], m[10],
                m[2], m[5], m[8], m[11]);
            accum_trafo.applyLeft(mat);
            return true;
        }
        if (kw == "inside_vector") {
            Pointf3 iv;
            return parseVec3OrScalar(iv, false);
        }
        if (kw == "hierarchy" || kw == "hollow" || kw == "no_shadow" || kw == "no_image" || kw == "no_reflection") {
            if (lex_.peek().kind == PovTokKind::Ident &&
                (lex_.peek().text == "on" || lex_.peek().text == "off")) {
                lex_.consume();
            }
            return true;
        }
        if (isIgnoredPovCosmeticBlock(kw)) {
            ctx_.source_had_materials = true;
            if (lex_.peek().kind == PovTokKind::LBrace) {
                return skipBalancedBraces();
            }
            return true;
        }
        if (lex_.peek().kind == PovTokKind::LBrace) {
            ctx_.source_had_materials = true;
            return skipBalancedBraces();
        }
        return true;
    }

    static void applyTransformToRawMesh(RawPovMesh& m, const TransformationMatrix& trafo) {
        if (trafo == TransformationMatrix::mat_eye()) return;
        for (Pointf3& v : m.vertices) {
            v = trafo.transform(v);
        }
        if (trafo.determinante() < 0.0) {
            for (Point3& f : m.faces) {
                std::swap(f.y, f.z);
            }
        }
    }

    bool parseSingleTriangleInto(RawPovMesh& m, bool smooth) {
        if (!expect(PovTokKind::LBrace, "'{' after triangle")) return false;
        Pointf3 v0, v1, v2, n_dummy;
        if (!parseVec3OrScalar(v0, false)) return false;
        consumeOptionalComma();
        if (smooth) {
            ctx_.source_had_uvs_or_normals = true;
            if (!parseVec3OrScalar(n_dummy, false)) return false;
            consumeOptionalComma();
        }
        if (!parseVec3OrScalar(v1, false)) return false;
        consumeOptionalComma();
        if (smooth) {
            if (!parseVec3OrScalar(n_dummy, false)) return false;
            consumeOptionalComma();
        }
        if (!parseVec3OrScalar(v2, false)) return false;
        if (smooth) {
            consumeOptionalComma();
            if (!parseVec3OrScalar(n_dummy, false)) return false;
        }
        // Skip optional per-triangle texture_list / texture { ... }
        while (lex_.peek().kind != PovTokKind::RBrace && lex_.peek().kind != PovTokKind::Eof) {
            if (lex_.peek().kind == PovTokKind::LBrace) {
                ctx_.source_had_materials = true;
                if (!skipBalancedBraces()) return false;
            } else {
                lex_.consume();
            }
        }
        if (!expect(PovTokKind::RBrace, "'}' closing triangle")) return false;

        const int base = static_cast<int>(m.vertices.size());
        m.vertices.push_back(v0);
        m.vertices.push_back(v1);
        m.vertices.push_back(v2);
        m.faces.emplace_back(base + 0, base + 1, base + 2);
        return true;
    }

    bool parseMeshBlock(RawPovMesh& out_m) {
        if (!expect(PovTokKind::LBrace, "'{' after mesh")) return false;
        TransformationMatrix trafo = TransformationMatrix::mat_eye();

        while (lex_.peek().kind != PovTokKind::RBrace && lex_.peek().kind != PovTokKind::Eof) {
            if (ctx_.isCancelled()) return false;
            if (lex_.peek().kind == PovTokKind::Ident &&
                (lex_.peek().text == "triangle" || lex_.peek().text == "smooth_triangle")) {
                const bool smooth = (lex_.consume().text == "smooth_triangle");
                if (!parseSingleTriangleInto(out_m, smooth)) return false;
            } else {
                if (!parseModifierOrSkip(trafo)) return false;
            }
        }
        if (!expect(PovTokKind::RBrace, "'}' closing mesh")) return false;
        applyTransformToRawMesh(out_m, trafo);
        return true;
    }

    bool parseMesh2Block(RawPovMesh& out_m) {
        if (!expect(PovTokKind::LBrace, "'{' after mesh2")) return false;
        TransformationMatrix trafo = TransformationMatrix::mat_eye();

        while (lex_.peek().kind != PovTokKind::RBrace && lex_.peek().kind != PovTokKind::Eof) {
            if (ctx_.isCancelled()) return false;
            const PovToken& p = lex_.peek();
            if (p.kind == PovTokKind::Ident && p.text == "vertex_vectors") {
                lex_.consume();
                if (!expect(PovTokKind::LBrace, "'{' after vertex_vectors")) return false;
                double cnt_d = 0.0;
                if (!parseNumber(cnt_d) || cnt_d < 0.0 || cnt_d > 5.0e7) {
                    fail(p.line, "Invalid vertex_vectors count in mesh2.");
                    return false;
                }
                const std::size_t cnt = static_cast<std::size_t>(cnt_d);
                out_m.vertices.reserve(cnt);
                for (std::size_t i = 0; i < cnt; ++i) {
                    if ((i & 0x3FFFu) == 0u && ctx_.isCancelled()) return false;
                    consumeOptionalComma();
                    Pointf3 v;
                    if (!parseVec3OrScalar(v, false)) return false;
                    out_m.vertices.push_back(v);
                }
                consumeOptionalComma();
                if (!expect(PovTokKind::RBrace, "'}' closing vertex_vectors")) return false;
            } else if (p.kind == PovTokKind::Ident && p.text == "face_indices") {
                lex_.consume();
                if (!expect(PovTokKind::LBrace, "'{' after face_indices")) return false;
                double cnt_d = 0.0;
                if (!parseNumber(cnt_d) || cnt_d < 0.0 || cnt_d > 1.0e8) {
                    fail(p.line, "Invalid face_indices count in mesh2.");
                    return false;
                }
                const std::size_t cnt = static_cast<std::size_t>(cnt_d);
                out_m.faces.reserve(cnt);
                for (std::size_t i = 0; i < cnt; ++i) {
                    if ((i & 0x3FFFu) == 0u && ctx_.isCancelled()) return false;
                    consumeOptionalComma();
                    Pointf3 idx_v;
                    if (!parseVec3OrScalar(idx_v, false)) return false;
                    const int i0 = static_cast<int>(std::llround(idx_v.x));
                    const int i1 = static_cast<int>(std::llround(idx_v.y));
                    const int i2 = static_cast<int>(std::llround(idx_v.z));
                    // Optional trailing texture index(es) per face in POV-Ray mesh2: `, tex0 [, tex1, tex2]`
                    while (lex_.peek().kind == PovTokKind::Comma) {
                        // Look ahead: if comma is followed by `<` or `}`, stop; if followed by scalar texture index, consume it
                        lex_.consume();
                        if (lex_.peek().kind == PovTokKind::Number) {
                            ctx_.source_had_materials = true;
                            lex_.consume();
                        } else {
                            break;
                        }
                    }
                    if (i0 < 0 || i1 < 0 || i2 < 0 ||
                        static_cast<std::size_t>(i0) >= out_m.vertices.size() ||
                        static_cast<std::size_t>(i1) >= out_m.vertices.size() ||
                        static_cast<std::size_t>(i2) >= out_m.vertices.size()) {
                        fail(p.line, "mesh2 face_indices entry out of bounds for vertex_vectors.");
                        return false;
                    }
                    if (i0 != i1 && i1 != i2 && i2 != i0) {
                        out_m.faces.emplace_back(i0, i1, i2);
                    }
                }
                consumeOptionalComma();
                if (!expect(PovTokKind::RBrace, "'}' closing face_indices")) return false;
            } else if (p.kind == PovTokKind::Ident &&
                       (p.text == "normal_vectors" || p.text == "uv_vectors" ||
                        p.text == "normal_indices" || p.text == "uv_indices")) {
                ctx_.source_had_uvs_or_normals = true;
                lex_.consume();
                if (!skipBalancedBraces()) return false;
            } else if (p.kind == PovTokKind::Ident && p.text == "texture_list") {
                ctx_.source_had_materials = true;
                lex_.consume();
                if (!skipBalancedBraces()) return false;
            } else {
                if (!parseModifierOrSkip(trafo)) return false;
            }
        }
        if (!expect(PovTokKind::RBrace, "'}' closing mesh2")) return false;
        applyTransformToRawMesh(out_m, trafo);
        return true;
    }

    bool parseDeclare() {
        const PovToken name_tok = lex_.consume();
        if (name_tok.kind != PovTokKind::Ident) {
            fail(name_tok.line, "Expected identifier after #declare.");
            return false;
        }
        if (!expect(PovTokKind::Equals, "'=' in #declare")) return false;

        if (lex_.peek().kind == PovTokKind::Ident && lex_.peek().text == "mesh2") {
            lex_.consume();
            RawPovMesh m;
            m.name = name_tok.text;
            if (!parseMesh2Block(m)) return false;
            declared_meshes_[name_tok.text] = std::move(m);
            if (lex_.peek().kind == PovTokKind::Semicolon) lex_.consume();
            return true;
        }
        if (lex_.peek().kind == PovTokKind::Ident && lex_.peek().text == "mesh") {
            lex_.consume();
            RawPovMesh m;
            m.name = name_tok.text;
            if (!parseMeshBlock(m)) return false;
            declared_meshes_[name_tok.text] = std::move(m);
            if (lex_.peek().kind == PovTokKind::Semicolon) lex_.consume();
            return true;
        }
        if (lex_.peek().kind == PovTokKind::Ident && isUnsupportedPovCsgKeyword(lex_.peek().text)) {
            saw_unsupported_csg_ = true;
            last_csg_keyword_    = lex_.peek().text;
            last_csg_line_       = lex_.peek().line;
        }
        ctx_.source_had_scene_elements = true;
        return skipBalancedBracesOrStatement();
    }

    bool parseObjectInstance(Model& out_model) {
        if (!expect(PovTokKind::LBrace, "'{' after object")) return false;
        RawPovMesh inst_mesh;
        bool has_mesh = false;

        if (lex_.peek().kind == PovTokKind::Ident) {
            const std::string target = lex_.peek().text;
            if (target == "mesh2") {
                lex_.consume();
                if (!parseMesh2Block(inst_mesh)) return false;
                has_mesh = true;
            } else if (target == "mesh") {
                lex_.consume();
                if (!parseMeshBlock(inst_mesh)) return false;
                has_mesh = true;
            } else {
                auto it = declared_meshes_.find(target);
                if (it != declared_meshes_.end()) {
                    lex_.consume();
                    inst_mesh = it->second;
                    has_mesh  = true;
                } else if (isUnsupportedPovCsgKeyword(target)) {
                    saw_unsupported_csg_ = true;
                    last_csg_keyword_    = target;
                    last_csg_line_       = lex_.peek().line;
                    lex_.consume();
                    if (!skipBalancedBracesOrStatement()) return false;
                } else {
                    lex_.consume();
                }
            }
        }

        TransformationMatrix trafo = TransformationMatrix::mat_eye();
        while (lex_.peek().kind != PovTokKind::RBrace && lex_.peek().kind != PovTokKind::Eof) {
            if (!parseModifierOrSkip(trafo)) return false;
        }
        if (!expect(PovTokKind::RBrace, "'}' closing object")) return false;

        if (has_mesh && !inst_mesh.faces.empty()) {
            applyTransformToRawMesh(inst_mesh, trafo);
            emitMeshToModel(out_model, std::move(inst_mesh));
        }
        return true;
    }

    bool parseUnionBlock(Model& out_model, const std::string& stem_name) {
        if (!expect(PovTokKind::LBrace, "'{' after union/merge")) return false;
        std::vector<RawPovMesh> children;
        TransformationMatrix trafo = TransformationMatrix::mat_eye();

        while (lex_.peek().kind != PovTokKind::RBrace && lex_.peek().kind != PovTokKind::Eof) {
            if (lex_.peek().kind == PovTokKind::Ident && lex_.peek().text == "mesh2") {
                lex_.consume();
                RawPovMesh m;
                m.name = stem_name + "_" + std::to_string(++mesh_counter_);
                if (!parseMesh2Block(m)) return false;
                children.push_back(std::move(m));
            } else if (lex_.peek().kind == PovTokKind::Ident && lex_.peek().text == "mesh") {
                lex_.consume();
                RawPovMesh m;
                m.name = stem_name + "_" + std::to_string(++mesh_counter_);
                if (!parseMeshBlock(m)) return false;
                children.push_back(std::move(m));
            } else if (lex_.peek().kind == PovTokKind::Ident && isUnsupportedPovCsgKeyword(lex_.peek().text)) {
                saw_unsupported_csg_ = true;
                last_csg_keyword_    = lex_.peek().text;
                last_csg_line_       = lex_.peek().line;
                ctx_.reportDiagnostic(
                    IODiagnosticSeverity::Warning,
                    IODiagnosticCode::PovUnsupportedConstruct,
                    "POV line " + std::to_string(last_csg_line_) + ": unsupported CSG primitive '" +
                    last_csg_keyword_ + "' inside union skipped.");
                lex_.consume();
                if (!skipBalancedBracesOrStatement()) return false;
            } else {
                if (!parseModifierOrSkip(trafo)) return false;
            }
        }
        if (!expect(PovTokKind::RBrace, "'}' closing union")) return false;

        for (RawPovMesh& child : children) {
            applyTransformToRawMesh(child, trafo);
            emitMeshToModel(out_model, std::move(child));
        }
        return true;
    }

    void emitMeshToModel(Model& out_model, RawPovMesh m) {
        if (m.vertices.empty() || m.faces.empty()) return;

        if (axis_mode_ == PovAxisMode::LeftHandedYUpToRightHandedZUp) {
            for (Pointf3& v : m.vertices) {
                std::swap(v.y, v.z);
            }
            for (Point3& f : m.faces) {
                std::swap(f.y, f.z);
            }
        }

        TriangleMesh tmesh(m.vertices, m.faces);
        tmesh.check_topology();
        ModelObject* obj = out_model.add_object();
        obj->name = m.name.empty() ? "POV_Mesh" : m.name;
        ModelVolume* vol = obj->add_volume(tmesh);
        vol->name = obj->name;
    }

    PovLexer&                                   lex_;
    PovAxisMode                                 axis_mode_;
    MeshIOContext&                              ctx_;
    std::unordered_map<std::string, RawPovMesh> declared_meshes_;
    std::size_t                                 mesh_counter_        = 0u;
    bool                                        saw_unsupported_csg_ = false;
    std::string                                 last_csg_keyword_;
    uint32_t                                    last_csg_line_       = 0u;
};

} // namespace

// =============================================================================
// POV-Ray Reader & Writer Entry Points
// =============================================================================
bool readPovModel(const std::string& utf8_path,
                  PovAxisMode axis_mode,
                  Model& out_model,
                  MeshIOContext& ctx) {
    boost::nowide::ifstream fin(utf8_path, std::ios::in | std::ios::binary);
    if (!fin.is_open()) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Cannot open POV-Ray file: '" + utf8_path + "'.");
        return false;
    }

    std::ostringstream ss;
    ss << fin.rdbuf();
    if (fin.bad()) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Read error on POV-Ray file: '" + utf8_path + "'.");
        return false;
    }
    fin.close();

    ctx.reportDiagnostic(
        IODiagnosticSeverity::Info,
        IODiagnosticCode::UnitAssumedMillimeter,
        "POV-Ray coordinates interpreted in millimeters.");

    PovLexer lexer(ss.str());
    PovMeshParser parser(lexer, axis_mode, ctx);
    const std::string stem = pathToUtf8(utf8ToPath(utf8_path).stem());
    return parser.parseScene(out_model, stem.empty() ? "POV_Model" : stem);
}

bool writePovMesh(const TriangleMesh& mesh,
                  const std::string& temp_utf8_path,
                  PovAxisMode axis_mode,
                  bool legacy_mesh,
                  MeshIOContext& ctx) {
    if (mesh.facets_count() == 0) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Cannot write POV-Ray mesh: 0 triangles.");
        return false;
    }

    boost::nowide::ofstream out(temp_utf8_path, std::ios::out | std::ios::trunc | std::ios::binary);
    if (!out.is_open()) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::PermissionDenied,
                             "Unable to open output POV-Ray file: '" + temp_utf8_path + "'.");
        return false;
    }

    const bool swap_yz = (axis_mode == PovAxisMode::LeftHandedYUpToRightHandedZUp);
    out << "// Generated by MarcSLM\n"
        << "// Units: millimeter | Axis mode: "
        << (swap_yz ? "POV-Ray Left-Handed Y-Up (swapped from Z-up)" : "Preserve XYZ (Right-Handed Z-Up)")
        << "\n";

    if (legacy_mesh) {
        out << "mesh {\n";
        const int n_facets = mesh.stl.stats.number_of_facets;
        for (int i = 0; i < n_facets; ++i) {
            if ((i & 0x3FFF) == 0 && ctx.isCancelled()) return false;
            const stl_facet& f = mesh.stl.facet_start[i];
            const int idx_order[3] = {0, swap_yz ? 2 : 1, swap_yz ? 1 : 2};
            out << "  triangle { ";
            for (int k = 0; k < 3; ++k) {
                const auto& v = f.vertex[idx_order[k]];
                const float vy = swap_yz ? v.z : v.y;
                const float vz = swap_yz ? v.y : v.z;
                out << '<' << formatFloatInvariant(v.x) << ','
                    << formatFloatInvariant(vy) << ','
                    << formatFloatInvariant(vz) << '>'
                    << (k < 2 ? ", " : "");
            }
            out << " }\n";
        }
        out << "}\n";
        out.flush();
        return out.good();
    }

    // Default: compact indexed POV-Ray 3.5+ mesh2 (fast O(N) vertex welding)
    std::vector<Pointf3> verts;
    std::vector<Point3> tris;
    extractIndexedMeshFast(mesh, verts, tris);
    if (verts.empty() || tris.empty()) {
        ctx.reportDiagnostic(IODiagnosticSeverity::Error, IODiagnosticCode::CorruptOrEmptyGeometry,
                             "Failed generating shared vertices for POV-Ray mesh2 export.");
        return false;
    }

    out << "mesh2 {\n  vertex_vectors {\n    " << verts.size();
    for (std::size_t v = 0; v < verts.size(); ++v) {
        if ((v & 0x3FFFu) == 0u && ctx.isCancelled()) return false;
        const float vx = static_cast<float>(verts[v].x);
        const float vy = swap_yz ? static_cast<float>(verts[v].z) : static_cast<float>(verts[v].y);
        const float vz = swap_yz ? static_cast<float>(verts[v].y) : static_cast<float>(verts[v].z);
        out << ",\n    <" << formatFloatInvariant(vx) << ", "
            << formatFloatInvariant(vy) << ", "
            << formatFloatInvariant(vz) << '>';
    }
    out << "\n  }\n  face_indices {\n    " << tris.size();
    for (std::size_t f = 0; f < tris.size(); ++f) {
        if ((f & 0x3FFFu) == 0u && ctx.isCancelled()) return false;
        const Point3& tri = tris[f];
        const int i0 = tri.x;
        const int i1 = swap_yz ? tri.z : tri.y;
        const int i2 = swap_yz ? tri.y : tri.z;
        out << ",\n    <" << i0 << ", " << i1 << ", " << i2 << '>';
    }
    out << "\n  }\n}\n";
    out.flush();
    return out.good();
}

} } // namespace Slic3r::IO
