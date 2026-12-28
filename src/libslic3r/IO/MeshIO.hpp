#ifndef SLIC3R_IO_MESH_IO_HPP_
#define SLIC3R_IO_MESH_IO_HPP_

#include "../Model.hpp"
#include "../TriangleMesh.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace Slic3r { namespace IO {

// Canonical format identifiers (numeric values match MarcMeshFormat in MarcAPIInterface.h)
enum class MeshFormat : int32_t {
    Auto = 0,
    STL  = 1,
    OBJ  = 2,
    AMF  = 3,
    TMF  = 4, // 3MF
    POV  = 5
};

// Capability bitmasks (numeric values match MarcMeshFormatCaps in MarcAPIInterface.h)
enum MeshFormatCapBits : uint32_t {
    kFmtCapImport        = (1u << 0),
    kFmtCapExport        = (1u << 1),
    kFmtCapAsciiAndBin   = (1u << 2),
    kFmtCapMultiObject   = (1u << 3),
    kFmtCapUnits         = (1u << 4),
    kFmtCapCompressed    = (1u << 5)
};

// POV-Ray handedness / axis convention (matches MarcPovAxisMode)
enum class PovAxisMode : int32_t {
    PreserveXYZ                  = 0, // Direct (X, Y, Z) round-trip parity (default)
    LeftHandedYUpToRightHandedZUp = 1  // Swap Y <-> Z and flip triangle winding
};

// Structured pipeline stages (matches MarcIOStage)
enum class IOStage : int32_t {
    Sniffing     = 0,
    Parsing      = 1,
    Transforming = 2,
    Validating   = 3,
    Serializing  = 4,
    Finalizing   = 5
};

// Diagnostic severities (matches existing DllNotifier AlertSeverity: 0=Info, 1=Warning, 2=Error)
enum class IODiagnosticSeverity : int32_t {
    Info    = 0,
    Warning = 1,
    Error   = 2
};

// Machine-readable diagnostic codes (matches MarcIODiagnosticCode)
enum class IODiagnosticCode : int32_t {
    None                    = 0,
    LossyMetadataDropped    = 1001,
    UnitAssumedMillimeter   = 1002,
    DegenerateTriangles     = 1003,
    MeshRepaired            = 1004,
    PovUnsupportedConstruct = 2001,
    ZipLimitExceeded        = 2002,
    PermissionDenied        = 2003,
    FormatMismatch          = 2004,
    CorruptOrEmptyGeometry  = 2005
};

struct MeshFormatMetadata {
    MeshFormat  format              = MeshFormat::Auto;
    uint32_t    capabilities        = 0u;
    const char* name                = "";
    const char* primary_extension   = ""; // e.g. ".stl"
    const char* extensions_csv      = ""; // e.g. "stl"
    const char* dialog_filter       = ""; // e.g. "STL Mesh (*.stl)"
};

struct ZipSecurityLimits {
    uint64_t max_uncompressed_bytes = 512ull * 1024ull * 1024ull; // 512 MiB cap
    uint64_t ratio_check_threshold  = 1024ull * 1024ull;          // Apply ratio cap above 1 MiB
    double   max_compression_ratio  = 100.0;                      // 100:1 zip-bomb guard
    uint32_t max_archive_entries    = 256u;
};

struct IODiagnosticEntry {
    IODiagnosticSeverity severity   = IODiagnosticSeverity::Info;
    IODiagnosticCode     code       = IODiagnosticCode::None;
    MeshFormat           src_format = MeshFormat::Auto;
    MeshFormat           dst_format = MeshFormat::Auto;
    std::string          message;
};

class MeshIOContext {
public:
    using ProgressFn = std::function<void(
        IOStage stage, int32_t percent,
        uint64_t processed, uint64_t total,
        const char* message)>;

    using DiagnosticFn = std::function<void(const IODiagnosticEntry& entry)>;

    MeshIOContext() = default;

    explicit MeshIOContext(const std::atomic<bool>* cancel_flag,
                           ProgressFn progress_cb = nullptr,
                           DiagnosticFn diagnostic_cb = nullptr)
        : cancel_flag_(cancel_flag),
          progress_cb_(std::move(progress_cb)),
          diagnostic_cb_(std::move(diagnostic_cb)) {}

    bool isCancelled() const noexcept {
        return cancel_flag_ != nullptr && cancel_flag_->load(std::memory_order_relaxed);
    }

    void setFormats(MeshFormat src, MeshFormat dst) noexcept {
        src_format_ = src;
        dst_format_ = dst;
    }

    MeshFormat srcFormat() const noexcept { return src_format_; }
    MeshFormat dstFormat() const noexcept { return dst_format_; }

    void setProgressRange(int32_t min_pct, int32_t max_pct) noexcept {
        prog_min_ = min_pct < 0 ? 0 : (min_pct > 100 ? 100 : min_pct);
        prog_max_ = max_pct < prog_min_ ? prog_min_ : (max_pct > 100 ? 100 : max_pct);
    }

    void reportProgress(IOStage stage, int32_t percent,
                        uint64_t processed, uint64_t total,
                        const char* message) const noexcept {
        if (!progress_cb_) return;
        const int32_t local_clamped = percent < 0 ? 0 : (percent > 100 ? 100 : percent);
        int32_t mapped = prog_min_ + ((prog_max_ - prog_min_) * local_clamped) / 100;
        if (mapped < last_reported_pct_) mapped = last_reported_pct_;
        last_reported_pct_ = mapped;
        try {
            progress_cb_(stage, mapped, processed, total, message ? message : "");
        } catch (...) {
        }
    }

    void reportDiagnostic(IODiagnosticSeverity severity,
                          IODiagnosticCode code,
                          std::string message);

    uint32_t warningCount() const noexcept { return warning_count_; }
    uint32_t errorCount() const noexcept { return error_count_; }
    const std::string& lastError() const noexcept { return last_error_; }
    const std::vector<IODiagnosticEntry>& diagnostics() const noexcept { return diagnostics_; }

    const ZipSecurityLimits& zipLimits() const noexcept { return zip_limits_; }
    void setZipLimits(const ZipSecurityLimits& lim) noexcept { zip_limits_ = lim; }

    // Metadata tracking flags populated by readers so writers can emit accurate lossiness warnings
    bool source_had_uvs_or_normals  = false;
    bool source_had_materials       = false;
    bool source_had_custom_metadata = false;
    bool source_had_scene_elements  = false;
    std::string detected_input_unit = "millimeter";

private:
    const std::atomic<bool>*       cancel_flag_   = nullptr;
    ProgressFn                     progress_cb_   = nullptr;
    DiagnosticFn                   diagnostic_cb_ = nullptr;
    MeshFormat                     src_format_    = MeshFormat::Auto;
    MeshFormat                     dst_format_    = MeshFormat::Auto;
    uint32_t                       warning_count_      = 0u;
    uint32_t                       error_count_        = 0u;
    int32_t                        prog_min_           = 0;
    int32_t                        prog_max_           = 100;
    mutable int32_t                last_reported_pct_  = 0;
    std::string                    last_error_;
    std::vector<IODiagnosticEntry> diagnostics_;
    ZipSecurityLimits              zip_limits_{};
};

struct MeshLoadOptions {
    MeshFormat  format              = MeshFormat::Auto;
    PovAxisMode pov_axis_mode       = PovAxisMode::PreserveXYZ;
    double      unit_scale_override = 0.0;  // <= 0 means use file's declared unit (or 1.0 mm)
    bool        repair_mesh         = true; // Run topology check / admesh repair
};

struct MeshSaveOptions {
    MeshFormat  format              = MeshFormat::Auto;
    PovAxisMode pov_axis_mode       = PovAxisMode::PreserveXYZ;
    bool        stl_binary          = true;  // Default binary STL
    bool        amf_compressed      = false; // Default uncompressed XML AMF
    bool        pov_legacy_mesh     = false; // Default indexed POV mesh2
    bool        repair_before_save  = false;
    bool        center_xy           = false;
    bool        drop_to_z0          = false;
    bool        overwrite_existing  = true;
    bool        create_parent_dirs  = false;
};

struct MeshConversionReport {
    MeshFormat    resolved_src_format = MeshFormat::Auto;
    MeshFormat    resolved_dst_format = MeshFormat::Auto;
    std::string   input_unit          = "millimeter";
    std::string   output_unit         = "millimeter";
    std::string   resolved_output_path;
    std::string   summary;
    double        elapsed_ms          = 0.0;
    uint32_t      vertex_count        = 0u;
    uint32_t      triangle_count      = 0u;
    uint32_t      object_count        = 0u;
    uint64_t      output_bytes        = 0ull;
    uint32_t      warning_count       = 0u;
    BoundingBoxf3 bbox;
};

// =============================================================================
// UTF-8 Path & Locale-Invariant Parsing Helpers
// =============================================================================
std::filesystem::path utf8ToPath(std::string_view utf8_path);
std::string           pathToUtf8(const std::filesystem::path& p);
const char*           meshFormatName(MeshFormat fmt) noexcept;
const char*           meshFormatExtension(MeshFormat fmt) noexcept;

bool parseDoubleInvariant(std::string_view token, double& out_val) noexcept;
bool parseFloatInvariant(std::string_view token, float& out_val) noexcept;
bool parseIntInvariant(std::string_view token, int& out_val) noexcept;
std::string formatFloatInvariant(float v);
std::string formatDoubleInvariant(double v);

// Converts AMF / 3MF unit string ("millimeter", "inch", "foot", "meter", "centimeter", "micron") to mm factor
bool unitNameToMmScale(std::string_view unit_name, double& out_scale_mm) noexcept;

// Fast O(N) bit-exact shared-vertex extractor (avoids O(N^2) admesh 10-pass repair during export)
void extractIndexedMeshFast(const TriangleMesh& mesh,
                            std::vector<Pointf3>& out_vertices,
                            std::vector<Point3>& out_triangles);

// =============================================================================
// RAII Atomic Sibling-Temp-File Writer (Protects GUI Save-Dialog Targets)
// =============================================================================
class AtomicFileWriter {
public:
    AtomicFileWriter() = default;
    ~AtomicFileWriter() noexcept;

    AtomicFileWriter(const AtomicFileWriter&)            = delete;
    AtomicFileWriter& operator=(const AtomicFileWriter&) = delete;
    AtomicFileWriter(AtomicFileWriter&&)                 = delete;
    AtomicFileWriter& operator=(AtomicFileWriter&&)      = delete;

    // Validates target directory/permissions and prepares a unique sibling temp path.
    bool prepare(const std::string& target_utf8,
                 bool overwrite_existing,
                 bool create_parent_dirs,
                 std::string& out_error);

    const std::filesystem::path& tempPath() const noexcept { return temp_path_; }
    const std::filesystem::path& targetPath() const noexcept { return target_path_; }
    std::string tempPathUtf8() const;
    std::string targetPathUtf8() const { return pathToUtf8(target_path_); }

    // Atomically replaces targetPath() with tempPath().
    bool commit(uint64_t& out_bytes, std::string& out_error);

    // Explicitly removes tempPath() if uncommitted.
    void rollback() noexcept;

private:
    std::filesystem::path target_path_;
    std::filesystem::path temp_path_;
    bool                  prepared_  = false;
    bool                  committed_ = false;
};

// =============================================================================
// Format Sniffer (Extension + Header Magic Bytes + ZIP Directory Inspection)
// =============================================================================
class MeshFormatSniffer {
public:
    static bool detectInputFormat(const std::string& utf8_path,
                                  MeshFormat explicit_hint,
                                  MeshFormat& out_format,
                                  bool* out_stl_is_binary,
                                  std::string& out_error);

    static MeshFormat detectOutputFormat(const std::string& utf8_path,
                                         MeshFormat explicit_hint) noexcept;

    // Exact binary vs ASCII STL discriminator (avoids admesh >127 byte misclassification)
    static bool classifyStlFile(const std::filesystem::path& path,
                                bool& out_is_binary,
                                uint32_t& out_binary_facets,
                                std::string& out_error);
};

// =============================================================================
// Canonical Hub-and-Spoke Codec Registry
// =============================================================================
class MeshCodecRegistry {
public:
    static const std::vector<MeshFormatMetadata>& supportedFormats();
    static std::string combinedOpenDialogFilter();

    static bool readModel(const std::string& utf8_path,
                          const MeshLoadOptions& opts,
                          Model& out_model,
                          MeshIOContext& ctx);

    // Fast single-pass direct ingestion into TriangleMesh for slicing/preview (zero temp files)
    static bool readTriangleMesh(const std::string& utf8_path,
                                 const MeshLoadOptions& opts,
                                 TriangleMesh& out_mesh,
                                 MeshIOContext& ctx);

    static bool writeModel(const Model& model,
                           const std::string& utf8_path,
                           const MeshSaveOptions& opts,
                           uint64_t& out_bytes,
                           std::string& out_resolved_path,
                           MeshIOContext& ctx);

    static bool writeTriangleMesh(const TriangleMesh& mesh,
                                  const std::string& utf8_path,
                                  const MeshSaveOptions& opts,
                                  uint64_t& out_bytes,
                                  std::string& out_resolved_path,
                                  MeshIOContext& ctx);

    static bool convertFile(const std::string& input_utf8,
                            const std::string& output_utf8,
                            const MeshLoadOptions& load_opts,
                            const MeshSaveOptions& save_opts,
                            MeshConversionReport& out_report,
                            MeshIOContext& ctx);

    // Flattens a multi-object / multi-instance Model into one world-space TriangleMesh
    static TriangleMesh flattenModelToMesh(const Model& model);
};

// Low-level format codec entry points implemented in IO.cpp, AMF.cpp, TMF.cpp, POV.cpp
bool readStlModel(const std::string& utf8_path, Model& out_model, TriangleMesh* direct_mesh, MeshIOContext& ctx);
bool writeStlMesh(const TriangleMesh& mesh, const std::string& temp_utf8_path, bool binary, MeshIOContext& ctx);

bool readObjModel(const std::string& utf8_path, Model& out_model, MeshIOContext& ctx);
bool writeObjModel(const Model& model, const std::string& temp_utf8_path, MeshIOContext& ctx);

bool readAmfModel(const std::string& utf8_path, Model& out_model, MeshIOContext& ctx);
bool writeAmfModel(const Model& model, const std::string& temp_utf8_path, bool compressed, MeshIOContext& ctx);

bool readTmfModel(const std::string& utf8_path, Model& out_model, MeshIOContext& ctx);
bool writeTmfModel(const Model& model, const std::string& temp_utf8_path, MeshIOContext& ctx);

bool readPovModel(const std::string& utf8_path, PovAxisMode axis_mode, Model& out_model, MeshIOContext& ctx);
bool writePovMesh(const TriangleMesh& mesh, const std::string& temp_utf8_path, PovAxisMode axis_mode, bool legacy_mesh, MeshIOContext& ctx);

} } // namespace Slic3r::IO

#endif // SLIC3R_IO_MESH_IO_HPP_
