#include "MarcAPIInterfaceInternal.h"
#include "MarcAPIInterface.h"
#include "../marc_src/MarcAPI.hpp"
#include "../marc_src/ErrorState.hpp"
#include "../marc_src/Logger.hpp"
#include "../marc_src/DllNotifier.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

using namespace Marc;

namespace {

// Safely reads a fixed-size C char buffer without reading past capacity
std::string safe_bounded_cstr(const char* buf, std::size_t capacity, const char* field_name) {
    if (!buf) {
        return std::string();
    }
    const std::size_t len = ::strnlen(buf, capacity);
    if (len >= capacity) {
        throw std::invalid_argument(
            std::string("Input field '") + field_name +
            "' exceeds the " + std::to_string(capacity - 1) +
            "-character buffer limit (path truncated or missing null terminator).");
    }
    return std::string(buf, len);
}

// Safely reads a variable-length UTF-8 C string (supports full 32,767-char Windows extended paths)
std::string safe_variable_utf8_cstr(const char* str, const char* field_name, bool allow_empty = false) {
    constexpr std::size_t kMaxExtendedPathBytes = 32768u;
    if (!str) {
        if (allow_empty) return std::string();
        throw std::invalid_argument(std::string("Null pointer passed for '") + field_name + "'.");
    }
    const std::size_t len = ::strnlen(str, kMaxExtendedPathBytes);
    if (len >= kMaxExtendedPathBytes) {
        throw std::invalid_argument(
            std::string("UTF-8 string '") + field_name + "' exceeds 32767-byte maximum length.");
    }
    if (!allow_empty && len == 0u) {
        throw std::invalid_argument(std::string("Empty string passed for '") + field_name + "'.");
    }
    return std::string(str, len);
}

char* dup_cstr_malloc(const std::string& s) noexcept {
    char* p = static_cast<char*>(std::malloc(s.size() + 1u));
    if (!p) return nullptr;
    if (!s.empty()) {
        std::memcpy(p, s.data(), s.size());
    }
    p[s.size()] = '\0';
    return p;
}

std::vector<InternalModel> convert_models_v3_to_internal(const MarcModelSpecArrayV3& modelArray) {
    if (modelArray.count == 0) {
        throw std::invalid_argument("MarcModelSpecArrayV3.count must be > 0.");
    }
    if (modelArray.models == nullptr) {
        throw std::invalid_argument("MarcModelSpecArrayV3.models is null while count > 0.");
    }

    std::vector<InternalModel> result;
    result.reserve(modelArray.count);

    for (std::size_t i = 0; i < modelArray.count; ++i) {
        const MarcModelSpecV3& m = modelArray.models[i];
        if (m.struct_size != sizeof(MarcModelSpecV3)) {
            throw std::invalid_argument(
                "MarcModelSpecV3.struct_size mismatch at index " + std::to_string(i) +
                " (expected " + std::to_string(sizeof(MarcModelSpecV3)) +
                ", got " + std::to_string(m.struct_size) + ").");
        }
        if (static_cast<int32_t>(m.input_format) < MARC_MESH_FORMAT_AUTO ||
            static_cast<int32_t>(m.input_format) > MARC_MESH_FORMAT_POV) {
            throw std::invalid_argument("Invalid MarcMeshFormat in MarcModelSpecV3 at index " + std::to_string(i) + ".");
        }
        if (static_cast<int32_t>(m.pov_axis_mode) < MARC_POV_AXIS_PRESERVE_XYZ ||
            static_cast<int32_t>(m.pov_axis_mode) > MARC_POV_AXIS_LH_YUP_TO_RH_ZUP) {
            throw std::invalid_argument("Invalid MarcPovAxisMode in MarcModelSpecV3 at index " + std::to_string(i) + ".");
        }
        if (!std::isfinite(m.unit_scale_override)) {
            throw std::invalid_argument("Non-finite unit_scale_override in MarcModelSpecV3 at index " + std::to_string(i) + ".");
        }

        InternalModel im;
        im.path                = safe_variable_utf8_cstr(m.path_utf8, "MarcModelSpecV3.path_utf8", false);
        im.buildconfig         = safe_variable_utf8_cstr(m.buildconfig_utf8, "MarcModelSpecV3.buildconfig_utf8", true);
        im.number              = static_cast<int>(m.model_id);
        im.xpos                = m.xpos;
        im.ypos                = m.ypos;
        im.zpos                = m.zpos;
        im.roll                = m.roll;
        im.pitch               = m.pitch;
        im.yaw                 = m.yaw;
        im.scale               = m.scale;
        im.flags               = m.flags;
        im.input_format        = static_cast<int32_t>(m.input_format);
        im.pov_axis_mode       = static_cast<int32_t>(m.pov_axis_mode);
        im.unit_scale_override = m.unit_scale_override;

        result.push_back(std::move(im));
    }
    return result;
}

void parse_convert_options_c_struct(
    const MarcConvertOptions* opts,
    Slic3r::IO::MeshLoadOptions& out_load,
    Slic3r::IO::MeshSaveOptions& out_save,
    bool& out_apply_world_trafo,
    MarcAPI::IOProgressHandler& out_prog_cb,
    MarcAPI::IODiagnosticHandler& out_diag_cb) {

    out_load = Slic3r::IO::MeshLoadOptions{};
    out_save = Slic3r::IO::MeshSaveOptions{};
    out_save.overwrite_existing = false; // Explicit flag controls overwrite in C-ABI
    out_apply_world_trafo       = false;
    out_prog_cb                 = nullptr;
    out_diag_cb                 = nullptr;

    if (!opts) {
        // Default options when caller passes NULL: binary STL / auto format, allow overwrite
        out_save.overwrite_existing = true;
        return;
    }

    if (opts->struct_size != sizeof(MarcConvertOptions)) {
        throw std::invalid_argument(
            "MarcConvertOptions.struct_size mismatch (expected " +
            std::to_string(sizeof(MarcConvertOptions)) + ", got " +
            std::to_string(opts->struct_size) + ").");
    }
    if (static_cast<int32_t>(opts->src_format) < MARC_MESH_FORMAT_AUTO ||
        static_cast<int32_t>(opts->src_format) > MARC_MESH_FORMAT_POV ||
        static_cast<int32_t>(opts->dst_format) < MARC_MESH_FORMAT_AUTO ||
        static_cast<int32_t>(opts->dst_format) > MARC_MESH_FORMAT_POV) {
        throw std::invalid_argument("Invalid MarcMeshFormat in MarcConvertOptions.");
    }
    if (static_cast<int32_t>(opts->pov_axis_mode) < MARC_POV_AXIS_PRESERVE_XYZ ||
        static_cast<int32_t>(opts->pov_axis_mode) > MARC_POV_AXIS_LH_YUP_TO_RH_ZUP) {
        throw std::invalid_argument("Invalid MarcPovAxisMode in MarcConvertOptions.");
    }
    if (!std::isfinite(opts->unit_scale_override)) {
        throw std::invalid_argument("Non-finite unit_scale_override in MarcConvertOptions.");
    }

    out_load.format              = static_cast<Slic3r::IO::MeshFormat>(opts->src_format);
    out_load.pov_axis_mode       = static_cast<Slic3r::IO::PovAxisMode>(opts->pov_axis_mode);
    out_load.unit_scale_override = opts->unit_scale_override;
    out_load.repair_mesh         = (opts->flags & MARC_CONV_FLAG_REPAIR_MESH) != 0u;

    out_save.format             = static_cast<Slic3r::IO::MeshFormat>(opts->dst_format);
    out_save.pov_axis_mode      = static_cast<Slic3r::IO::PovAxisMode>(opts->pov_axis_mode);
    out_save.stl_binary         = (opts->flags & MARC_CONV_FLAG_STL_ASCII) == 0u;
    out_save.amf_compressed     = (opts->flags & MARC_CONV_FLAG_AMF_COMPRESSED) != 0u;
    out_save.pov_legacy_mesh    = (opts->flags & MARC_CONV_FLAG_POV_LEGACY_MESH) != 0u;
    out_save.repair_before_save = (opts->flags & MARC_CONV_FLAG_REPAIR_MESH) != 0u;
    out_save.center_xy          = (opts->flags & MARC_CONV_FLAG_CENTER_XY) != 0u;
    out_save.drop_to_z0         = (opts->flags & MARC_CONV_FLAG_DROP_TO_Z0) != 0u;
    out_save.overwrite_existing = (opts->flags & MARC_CONV_FLAG_OVERWRITE_EXISTING) != 0u;
    out_save.create_parent_dirs = (opts->flags & MARC_CONV_FLAG_CREATE_PARENT_DIRS) != 0u;

    out_apply_world_trafo = (opts->flags & MARC_CONV_FLAG_APPLY_WORLD_TRAFO) != 0u;

    if (opts->progress_cb != nullptr) {
        MarcIOProgressCallback c_prog = opts->progress_cb;
        void* ud = opts->user_data;
        out_prog_cb = [c_prog, ud](Slic3r::IO::IOStage stg, int32_t pct, uint64_t proc, uint64_t tot, const char* msg) {
            c_prog(static_cast<MarcIOStage>(stg), pct, proc, tot, msg ? msg : "", ud);
        };
    }
    if (opts->diagnostic_cb != nullptr) {
        MarcIODiagnosticCallback c_diag = opts->diagnostic_cb;
        void* ud = opts->user_data;
        out_diag_cb = [c_diag, ud](const Slic3r::IO::IODiagnosticEntry& e) {
            c_diag(static_cast<int32_t>(e.severity),
                   static_cast<MarcIODiagnosticCode>(e.code),
                   static_cast<MarcMeshFormat>(e.src_format),
                   static_cast<MarcMeshFormat>(e.dst_format),
                   e.message.c_str(),
                   ud);
        };
    }
}

void populate_c_convert_result(
    MarcConvertResult* dst,
    MarcErrorCode status,
    const Slic3r::IO::MeshConversionReport& rep) noexcept {

    if (!dst) return;
    std::memset(dst, 0, sizeof(MarcConvertResult));
    dst->struct_size         = static_cast<uint32_t>(sizeof(MarcConvertResult));
    dst->status              = status;
    dst->resolved_src_format = static_cast<MarcMeshFormat>(rep.resolved_src_format);
    dst->resolved_dst_format = static_cast<MarcMeshFormat>(rep.resolved_dst_format);
    dst->elapsed_ms          = rep.elapsed_ms;
    dst->vertex_count        = rep.vertex_count;
    dst->triangle_count      = rep.triangle_count;
    dst->object_count        = rep.object_count;
    dst->output_bytes        = rep.output_bytes;
    dst->warning_count       = rep.warning_count;

    if (rep.bbox.defined) {
        dst->bbox_min[0] = rep.bbox.min.x;
        dst->bbox_min[1] = rep.bbox.min.y;
        dst->bbox_min[2] = rep.bbox.min.z;
        dst->bbox_max[0] = rep.bbox.max.x;
        dst->bbox_max[1] = rep.bbox.max.y;
        dst->bbox_max[2] = rep.bbox.max.z;
    }

    std::strncpy(dst->input_unit, rep.input_unit.c_str(), sizeof(dst->input_unit) - 1);
    std::strncpy(dst->output_unit, rep.output_unit.c_str(), sizeof(dst->output_unit) - 1);

    if (!rep.resolved_output_path.empty()) {
        dst->resolved_output_path = dup_cstr_malloc(rep.resolved_output_path);
    }
    const std::string& summary = !rep.summary.empty()
        ? rep.summary
        : std::string(ErrorState::instance().get_last_error());
    dst->summary_message = dup_cstr_malloc(summary);
}

std::vector<InternalModel> convert_models_to_internal(const GuiDataArray& modelArray) {
    if (modelArray.count > 0 && modelArray.models == nullptr) {
        throw std::invalid_argument("GuiDataArray.models is null while count > 0.");
    }

    std::vector<InternalModel> result;
    result.reserve(modelArray.count);

    for (std::size_t i = 0; i < modelArray.count; ++i) {
        const GuiData& m = modelArray.models[i];

        InternalModel im;
        im.path         = safe_bounded_cstr(m.path, sizeof(m.path), "GuiData.path");
        im.buildconfig  = safe_bounded_cstr(m.buildconfig, sizeof(m.buildconfig), "GuiData.buildconfig");
        im.stylesconfig = safe_bounded_cstr(m.stylesconfig, sizeof(m.stylesconfig), "GuiData.stylesconfig");
        im.number       = m.number;
        im.xpos         = m.xpos;
        im.ypos         = m.ypos;
        im.zpos         = m.zpos;
        im.roll         = m.roll;
        im.pitch        = m.pitch;
        im.yaw          = m.yaw;
        im.scale        = 1.0;
        im.flags        = 0u;

        result.push_back(std::move(im));
    }

    return result;
}

std::vector<InternalModel> convert_models_v2_to_internal(const MarcModelSpecArrayV2& modelArray) {
    if (modelArray.count == 0) {
        throw std::invalid_argument("MarcModelSpecArrayV2.count must be > 0.");
    }
    if (modelArray.models == nullptr) {
        throw std::invalid_argument("MarcModelSpecArrayV2.models is null while count > 0.");
    }

    std::vector<InternalModel> result;
    result.reserve(modelArray.count);

    for (std::size_t i = 0; i < modelArray.count; ++i) {
        const MarcModelSpecV2& m = modelArray.models[i];
        if (m.struct_size != sizeof(MarcModelSpecV2)) {
            throw std::invalid_argument(
                "MarcModelSpecV2.struct_size mismatch at index " + std::to_string(i) +
                " (expected " + std::to_string(sizeof(MarcModelSpecV2)) +
                ", got " + std::to_string(m.struct_size) + ").");
        }

        InternalModel im;
        im.path         = safe_bounded_cstr(m.path, sizeof(m.path), "MarcModelSpecV2.path");
        im.buildconfig  = safe_bounded_cstr(m.buildconfig, sizeof(m.buildconfig), "MarcModelSpecV2.buildconfig");
        im.stylesconfig = safe_bounded_cstr(m.stylesconfig, sizeof(m.stylesconfig), "MarcModelSpecV2.stylesconfig");
        im.number       = static_cast<int>(m.model_id);
        im.xpos         = m.xpos;
        im.ypos         = m.ypos;
        im.zpos         = m.zpos;
        im.roll         = m.roll;
        im.pitch        = m.pitch;
        im.yaw          = m.yaw;
        im.scale        = m.scale;
        im.flags        = m.flags;

        result.push_back(std::move(im));
    }

    return result;
}

std::vector<std::filesystem::path> convert_paths(const MarcPathArray& arr) {
    if (arr.count > 0 && arr.paths == nullptr) {
        throw std::invalid_argument("MarcPathArray.paths is null while count > 0.");
    }

    std::vector<std::filesystem::path> result;
    result.reserve(arr.count);
    for (std::size_t i = 0; i < arr.count; ++i) {
        if (!arr.paths[i]) {
            throw std::invalid_argument("MarcPathArray contains a null path entry at index " + std::to_string(i) + ".");
        }
        result.emplace_back(arr.paths[i]);
    }
    return result;
}

std::vector<std::string> convert_strings(const char** arr, std::size_t count, const char* arg_name) {
    if (count > 0 && arr == nullptr) {
        throw std::invalid_argument(std::string(arg_name) + " array pointer is null while count > 0.");
    }

    std::vector<std::string> result;
    result.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        if (!arr[i]) {
            throw std::invalid_argument(std::string(arg_name) + " contains a null string at index " + std::to_string(i) + ".");
        }
        result.emplace_back(arr[i]);
    }
    return result;
}

void notify_error_non_blocking_or_ui(const std::string& title,
                                     const std::string& msg,
                                     bool allow_modal_ui) noexcept {
    if (allow_modal_ui) {
        DllNotifier::show_error(title, msg);
    } else {
        Logger::instance().log("[ERROR] " + title + " - " + msg);
        AlertCallback cb = DllNotifier::alert_callback();
        if (cb != nullptr) {
            try {
                cb(static_cast<int>(AlertSeverity::Error), title.c_str(), msg.c_str());
            } catch (...) {
            }
        }
    }
}

void report_dll_error(const char* func_name,
                      const std::string& fallback_detail,
                      bool allow_modal_ui) noexcept {
    const char* recorded = ErrorState::instance().get_last_error();
    std::string msg;
    if (recorded && recorded[0] != '\0') {
        msg = std::string("[") + func_name + "] " + recorded;
    } else {
        msg = std::string("[") + func_name + "] " + fallback_detail;
        ErrorState::instance().set_error(msg);
    }
    notify_error_non_blocking_or_ui("MARC Slicer DLL Error", msg, allow_modal_ui);
}

template <typename Func>
MarcErrorCode invoke_api_op(MarcHandle handle,
                            const char* func_name,
                            Func&& fn,
                            bool allow_modal_ui = true) noexcept {
    ScopedDllCallGuard crash_guard(func_name);
    try {
        ErrorState::instance().clear_error();

        if (!handle) {
            const std::string msg = std::string("Invalid (null) MarcHandle passed to ") + func_name + ".";
            ErrorState::instance().set_error(msg);
            notify_error_non_blocking_or_ui("MARC Slicer DLL Error", msg, allow_modal_ui);
            return MARC_E_INVALID;
        }

        MarcAPI* api = static_cast<MarcAPI*>(handle);
        auto handle_lock = api->lockHandle();

        MarcErrorCode rc = fn(api);
        if (rc != MARC_S_OK) {
            // Cooperative cancellation is an expected interactive outcome, never an error dialog
            if (rc == static_cast<MarcErrorCode>(MARC_E_CANCELLED)) {
                if (!ErrorState::instance().has_error()) {
                    ErrorState::instance().set_error(std::string("Operation cancelled in ") + func_name + ".");
                }
                return rc;
            }
            if (rc == static_cast<MarcErrorCode>(MARC_E_NOTIMPL)) {
                report_dll_error(func_name, "Requested operation is not implemented.", allow_modal_ui);
            } else {
                report_dll_error(func_name, "Operation failed.", allow_modal_ui);
            }
        }
        return rc;
    } catch (const std::invalid_argument& e) {
        const std::string msg = std::string("Invalid argument in ") + func_name + ": " + e.what();
        ErrorState::instance().set_error(msg);
        notify_error_non_blocking_or_ui("MARC Slicer DLL - Invalid Input", msg, allow_modal_ui);
        return MARC_E_INVALID;
    } catch (const std::exception& e) {
        const std::string msg = std::string("Exception in ") + func_name + ": " + e.what();
        ErrorState::instance().set_error(msg);
        notify_error_non_blocking_or_ui("MARC Slicer DLL Exception", msg, allow_modal_ui);
        return MARC_E_FAIL;
    } catch (...) {
        const std::string msg = std::string("Unknown non-standard C++ exception caught in ") + func_name + ".";
        ErrorState::instance().set_error(msg);
        notify_error_non_blocking_or_ui("MARC Slicer DLL Exception", msg, allow_modal_ui);
        return MARC_E_FAIL;
    }
}

} // namespace

extern "C" {

MARC_API uint32_t get_api_version(void) {
    return MARC_API_ABI_VERSION;
}

MARC_API const char* get_last_error_message(void) {
    return ErrorState::instance().get_last_error();
}

MARC_API void set_ui_alerts_enabled(int enabled) {
    DllNotifier::set_ui_alerts_enabled(enabled != 0);
}

MARC_API void register_alert_callback(MarcAlertCallback callback) {
    DllNotifier::set_alert_callback(callback);
}

MARC_API MarcHandle create_marc_api(float bed_width, float bed_depth, float spacing) {
    ScopedDllCallGuard crash_guard("create_marc_api");
    try {
        ErrorState::instance().clear_error();
        if (!std::isfinite(bed_width) || !std::isfinite(bed_depth) || !std::isfinite(spacing) ||
            bed_width <= 0.0f || bed_depth <= 0.0f || spacing < 0.0f) {
            const std::string msg = "Invalid build plate dimensions passed to create_marc_api (bed_width and bed_depth must be finite and > 0).";
            ErrorState::instance().set_error(msg);
            DllNotifier::show_error("MARC Slicer DLL Error", msg);
            return nullptr;
        }
        return static_cast<MarcHandle>(new MarcAPI(bed_width, bed_depth, spacing));
    } catch (const std::exception& e) {
        const std::string msg = std::string("Error creating MarcAPI instance: ") + e.what();
        ErrorState::instance().set_error(msg);
        DllNotifier::show_error("MARC Slicer DLL Exception", msg);
        return nullptr;
    } catch (...) {
        const std::string msg = "Unknown exception creating MarcAPI instance.";
        ErrorState::instance().set_error(msg);
        DllNotifier::show_error("MARC Slicer DLL Exception", msg);
        return nullptr;
    }
}

MARC_API void destroy_marc_api(MarcHandle handle) {
    ScopedDllCallGuard crash_guard("destroy_marc_api");
    try {
        if (handle) {
            MarcAPI* api = static_cast<MarcAPI*>(handle);
            api->requestCancel();
            {
                auto lock = api->lockHandle();
            }
            delete api;
        } else {
            Logger::instance().log("Notice: destroy_marc_api called with null MarcHandle.");
        }
    } catch (const std::exception& e) {
        const std::string msg = std::string("Error destroying MarcAPI instance: ") + e.what();
        ErrorState::instance().set_error(msg);
        DllNotifier::show_error("MARC Slicer DLL Exception", msg);
    } catch (...) {
        const std::string msg = "Unknown exception destroying MarcAPI instance.";
        ErrorState::instance().set_error(msg);
        DllNotifier::show_error("MARC Slicer DLL Exception", msg);
    }
}

MARC_API MarcErrorCode set_models(MarcHandle handle, GuiDataArray models) {
    return invoke_api_op(handle, "set_models", [&](MarcAPI* api) {
        return api->setModels(convert_models_to_internal(models));
    });
}

MARC_API MarcErrorCode set_configs(MarcHandle handle, MarcPathArray configs) {
    return invoke_api_op(handle, "set_configs", [&](MarcAPI* api) {
        return api->setConfigs(convert_paths(configs));
    });
}

MARC_API MarcErrorCode set_config_json(MarcHandle handle, const char* filePath) {
    return invoke_api_op(handle, "set_config_json", [&](MarcAPI* api) {
        if (!filePath || filePath[0] == '\0') {
            throw std::invalid_argument("Configuration JSON filePath is null or empty.");
        }
        return api->set_config_json(std::filesystem::path(filePath));
    });
}

MARC_API MarcErrorCode set_actions(MarcHandle handle, const char** actions, std::size_t count) {
    return invoke_api_op(handle, "set_actions", [&](MarcAPI* api) {
        return api->setActions(convert_strings(actions, count, "actions"));
    });
}

MARC_API MarcErrorCode set_transforms(MarcHandle handle, const char** transforms, std::size_t count) {
    return invoke_api_op(handle, "set_transforms", [&](MarcAPI* api) {
        return api->setTransforms(convert_strings(transforms, count, "transforms"));
    });
}

MARC_API MarcErrorCode update_model(MarcHandle handle) {
    return invoke_api_op(handle, "update_model", [](MarcAPI* api) {
        return api->updateModel();
    });
}

MARC_API MarcErrorCode duplicate(MarcHandle handle) {
    return invoke_api_op(handle, "duplicate", [](MarcAPI* api) {
        return api->duplicate();
    });
}

MARC_API MarcErrorCode duplicate_grid(MarcHandle handle) {
    return invoke_api_op(handle, "duplicate_grid", [](MarcAPI* api) {
        return api->duplicate_grid();
    });
}

MARC_API MarcErrorCode around_center(MarcHandle handle) {
    return invoke_api_op(handle, "around_center", [](MarcAPI* api) {
        return api->around_center();
    });
}

MARC_API MarcErrorCode align_xy(MarcHandle handle, float px, float py) {
    return invoke_api_op(handle, "align_xy", [px, py](MarcAPI* api) {
        return api->alignXY(px, py);
    });
}

MARC_API MarcErrorCode rotate_x(MarcHandle handle, float angle) {
    return invoke_api_op(handle, "rotate_x", [angle](MarcAPI* api) {
        return api->rotateX(angle);
    });
}

MARC_API MarcErrorCode rotate_y(MarcHandle handle, float angle) {
    return invoke_api_op(handle, "rotate_y", [angle](MarcAPI* api) {
        return api->rotateY(angle);
    });
}

MARC_API MarcErrorCode rotate_z(MarcHandle handle, float angle) {
    return invoke_api_op(handle, "rotate_z", [angle](MarcAPI* api) {
        return api->rotateZ(angle);
    });
}

MARC_API MarcErrorCode scale(MarcHandle handle, float s) {
    return invoke_api_op(handle, "scale", [s](MarcAPI* api) {
        return api->scale(s);
    });
}

MARC_API MarcErrorCode scale_to_fit(MarcHandle handle) {
    return invoke_api_op(handle, "scale_to_fit", [](MarcAPI* api) {
        return api->scaleToFit();
    });
}

MARC_API MarcErrorCode split(MarcHandle handle) {
    return invoke_api_op(handle, "split", [](MarcAPI* api) {
        return api->split();
    });
}

MARC_API MarcErrorCode repair(MarcHandle handle) {
    return invoke_api_op(handle, "repair", [](MarcAPI* api) {
        return api->repair();
    });
}

MARC_API MarcErrorCode info(MarcHandle handle) {
    return invoke_api_op(handle, "info", [](MarcAPI* api) {
        return api->info();
    });
}

MARC_API MarcErrorCode print(MarcHandle handle) {
    return invoke_api_op(handle, "print", [](MarcAPI* api) {
        return api->print();
    });
}

MARC_API MarcErrorCode export_slm_file(MarcHandle handle) {
    return invoke_api_op(handle, "export_slm_file", [](MarcAPI* api) {
        return api->exportSlmFile();
    });
}

MARC_API void register_progress_callback(MarcHandle handle, MarcProgressCallback callback) {
    ScopedDllCallGuard crash_guard("register_progress_callback");
    try {
        if (!handle) {
            const std::string msg = "Invalid (null) MarcHandle passed to register_progress_callback.";
            ErrorState::instance().set_error(msg);
            DllNotifier::show_error("MARC Slicer DLL Error", msg);
            return;
        }
        MarcAPI* api = static_cast<MarcAPI*>(handle);
        auto lock = api->lockHandle();
        api->registerProgressCallback(callback);
    } catch (const std::exception& e) {
        const std::string msg = std::string("Error in register_progress_callback: ") + e.what();
        ErrorState::instance().set_error(msg);
        DllNotifier::show_error("MARC Slicer DLL Exception", msg);
    } catch (...) {
        const std::string msg = "Unknown exception in register_progress_callback.";
        ErrorState::instance().set_error(msg);
        DllNotifier::show_error("MARC Slicer DLL Exception", msg);
    }
}

MARC_API GuiDataArray get_models(MarcHandle handle) {
    ScopedDllCallGuard crash_guard("get_models");
    GuiDataArray result{};
    result.models = nullptr;
    result.count  = 0;

    try {
        ErrorState::instance().clear_error();

        if (!handle) {
            const std::string msg = "Invalid (null) MarcHandle passed to get_models.";
            ErrorState::instance().set_error(msg);
            DllNotifier::show_error("MARC Slicer DLL Error", msg);
            return result;
        }

        MarcAPI* api = static_cast<MarcAPI*>(handle);
        auto lock = api->lockHandle();

        std::vector<InternalModel> internal_models = api->get_internal_models();
        if (internal_models.empty()) {
            return result;
        }

        GuiData* allocated = static_cast<GuiData*>(std::calloc(internal_models.size(), sizeof(GuiData)));
        if (!allocated) {
            const std::string msg = "Out of memory allocating GuiDataArray in get_models.";
            ErrorState::instance().set_error(msg);
            DllNotifier::show_error("MARC Slicer DLL Memory Error", msg);
            return result;
        }

        for (std::size_t i = 0; i < internal_models.size(); ++i) {
            std::strncpy(allocated[i].path, internal_models[i].path.c_str(), sizeof(allocated[i].path) - 1);
            allocated[i].path[sizeof(allocated[i].path) - 1] = '\0';

            std::strncpy(allocated[i].buildconfig, internal_models[i].buildconfig.c_str(), sizeof(allocated[i].buildconfig) - 1);
            allocated[i].buildconfig[sizeof(allocated[i].buildconfig) - 1] = '\0';

            std::strncpy(allocated[i].stylesconfig, internal_models[i].stylesconfig.c_str(), sizeof(allocated[i].stylesconfig) - 1);
            allocated[i].stylesconfig[sizeof(allocated[i].stylesconfig) - 1] = '\0';

            allocated[i].number = internal_models[i].number;
            allocated[i].xpos   = internal_models[i].xpos;
            allocated[i].ypos   = internal_models[i].ypos;
            allocated[i].zpos   = internal_models[i].zpos;
            allocated[i].roll   = internal_models[i].roll;
            allocated[i].pitch  = internal_models[i].pitch;
            allocated[i].yaw    = internal_models[i].yaw;
        }

        result.models = allocated;
        result.count  = internal_models.size();
        return result;
    } catch (const std::exception& e) {
        const std::string msg = std::string("Exception in get_models: ") + e.what();
        ErrorState::instance().set_error(msg);
        DllNotifier::show_error("MARC Slicer DLL Exception", msg);
        return result;
    } catch (...) {
        const std::string msg = "Unknown exception in get_models.";
        ErrorState::instance().set_error(msg);
        DllNotifier::show_error("MARC Slicer DLL Exception", msg);
        return result;
    }
}

MARC_API MarcErrorCode free_model_array(GuiDataArray array) {
    ScopedDllCallGuard crash_guard("free_model_array");
    try {
        if (array.models) {
            std::free(array.models);
        }
        return MARC_S_OK;
    } catch (const std::exception& e) {
        const std::string msg = std::string("Error in free_model_array: ") + e.what();
        ErrorState::instance().set_error(msg);
        DllNotifier::show_error("MARC Slicer DLL Exception", msg);
        return MARC_E_FAIL;
    } catch (...) {
        const std::string msg = "Unknown exception in free_model_array.";
        ErrorState::instance().set_error(msg);
        DllNotifier::show_error("MARC Slicer DLL Exception", msg);
        return MARC_E_FAIL;
    }
}

// ============================================================================
// V2 Additive C-ABI Implementations
// ============================================================================

MARC_API MarcErrorCode set_placement_mode(MarcHandle handle, MarcPlacementMode mode) {
    return invoke_api_op(handle, "set_placement_mode", [mode](MarcAPI* api) {
        return api->setPlacementMode(static_cast<int>(mode));
    }, /*allow_modal_ui=*/false);
}

MARC_API MarcErrorCode set_models_v2(MarcHandle handle, MarcModelSpecArrayV2 models) {
    return invoke_api_op(handle, "set_models_v2", [&](MarcAPI* api) {
        return api->setModelsV2(convert_models_v2_to_internal(models));
    }, /*allow_modal_ui=*/false);
}

MARC_API MarcErrorCode set_output_directory(MarcHandle handle, const char* dir_path) {
    return invoke_api_op(handle, "set_output_directory", [dir_path](MarcAPI* api) {
        if (!dir_path || dir_path[0] == '\0') {
            throw std::invalid_argument("dir_path passed to set_output_directory is null or empty.");
        }
        const std::string bounded = safe_bounded_cstr(dir_path, MARC_MAX_PATH_LEN, "dir_path");
        return api->setOutputDirectory(std::filesystem::path(bounded));
    }, /*allow_modal_ui=*/false);
}

MARC_API MarcErrorCode generate_supports_preview(MarcHandle handle) {
    return invoke_api_op(handle, "generate_supports_preview", [](MarcAPI* api) {
        return api->generateSupportsPreview();
    }, /*allow_modal_ui=*/false);
}

MARC_API MarcErrorCode generate_supports_for_model(MarcHandle handle, int32_t model_id) {
    return invoke_api_op(handle, "generate_supports_for_model", [model_id](MarcAPI* api) {
        return api->generateSupportsForModel(model_id);
    }, /*allow_modal_ui=*/false);
}

MARC_API MarcSupportResultArray get_support_results(MarcHandle handle) {
    ScopedDllCallGuard crash_guard("get_support_results");
    MarcSupportResultArray out{};
    out.results = nullptr;
    out.count   = 0;

    try {
        ErrorState::instance().clear_error();
        if (!handle) {
            ErrorState::instance().set_error("Invalid (null) MarcHandle passed to get_support_results.");
            return out;
        }

        MarcAPI* api = static_cast<MarcAPI*>(handle);
        auto lock = api->lockHandle();
        const auto& records = api->getSupportResults();
        if (records.empty()) {
            return out;
        }

        MarcSupportResult* arr = static_cast<MarcSupportResult*>(
            std::calloc(records.size(), sizeof(MarcSupportResult)));
        if (!arr) {
            ErrorState::instance().set_error("Out of memory allocating MarcSupportResultArray.");
            return out;
        }

        auto rollback_allocations = [&](std::size_t allocated_count) noexcept {
            for (std::size_t k = 0; k < allocated_count; ++k) {
                if (arr[k].vertices) std::free(const_cast<float*>(arr[k].vertices));
                if (arr[k].indices)  std::free(const_cast<uint32_t*>(arr[k].indices));
            }
            std::free(arr);
        };

        for (std::size_t i = 0; i < records.size(); ++i) {
            const SupportPreviewRecord& rec = records[i];
            MarcSupportResult& dst = arr[i];

            dst.struct_size      = static_cast<uint32_t>(sizeof(MarcSupportResult));
            dst.model_id         = rec.model_id;
            dst.status           = rec.status;
            dst.coordinate_frame = static_cast<MarcCoordinateFrame>(rec.coordinate_frame);

            std::strncpy(dst.support_stl_path, rec.support_stl_path.c_str(), sizeof(dst.support_stl_path) - 1);
            dst.support_stl_path[sizeof(dst.support_stl_path) - 1] = '\0';

            std::strncpy(dst.elevated_part_stl_path, rec.elevated_part_stl_path.c_str(), sizeof(dst.elevated_part_stl_path) - 1);
            dst.elevated_part_stl_path[sizeof(dst.elevated_part_stl_path) - 1] = '\0';

            std::strncpy(dst.error_message, rec.error_message.c_str(), sizeof(dst.error_message) - 1);
            dst.error_message[sizeof(dst.error_message) - 1] = '\0';

            dst.overhang_area_mm2  = rec.overhang_area_mm2;
            dst.support_volume_mm3 = rec.support_volume_mm3;
            dst.bounds_min_z_mm    = rec.bounds_min_z_mm;
            dst.bounds_max_z_mm    = rec.bounds_max_z_mm;

            if (!rec.vertices.empty() && rec.vertex_count > 0) {
                const std::size_t byte_len = rec.vertices.size() * sizeof(float);
                float* vbuf = static_cast<float*>(std::malloc(byte_len));
                if (!vbuf) {
                    rollback_allocations(i + 1);
                    ErrorState::instance().set_error("Out of memory allocating support preview vertex buffer.");
                    return out;
                }
                std::memcpy(vbuf, rec.vertices.data(), byte_len);
                dst.vertices     = vbuf;
                dst.vertex_count = rec.vertex_count;
            }

            if (!rec.indices.empty() && rec.triangle_count > 0) {
                const std::size_t byte_len = rec.indices.size() * sizeof(uint32_t);
                uint32_t* ibuf = static_cast<uint32_t*>(std::malloc(byte_len));
                if (!ibuf) {
                    rollback_allocations(i + 1);
                    ErrorState::instance().set_error("Out of memory allocating support preview index buffer.");
                    return out;
                }
                std::memcpy(ibuf, rec.indices.data(), byte_len);
                dst.indices        = ibuf;
                dst.triangle_count = rec.triangle_count;
            }
        }

        out.results = arr;
        out.count   = records.size();
        return out;
    } catch (const std::exception& e) {
        ErrorState::instance().set_error(std::string("Exception in get_support_results: ") + e.what());
        return out;
    } catch (...) {
        ErrorState::instance().set_error("Unknown exception in get_support_results.");
        return out;
    }
}

MARC_API MarcErrorCode free_support_results(MarcSupportResultArray array) {
    ScopedDllCallGuard crash_guard("free_support_results");
    try {
        if (array.results) {
            for (std::size_t i = 0; i < array.count; ++i) {
                if (array.results[i].vertices) {
                    std::free(const_cast<float*>(array.results[i].vertices));
                }
                if (array.results[i].indices) {
                    std::free(const_cast<uint32_t*>(array.results[i].indices));
                }
            }
            std::free(array.results);
        }
        return MARC_S_OK;
    } catch (const std::exception& e) {
        ErrorState::instance().set_error(std::string("Exception in free_support_results: ") + e.what());
        return MARC_E_FAIL;
    } catch (...) {
        ErrorState::instance().set_error("Unknown exception in free_support_results.");
        return MARC_E_FAIL;
    }
}

MARC_API void cancel_current_operation(MarcHandle handle) {
    ScopedDllCallGuard crash_guard("cancel_current_operation");
    if (!handle) {
        return;
    }
    // Lock-free atomic flag write: never blocks on handle mutex while preview/slicing/conversion is active
    static_cast<MarcAPI*>(handle)->requestCancel();
}

// ============================================================================
// V2.2 Additive Multi-Format I/O & Interconversion C-ABI Implementations
// ============================================================================

MARC_API MarcErrorCode get_supported_mesh_formats(MarcMeshFormatInfoArray* out_formats) {
    ScopedDllCallGuard crash_guard("get_supported_mesh_formats");
    try {
        ErrorState::instance().clear_error();
        if (!out_formats) {
            ErrorState::instance().set_error("Null out_formats pointer passed to get_supported_mesh_formats.");
            return MARC_E_INVALID;
        }
        out_formats->formats              = nullptr;
        out_formats->count                = 0u;
        out_formats->combined_open_filter = nullptr;

        const auto& meta = Slic3r::IO::MeshCodecRegistry::supportedFormats();
        MarcMeshFormatInfo* arr = static_cast<MarcMeshFormatInfo*>(
            std::calloc(meta.size(), sizeof(MarcMeshFormatInfo)));
        if (!arr) {
            ErrorState::instance().set_error("Out of memory allocating MarcMeshFormatInfoArray.");
            return MARC_E_FAIL;
        }

        auto rollback = [&](std::size_t n) noexcept {
            for (std::size_t k = 0; k < n; ++k) {
                std::free(const_cast<char*>(arr[k].name));
                std::free(const_cast<char*>(arr[k].primary_extension));
                std::free(const_cast<char*>(arr[k].extensions_csv));
                std::free(const_cast<char*>(arr[k].dialog_filter));
            }
            std::free(arr);
        };

        for (std::size_t i = 0; i < meta.size(); ++i) {
            arr[i].struct_size       = static_cast<uint32_t>(sizeof(MarcMeshFormatInfo));
            arr[i].format            = static_cast<MarcMeshFormat>(meta[i].format);
            arr[i].capabilities      = meta[i].capabilities;
            arr[i].name              = dup_cstr_malloc(meta[i].name);
            arr[i].primary_extension = dup_cstr_malloc(meta[i].primary_extension);
            arr[i].extensions_csv    = dup_cstr_malloc(meta[i].extensions_csv);
            arr[i].dialog_filter     = dup_cstr_malloc(meta[i].dialog_filter);
            if (!arr[i].name || !arr[i].primary_extension || !arr[i].extensions_csv || !arr[i].dialog_filter) {
                rollback(i + 1);
                ErrorState::instance().set_error("Out of memory duplicating format descriptor strings.");
                return MARC_E_FAIL;
            }
        }

        char* combined = dup_cstr_malloc(Slic3r::IO::MeshCodecRegistry::combinedOpenDialogFilter());
        if (!combined) {
            rollback(meta.size());
            ErrorState::instance().set_error("Out of memory duplicating combined open dialog filter.");
            return MARC_E_FAIL;
        }

        out_formats->formats              = arr;
        out_formats->count                = meta.size();
        out_formats->combined_open_filter = combined;
        return MARC_S_OK;
    } catch (const std::exception& e) {
        ErrorState::instance().set_error(std::string("Exception in get_supported_mesh_formats: ") + e.what());
        return MARC_E_FAIL;
    } catch (...) {
        ErrorState::instance().set_error("Unknown exception in get_supported_mesh_formats.");
        return MARC_E_FAIL;
    }
}

MARC_API MarcErrorCode free_mesh_format_info_array(MarcMeshFormatInfoArray array) {
    ScopedDllCallGuard crash_guard("free_mesh_format_info_array");
    try {
        if (array.formats) {
            for (std::size_t i = 0; i < array.count; ++i) {
                std::free(const_cast<char*>(array.formats[i].name));
                std::free(const_cast<char*>(array.formats[i].primary_extension));
                std::free(const_cast<char*>(array.formats[i].extensions_csv));
                std::free(const_cast<char*>(array.formats[i].dialog_filter));
            }
            std::free(array.formats);
        }
        if (array.combined_open_filter) {
            std::free(const_cast<char*>(array.combined_open_filter));
        }
        return MARC_S_OK;
    } catch (const std::exception& e) {
        ErrorState::instance().set_error(std::string("Exception in free_mesh_format_info_array: ") + e.what());
        return MARC_E_FAIL;
    } catch (...) {
        ErrorState::instance().set_error("Unknown exception in free_mesh_format_info_array.");
        return MARC_E_FAIL;
    }
}

MARC_API MarcErrorCode detect_mesh_format(const char* file_path_utf8, MarcMeshFormat* out_format) {
    ScopedDllCallGuard crash_guard("detect_mesh_format");
    try {
        ErrorState::instance().clear_error();
        if (!out_format) {
            ErrorState::instance().set_error("Null out_format pointer passed to detect_mesh_format.");
            return MARC_E_INVALID;
        }
        *out_format = MARC_MESH_FORMAT_AUTO;
        const std::string path_str = safe_variable_utf8_cstr(file_path_utf8, "file_path_utf8", false);

        Slic3r::IO::MeshFormat detected = Slic3r::IO::MeshFormat::Auto;
        std::string err;
        if (!Slic3r::IO::MeshFormatSniffer::detectInputFormat(
                path_str, Slic3r::IO::MeshFormat::Auto, detected, nullptr, err)) {
            ErrorState::instance().set_error(err);
            return MARC_E_FAIL;
        }
        *out_format = static_cast<MarcMeshFormat>(detected);
        return MARC_S_OK;
    } catch (const std::invalid_argument& e) {
        ErrorState::instance().set_error(std::string("Invalid argument in detect_mesh_format: ") + e.what());
        return MARC_E_INVALID;
    } catch (const std::exception& e) {
        ErrorState::instance().set_error(std::string("Exception in detect_mesh_format: ") + e.what());
        return MARC_E_FAIL;
    } catch (...) {
        ErrorState::instance().set_error("Unknown exception in detect_mesh_format.");
        return MARC_E_FAIL;
    }
}

MARC_API MarcErrorCode register_io_progress_callback(
    MarcHandle handle,
    MarcIOProgressCallback callback,
    void* user_data) {
    return invoke_api_op(handle, "register_io_progress_callback", [callback, user_data](MarcAPI* api) {
        if (!callback) {
            api->registerIOProgressCallback(nullptr);
        } else {
            api->registerIOProgressCallback(
                [callback, user_data](Slic3r::IO::IOStage stg, int32_t pct, uint64_t proc, uint64_t tot, const char* msg) {
                    callback(static_cast<MarcIOStage>(stg), pct, proc, tot, msg ? msg : "", user_data);
                });
        }
        return MARC_S_OK;
    }, /*allow_modal_ui=*/false);
}

MARC_API MarcErrorCode register_io_diagnostic_callback(
    MarcHandle handle,
    MarcIODiagnosticCallback callback,
    void* user_data) {
    return invoke_api_op(handle, "register_io_diagnostic_callback", [callback, user_data](MarcAPI* api) {
        if (!callback) {
            api->registerIODiagnosticCallback(nullptr);
        } else {
            api->registerIODiagnosticCallback(
                [callback, user_data](const Slic3r::IO::IODiagnosticEntry& e) {
                    callback(static_cast<int32_t>(e.severity),
                             static_cast<MarcIODiagnosticCode>(e.code),
                             static_cast<MarcMeshFormat>(e.src_format),
                             static_cast<MarcMeshFormat>(e.dst_format),
                             e.message.c_str(),
                             user_data);
                });
        }
        return MARC_S_OK;
    }, /*allow_modal_ui=*/false);
}

MARC_API MarcErrorCode convert_mesh_file(
    MarcHandle                handle,
    const char*               input_path_utf8,
    const char*               output_path_utf8,
    const MarcConvertOptions* options,
    MarcConvertResult*        out_result) {

    if (out_result) {
        std::memset(out_result, 0, sizeof(MarcConvertResult));
        out_result->struct_size = static_cast<uint32_t>(sizeof(MarcConvertResult));
        out_result->status      = MARC_E_FAIL;
    }

    Slic3r::IO::MeshConversionReport report;
    MarcErrorCode rc = invoke_api_op(handle, "convert_mesh_file", [&](MarcAPI* api) {
        const std::string in_str  = safe_variable_utf8_cstr(input_path_utf8, "input_path_utf8", false);
        const std::string out_str = safe_variable_utf8_cstr(output_path_utf8, "output_path_utf8", false);

        Slic3r::IO::MeshLoadOptions load_opts;
        Slic3r::IO::MeshSaveOptions save_opts;
        bool apply_world = false;
        MarcAPI::IOProgressHandler op_prog;
        MarcAPI::IODiagnosticHandler op_diag;
        parse_convert_options_c_struct(options, load_opts, save_opts, apply_world, op_prog, op_diag);

        return api->convertMeshFile(in_str, out_str, load_opts, save_opts, report, std::move(op_prog), std::move(op_diag));
    }, /*allow_modal_ui=*/false);

    if (out_result) {
        populate_c_convert_result(out_result, rc, report);
    }
    return rc;
}

MARC_API MarcErrorCode export_loaded_model(
    MarcHandle                handle,
    int32_t                   model_id,
    const char*               output_path_utf8,
    const MarcConvertOptions* options,
    MarcConvertResult*        out_result) {

    if (out_result) {
        std::memset(out_result, 0, sizeof(MarcConvertResult));
        out_result->struct_size = static_cast<uint32_t>(sizeof(MarcConvertResult));
        out_result->status      = MARC_E_FAIL;
    }

    Slic3r::IO::MeshConversionReport report;
    MarcErrorCode rc = invoke_api_op(handle, "export_loaded_model", [&](MarcAPI* api) {
        const std::string out_str = safe_variable_utf8_cstr(output_path_utf8, "output_path_utf8", false);

        Slic3r::IO::MeshLoadOptions load_opts;
        Slic3r::IO::MeshSaveOptions save_opts;
        bool apply_world = false;
        MarcAPI::IOProgressHandler op_prog;
        MarcAPI::IODiagnosticHandler op_diag;
        parse_convert_options_c_struct(options, load_opts, save_opts, apply_world, op_prog, op_diag);

        return api->exportLoadedModel(
            model_id, out_str, apply_world, save_opts, report, std::move(op_prog), std::move(op_diag));
    }, /*allow_modal_ui=*/false);

    if (out_result) {
        populate_c_convert_result(out_result, rc, report);
    }
    return rc;
}

MARC_API MarcErrorCode free_convert_result(MarcConvertResult* result) {
    ScopedDllCallGuard crash_guard("free_convert_result");
    try {
        if (!result) return MARC_S_OK;
        if (result->resolved_output_path) {
            std::free(const_cast<char*>(result->resolved_output_path));
            result->resolved_output_path = nullptr;
        }
        if (result->summary_message) {
            std::free(const_cast<char*>(result->summary_message));
            result->summary_message = nullptr;
        }
        return MARC_S_OK;
    } catch (const std::exception& e) {
        ErrorState::instance().set_error(std::string("Exception in free_convert_result: ") + e.what());
        return MARC_E_FAIL;
    } catch (...) {
        ErrorState::instance().set_error("Unknown exception in free_convert_result.");
        return MARC_E_FAIL;
    }
}

MARC_API MarcErrorCode set_models_v3(MarcHandle handle, MarcModelSpecArrayV3 models) {
    return invoke_api_op(handle, "set_models_v3", [&](MarcAPI* api) {
        return api->setModelsV3(convert_models_v3_to_internal(models));
    }, /*allow_modal_ui=*/false);
}

} // extern "C"
