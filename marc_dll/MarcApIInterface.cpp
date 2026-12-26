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
    // Lock-free atomic flag write: never blocks on handle mutex while preview/slicing is active
    static_cast<MarcAPI*>(handle)->requestCancel();
}

} // extern "C"
