#include "MarcAPIInterfaceInternal.h"
#include "MarcAPIInterface.h"
#include "../marc_src/MarcAPI.hpp"
#include "../marc_src/ErrorState.hpp"
#include "../marc_src/Logger.hpp"
#include "../marc_src/DllNotifier.hpp"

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

std::mutex g_api_gate; // Serializes cross-DLL calls across threads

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
            "-character GuiData buffer limit (path truncated or missing null terminator).");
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
        im.path        = safe_bounded_cstr(m.path, sizeof(m.path), "GuiData.path");
        im.buildconfig = safe_bounded_cstr(m.buildconfig, sizeof(m.buildconfig), "GuiData.buildconfig");
        im.number      = m.number;
        im.xpos        = m.xpos;
        im.ypos        = m.ypos;
        im.zpos        = m.zpos;
        im.roll        = m.roll;
        im.pitch       = m.pitch;
        im.yaw         = m.yaw;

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

void report_dll_error(const char* func_name, const std::string& fallback_detail) noexcept {
    const char* recorded = ErrorState::instance().get_last_error();
    std::string msg;
    if (recorded && recorded[0] != '\0') {
        msg = std::string("[") + func_name + "] " + recorded;
    } else {
        msg = std::string("[") + func_name + "] " + fallback_detail;
        ErrorState::instance().set_error(msg);
    }
    DllNotifier::show_error("MARC Slicer DLL Error", msg);
}

template <typename Func>
MarcErrorCode invoke_api_op(MarcHandle handle, const char* func_name, Func&& fn) noexcept {
    ScopedDllCallGuard crash_guard(func_name);
    try {
        std::lock_guard<std::mutex> lock(g_api_gate);
        ErrorState::instance().clear_error();

        if (!handle) {
            const std::string msg = std::string("Invalid (null) MarcHandle passed to ") + func_name + ".";
            ErrorState::instance().set_error(msg);
            DllNotifier::show_error("MARC Slicer DLL Error", msg);
            return MARC_E_INVALID;
        }

        MarcErrorCode rc = fn(static_cast<MarcAPI*>(handle));
        if (rc != MARC_S_OK) {
            if (rc == static_cast<MarcErrorCode>(MARC_E_NOTIMPL)) {
                report_dll_error(func_name, "Requested operation is not implemented.");
            } else {
                report_dll_error(func_name, "Operation failed.");
            }
        }
        return rc;
    } catch (const std::invalid_argument& e) {
        const std::string msg = std::string("Invalid argument in ") + func_name + ": " + e.what();
        ErrorState::instance().set_error(msg);
        DllNotifier::show_error("MARC Slicer DLL - Invalid Input", msg);
        return MARC_E_INVALID;
    } catch (const std::exception& e) {
        const std::string msg = std::string("Exception in ") + func_name + ": " + e.what();
        ErrorState::instance().set_error(msg);
        DllNotifier::show_error("MARC Slicer DLL Exception", msg);
        return MARC_E_FAIL;
    } catch (...) {
        const std::string msg = std::string("Unknown non-standard C++ exception caught in ") + func_name + ".";
        ErrorState::instance().set_error(msg);
        DllNotifier::show_error("MARC Slicer DLL Exception", msg);
        return MARC_E_FAIL;
    }
}

} // namespace

extern "C" {

MARC_API const char* get_last_error_message() {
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
        std::lock_guard<std::mutex> lock(g_api_gate);
        ErrorState::instance().clear_error();
        if (bed_width <= 0.0f || bed_depth <= 0.0f) {
            const std::string msg = "Invalid build plate dimensions passed to create_marc_api (bed_width and bed_depth must be > 0).";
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
        std::lock_guard<std::mutex> lock(g_api_gate);
        if (handle) {
            delete static_cast<MarcAPI*>(handle);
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
        std::lock_guard<std::mutex> lock(g_api_gate);
        if (!handle) {
            const std::string msg = "Invalid (null) MarcHandle passed to register_progress_callback.";
            ErrorState::instance().set_error(msg);
            DllNotifier::show_error("MARC Slicer DLL Error", msg);
            return;
        }
        static_cast<MarcAPI*>(handle)->registerProgressCallback(callback);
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
        std::lock_guard<std::mutex> lock(g_api_gate);
        ErrorState::instance().clear_error();

        if (!handle) {
            const std::string msg = "Invalid (null) MarcHandle passed to get_models.";
            ErrorState::instance().set_error(msg);
            DllNotifier::show_error("MARC Slicer DLL Error", msg);
            return result;
        }

        std::vector<InternalModel> internal_models = static_cast<MarcAPI*>(handle)->get_internal_models();
        if (internal_models.empty()) {
            return result;
        }

        // Use calloc so every field (including stylesconfig) is guaranteed zero-initialized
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

            allocated[i].stylesconfig[0] = '\0';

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

} // extern "C"
