// ErrorState.cpp
#include "ErrorState.hpp"

namespace Marc {

ErrorState& ErrorState::instance() {
    static ErrorState inst;
    return inst;
}

void ErrorState::set_error(const std::string& message) {
    {
        std::lock_guard<std::mutex> lock(error_mutex);
        last_error = message;
    }
    Logger::instance().log("Error: " + message);
}

void ErrorState::clear_error() noexcept {
    try {
        std::lock_guard<std::mutex> lock(error_mutex);
        last_error.clear();
    } catch (...) {
    }
}

const char* ErrorState::get_last_error() noexcept {
    static thread_local std::string tls_snapshot;
    try {
        std::lock_guard<std::mutex> lock(error_mutex);
        tls_snapshot = last_error;
    } catch (...) {
        return "Error retrieving last error state.";
    }
    return tls_snapshot.c_str();
}

bool ErrorState::has_error() noexcept {
    try {
        std::lock_guard<std::mutex> lock(error_mutex);
        return !last_error.empty();
    } catch (...) {
        return false;
    }
}

} // namespace Marc
