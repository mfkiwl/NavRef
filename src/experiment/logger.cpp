#include "navref/experiment/logger.hpp"

#include <nlohmann/json.hpp>

#include <chrono>
#include <stdexcept>

namespace navref::experiment {

/**
 * @brief Bind a synchronous structured logger to an output stream.
 * @param stream Output stream that must outlive the logger.
 * @param threshold Maximum accepted verbosity.
 */
Logger::Logger(std::ostream& stream, LogLevel threshold) : stream_(stream), threshold_(threshold) {}

/**
 * @brief Write one JSON log record when its severity passes the threshold.
 * @param level Message severity.
 * @param module Originating component.
 * @param message Diagnostic text.
 * @throws std::runtime_error If the log cannot be written.
 * @note Wall-clock Unix milliseconds are not GPST measurement time.
 */
void Logger::write(LogLevel level, std::string_view module, std::string_view message) {
    if (level > threshold_) {
        return;
    }
    const auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    const nlohmann::json record{{"unix_ms", timestamp}, {"level", log_level_name(level)},
                                {"module", module}, {"message", message}};
    stream_ << record.dump() << '\n';
    stream_.flush();
    if (!stream_) {
        throw std::runtime_error("Log write failed");
    }
}

}
