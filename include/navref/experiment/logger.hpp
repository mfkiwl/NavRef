#pragma once

#include "navref/experiment/config.hpp"

#include <ostream>
#include <string_view>

namespace navref::experiment {

class Logger {
public:
    Logger(std::ostream& stream, LogLevel threshold);
    void write(LogLevel level, std::string_view module, std::string_view message);

private:
    std::ostream& stream_;
    LogLevel threshold_;
};

}
