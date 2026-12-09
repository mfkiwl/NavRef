#include "navref/core/version.hpp"

namespace navref {

std::string_view version() noexcept {
    return NAVREF_VERSION;
}

} // namespace navref
