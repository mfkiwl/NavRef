#include "navref/core/version.hpp"

namespace navref {

/**
 * @brief Obtain the build-configured NavRef version.
 * @return Non-owning view of the static project version string.
 */
std::string_view version() noexcept {
    return NAVREF_VERSION;
}

}
