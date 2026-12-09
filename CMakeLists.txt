cmake_minimum_required(VERSION 3.24)
project(NavRef VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Compatibility for older, pinned upstream CMake projects with CMake 4.
if(CMAKE_VERSION VERSION_GREATER_EQUAL 4.0 AND NOT DEFINED CMAKE_POLICY_VERSION_MINIMUM)
    set(CMAKE_POLICY_VERSION_MINIMUM 3.10)
endif()

include(CTest)
include(cmake/dependencies.cmake)

add_library(navref_core STATIC
    src/core/version.cpp
    src/core/gnss_time.cpp
    src/core/chronos_clock_mapper.cpp
    src/core/signal_id.cpp
    src/core/nav_state.cpp
    src/math/atlas.cpp
    src/math/so3.cpp
    src/math/numerical.cpp
)
target_compile_features(navref_core PUBLIC cxx_std_17)
target_include_directories(navref_core PUBLIC "${PROJECT_SOURCE_DIR}/include")
target_compile_definitions(navref_core PRIVATE NAVREF_VERSION="${PROJECT_VERSION}")
target_link_libraries(navref_core PUBLIC Eigen3::Eigen)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang|AppleClang")
    target_compile_options(navref_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(navref apps/navref.cpp)
target_link_libraries(navref PRIVATE navref_core CLI11::CLI11 fmt::fmt)

if(BUILD_TESTING)
    add_executable(navref_tests
        tests/core/smoke_test.cpp
        tests/core/gnss_time_test.cpp
        tests/core/observations_test.cpp
        tests/math/atlas_test.cpp
        tests/math/so3_test.cpp
        tests/math/nav_state_test.cpp
    )
    target_link_libraries(navref_tests PRIVATE navref_core GTest::gtest_main fmt::fmt yaml-cpp::yaml-cpp)
    include(GoogleTest)
    gtest_discover_tests(navref_tests)
    add_test(NAME cli_version COMMAND navref --version)
endif()
