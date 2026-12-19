include(FetchContent)

# ============================================================
# GoogleTest configuration
# ============================================================

set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
        googletest
        URL https://github.com/google/googletest/archive/refs/tags/v1.17.0.tar.gz
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)

FetchContent_MakeAvailable(googletest)

# ============================================================
# Testing executable
# ============================================================

add_executable(AirfoilSimulator_tests
        math/constants_test.cpp
        math/vector2_test.cpp
        math/vector3_test.cpp
        geometry/airfoil_test.cpp
        geometry/naca4_test.cpp
        io/airfoilio_test.cpp
        io/airfoillib_test.cpp
        geometry/wing_test.cpp
        geometry/mesh_test.cpp
        geometry/wingmeshgenerator_test.cpp
        io/stlexporter_test.cpp
)

target_link_libraries(AirfoilSimulator_tests PRIVATE
        AirfoilSimulator_core
        GTest::gtest_main
)

# ============================================================
# MinGW runtime configuration
# ============================================================

if (WIN32 AND MINGW)

    get_filename_component(
            MINGW_BIN_DIR
            "${CMAKE_CXX_COMPILER}"
            DIRECTORY
    )

    set_property(
            TARGET AirfoilSimulator_tests
            PROPERTY TEST_LAUNCHER
            "${CMAKE_COMMAND};-E;env;--modify;PATH=path_list_prepend:${MINGW_BIN_DIR};--"
    )

endif ()

# ============================================================
# Automatic test discovery
# ============================================================

include(GoogleTest)

gtest_discover_tests(
        AirfoilSimulator_tests
        DISCOVERY_TIMEOUT 30
)