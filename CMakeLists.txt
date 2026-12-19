cmake_minimum_required(VERSION 3.29)

project(AirfoilSimulator
        VERSION 0.1.0
        LANGUAGES CXX
)

# ============================================================
# C++ configuration
# ============================================================

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)

# ============================================================
# Build options
# ============================================================

option(AIRFOIL_BUILD_GUI "Build the Qt desktop application" ON)

# ============================================================
# Core library
# ============================================================

add_library(AirfoilSimulator_core STATIC
        src/core/math/vector2.h
        src/core/math/vector3.h
        src/core/math/constants.h

        src/core/geometry/airfoil.h
        src/core/geometry/airfoil.cpp
        src/core/geometry/naca4.cpp
        src/core/geometry/naca4.h

        src/core/io/airfoilio.cpp
        src/core/io/airfoilio.h
        src/core/io/airfoillib.cpp
        src/core/io/airfoillib.h
        src/core/geometry/wing.cpp
        src/core/geometry/wing.h
        src/core/geometry/mesh.cpp
        src/core/geometry/mesh.h
        src/core/geometry/wingmeshgenerator.cpp
        src/core/geometry/wingmeshgenerator.h
        src/core/io/stlexporter.cpp
        src/core/io/stlexporter.h
)

target_include_directories(AirfoilSimulator_core PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

target_compile_features(AirfoilSimulator_core PUBLIC
        cxx_std_20
)

# ============================================================
# Qt desktop application
# ============================================================

if (AIRFOIL_BUILD_GUI)

    find_package(Qt6 REQUIRED COMPONENTS
            Core
            Gui
            Widgets
    )

    add_executable(AirfoilSimulator
            src/main.cpp
    )

    set_target_properties(AirfoilSimulator PROPERTIES
            AUTOMOC ON
            AUTOUIC ON
            AUTORCC ON
    )

    target_link_libraries(AirfoilSimulator PRIVATE
            AirfoilSimulator_core
            Qt6::Core
            Qt6::Gui
            Qt6::Widgets
    )

endif ()

# ============================================================
# Unit testing
# ============================================================

include(CTest)

if (BUILD_TESTING)
    add_subdirectory(tests)
endif ()