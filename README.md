# AirfoilSimulator

A C++20 desktop application under development for designing airfoils, analyzing aerodynamic behavior, and generating 3D-printable wings for experimental wind-tunnel testing.

The project aims to connect mathematical airfoil geometry, aerodynamic simulation, and physical experimentation in a single application. Its computational core is independent of Qt so that numerical algorithms can be tested and developed separately from the graphical interface.

**Status:** Early development (v0.1.0). The mathematical foundation, generic airfoil geometry, NACA four-digit generator, and unit-testing infrastructure are operational. Airfoil file import/export, aerodynamic analysis, interactive visualization, and wing export are planned features.

## Features and roadmap

- [x] Double-precision 2D and 3D vector mathematics
- [x] Dot products, cross products, normalization, distances, and angles
- [x] Principal-axis and arbitrary-axis 3D rotations using Rodrigues' formula
- [x] Mathematical constants and degree/radian conversions
- [x] GoogleTest and CTest integration
- [x] Generic airfoil geometry and geometric properties
- [x] NACA four-digit airfoil generation with cosine spacing and open or closed trailing edges
- [x] Unit tests for airfoil geometry and NACA four-digit generation
- [ ] Airfoil coordinate file (.dat) import and export
- [ ] Three-dimensional wing geometry and mesh generation
- [ ] Flow conditions and aerodynamic analysis
- [ ] Pressure, velocity, and airflow visualization
- [ ] Qt Widgets interface for interactive airfoil design
- [ ] STL export of printable wings with a configurable spanwise mounting hole for a 6 mm rod
- [ ] Validation against reference data and physical wind-tunnel measurements

The initial aerodynamic solver is intended for educational and preliminary engineering analysis. An inviscid panel method alone cannot reliably predict viscous drag, flow separation, or stall.

## Technology stack

| Component | Technology |
| --- | --- |
| Language | C++20 |
| Desktop framework | Qt 6 Widgets |
| Build system | CMake 3.29+ and Ninja |
| Testing | GoogleTest 1.17.0 and CTest |
| Development IDE | CLion |
| Initial target platform | Windows, MinGW-w64 |

## Project structure

```text
AirfoilSimulator/
├── CMakeLists.txt
├── README.md
├── .gitignore
├── src/
│   ├── main.cpp
│   └── core/
│       ├── math/
│       │   ├── constants.h
│       │   ├── vector2.h
│       │   └── vector3.h
│       ├── geometry/
│       │   ├── airfoil.h
│       │   ├── airfoil.cpp
│       │   ├── naca4.h
│       │   └── naca4.cpp
│       ├── io/             # Planned
│       ├── mesh/           # Planned
│       ├── aerodynamics/   # Planned
│       ├── simulation/     # Planned
│       └── export/         # Planned
├── tests/
│   ├── CMakeLists.txt
│   ├── math/
│   │   ├── constants_test.cpp
│   │   ├── vector2_test.cpp
│   │   └── vector3_test.cpp
│   └── geometry/
│       ├── airfoil_test.cpp
│       └── naca4_test.cpp
├── resources/
└── docs/
```

Empty directories may not appear in a Git checkout until files are added to them.

## Getting started

### Prerequisites

- A compiler supporting C++20
- CMake 3.29 or newer
- Ninja
- Qt 6 with a compiler-compatible build of the Core, Gui, and Widgets modules (GUI builds only)
- Internet access for the initial GoogleTest download (test builds only)

On Windows, use a MinGW compiler compatible with the installed Qt package. The current development setup uses the official Qt MinGW toolchain. Make CMake, Ninja, and the selected compiler available on `PATH`, or configure their locations through CLion.

### Build the application

From the repository root, configure a Debug build (PowerShell example; replace the Qt prefix with your own installation directory):

```powershell
cmake -S . -B cmake-build-debug -G Ninja -DCMAKE_BUILD_TYPE=Debug -DAIRFOIL_BUILD_GUI=ON -DBUILD_TESTING=OFF -DCMAKE_PREFIX_PATH="F:/Qt/6.12.1/mingw_64"
cmake --build cmake-build-debug
```

For a Release build, use a separate build directory and set `CMAKE_BUILD_TYPE=Release`.

On Windows, the Qt `bin` directory and the matching MinGW `bin` directory must be available on the application's runtime `PATH`. Distribution packaging with Qt deployment tools is planned separately.

### Build and run the unit tests

The testing configuration does not require Qt. GoogleTest is downloaded and built automatically by CMake using `FetchContent`.

```powershell
cmake -S . -B cmake-build-testing -G Ninja -DCMAKE_BUILD_TYPE=Debug -DAIRFOIL_BUILD_GUI=OFF -DBUILD_TESTING=ON
cmake --build cmake-build-testing --target AirfoilSimulator_tests
ctest --test-dir cmake-build-testing --output-on-failure
```

### CLion profiles

Configure the following CMake options in **Settings > Build, Execution, Deployment > CMake**. Select the same compatible compiler toolchain for each profile.

| Profile | Build type | GUI | Testing |
| --- | --- | --- | --- |
| Debug | Debug | ON | OFF |
| Release | Release | ON | OFF |
| Testing | Debug | OFF | ON |

Set `-DAIRFOIL_BUILD_GUI` and `-DBUILD_TESTING` according to the table. Set `-DCMAKE_PREFIX_PATH` to the local Qt installation for GUI profiles. Use separate build directories for each profile. Run `All CTest` or the `AirfoilSimulator_tests` GoogleTest configuration to execute the tests.

Local IDE settings and machine-specific CMake user presets are intentionally excluded from version control.

## Testing status

Latest reported local test run: **December 18, 2026** — all tests passed, including the airfoil geometry and NACA four-digit suites.

The current suite covers mathematical constants, angle conversions, vector arithmetic, exception handling, dot and cross products, normalization, angular calculations, and 2D and 3D rotation invariants. The geometry suites additionally exercise airfoil properties, input validation, and NACA four-digit generation. These tests verify the covered mathematical and geometric behavior; they do not establish aerodynamic accuracy or validate future simulation features.

## Design principles

- Keep the mathematical and engineering core independent of GUI dependencies.
- Use double-precision calculations and radians internally.
- Use a right-handed Cartesian coordinate system.
- Keep small mathematical utilities header-only; separate larger algorithms into headers and source files.
- Develop new functionality incrementally and verify it with automated tests.
- Keep local build configuration, generated binaries, and downloaded dependencies out of version control.

## License

A project license has not yet been selected. Third-party dependencies are distributed under their respective licenses.
