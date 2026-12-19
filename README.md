# AirfoilSimulator

A C++20 desktop application under development for designing airfoils, analyzing aerodynamic behavior, and generating 3D-printable wings for experimental wind-tunnel testing.

The project aims to connect mathematical airfoil geometry, aerodynamic simulation, and physical experimentation in a single application. Its computational core is independent of Qt so that numerical algorithms can be tested and developed separately from the graphical interface.

**Status:** Early development (v0.1.0). The mathematical foundation, generic airfoil geometry, NACA four-digit generator, DAT file import/export, a directory-backed airfoil library, and unit-testing infrastructure are implemented. A default storage location, aerodynamic analysis, interactive visualization, and wing export are planned features.

## Features and roadmap

- [x] Double-precision 2D and 3D vector mathematics
- [x] Dot products, cross products, normalization, distances, and angles
- [x] Principal-axis and arbitrary-axis 3D rotations using Rodrigues' formula
- [x] Mathematical constants and degree/radian conversions
- [x] GoogleTest and CTest integration
- [x] Generic airfoil geometry and geometric properties
- [x] NACA four-digit airfoil generation with cosine spacing and open or closed trailing edges
- [x] Unit tests for airfoil geometry and NACA four-digit generation
- [x] Airfoil coordinate file (`.dat`) import and export with geometry validation and round-trip coordinate precision
- [x] Unit tests for DAT import and export
- [x] Directory-backed airfoil library: list, load, save without overwriting, and remove DAT entries
- [x] Unit tests for airfoil library operations and concurrent saves
- [ ] Default library storage directory and graphical library controls
- [ ] Three-dimensional wing geometry and mesh generation
- [ ] Flow conditions and aerodynamic analysis
- [ ] Pressure, velocity, and airflow visualization
- [ ] Qt Widgets interface for interactive airfoil design
- [ ] STL export of printable wings with a configurable spanwise mounting hole for a 6 mm rod
- [ ] Validate aerodynamic predictions against reference data and wind-tunnel measurements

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
│       ├── io/
│       │   ├── airfoilio.h
│       │   ├── airfoilio.cpp
│       │   ├── airfoillib.h
│       │   └── airfoillib.cpp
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
│   ├── geometry/
│   │   ├── airfoil_test.cpp
│   │   └── naca4_test.cpp
│   └── io/
│       ├── airfoilio_test.cpp
│       └── airfoillib_test.cpp
├── resources/
└── docs/
```

Empty directories may not appear in a Git checkout until files are added to them.

## Airfoil file import and export

The core exposes `airfoil::io::AirfoilIO` for reading and writing Selig-style DAT coordinate files without Qt.

A supported file starts with the airfoil name, followed by whitespace-separated normalized `x y` coordinate pairs in this order: upper trailing edge → leading edge → lower trailing edge.

For example:

```text
Example airfoil
1.0 0.0
0.5 0.06
0.0 0.0
0.5 -0.06
1.0 0.0
```

- Open and closed trailing edges are supported.
- The importer validates the file, coordinate syntax, finite values, leading-edge location, and airfoil geometry. An exact origin is preferred; a unique point within the leading-edge tolerance may be snapped to the origin.
- Scientific notation, tabs, and blank coordinate lines are accepted. Numbers use a decimal point regardless of the user's locale.
- Coordinates remain normalized to the chord. The physical chord length is supplied on import; it is not stored in the DAT file.
- Export preserves double-precision coordinate values using `max_digits10`, and replaces an existing destination file.

Example using the core API:

```cpp
#include "core/io/airfoilio.h"

const auto foil = airfoil::io::AirfoilIO::importDAT("example.dat", 0.2);
airfoil::io::AirfoilIO::exportDAT("copy.dat", foil);
```

The example uses a chord length of 0.2 in the desired length unit (for example, meters). Other DAT layouts, such as Lednicer-style files, and automatic normalization of arbitrary coordinates are not currently supported.

## Airfoil library

Use `airfoil::io::AirfoilLib` to manage DAT files within a directory you choose. The constructor creates missing directories; there is no built-in default or GUI library yet.

```cpp
#include "core/geometry/naca4.h"
#include "core/io/airfoillib.h"

airfoil::io::AirfoilLib library("my-airfoils");
const auto foil = airfoil::geometry::NACA4::generate("2412", 0.2);
library.saveAirfoil("naca2412.dat", foil); // Fails if this entry already exists.
const auto loaded = library.loadAirfoil("naca2412.dat", 0.2);
```

Library operations accept a DAT basename, not an absolute path or subdirectory. Listing returns sorted paths without scanning file contents or following file symlinks. Library saves require filesystem hard-link support and never intentionally replace an existing entry. Unlike `AirfoilLib::saveAirfoil`, direct `AirfoilIO::exportDAT` **does** overwrite.

## Developer documentation

- [Source architecture](src/README.md)
- [Mathematical utilities](src/core/math/README.md)
- [Airfoil geometry and NACA formulas](src/core/geometry/README.md)
- [DAT format and library contracts](src/core/io/README.md), including [`airfoillib.h` API](src/core/io/README.md#airfoillibh) and [`airfoillib.cpp` implementation](src/core/io/README.md#airfoillibcpp)
- Test coverage: [math](tests/math/README.md), [geometry](tests/geometry/README.md), and [I/O](tests/io/README.md)
- [Technical debt and known limitations](docs/technical-debt.md)

## Getting started

### Prerequisites

- A compiler supporting C++20
- CMake 3.29 or newer
- Ninja
- Qt 6 with a compiler-compatible build of the Core, Gui, and Widgets modules (GUI builds only)
- Internet access for the initial GoogleTest download (test builds only)

On Windows, use a MinGW compiler compatible with the installed Qt package. If you use MSYS2 UCRT64, use Qt and MinGW from that same toolchain; do not mix them with a different Qt distribution. Make CMake, Ninja, and the selected compiler available on `PATH`, or configure their locations through CLion.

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

Latest verified test run: **December 19, 2026** — **342 discovered: 341 passed, 1 skipped, 0 failed** (Linux, GCC 14.2, GoogleTest 1.17.0, Qt-independent core). The skipped test requires a case-insensitive volume.

| Test suite | Tests |
| --- | ---: |
| Mathematical constants and angle conversions | 21 |
| Vector2 | 36 |
| Vector3 | 49 |
| Airfoil geometry | 58 |
| NACA four-digit generation | 8 |
| AirfoilIO | 58 |
| AirfoilLib (including 44 parameterized filename cases) | 112 |
| **Total discovered** | **342** |

The DAT integration tests cover malformed files, filesystem errors, coordinate ordering, open and closed trailing edges, near-origin handling, locale independence, precision, and repeated import/export round trips. Library coverage includes validation, no-overwrite saves, and concurrent saves. These tests verify the covered mathematical, geometric, and file I/O behavior; they do not establish aerodynamic accuracy or validate future simulation features.

## Design principles

- Keep the mathematical and engineering core independent of GUI dependencies.
- Use double-precision calculations and radians internally.
- Use a right-handed Cartesian coordinate system.
- Keep small mathematical utilities header-only; separate larger algorithms into headers and source files.
- Develop new functionality incrementally and verify it with automated tests.
- Keep local build configuration, generated binaries, and downloaded dependencies out of version control.

## License

A project license has not yet been selected. Third-party dependencies are distributed under their respective licenses.
