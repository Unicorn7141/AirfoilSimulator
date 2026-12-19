# AirfoilSimulator

A C++20 desktop application under development for designing airfoils, analyzing aerodynamic behavior, and generating 3D-printable wings for experimental wind-tunnel testing.

The project aims to connect mathematical airfoil geometry, aerodynamic simulation, and physical experimentation in a single application. Its computational core is independent of Qt so that numerical algorithms can be tested and developed separately from the graphical interface.

**Status:** Early development (v0.1.0). The mathematical foundation, generic airfoil geometry, NACA four-digit generator, DAT file import/export, directory-based airfoil library, rectangular wing geometry, indexed triangular meshes, wing mesh generation, binary STL export, and unit-testing infrastructure are implemented. The core can now generate, import, save, list, reopen, and remove airfoil profiles. Automatic selection of a default storage location, aerodynamic analysis, interactive visualization, and mounting-hole geometry remain planned.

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
- [x] Directory-based airfoil library: create, list, load, save without overwriting, and remove normalized DAT profiles
- [x] Library filename validation, staged saves, and filesystem/integration tests
- [ ] Application-managed default storage directory and graphical library browser
- [x] Three-dimensional rectangular wing geometry and unit tests
- [x] Indexed triangular mesh storage, geometric queries and edge validation
- [x] Triangulated wing mesh generation with closed end caps and topology validation
- [ ] Interactive 3D preview
- [ ] Flow conditions and aerodynamic analysis
- [ ] Pressure, velocity, and airflow visualization
- [ ] Qt Widgets interface for interactive airfoil design
- [x] Binary STL export with unit scaling and float-precision validation
- [ ] Configurable spanwise mounting hole for a 6 mm rod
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
│       │   ├── naca4.cpp
│       │   ├── wing.h
│       │   ├── wing.cpp
│       │   ├── mesh.h
│       │   ├── mesh.cpp
│       │   ├── wingmeshgenerator.h
│       │   └── wingmeshgenerator.cpp
│       ├── io/
│       │   ├── airfoilio.h
│       │   ├── airfoilio.cpp
│       │   ├── airfoillib.h
│       │   ├── airfoillib.cpp
│       │   ├── stlexporter.h
│       │   └── stlexporter.cpp
│       ├── aerodynamics/   # Planned
│       └── simulation/     # Planned
├── tests/
│   ├── CMakeLists.txt
│   ├── math/
│   │   ├── constants_test.cpp
│   │   ├── vector2_test.cpp
│   │   └── vector3_test.cpp
│   ├── geometry/
│   │   ├── airfoil_test.cpp
│   │   ├── naca4_test.cpp
│   │   ├── wing_test.cpp
│   │   ├── mesh_test.cpp
│   │   └── wingmeshgenerator_test.cpp
│   └── io/
│       ├── airfoilio_test.cpp
│       ├── airfoillib_test.cpp
│       └── stlexporter_test.cpp
├── resources/
└── docs/
    └── technical-debt.md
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
- Direct export preserves double-precision coordinate values using `max_digits10`. It creates or truncates the destination and does not provide failure-atomic replacement. Use the library API for no-overwrite saves.

Example using the core API:

```cpp
#include "core/io/airfoilio.h"

const auto foil = airfoil::io::AirfoilIO::importDAT("example.dat", 0.2);
airfoil::io::AirfoilIO::exportDAT("copy.dat", foil);
```

The example uses a chord length of 0.2 in the desired length unit (for example, meters). Other DAT layouts, such as Lednicer-style files, and automatic normalization of arbitrary coordinates are not currently supported.

## Airfoil library

`airfoil::io::AirfoilLib` manages a caller-selected directory of the same Selig-style `.dat` files used by direct import and export. There is no separate proprietary file format or database.

- The directory is resolved to an absolute path and missing directories are created.
- Listing returns sorted absolute paths to eligible regular DAT files directly inside the directory; extensions are case-insensitive, symbolic links and subdirectories are excluded, and content is validated when loading.
- Load, save, and remove accept a **filename**, not an absolute path or a nested path. A filename is separate from the airfoil's internal display name. Files are opened using the name returned by the listing.
- Saving exports to a uniquely created temporary subdirectory, then publishes the complete file using a hard link to the requested name. Existing destinations are never intentionally overwritten, even if competing saves target the same filename. Hard-link support on the library filesystem is required.
- Removal deletes the selected regular DAT file, not directories or symbolic links. There is no recycle bin or undo in the core API.
- The physical chord remains a caller-supplied parameter on load. The saved DAT contains normalized geometry and a display name only.

Example using generated geometry and the library API:

```cpp
#include "core/geometry/naca4.h"
#include "core/io/airfoillib.h"

void libraryExample() {
    const airfoil::io::AirfoilLib library("airfoils");
    const auto foil = airfoil::geometry::NACA4::generate("2412", 0.2);

    // Requires the destination filename not to exist.
    library.saveAirfoil("NACA2412.dat", foil);

    for (const auto& path : library.listAirfoils()) {
        const auto saved = library.loadAirfoil(path.filename(), 0.2);
        // Use saved geometry here.
    }

    // Explicit deletion, if requested by the user:
    // library.removeAirfoil("NACA2412.dat");
}
```

To add an external DAT file to the library, import it with `AirfoilIO::importDAT` and then call `saveAirfoil` with the desired library filename. The library directory is supplied by the caller; an application-wide default and GUI workflow are not implemented yet. See [I/O contracts and known limitations](src/core/io/README.md) before integrating the API into the interface.

## Rectangular wing geometry

`airfoil::geometry::Wing` extrudes a constant airfoil section along a finite positive span, centered at Z = 0. It provides aspect ratio, nominal planform area, solid volume and physical 3D upper/lower section coordinates. Both open and closed trailing edges are supported. Chord and span use the same length unit. Mesh generation is available separately; binary STL export is available separately; mounting holes are not implemented yet.

See [geometry documentation](src/core/geometry/README.md#rectangular-wing-geometry) for formulas and API contracts.

## Indexed triangular meshes

`airfoil::geometry::Mesh` stores physical 3D vertices and indexed triangles independently of `Wing`. It calculates face normals, triangle and surface areas, signed volume and axis-aligned bounds. Checked volume requires closed indexed edges and consistent winding. These checks do not establish a geometrically valid solid or printability. `WingMeshGenerator::generate(wing)` now constructs a closed triangular surface from a valid wing.

See [mesh API and formulas](src/core/geometry/README.md#indexed-triangular-meshes).

## From a profile to a solid wing

An airfoil is the shape seen when a wing is cut across its span. The chord is the reference distance from the front (leading edge) to the rear (trailing edge). Span is the distance between the two wing tips. Thickness describes the separation between upper and lower surfaces; camber describes their mean position relative to the chord line. These geometric properties do not by themselves predict lift or drag.

For example, a normalized point (0.5, 0.1) on a 0.2 m chord becomes (0.1 m, 0.02 m). A 0.5 m span places copies of that section at Z = -0.25 m and +0.25 m. The generator joins corresponding boundary edges with triangles and fills both tips using ear clipping (successively removing valid corner triangles).

```cpp
#include "core/geometry/naca4.h"
#include "core/geometry/wingmeshgenerator.h"

const auto foil = airfoil::geometry::NACA4::generate("2412", 0.2);
const airfoil::geometry::Wing wing(foil, 0.5);
const auto mesh = airfoil::geometry::WingMeshGenerator::generate(wing);
```

The mesh represents the exterior of a solid constant-section wing, not a flow simulation or a hollow printable shell. See [the generator algorithm](src/core/geometry/README.md#wing-mesh-generation) for the geometry and limitations.

## Binary STL export

The core can write a closed triangular wing surface to a binary STL file for inspection in a slicer. STL stores coordinates without units: the default scale of 1000 converts metres to millimetres. Pass 1.0 if the mesh already uses millimetres.

```cpp
#include "core/geometry/naca4.h"
#include "core/geometry/wingmeshgenerator.h"
#include "core/io/stlexporter.h"

const auto foil = airfoil::geometry::NACA4::generate("2412", 0.2, 150, true);
const airfoil::geometry::Wing wing(foil, 0.15);
const auto mesh = airfoil::geometry::WingMeshGenerator::generate(wing);
airfoil::io::STLExporter::exportBinary("NACA2412.stl", mesh);
```

This example specifies a 200 mm reference chord and 150 mm span. The closed profile has 298 boundary vertices and the mesh has 1,188 triangles, giving a 59,484-byte STL. The NACA designation specifies 2% maximum mean-line camber at 40% chord and 12% nominal thickness. The exporter writes the exterior surface, not infill, a mounting hole, or printer instructions.

Geometry and float conversion are checked before opening the destination. Existing files are overwritten; write failures may leave incomplete output. See [STL format and export contracts](src/core/io/README.md#stlexporter--binary-mesh-export).

## Developer documentation

- [Source architecture](src/README.md)
- [Mathematical utilities](src/core/math/README.md)
- [Airfoil geometry and NACA formulas](src/core/geometry/README.md)
- [DAT and STL formats, file I/O and airfoil library contracts](src/core/io/README.md), including [the library API](src/core/io/README.md#airfoillibh) and [implementation details](src/core/io/README.md#airfoillibcpp)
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

Latest reported Windows/MinGW CTest run: **December 19, 2026** — **615 passed, 11 skipped, 0 failed (626 tests discovered)**. Reported from CLion for the WingMeshGenerator milestone; skipped tests are not counted as passed.

| Test suite | Expected Windows test instances |
| --- | ---: |
| Mathematical constants and angle conversions | 21 |
| Vector2 | 36 |
| Vector3 | 49 |
| Airfoil geometry | 58 |
| NACA four-digit generation | 8 |
| AirfoilIO | 58 |
| AirfoilLib (including parameterized filename cases) | 111 |
| Wing | 106 |
| Mesh | 101 |
| WingMeshGenerator | 78 |
| STLExporter (including parameterized cases) | 86 |
| **Expected source-level total** | **712** |

The DAT integration tests cover malformed files, filesystem errors, coordinate ordering, open and closed trailing edges, near-origin handling, locale independence, precision, and repeated import/export round trips. The library tests cover directory creation, filename validation, discovery, reading, no-overwrite saves, failed-export cleanup, deletion, isolation, NACA round trips, and concurrent saves.

The Wing suite covers span and station validation, ownership, scaling, volume, surface generation and copy semantics. The Mesh suite covers insertion validation, normals, areas, volumes, bounds, edge incidence, winding, reservation, clearing, copying and API contracts. The WingMeshGenerator suite checks independent geometry and topology, concave and collinear boundaries, small trailing-edge gaps and dimension scaling. The STLExporter suite adds 60 fixture tests and 26 parameterized instances, including NACA integration and independent binary decoding. Its run results have not yet been reported. One extra POSIX-only filename-filtering test brings the expected source-level total to 713 on non-Windows builds; the Wing, Mesh and WingMeshGenerator milestones have not been reported as run on Linux. The earlier Linux run recorded in the repository documentation reported 341 passed, 1 skipped and 0 failed out of 342 discovered tests (GCC 14.2, GoogleTest 1.17.0). Some library tests conditionally skip when the test volume lacks the necessary symbolic-link capability, when no relative path between the working and temporary directories is available, or when the case-insensitive overwrite condition does not apply. See the [I/O tests](tests/io/README.md) for details. The full CLion skip messages are required to confirm individual reasons for the reported run.

These tests verify covered mathematical, geometric, and file I/O behavior; they do not establish aerodynamic accuracy, prove race-free behavior in an untrusted directory, or validate future simulation features.

## Design principles

- Keep the mathematical and engineering core independent of GUI dependencies.
- Use double-precision calculations and radians internally.
- Use a right-handed Cartesian coordinate system.
- Keep small mathematical utilities header-only; separate larger algorithms into headers and source files.
- Develop new functionality incrementally and verify it with automated tests.
- Keep local build configuration, generated binaries, and downloaded dependencies out of version control.

## License

A project license has not yet been selected. Third-party dependencies are distributed under their respective licenses.
