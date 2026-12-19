# `src` - Application Sources

Root of the C++ include tree and home of the GUI entry point.

## Operation and overview

| Item | Value |
| --- | --- |
| Role | `src/` is the public include root of `AirfoilSimulator_core` (`target_include_directories(... PUBLIC src)`), so every include reads `"core/<area>/<file>.h"` |
| Files directly in this folder | `main.cpp` |
| Subfolders | [`core/math`](core/math/README.md), [`core/geometry`](core/geometry/README.md), [`core/io`](core/io/README.md) |
| Namespaces | `airfoil::math`, `airfoil::geometry`, `airfoil::io` (none in `main.cpp`) |
| Build targets | `AirfoilSimulator_core` (static library, all of `core/`); `AirfoilSimulator` (Qt executable from `main.cpp`, only when `AIRFOIL_BUILD_GUI=ON`) |

### Layering

```text
core/math      Vector2, Vector3, constants         (header-only, no deps)
   ▲
core/geometry  Airfoil, NACA4, Wing, Mesh, WingMeshGenerator (math)
   ▲
core/io        AirfoilIO, AirfoilLib, STLExporter  (geometry, filesystem)
               AirfoilLib -> AirfoilIO             (single DAT format)

main.cpp       Qt Widgets placeholder              (Qt6 only; links core but includes none of it)
```

Dependencies point toward the math and geometry foundations: geometry uses math, `AirfoilIO` serializes validated geometry, and `AirfoilLib` adds directory management around `AirfoilIO`. `Wing` owns an `Airfoil` and converts normalized section coordinates into physical 3D sections; it does not create a mesh. `Mesh` independently owns physical vertices and indexed faces, computes geometric properties and checks edge incidence and winding. `WingMeshGenerator` connects the two models by building a closed indexed surface from the wing boundary. None of `core/` depends on Qt. The GUI target links the core, but its current placeholder does not instantiate the library.

### File persistence

- `AirfoilIO`: direct Selig DAT import/export at a caller-supplied path, including external files.
- `AirfoilLib`: persistent directory with sorted discovery, filename validation, loading, no-overwrite saving, and removal. It delegates file serialization and parsing to `AirfoilIO` rather than duplicating that logic.
- `STLExporter`: binary triangular surface export with configurable coordinate scaling, float conversion and validation before writing.
- Both DAT classes use the same normalized DAT format; the physical chord is provided at load time. A future GUI or configuration layer chooses the actual default library path.

See [I/O contracts](core/io/README.md) for filesystem assumptions and [the roadmap](../README.md#features-and-roadmap) for planned features.

## Mathematical basis and formulas

`main.cpp` contains no mathematics. The library-wide conventions are:

- Units: radians internally; airfoil coordinates normalized by chord $c$; physical lengths $= c \bar\ell$ and areas $= c^2\bar A$.
- Frame: right-handed Cartesian. For airfoils, $+x$ runs from the LE to the TE and $+y$ points up (geometric upper direction; suction and pressure depend on the flow). For wings, Z is spanwise, centered at zero, with tips at ±span/2.
- Numerical geometry uses `double`. See the geometry and I/O READMEs for the checks that use tolerances.

A normalized coordinate is a fraction of chord, not a length in metres. Multiplying both coordinates by chord scales every length by chord and every section area by chord squared. Extruding that section along span gives volume = section area × span. For example, a 0.004 m² section extruded 0.5 m encloses 0.002 m³. The mesh is a surface representation of that volume; it does not calculate airflow. STL export scales physical coordinates by a positive factor (1000 by default), rounds them to binary32, and computes normals from the rounded geometry. Scaling lengths by a factor s scales areas by s² and volumes by s³; unit normals remain dimensionless.

See each subfolder README for the formulas.

## File-by-file breakdown

### `main.cpp`

- Responsibilities: a placeholder Qt 6 Widgets program that creates a `QApplication`, shows a 200 x 100 `QPushButton` labeled "Hello world!", and returns `QApplication::exec()`.
- Includes: `<QApplication>`, `<QPushButton>`. It includes no core headers, although the target links `AirfoilSimulator_core`.
- Preconditions: Qt 6 Core, Gui and Widgets found by CMake (`CMAKE_PREFIX_PATH`); on Windows, Qt and MinGW `bin` directories on the runtime `PATH`.
- Failure modes: standard Qt startup failures, for example a missing platform plugin.
- Complexity: not applicable. Not covered by tests.
