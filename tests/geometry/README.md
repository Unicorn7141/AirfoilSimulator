# `tests/geometry` - Airfoil, NACA4, Wing and Mesh Tests

GoogleTest suites for [`src/core/geometry`](../../src/core/geometry/README.md).

## Operation and overview

| Item | Value |
| --- | --- |
| Files | `airfoil_test.cpp`, `naca4_test.cpp`, `wing_test.cpp`, `mesh_test.cpp`, `wingmeshgenerator_test.cpp` (0 headers, 5 sources) |
| Suites | `AirfoilTest`, `NACA4Test`, `WingTest`, `MeshTest`, `WingMeshGeneratorTest` |
| Under test | `geometry::Airfoil` (public API only; private helpers are exercised through the constructor), `geometry::NACA4` `geometry::Wing` and `geometry::Mesh` and `geometry::WingMeshGenerator` |
| Build and run | Same `AirfoilSimulator_tests` executable and CTest registration as [`tests/math`](../math/README.md) |

Strategy: `airfoil_test.cpp` uses small piecewise-linear profiles whose area, perimeter, thickness and camber can be computed by hand. Results therefore check against independent values, not against the implementation. `naca4_test.cpp` checks the generator against analytic NACA properties.

Shared fixtures in `airfoil_test.cpp`: `chord = 0.2` (metres), `tolerance = 1e-12`. Normalized profiles:

| Name | Upper (LE to TE) | Lower (LE to TE) | Shape |
| --- | --- | --- | --- |
| `upper` / `lower` | (0,0) (0.5,0.125) (1,0) | (0,0) (0.5,-0.125) (1,0) | closed diamond |
| `openUpper` / `openLower` | (0,0) (1,0.125) | (0,0) (1,-0.125) | triangle, open TE |
| `tiltedUpper` / `tiltedLower` | (0,0) (1.125,0.125) | (0,0) (0.875,-0.125) | open, tilted TE |
| `negativeCamber()` | `upper` | (0,0) (0.25,-0.25) (1,0) | negative camber |

## Mathematical basis and formulas

The expected values in the tests follow from elementary geometry.

- Diamond area, with diagonals $1$ and $0.25$: $\bar A = \tfrac12(1)(0.25) = 0.125$, so $A = 0.125 c^2 = 0.005$.
- Triangle area, with base $0.25$ at $x=1$ and height $1$: $\bar A = 0.125$, again $A = 0.005$.
- Diamond perimeter: $P = 4\sqrt{0.5^2 + 0.125^2} c$. Open triangle: $P = \big(2\sqrt{1 + 0.125^2} + 0.25\big)c$.
- Tilted TE at $x = 1$: the upper segment gives $\bar y = 0.125/1.125 = 1/9$, and the closing segment from $(1.125, 0.125)$ to $(0.875,-0.125)$ crosses $x = 1$ at $\bar y = 0$. So $t = c/9$ and $z = c/18$.
- Negative camber at $x = 0.25$: the upper envelope is $0.0625$ and the lower is $-0.25$, so $z = \tfrac12(0.0625 - 0.25) c = -0.01875$.
- Scaling: thickness, camber and perimeter scale linearly with $c$, and area scales with $c^2$.

NACA checks:

- Cosine spacing for $N = 5$: $x_1 = (1 - \cos\frac{\pi}{4})/2 = 0.1464466094$, $x_2 = 0.5$, $x_3 = 0.8535533906$.
- 0012 symmetry: $\mathbf u_i = (l_{i,x}, -l_{i,y})$ to $10^{-12}$, and the maximum thickness is $0.12 c = 0.012$ within $2\times10^{-5}$.
- 2412 camber recovery: averaging each upper and lower pair cancels the normal offset, $\tfrac12(\mathbf u_i + \mathbf l_i) = (x_i, y_c(x_i))$. The test expects a maximum of $0.02$ (within $2\times10^{-6}$) near $x = 0.4$ (within $0.006$).
- Open 2412 TE gap: $2 \cdot 5t \cdot 0.0021 \cdot c = 0.021 \cdot 0.12 \cdot 0.1 = 0.000252$.

## File-by-file breakdown

### `airfoil_test.cpp`

| Group | What it verifies |
| --- | --- |
| Construction and getters | stores the inputs; rejects an empty name and bad chords (0, -0, negative, $\pm\infty$, NaN); copies the surfaces; `getPointCount` counts shared endpoints |
| Validation through the constructor | rejects empty or single-point surfaces, non-finite values, a wrong LE, a wrong TE midpoint, a TE at $1-10^{-10}$; accepts a TE at $1+10^{-10}$; rejects consecutive duplicates, fewer than 3 boundary vertices, zero area, swapped surfaces, crossings, self-intersection, non-adjacent touching, collinear backtracking, and overlap at the LE or TE; accepts a straight collinear continuation |
| Setters | strong guarantee for `setName`, `setChordLength` and `setSurfaces`; `setSurfaces` copies its inputs and accepts aliases of its own surfaces |
| LE and TE | LE is the origin; closed, open and tilted TE midpoints |
| Thickness | at vertices, interpolated, at the chord ends (closed and open), tilted TE closing segment, vertical segments, overhanging nose with $x < 0$, out-of-range queries, and maxima located on the lower surface or at the TE |
| Camber | zero for symmetric profiles, positive, signed negative, largest-magnitude selection, open-profile ends, out-of-range queries |
| Area, perimeter, scaling | diamond, triangle and tilted values; linear and quadratic chord scaling |

### `naca4_test.cpp`

`ValidatesDesignations`, `RejectsInvalidInputs` (`24A2`, $N = 2$, bad chords), `DefaultGeometryHas150PointsPerSurfaceAndClosedEdges`, `Symmetric0012HasMirroredSurfaces`, `Symmetric0012UsesCosineSpacing`, `PairedMidpointsRecover2412Camber`, `OpenCamberedTrailingEdgeUsesEndpointDistance`, `PhysicalDimensionsScaleWithChord`.

See [technical debt](../../docs/technical-debt.md) for proposed coverage improvements and the maximum-camber counterexample.

### `wing_test.cpp`

106 fixture tests cover construction, span validation (including signed zero, NaN and infinities), airfoil ownership, getters, aspect ratio, nominal planform area, volume and dimensional scaling, setter behavior, independent copies, inclusive tip stations and adjacent floating-point values, open/closed trailing edges, unequal surface point counts, constant sections, point ordering and nonthrowing API contracts.

The open-edge volume regression uses chord 0.4 m and span 0.75 m. Upper points are (0,0), (0.3,0.15), (0.8,0.10), (1,0.03); lower points are (0,0), (0.4,-0.08), (1,-0.03). Independent trapezoid areas are 0.0225 + 0.0625 + 0.013 = 0.098 above the chord and 0.016 + 0.033 = 0.049 below. The expected physical volume is (0.098 + 0.049) × 0.4² × 0.75 = 0.01764 m³.

Reported Windows milestone: 436 passed, 11 skipped, 0 failed across 447 discovered tests. Mesh topology and aerodynamic behavior are not tested by this suite.

### `mesh_test.cpp`

101 ordinary `MeshTest` cases exercise the public API. Fixtures construct a right triangle (legs 2 and 3), unit square, unit-coordinate tetrahedron and cubes with configurable size, translation, winding and omitted/reversed faces. Independent expected values include triangle area 3, square area 1, tetrahedron area $(3+\\sqrt3)/2$ and volume $1/6$, and cube area $6s^2$ and volume $s^3$.

Coverage includes default construction, sequential indices, duplicate vertices/faces, nonfinite coordinates, invalid/repeated indices, collinear/coincident vertices, cross-product overflow, rejected-insertion state preservation, normal direction and perpendicularity, areas, signed and checked volumes, translation, bounds including unused vertices, missing faces, three-face edges, winding, reserve/clear/reuse, copy independence and const-reference/noexcept contracts. The usual absolute tolerance is 1e-12, with a tighter tolerance for the small-triangle case.

Mesh milestone user-reported Windows run (December 19, 2026): 537 passed, 11 skipped, 0 failed, 548 discovered across the project. The 101 Mesh tests are registered in the shared test executable. No new execution was performed for this documentation revision.

```powershell
ctest --test-dir cmake-build-testing -R "^MeshTest\\." --output-on-failure
```

Not covered exhaustively: extreme volume arithmetic, self-intersections, non-manifold vertices, disconnected shells and general geometric validity beyond indexed edge checks.


### `wingmeshgenerator_test.cpp`

78 tests exercise the public generator with explicit profiles, including triangular and diamond sections, asymmetric camber, concavities, collinear vertices, unequal surface counts, blunt and closed trailing edges, dense zigzags and small nonzero trailing-edge gaps. Dimension sweeps include 1e-20 and 1e20 and highly unequal chord/span values. The suite checks vertex and face counts, coordinates, index validity, topology, orientation, areas, volumes and independent mesh ownership.

The expected extrusion identities are V = A × span and S = 2A + P × span, where A is section area and P is closed section perimeter. Euler's identity V_count - E_count + F_count = 2 checks the expected topology of a closed genus-zero surface; it is not by itself a proof of geometric validity.

Latest user-reported Windows run (December 19, 2026): **615 passed, 11 skipped, 0 failed, 626 discovered** across the project. This adds 78 passing generator tests to the Mesh milestone. No tests were rerun during documentation editing. NACA-to-mesh integration and robust near-degenerate predicates remain follow-up work.
