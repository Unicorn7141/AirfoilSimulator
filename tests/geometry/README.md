# `tests/geometry` - Airfoil and NACA4 Tests

GoogleTest suites for [`src/core/geometry`](../../src/core/geometry/README.md).

## Operation and overview

| Item | Value |
| --- | --- |
| Files | `airfoil_test.cpp`, `naca4_test.cpp` (0 headers, 2 sources) |
| Suites | `AirfoilTest`, `NACA4Test` |
| Under test | `geometry::Airfoil` (public API only; private helpers are exercised through the constructor) and `geometry::NACA4` |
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

- Diamond area, with diagonals $1$ and $0.25$: $\bar A = \tfrac12(1)(0.25) = 0.125$, so $A = 0.125\,c^2 = 0.005$.
- Triangle area, with base $0.25$ at $x=1$ and height $1$: $\bar A = 0.125$, again $A = 0.005$.
- Diamond perimeter: $P = 4\sqrt{0.5^2 + 0.125^2}\;c$. Open triangle: $P = \big(2\sqrt{1 + 0.125^2} + 0.25\big)c$.
- Tilted TE at $x = 1$: the upper segment gives $\bar y = 0.125/1.125 = 1/9$, and the closing segment from $(1.125, 0.125)$ to $(0.875,-0.125)$ crosses $x = 1$ at $\bar y = 0$. So $t = c/9$ and $z = c/18$.
- Negative camber at $x = 0.25$: the upper envelope is $0.0625$ and the lower is $-0.25$, so $z = \tfrac12(0.0625 - 0.25)\,c = -0.01875$.
- Scaling: thickness, camber and perimeter scale linearly with $c$, and area scales with $c^2$.

NACA checks:

- Cosine spacing for $N = 5$: $x_1 = (1 - \cos\frac{\pi}{4})/2 = 0.1464466094$, $x_2 = 0.5$, $x_3 = 0.8535533906$.
- 0012 symmetry: $\mathbf u_i = (l_{i,x}, -l_{i,y})$ to $10^{-12}$, and the maximum thickness is $0.12\,c = 0.012$ within $2\times10^{-5}$.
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
