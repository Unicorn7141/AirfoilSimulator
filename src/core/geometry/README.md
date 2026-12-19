# `src/core/geometry` - Airfoil, NACA Generator, Wing and Mesh Geometry

The validated 2D airfoil representation, NACA four-digit section generator and constant-section 3D wing model and indexed triangular mesh.

## Operation and overview

| Item | Value |
| --- | --- |
| Role | Owns airfoil, wing and mesh data models and their invariants; produces airfoils analytically |
| Namespace | `airfoil::geometry` |
| Files | `airfoil.h`, `airfoil.cpp`, `naca4.h`, `naca4.cpp`, `wing.h`, `wing.cpp`, `mesh.h`, `mesh.cpp`, `wingmeshgenerator.h`, `wingmeshgenerator.cpp` (5 headers, 5 sources) |
| Project dependencies | `core/math/vector2.h` (both), `core/math/constants.h` (`naca4.cpp`), `core/math/vector3.h` (`wing.h`, `mesh.h`) |
| Used by | `core/io/airfoilio.*`, `core/io/airfoillib.*`, `tests/geometry/*`, `tests/io/airfoilio_test.cpp`, `tests/io/airfoillib_test.cpp` |
| Build | Part of the `AirfoilSimulator_core` static library; include root is `src/` (so includes read `"core/..."`) |
| Tests | [Geometry tests](../../../tests/geometry/README.md) and [IO tests](../../../tests/io/README.md) |

### Data flow

```text
"2412", chord, N, closedTE
        │
        ▼
NACA4::generate ──► parseDesignation ──► {m, p, t}
        │            for i in 0..N-1: x_i (cosine) → y_t, y_c, θ → upper/lower point
        ▼
Airfoil(name, chord, upper, lower) ──► areSurfacesValid (throws on failure)
        │
        ├──► getters / thickness / camber / area / perimeter   (chord-scaled)
        ├──► io::AirfoilIO::exportDAT                           (direct normalized export)
        └──► io::AirfoilLib::saveAirfoil -> exportDAT           (library, no overwrite)
```

`Airfoil` is a value type. It owns `std::string name`, `double chordLength` and two `std::vector<Vector2>` surfaces, and it is copyable and movable with the implicit special members. Surfaces are always copied in, by the constructor and by `setSurfaces`. Surface getters return references to the vectors owned by the object. References to their elements and iterators may be invalidated when surfaces are replaced.

The library stores the same normalized coordinates used by direct DAT export. Loading a stored file reconstructs an `Airfoil` through the validated constructor, with a new caller-supplied physical chord. The library filename is independent of the internal display name. A non-empty `Airfoil` name is not necessarily exportable: DAT export rejects whitespace-only and multiline names; import trims surrounding whitespace. See [I/O contracts](../io/README.md) for details.

### `Airfoil` class invariants

A successfully constructed object satisfies the following checks (unless later moved from). Name and chord are checked separately; surface rules are checked by `areSurfacesValid`:

1. `name` is non-empty.
2. `chordLength` is finite and $> 0$.
3. Each surface has $\ge 2$ points, every coordinate is finite, and no two consecutive points on one surface are exactly equal.
4. Both surfaces run LE to TE and start at exactly $(0, 0)$.
5. The TE midpoint $\tfrac12(\mathbf u_{\text{last}} + \mathbf l_{\text{last}})$ lies within $10^{-9}$ of $(1, 0)$.
6. At least one boundary vertex has $x \ge 1$.
7. The closed boundary (upper LE to TE, closing segment, lower TE to LE) is a simple polygon with negative (clockwise) signed area.

`NACA4` is a non-instantiable (`NACA4() = delete`) set of stateless static functions.

Thread safety: all `NACA4` functions and all `Airfoil` `const` members are safe to call concurrently. `Airfoil` setters need external synchronization.

## Mathematical basis and formulas

### Geometry and physics primer

Imagine slicing a wing perpendicular to its span. The resulting outline is the airfoil. The leading edge (LE) is its front and the trailing edge (TE) is its rear. Chord c is the reference length joining them; span b measures tip-to-tip length. Normalized coordinates are dimensionless fractions of chord, so a point (0.5, 0.1) with c = 0.2 m lies 0.1 m along X and 0.02 m along Y. A normalized area of 0.1 becomes 0.1 × 0.2² = 0.004 m².

Thickness is the vertical distance between the upper and lower envelope at a given X; camber is their average height. For example, heights +0.03 m and -0.01 m give thickness 0.04 m and camber +0.01 m. These vertical measurements differ from the normal thickness used in analytic NACA construction. A NACA 2412 designation encodes 2% maximum mean-line camber at 40% chord and 12% nominal thickness. These describe shape, not measured aerodynamic performance.

Lift is the aerodynamic force perpendicular to the relative airflow; drag is the component parallel to it. Angle of attack is the angle between the chord reference and incoming flow direction (using the usual aerodynamic convention). Neither lift nor drag is computed by the current geometry core. Aspect ratio describes how slender a wing is: for a rectangular planform it is span/chord. Planform area is the nominal top-view reference area, not the wetted exterior surface area.

A polygon joins sampled points with straight segments. More samples can better approximate a smooth curve but do not make the representation analytic. A mesh represents a 3D surface with triangles; its vertices are positions and its triangle indices specify connectivity. Winding means the order in which a triangle lists its vertices, which determines the direction of its normal.

### Coordinate frame

Coordinates are normalized by chord $c$: $\bar x = x/c$, $\bar y = y/c$, with the LE at $(0,0)$ and the nominal TE at $(1,0)$, $+\bar y$ up. Results are scaled on the way out:

$$t_{\text{phys}} = c \bar t,\qquad z_{\text{phys}} = c \bar z,\qquad A_{\text{phys}} = c^2 \bar A,\qquad P_{\text{phys}} = c \bar P$$

The unit of chord c (metres in the tests) determines the physical length unit. Lengths use metres, areas square metres, and extruded volumes cubic metres when chord and span are in metres.

### Boundary polygon

With upper points $\mathbf u_0..\mathbf u_m$ and lower points $\mathbf l_0..\mathbf l_n$ with both first points at the origin, the validation boundary is

$$B = (\mathbf u_0, \ldots, \mathbf u_m,\ \mathbf l_n, \ldots, \mathbf l_1)$$

$\mathbf l_n$ is dropped when $\mathbf l_n = \mathbf u_m$ exactly (closed TE). For an open TE, the edge $\mathbf u_m \to \mathbf l_n$ is the TE closing segment.

Signed area (shoelace) and the orientation requirement:

$$\bar A_s = \frac12\sum_{i=0}^{N-1} \mathbf b_i \times \mathbf b_{(i+1)\bmod N} < 0$$

The boundary must be clockwise. Swapping the two surfaces reverses the sign of the area; a zero or positive signed area is rejected. The orientation check does not independently guarantee that the named upper surface is above the named lower surface at every station on a non-x-monotone profile.

### Simplicity test

For segments $[\mathbf a,\mathbf b]$ and $[\mathbf c,\mathbf d]$, the orientations are

$$o_1 = (\mathbf b-\mathbf a)\times(\mathbf c-\mathbf a),\ o_2 = (\mathbf b-\mathbf a)\times(\mathbf d-\mathbf a),\ o_3 = (\mathbf d-\mathbf c)\times(\mathbf a-\mathbf c),\ o_4 = (\mathbf d-\mathbf c)\times(\mathbf b-\mathbf c)$$

The segments properly cross when $o_1 o_2 < 0$ and $o_3 o_4 < 0$. They touch when some $o_k = 0$ and the corresponding endpoint lies in the other segment's bounding box. Edges that share a vertex are checked only for collinear overlap (backtracking). All non-adjacent edge pairs are tested, which costs $O(N^2)$.

### Vertical envelope, thickness and camber

For a station $\bar x \in [0,1]$, each segment with $\min(a_x,b_x) \le \bar x \le \max(a_x,b_x)$ contributes

$$\bar y = a_y + \frac{\bar x - a_x}{b_x - a_x}(b_y - a_y)$$

If $a_x = b_x$, both endpoint $y$ values contribute. Over all segments, including the TE closing segment:

$$\bar t(\bar x) = \max \bar y - \min \bar y, \qquad \bar z(\bar x) = \tfrac12(\max \bar y + \min \bar y)$$

These are vertical measures over the whole boundary. On a non-x-monotone profile, such as an overhanging nose, they span every crossing. They are not the thickness and camber measured normal to the mean line.

Both maximum queries sample the vertex abscissae in $[0,1]$, plus $\bar x = 0$ and $\bar x = 1$. On a vertex-free interval, the top and bottom of a simple piecewise-linear boundary are linear functions, so their difference and mean are linear there.

For thickness, the sampled endpoints include every incident boundary segment, so the thickness at a vertex is at least as large as either one-sided limiting thickness. The sampled maximum is therefore exact in ideal arithmetic. For camber, the same argument requires continuous upper and lower envelopes at the interval endpoints. On a general non-x-monotone profile, the extrema of the vertical envelope can jump at a vertex; the signed average can then miss a larger magnitude approached from one side. `getMaxCamber()` returns the signed largest magnitude **among the sampled stations**, not a guaranteed global maximum for all accepted profiles. See [technical debt](../../../docs/technical-debt.md) for a counterexample.

### Perimeter

$$\bar P = \sum_{i=0}^{m-1}\lVert \mathbf u_{i+1}-\mathbf u_i\rVert + \sum_{j=0}^{n-1}\lVert \mathbf l_{j+1}-\mathbf l_j\rVert + \lVert \mathbf u_m - \mathbf l_n\rVert$$

### NACA four-digit sections

Designation $MPTT$: $m = M/100$, $p = P/10$, $t = TT/100$.

Thickness (half-thickness) distribution:

$$y_t(x) = 5t\left(0.2969\sqrt{x} - 0.1260 x - 0.3516 x^2 + 0.2843 x^3 + a_4 x^4\right)$$

For a closed trailing edge, use `a₄ = −0.1036` and `yₜ(1) = 0`. For an open trailing edge, use `a₄ = −0.1015` and `yₜ(1) = 0.0105t`.

So an open TE has a total gap of $0.021 t$ along the normal. For 2412 at $c = 0.1$ m, that is $0.000252$ m, which is the value in `OpenCamberedTrailingEdgeUsesEndpointDistance`.

Mean camber line and slope (for symmetric sections, $m=0$ and both quantities are defined as zero without division by $p$):

| Chord station | Mean camber `y_c` | Slope `dy_c/dx` |
| --- | --- | --- |
| `0 ≤ x ≤ p` | `(m / p²) × (2px − x²)` | `(2m / p²) × (p − x)` |
| `p < x ≤ 1` | `[m / (1 − p)²] × (1 − 2p + 2px − x²)` | `[2m / (1 − p)²] × (p − x)` |

Thickness applied perpendicular to the camber line, with $\theta = \arctan(dy_c/dx)$:

$$x_{u,l} = x \mp y_t\sin\theta, \qquad y_{u,l} = y_c \pm y_t\cos\theta$$

Cosine spacing for $N$ samples per surface:

$$\beta_i = \frac{i\pi}{N-1},\qquad x_i = \frac{1-\cos\beta_i}{2},\qquad i = 0,\ldots,N-1$$

This clusters points near the LE and TE, where curvature is highest. For $N = 5$: $x = 0,\ 0.1464,\ 0.5,\ 0.8536,\ 1$.

### Edge cases and numerical stability

- LE tolerance: the LE must be exactly $(0,0)$. `NACA4::generate` overwrites `front()` with the exact origin, and `AirfoilIO::importDAT` snaps a near-origin point.
- The midpoint tolerance is symmetric, but the independent full-chord coverage rule requires some $x \ge 1$. For a profile whose maximum $x$ is its TE, a TE at $1 + 10^{-10}$ may pass while one at $1 - 10^{-10}$ fails.
- Exact predicates: orientation and on-segment tests compare rounded products against exactly $0$, with no epsilon. Nearly collinear or nearly touching segments are classified by rounding. The predicates are not robust in the computational-geometry sense.
- The normal thickness offset can move upper-surface $x$ slightly below $0$ near a cambered nose. The envelope logic supports this.
- For an open, cambered TE, upper $x_m > 1$ and lower $x_n < 1$. Their midpoint is the camber point at $x = 1$.
- Vertical-envelope camber can differ from the analytic mean line, especially for thick, highly cambered sections.
- Validation and maximum queries are quadratic in the number of points. See [technical debt](../../../docs/technical-debt.md) for performance and coverage notes.

## File-by-file breakdown

### `airfoil.h`

- Responsibilities: declares `geometry::Airfoil` and documents its invariants, frame and units, moved-from state, and thread-safety and exception contracts.
- Public API: the constructor; getters `getName`, `getChordLength`, `getUpperSurface`, `getLowerSurface`, `getPointCount`; setters `setName`, `setChordLength`, `setSurfaces`; geometry queries `getLeadingEdge`, `getTrailingEdge`, `getThicknessAt`, `getMaxThickness`, `getCamberAt`, `getMaxCamber`, `getArea`, `getPerimeter`.
- Private helpers: `isChordLengthValid`, `areSurfacesValid`, `segmentsIntersect`, `isPointOnSegment` (all `static`), and `getVerticalBoundsAt`.
- Includes: `<string>`, `<vector>`, `<cstddef>`, `<utility>`, `"core/math/vector2.h"`.

### `airfoil.cpp`

| Function | Preconditions | Postconditions or result | Complexity | Failure modes |
| --- | --- | --- | --- | --- |
| Constructor | none | invariants hold | $O(N^2)$ | `invalid_argument` (empty name, bad chord, bad surfaces) |
| `setName` | none | name replaced | $O(L)$ | `invalid_argument` if empty; strong guarantee |
| `setChordLength` | none | chord replaced | $O(1)$ | `invalid_argument` if non-finite or $\le 0$ |
| `setSurfaces` | none | both replaced, or neither | $O(N^2)$ | `invalid_argument`; `bad_alloc` from the copy; strong guarantee; alias-safe |
| `getLeadingEdge` | invariants | exactly $(0,0)$ | $O(1)$ | UB on a moved-from object |
| `getTrailingEdge` | invariants | normalized TE midpoint | $O(1)$ | UB on a moved-from object |
| `getThicknessAt` / `getCamberAt` | $\bar x \in [0,1]$ | chord-scaled vertical measure | $O(N)$ | `invalid_argument` if out of range or NaN; `domain_error` if non-finite or missing vertical bounds result (e.g. extreme arithmetic) |
| `getMaxThickness` / `getMaxCamber` | invariants | largest sampled thickness / signed camber magnitude; global exactness caveat above | $O(N^2)$ | same errors as vertical queries |
| `getArea` | invariants | $c^2\lvert\bar A_s\rvert$ | $O(N)$ | `std::terminate` on a moved-from object (`noexcept` plus `.at()`) |
| `getPerimeter` | invariants | $c \bar P$, including the TE gap | $O(N)$ | UB on a moved-from object (`back()` of an empty vector) |

The `getPointCount()` result counts the shared LE twice, and a closed TE twice. The diamond test profile therefore reports 6 points for a 4-vertex polygon.

### `naca4.h`

- Responsibilities: declares `geometry::NACA4`.
- Public API: `isDesignationValid(std::string)` and `generate(designation, chordLength, pointsPerSurface = 150, closedTrailingEdge = true)`.
- Private API: `Parameters {maxCamber, camberPosition, maxThickness}`, `parseDesignation`, `getThicknessAt`, `getCamberAt`, `getCamberSlopeAt`.

### `naca4.cpp`

| Function | Preconditions | Result | Complexity | Failure modes |
| --- | --- | --- | --- | --- |
| `isDesignationValid` | none | true for 4 ASCII digits, $TT \ne 00$, and ($M = 0 \Leftrightarrow P = 0$) | $O(1)$ | none (`noexcept`) |
| `parseDesignation` | none | $\{m, p, t\}$ | $O(1)$ | `invalid_argument` |
| `getThicknessAt` | $x \in [0,1]$ | $y_t(x)$; exactly $0$ at $x = 1$ when closed | $O(1)$ | NaN for $x < 0$ (never passed) |
| `getCamberAt` / `getCamberSlopeAt` | $m = 0$, or $0 < p < 1$ | $y_c$, $dy_c/dx$ | $O(1)$ | none |
| `generate` | none | `Airfoil` named `"NACA " + designation` | $O(N)$ sampling plus $O(N^2)$ validation | `invalid_argument` (chord, $N < 3$, designation); `length_error` or `bad_alloc` for a huge $N$ |

Valid examples: `0012`, `2412`, `4415`. Rejected: `""`, `241`, `24125`, `24A2`, `2400` (zero thickness), `2012` (camber without position), `0412` (position without camber).


### Rectangular wing geometry

`Wing` owns an `Airfoil` by value and a finite positive span $b$. The section is constant along the span, without sweep, taper, twist or dihedral. The right-handed frame uses chordwise X, vertical Y and spanwise Z, with the wing centered at Z = 0. Chord and span must use the same physical length unit.

For chord $c$ and normalized section area $A_n$:

- Aspect ratio: $AR = b/c$.
- Nominal planform area: $S = bc$ (not the actual projected envelope of an overhanging section).
- Solid extrusion volume: $V = b c^2 A_n = b A$, where `Airfoil::getArea()` already returns physical area, including the trailing-edge closing segment.
- Section coordinates: $(x,y,z) = (c\bar x,c\bar y,z)$ for finite $z$ in the inclusive interval $[-b/2,b/2]$.

Surface queries return independent vectors in the original LE-to-TE order. They preserve different upper/lower point counts and open trailing edges; they do not generate triangles or end caps.

### `wing.h` and `wing.cpp`

| API | Result or contract | Complexity |
| --- | --- | --- |
| Constructor | Owns the supplied valid airfoil; rejects nonfinite or nonpositive span with `invalid_argument` | O(N) for an lvalue airfoil copy; O(1) move |
| `getAirfoil` | Const reference to owned section | O(1) |
| `getSpan`, `getChordLength`, `getAspectRatio`, `getPlanformArea` | Physical dimensions, dimensionless aspect ratio and nominal area | O(1) |
| `getVolume` | Physical section area times span | O(N) |
| `getUpperSurfaceAt`, `getLowerSurfaceAt` | New vector of physical 3D points; invalid station throws `invalid_argument`; allocation can fail | O(N) |
| `setSpan` | Validates before assignment; invalid input preserves state | O(1) |
| `setAirfoil` | Replaces owned section by move; copying an lvalue argument can throw before entry | O(N) copy or O(1) move |

The private `generateSurfaceAt` shares validation and coordinate conversion between both surface queries. Here N denotes the relevant number of section points. The class assumes a valid, non-moved-from airfoil. Finite inputs do not guarantee finite derived products at extreme magnitudes. Concurrent const access requires no concurrent mutation. Mesh generation is implemented separately by WingMeshGenerator; export remains future work.

### Indexed triangular meshes

`Mesh` is a Qt-independent value type owning vectors of physical `Vector3` vertices and `Triangle` records. Each triangle contains three zero-based vertex indices (`a`, `b`, `c`) in winding order. `BoundingBox` contains componentwise minimum and maximum coordinates. No unit conversion, vertex welding or automatic triangulation occurs.

For vertex positions $a,b,c$, the oriented cross product is $q=(b-a)\\times(c-a)$. Its magnitude is twice the triangle area; the unit normal is $q/\\lVert q\\rVert$. Reversing two indices reverses the normal but preserves area. Surface area sums all stored triangle areas, including duplicate faces.

The signed volume is $V_s=\\frac16\\sum a\\cdot(b\\times c)$, the sum of oriented tetrahedral volumes relative to the origin. For a valid closed outward-oriented solid it is positive, and reversing every face negates it. Open meshes have no guaranteed physical volume; cancellation and overflow are possible. Checked volume returns $|V_s|$ after the edge checks and a finite-result check.

### `mesh.h` and `mesh.cpp`

| API | Contract | Complexity |
| --- | --- | --- |
| `Mesh()` | Default constructs two empty vectors | O(1) |
| `addVertex(vertex)` | Appends finite coordinates; returns index; rejects nonfinite components with `invalid_argument` | Amortized O(1) |
| `addTriangle(triangle)` | Checks indices first (`out_of_range`), then distinct indices and finite nonzero cross magnitude (`invalid_argument`); returns index | Amortized O(1) |
| `getVertices()`, `getTriangles()` | Const references to owned vectors | O(1) |
| `getVertexCount()`, `getTriangleCount()`, `isEmpty()` | Counts and whether both containers are empty | O(1) |
| `getTriangleNormal(index)`, `getTriangleArea(index)` | Unit normal or area; invalid index throws `out_of_range` | O(1) |
| `getSurfaceArea()`, `getSignedVolume()` | Unchecked sums; zero for no faces | O(T) |
| `getVolume()` | Requires watertightness and consistent winding (`domain_error`); nonfinite signed volume throws `overflow_error` | O(T log T) |
| `getBounds()` | Axis-aligned bounds of all vertices, including unused ones; no vertices throws `domain_error` | O(V) |
| `isWatertight()` | False for no faces; every unordered indexed edge must occur exactly twice | O(T log T) |
| `hasConsistentWinding()` | Every directed indexed edge occurs at most once; true for empty meshes | O(T log T) |
| `reserve(vertexCount, triangleCount)` | Reserves capacity without changing counts; allocation/length errors may propagate | O(V+T) worst case |
| `clear()` | Removes faces and vertices, retains capacity | O(V+T) upper bound |

V and T denote vertex and triangle counts. Edge checks use ordered maps with O(T) auxiliary storage. The private cross-product and triangle-area helpers assume validated indices. Insertion validates before modifying geometry; duplicate positions and duplicate faces are allowed. Vector growth can invalidate element references and iterators; clearing invalidates references to removed elements. Copies own independent storage. A failed second reservation can leave the first capacity increased. Concurrent reads require no concurrent mutation.

The edge tests are combinatorial, not geometric: they do not detect self-intersections, coincident opposite faces, non-manifold vertices, disconnected shell orientation or zero enclosed volume. Extreme finite coordinates can overflow or underflow intermediate arithmetic; even halving a positive cross magnitude can underflow. See [technical debt](../../../docs/technical-debt.md) before using these checks as export validation.


## Wing mesh generation

`WingMeshGenerator::generate(const Wing &wing)` is a stateless static operation returning an independent `Mesh`. The source wing is not modified. It requires a valid, non-moved-from wing and its validated simple clockwise airfoil boundary.

### Boundary and extrusion

Both stored surfaces run LE to TE. Append the upper surface, then traverse the lower surface backwards. Omit the shared LE and omit the lower TE only when both TE coordinates exactly match. A blunt TE retains both endpoints and the connecting edge. The result is a clockwise polygon when viewed from +Z. No tolerance-based vertex merging is performed.

Let n be the number of unique boundary positions after this endpoint handling, c the physical chord and b the span. Each normalized point (x,y) produces two physical vertices:

- Negative tip: (cx, cy, -b/2), index i.
- Positive tip: (cx, cy, +b/2), index i+n.

For each boundary edge i to j=(i+1) mod n, the four corresponding tip vertices form a rectangular side face. Two triangles (i, i+n, j) and (j, i+n, j+n) cover it. The right-hand rule gives an outward normal because the polygon interior lies to the right of each clockwise edge.

### Ear clipping and cap orientation

A fan from one vertex can cross the exterior of a concave polygon. Ear clipping instead finds a convex corner whose triangle contains no other remaining boundary vertex, removes that corner from the active index list, and repeats. The original vertex indices are retained.

For consecutive points A, B, C, compute the scalar cross product of B-A and C-B. A negative result means a clockwise turn and hence a strictly convex corner for this boundary. Zero means collinear and is not accepted as an ear. To test a point P against a clockwise triangle, compute the cross product of each directed edge with the vector from its start to P. All three results must be nonpositive for P to be inside or on the boundary. Including points on the edges prevents clipping across another retained boundary vertex. The final three vertices must also form a strictly clockwise triangle.

A clockwise cap triangle has normal toward -Z, so its order is retained at the negative tip. At the positive tip, add n to each index and swap the last two indices to reverse the normal. Both caps use the same triangulation.

### Counts and physical checks

A simple n-vertex polygon has n-2 cap triangles. The closed extrusion therefore contains 2n vertices and 2n + 2(n-2) = 4n-4 triangles. For a four-vertex diamond this means eight vertices and twelve triangles.

If A is the physical section area, P its closed perimeter and b the span, the solid volume is A × b and exterior surface area is 2A + P × b. The first term covers both tips; the second covers the extruded boundary. For a diamond with normalized diagonals 1 and 0.2, chord 0.2 m and span 0.5 m, A = 0.004 m², P = 4√(0.1² + 0.02²) m, volume = 0.002 m³ and surface area ≈ 0.211961 m².

The generator checks watertight indexed edges, consistent winding and finite strictly positive signed volume. Signed volume is the sum of oriented tetrahedron volumes relative to the origin; each contribution is A·(B×C)/6 for triangle positions A, B, C. The factor six combines the triangle's half-parallelogram area and the pyramid's one-third height factor. A closed outward-oriented surface has positive total volume. Taking an absolute value before validation would hide globally reversed winding.

### API and limitations

| Function | Responsibility |
| --- | --- |
| generateBoundary | Extract normalized clockwise boundary |
| isConvex | Strict clockwise orientation test |
| isPointInTriangle | Inclusive clockwise triangle containment |
| isEar | Check convexity and all other active vertices |
| triangulateBoundary | Ear clipping using original indices |
| generate | Scale, extrude, cap and validate the mesh |

Only generate is public. Boundary extraction and extrusion are O(n); ear clipping is O(n³) worst case because each candidate may scan all active vertices and each clipping step may scan all candidates. Auxiliary storage is O(n), as is the output. Mesh edge checks add O(n log n) time. Failure to find an ear, invalid final triangle or failed final validation throws std::runtime_error; Mesh insertion and allocation exceptions may propagate. Exact floating-point orientation comparisons can be unreliable near degeneracy; finite dimensions can still overflow or underflow intermediate arithmetic. No general geometric intersection validator, mesh quality optimization, mounting hole or aerodynamic solver is implemented here. Binary STL serialization is handled separately by STLExporter in core/io.
