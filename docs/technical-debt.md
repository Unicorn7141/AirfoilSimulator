# Technical debt and follow-up work

This is a living list of known limitations and suggested improvements, not a list of implemented features. The initial audit covered DAT import/export; the current revision includes the WingMeshGenerator milestone. The application still has no automatic default library location or graphical library workflow.

## Persistent library milestone

The following items are implemented in the core:

- A caller-selected directory, created if missing, with nonrecursive sorted DAT discovery.
- Shared portable filename validation (including paths, control characters and reserved device names), and distinct display names vs. filenames.
- No-overwrite saves using exclusive staging-directory creation, checked DAT export, hard-link publication and best-effort cleanup.
- Loading through the existing parser and validated geometry constructor; removing regular DAT entries without intentionally following or deleting symbolic links.
- Filesystem and integration tests covering invalid filenames, overwrite protection, DAT round trips, export-failure cleanup, removal and concurrent saves. The reported Windows run had 330 passing, 11 skipped and no failed tests.

### Remaining filesystem and persistence work

| Item | Priority | Current behavior and proposed follow-up |
| --- | --- | --- |
| Default library directory and GUI | High | `AirfoilLib` takes a caller-supplied path; no app-wide default, setting, file picker, overwrite confirmation or removal confirmation is implemented. Choose a per-user writable location at the application layer, then call the core. |
| Consistent display names | Medium | `Airfoil` only rejects an empty name; DAT export rejects blank or multiline names, and import trims surrounding whitespace. The filename is independent of the display name. Define a shared name policy if faithful display-name round trips become a requirement. |
| Filesystem validation / trust boundary | Medium | Library filename validation is lexical; the root is absolute rather than canonical, and type checks and subsequent open/remove operations can race with outside edits. Loading enumerates before opening, and removal's check and delete are separate. Use a trusted directory; coordinate concurrent mutation or design stronger platform-specific handling if untrusted folders must be supported. |
| Hard-link support | Medium | Saving needs hard links on the library volume. There is no fallback or user-facing compatibility diagnostic. Test representative filesystems and retain no-overwrite semantics if introducing an alternative. |
| Temporary residue and crash durability | Medium | Cleanup errors are ignored; interruption before or after publication can leave staging directories. There is no startup recovery policy or durable flush/journal. Do not indiscriminately delete staging-looking directories; another save may own one. Decide whether to surface cleanup errors and introduce safe recovery later. |
| Explicit replacement or rename | Low | The library has no overwrite/update or rename operation. Existing destinations are refused. Direct `AirfoilIO::exportDAT` can truncate and leave a partial file on failure; it is not a substitute for a safe library replacement workflow. |
| Filename identity and filesystem aliases | Low | Load uses exact path equality against the current listing, even on case-insensitive volumes. Save relies on filesystem collision rules. Unicode normalization, path aliases and length/encoding restrictions are not handled beyond the current lexical checks. Use names returned by listings, and define any stronger filename identity policy deliberately. |
| Stored metadata | Low | DAT intentionally stores normalized coordinates and display name, not chord, generation parameters or other application state. Keep the single format unless a separate persistence requirement is explicitly introduced. |
| Exception policy | Low | DAT import treats an empty path as a missing file; direct export and library filename checks treat invalid names/paths as invalid arguments. Filesystem exceptions can propagate. Preserve tested contracts until an API-wide error policy is chosen. |

## Rectangular wing milestone

The constant-section Wing model and its 106 tests are implemented. The latest reported Windows run has 436 passing, 11 skipped and no failures out of 447 discovered tests.

- Geometry is a straight extrusion with nominal rectangular planform; taper, sweep, twist and dihedral are not supported.
- Extreme finite chord/span values can overflow or underflow derived dimensions or coordinates. Establish numerical bounds if needed.
- Mesh generation must handle shared leading edges, open or closed trailing edges, unequal point counts, end caps for general simple polygons, consistent winding and watertightness. The independent Mesh container is now implemented; wing triangulation is now implemented; mounting holes remain pending.
- Add integration coverage for generated NACA sections and additional mesh volume comparisons; the current Wing tests use explicit section geometry.

## Indexed mesh milestone

The Mesh API and 101 tests are implemented. Latest reported Windows result: 537 passed, 11 skipped, 0 failed out of 548 discovered.

| Item | Priority | Current behavior and follow-up |
| --- | --- | --- |
| Geometric validity | High | Edge incidence and directed-edge uniqueness do not prove a valid solid. Opposite coincident faces can pass both checks with zero volume; self-intersections and non-manifold vertices are not detected. Add export-specific validation. |
| Shell orientation | High | Disconnected components can have opposite orientations and cancel signed volumes. Establish shell and cavity orientation policy before export. |
| Wing mesh robustness | Medium | Basic shared endpoint handling, side strips and ear-clipped caps are implemented and tested. Investigate robust predicates, triangle quality and geometric intersection checks. |
| Numeric stability | Medium | Finite coordinates can overflow cross products or volume sums, and small areas can underflow. Consider local reference origins, compensated sums and robust predicates. Add extreme-range tests. |
| Mounting hole and STL | High | Implement the spanwise hole with configurable clearance and verify wall thickness, topology and export units (STL is unitless). |
| Performance | Low | Both edge checks build ordered maps independently. Benchmark before combining or replacing them. |

## Wing mesh generation milestone

The generator and 78 tests are implemented. User-reported Windows results: 615 passed, 11 skipped, 0 failed, 626 discovered.

- Ear clipping uses exact comparisons of floating-point cross products; near-collinear geometry may be misclassified. Investigate robust predicates and regression fixtures rather than an arbitrary global epsilon.
- Worst-case triangulation is cubic in boundary vertex count. Benchmark dense profiles before optimizing.
- Physical scaling and signed-volume arithmetic can overflow or underflow despite finite input dimensions. Tested scale sweeps do not establish correctness for every representable double.
- Edge incidence, winding and positive signed volume do not prove absence of geometric intersections or guarantee printability.
- NACA-to-mesh integration is now covered by STLExporter test cases; add representative overhanging profiles and targeted numerical degeneracy tests.
- Binary STL unit conversion is implemented separately; mounting-hole geometry, clearance and printable wall thickness remain future work.

## Mathematical and geometry correctness

| Item | Priority | Current behavior and proposed follow-up |
| --- | --- | --- |
| Maximum camber on non-x-monotone profiles | Medium | The implementation samples vertex stations and endpoints only. Vertical envelopes can jump at a vertex, so the largest signed camber magnitude is not always found. Define whether to restrict profiles, evaluate one-sided limits as a supremum, or expose a distinct sampled statistic. Add a regression test before changing the algorithm. |
| Orientation predicates | Medium | Floating-point cross products are compared directly with zero. Nearly collinear or touching edges may be misclassified. Investigate robust orientation predicates instead of introducing an arbitrary global epsilon. |
| Trailing-edge normalization | Medium | The midpoint is checked within a tolerance, but the boundary must also reach x >= 1. A profile ending slightly below 1 at its maximum x is rejected. Decide whether to support explicit translation, rotation, and scaling of imported coordinates; do not silently change the established normalized-coordinate contract. |
| Moved-from objects | Medium | Implicit moves leave the source with unspecified member values. Geometry queries may be unsafe once the surface invariants no longer hold (empty vectors can cause undefined behavior or termination). The public documentation limits moved-from objects to reassignment or destruction; review special member functions and invariants when needed. |
| Extreme numeric ranges | Low | Finite inputs do not guarantee finite intermediate products, area, or vector norms. Consider rescaling dot/cross calculations for angles and tightening numerical input bounds where appropriate. |
| Equal camber magnitudes | Low | The first sampled value is retained when positive and negative magnitudes tie. This behavior is documented; change only if a different tie policy is required. |
| Vertical vs. normal quantities | Low | The generic profile measures its vertical envelope. Its thickness and camber do not necessarily match the analytic NACA normal-thickness and mean-line parameters. Preserve this distinction in future UI labels and solver interfaces. |

### Reproduced maximum-camber counterexample

This profile passes the current `Airfoil` constructor. It has an overhanging lower surface:

```cpp
const airfoil::geometry::Airfoil foil(
    "Overhang", 1.0,
    {{0, 0}, {0.8, 0.4}, {1, 0}},
    {{0, 0}, {0.85, 0.2}, {0.8, -0.4}, {0.95, -0.3}, {1, 0}}
);
```

Local GCC 14.2 results (rounded):

| Query | Result |
| --- | ---: |
| `getMaxCamber()` | -0.1 |
| `getCamberAt(0.7)` | 0.257353 |
| `getCamberAt(0.799)` | 0.29375 |
| `getCamberAt(0.8)` | approximately 0 |

The maximum-magnitude contract cannot be established for all accepted profiles by the existing sample set. At a discontinuity the one-sided limiting value need not even be attained, so merely adding a fixed sampling grid is not a general solution.

## Performance, formats and maintenance

- Geometry validation and the maximum queries currently take O(N²) work. Benchmark realistic interactive workloads before adding more complex algorithms. A robust sweep-line intersection test or a merged envelope sweep may be appropriate later.
- The original audit reported a full designation sweep (97,416 combinations of valid designations, sample counts and TE modes) without a rejected generated profile, and quadratic validation timings. These were separate audit probes, not part of the automated suite or independently rerun for this documentation revision.
- DAT support deliberately focuses on normalized Selig-format inputs. UTF-8 BOM stripping, explicit Lednicer format detection/support, and comments can be added with fixtures as needed.
- LE identification and TE midpoint validation currently share the numerical value 1e-9 but represent distinct geometric decisions. Consider named constants with separately documented meanings rather than assuming the tolerances must always match.
- The NACA cosine loop converts the sample index to double implicitly; a clear explicit cast can address a conversion warning.
- Consider making the stateless `AirfoilIO` non-instantiable and marking `importDAT` as `[[nodiscard]]` for API consistency. Parameter naming is a style preference, not a correctness defect.
- Remaining test gaps include extreme magnitudes, one-sided camber limits, representative high-camber sections, BOM handling and the display-name policy. Library tests now cover Unicode filenames, no-overwrite publication, export-failure cleanup and competing saves; additional cases should target controlled filesystem failures during hard-link publication, cleanup failure, process interruption, hostile path mutation and platform/volume compatibility. The skipped symlink and relative-path scenarios need a suitable test environment before being counted as verified.
- GUI builds default to ON by design. Core-only testing uses the explicit CMake options documented in the root README; no default change is required.

Keep the root README's test status tied to a reported or verified run and distinguish skips from passes. Keep benchmark results, test-count snapshots and issue-triage notes separate from stable API contracts.

## Binary STL export milestone

The exporter and 86 test instances are implemented; execution results have not yet been reported.

- Direct truncating output is not failure-atomic. Consider staged replacement and an explicit overwrite policy before GUI integration.
- Float conversion rejects out-of-range coordinates and degenerate individual triangles, but not all merged vertices, orientation changes, intersections or zero-volume rounded solids. Add targeted fixtures and decide whether to require full post-conversion solid validation.
- Positive aggregate signed volume and indexed edge checks do not establish outward orientation of every shell or printability.
- Add deterministic stream failure injection, count-limit testing without enormous allocations, and cross-platform filesystem coverage.
- STL is unitless; expose the scale/unit convention clearly in the GUI. Mounting holes and clearance remain geometry operations, not serialization.
- Binary32 and conventional eight-bit bytes are assumed by the format; float size and IEEE representation are checked at compile time.
