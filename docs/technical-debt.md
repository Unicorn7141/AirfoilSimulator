# Technical debt and follow-up work

This is a living list of known limitations and suggested improvements, not a list of implemented features. The initial audit reviewed commit `2fa5356` (DAT import/export); the subsequent documentation review confirmed the code behavior where noted below. The directory-backed library now exists. The items below describe what remains.

## Airfoil library follow-up

| Item | Priority | Current behavior and proposed follow-up |
| --- | --- | --- |
| Consistent display names | High | `Airfoil` only rejects an empty name; DAT export rejects blank or multiline names, and import trims surrounding whitespace. Define and test a shared display-name policy. The library already keeps filenames separate and validates basenames for traversal, reserved names and collisions. |
| Safe saves | High | `exportDAT` truncates an existing destination before writing and can leave a partial file if the write fails. `AirfoilLib` already stages a complete export and publishes with a no-overwrite hard link. Explicit replacement, crash recovery, cleanup errors, and filesystems without hard-link support remain unaddressed. Validate on the target Windows filesystem. |
| Filesystem validation | Medium | Import's preliminary file checks can race with open. The library excludes symlink entries in its scan and checks destination types, but neither a scan nor a path check prevents unrelated processes from replacing paths before use. Directory creation does not guarantee later accessibility. |
| Exception policy | Low | Import treats an empty path as a missing file; export treats it as an invalid argument. Preserve the currently tested contracts until a deliberate API-wide decision is made. |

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
- Test gaps include extreme magnitudes, one-sided camber limits, representative high-camber sections, Unicode/BOM files, name policy, and failure-safe library saves.
- GUI builds default to ON by design. Core-only testing uses the explicit CMake options documented in the root README; no default change is required.

Keep the root README's test status tied to an actual verified run. Keep benchmark results, test-count snapshots and issue-triage notes separate from the stable API contracts. The initial duplicate header preamble was removed as a harmless cleanup during the documentation revision.
