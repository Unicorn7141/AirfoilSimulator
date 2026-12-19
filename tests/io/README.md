# `tests/io` - DAT and Airfoil Library Tests

GoogleTest suites for [`src/core/io`](../../src/core/io/README.md).

## Operation and overview

| Item | Value |
| --- | --- |
| Files | `airfoilio_test.cpp`, `airfoillib_test.cpp` |
| Suites | `AirfoilIOTest`, `AirfoilLibTest`, and parameterized invalid-filename tests |
| Under test | `io::AirfoilIO` and `io::AirfoilLib`; some round-trip fixtures use `geometry::NACA4` |
| Build and run | Same `AirfoilSimulator_tests` executable and CTest registration as [`tests/math`](../math/README.md) |

### Fixture infrastructure

- `AirfoilIOTest::SetUp` exclusively creates a fresh directory under `std::filesystem::temp_directory_path()`, named from a clock tick count plus an atomic sequence number, with up to 64 attempts. It never reuses or deletes an existing directory, so parallel CTest runs are safe. `TearDown` calls `remove_all` and reports cleanup errors.
- `writeText` writes in binary mode, so CRLF and missing-final-newline fixtures stay byte-exact. `readText` reads in text mode.
- `expectDATContents` re-parses the exported file independently of `importDAT`, row by row.
- `expectAirfoilsEqual` requires exact coordinate equality (`EXPECT_EQ` on doubles). It also compares the derived geometry (area, perimeter, maxima, thickness and camber at 10 stations) with `EXPECT_DOUBLE_EQ`.
- `ScopedCommaLocale` installs a global locale with a `,` decimal point (a custom `numpunct`, with no dependence on installed system locales) and restores the original in its destructor.

## Mathematical basis and formulas

- Reference diamond (`diamondDAT`): diagonals $1.0$ and $0.12$, chord $0.2$. File order is upper TE, LE, lower TE.
- Numerical round trip: writing binary64 values with 17 significant digits and correctly rounded parsing makes $\operatorname{parse}(\operatorname{print}_{17}(v)) = v$ for every finite double. The tests check this with exact equality:
  - once, for open and closed 0012 and 2412;
  - across the matrix $\{0006, 0018, 2412, 4415\} \times \{\text{open}, \text{closed}\} \times N \in \{3, 17, 73, 301\}$ at $c = 1.25$;
  - five times in a row for 4415, to show that error does not accumulate.
- Chord independence: re-importing with $c' = 0.4$ instead of $0.1$ keeps the normalized points identical and scales $A$ by $(c'/c)^2 = 16$ and $P$ by $c'/c = 4$.
- LE tolerance $\tau = 10^{-9}$: $(3\times10^{-10}, -4\times10^{-10})$ (distance $5\times10^{-10}$) is snapped. Two such points are ambiguous. $(2\times10^{-9}, 0)$ is out of tolerance.

## File-by-file breakdown

### `airfoilio_test.cpp`

| Group | What it verifies |
| --- | --- |
| Import, valid input | closed diamond, unequal surface counts, open and tilted TE, minimal triangle, name trimming with blank lines, tabs and CRLF, scientific notation and signs, no final newline, near-LE snapping, a negative-x nose point not mistaken for the LE, chord independence |
| Import, rejection | bad chord (non-positive, non-finite); empty, missing or directory paths; empty file; blank or whitespace-only name; too few points; missing, non-numeric, non-finite or overflowing values; a third column, trailing text or `#` comments; comma separators and decimal commas; a malformed last row (no partial import); LE missing, first, last, duplicated, ambiguous or out of tolerance; wrong TE midpoint, duplicates, zero area, self-intersection and reversed order (the geometry cases expect `std::invalid_argument`) |
| Export | exact Selig order and a final `\n`; unequal counts; both open-TE points kept; all 17 digits; no chord scaling; overwrite with no leftover content; rejects an empty path, a directory or a missing parent (without creating it); rejects whitespace-only or multi-line names before touching the file; `.` decimals under a comma global locale |
| Round trip | listed above |
| Strict regression | `ImportRejectsCoordinatePairsWithoutWhitespaceSeparator` (`0.5+0.06`, `0.5.06`); `RoundTripExactLeadingEdgeWithDistinctNearbyVertex` (an exact origin plus a point at $(10^{-10}, 2\times10^{-10})$ must not be ambiguous) |

The source comments mark the two strict-regression tests as deliberately not disabled: "A failure here is a real limitation to investigate". Keep both regressions enabled.

### `airfoillib_test.cpp`

| Group | What it verifies |
| --- | --- |
| Directory and listing | Create and reopen directories; list sorted DAT paths; ignore nested directories and symlinks; reflect changes made by another instance. |
| Name validation | Reject traversal, absolute paths, disallowed characters, and reserved device names; accept supported Unicode and similar non-reserved names. |
| Load and round trip | Validate file content and supplied chord; preserve coordinates, including open trailing edges and distinct near-origin vertices. |
| Save and remove | Preserve existing bytes, reject non-regular targets, clean up staging after a failed export, and remove only the selected regular DAT file. |
| Concurrent saves | Different names can be saved concurrently; competing saves to one name leave one complete file without temporary residue. |

Fixtures use isolated temporary directories. Symlink tests can skip when the platform does not permit symlink creation. The suite requires a temporary filesystem that supports hard links for its save tests.

Run the I/O groups alone:

```powershell
ctest --test-dir cmake-build-testing -R "AirfoilIOTest|AirfoilLibTest|InvalidLibraryFilenameTest" --output-on-failure
```
