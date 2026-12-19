# `tests/io` - DAT, Airfoil Library and STL Tests

GoogleTest suites for [`src/core/io`](../../src/core/io/README.md).

## Operation and overview

| Item | Value |
| --- | --- |
| Files | `airfoilio_test.cpp`, `airfoillib_test.cpp`, `stlexporter_test.cpp` (0 headers, 3 sources) |
| Suites | `AirfoilIOTest`, `AirfoilLibTest`, `InvalidNames/InvalidLibraryFilenameTest` (parameterized); STLExporterTest, STLExporterNACATest and STLExporterScaleTest |
| Under test | `io::AirfoilIO` and `io::AirfoilLib`; also uses `geometry::NACA4` and `geometry::Airfoil` to generate round-trip inputs |
| Build and run | Same `AirfoilSimulator_tests` executable and CTest registration as [`tests/math`](../math/README.md) |

### AirfoilIO fixture infrastructure

- `AirfoilIOTest::SetUp` exclusively creates a fresh directory under `std::filesystem::temp_directory_path()`, named from a clock tick count plus an atomic sequence number, with up to 64 attempts. It never reuses or deletes an existing directory, so parallel CTest runs are safe. `TearDown` calls `remove_all` and reports cleanup errors.
- `writeText` writes in binary mode, so CRLF and missing-final-newline fixtures stay byte-exact. `readText` reads in text mode.
- `expectDATContents` re-parses the exported file independently of `importDAT`, row by row.
- `expectAirfoilsEqual` requires exact coordinate equality (`EXPECT_EQ` on doubles). It also compares the derived geometry (area, perimeter, maxima, thickness and camber at 10 stations) with `EXPECT_DOUBLE_EQ`.
- `ScopedCommaLocale` installs a global locale with a `,` decimal point (a custom `numpunct`, with no dependence on installed system locales) and restores the original in its destructor.

## Mathematical basis and formulas

- Reference diamond (`diamondDAT`): diagonals $1.0$ and $0.12$, chord $0.2$. File order is upper TE, LE, lower TE.
- Numerical round trip: writing binary64 values with 17 significant digits and correctly rounded parsing makes `parse(print17(v)) = v` for every finite double. The tests check this with exact equality:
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

Exercises the public API rather than exposing private helpers. The suite adds **111 CTest instances on Windows, 112 on non-Windows builds**: 67 or 68 ordinary fixture tests respectively, plus 44 parameterized invalid-filename cases. Each parameterized case verifies that load, save and remove all reject the supplied filename.

#### Fixture infrastructure

- `TemporaryDirectory` obtains a unique directory below `std::filesystem::temp_directory_path()` using exclusive creation, a steady-clock count, an atomic counter and up to 128 attempts. It never reuses or deletes a directory it did not create. Its destructor attempts recursive cleanup via an error-code overload.
- `AirfoilLibTest` owns a distinct `library` subdirectory per test. It does not change the process working directory or touch the real application library.
- `writeFile` and `readFile` use binary streams for independent, byte-exact fixtures, including malformed files and overwrite sentinels. `allEntries` inspects even temporary artifacts that the public listing intentionally hides.
- `expectAirfoilEqual` compares the name, caller-supplied chord, exact coordinate values, point count, area, perimeter, maximum thickness and maximum camber.
- The concurrency tests use a shared start gate and 12 asynchronous operations. One case requires all distinct-filename saves to succeed; the other requires exactly one successful publication of a contended filename and verifies the winner's complete geometry. Both check for unexpected temporary residue.

| Group | Coverage |
| --- | --- |
| Constructor / getter | Missing and nested directory creation; preservation of existing files; empty path and non-directory rejection; blocked parent; relative to absolute path; stable reference; spaces and Unicode directory |
| Listing | Empty library; case-insensitive extension; native path sorting; no recursion; directory and symlink filtering (file, dangling, directory); filename validation on POSIX; listing corrupt files without parsing; external changes; missing library directory |
| Filename validation | 44 invalid names tested through load/save/remove; all ASCII control characters 0–31; reserved Windows device names, superscripts and extensions; absolute and traversal paths; Unicode and non-reserved lookalike names |
| Loading | Independent Selig fixture; chord scaling without changing normalized coordinates; invalid chord, missing file, invalid syntax, empty file, invalid geometry, wrong file type and symlinks; reopening the library |
| Saving | Requested filename vs. display name; standard DAT order and single LE; exact double precision; Unicode and mixed-case names; refusal to overwrite regular, empty or corrupt files, directories or symlinks; case-insensitive overwrite on applicable volumes; cleanup after invalid-name export failure; preserving another staging directory; missing parent |
| Removal | Delete only selected entry; missing and repeated removal; invalid extension; empty/nonempty directories and symlinks rejected; malformed DATs removable; reuse a filename after removal |
| Integration | NACA 0012, 2412 and 4415, both TE modes; distinct near-LE vertex; persistence across library objects and directory isolation; concurrent distinct/contended saves |

#### Environment-dependent skips

These are conditional `GTEST_SKIP()` calls, not disabled regressions:

| Condition | Affected tests | Reason |
| --- | ---: | --- |
| Symbolic-link creation fails on the test volume | 10 | Three listing, two loading, two saving, three removal tests require creating file/dangling/directory links before checking that the library rejects them. Their skip messages include the OS error. |
| No relative path can be computed | 1 | The working directory and temporary directory may be on different Windows drives; the fixture cannot exercise the relative-path case. |
| Differently cased filenames are distinct on the actual volume | 1 | The case-insensitive overwrite test cannot exercise its intended collision on a case-sensitive filesystem. |
| `_WIN32` defined | 1 omitted, not skipped | The POSIX fixture that creates filenames reserved on Windows is not compiled there. |

On Windows, symlink creation may require Developer Mode and compatible runtime support or elevated permissions. To exercise the relative-path case, place the test process's temporary directory and working directory on the same drive (for example by selecting an existing temporary directory via the local test environment). Keep these machine-specific settings out of the repository. The test volume must support hard links for real saves; unsupported hard links are an actual limitation of the library, not automatically skipped.

Latest reported result for the entire project, December 19, 2026: **341 tests discovered, 330 passed, 11 skipped, 0 failed** (Windows/MinGW in CLion). The visible skipped test groups are consistent with unavailable relative-path and symlink fixtures; the complete skip messages are needed to confirm each reason. A skip does not verify the corresponding behavior.

Run the I/O groups after building, from the project root (adjust build directory):

```powershell
ctest --test-dir cmake-build-testing -R "AirfoilIOTest|AirfoilLibTest|InvalidLibraryFilenameTest" --output-on-failure
```

Permission failures, deterministic staging/publication failure injection, cleanup failure, process interruption, and hostile concurrent path replacement are not exhaustively simulated by this suite. See [technical debt](../../docs/technical-debt.md) for those follow-up cases.

## Binary STL tests

The STL suite contains 60 fixture tests and 26 parameterized instances (86 total). The source-level count is not a reported execution result.

| Group | Instances | Verification |
| --- | ---: | --- |
| Binary layout | 9 | Header, zero padding, byte order, count, file size, attributes and deterministic bytes |
| Geometry | 8 | Face order, winding, unit/outward/perpendicular normals, translated and negative coordinates, unchanged input |
| Scaling | 7 | Default, unit, fractional and extreme scales, cubic volume scaling, unscaled normals |
| Rejection | 12 | Invalid paths/scales, empty/open meshes, winding and signed volume |
| Precision | 7 | Overflow, underflow, rounding collapse, representable small coordinates and recomputed normals |
| Filesystem | 11 | Overwrite/truncation, missing or invalid parents, spaces, existing subdirectories and preservation on validation failure |
| Wing integration | 6 | Diamond dimensions/volume and open/closed NACA 2412 export |
| NACA parameters | 12 | 0012, 0015, 2412 and 4412 profiles, different dimensions, sampling and trailing edges |
| Scale parameters | 14 | Diamond geometry and cubic volume scaling from 1e-20 to 1e20 |

The test reader decodes little-endian integers from individual bytes, reconstructs binary32 values and verifies exact file size before reading triangles. It checks coordinates against float-rounded source coordinates and normals against the decoded edges. A tetrahedron with unit edges along the coordinate axes has volume 1/6; the reference diamond wing has volume 600,000 mm³ at default scale. Temporary directories are exclusively created with clock-based names and up to 100 attempts; teardown attempts cleanup without reporting cleanup errors.

The uint32 count limit is not exercised by allocating billions of faces. Disk exhaustion, close failure, hostile path mutation and general post-rounding topology defects are not covered.
