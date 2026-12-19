# `src/core/io` - DAT, Airfoil Library and STL Export

Reads and writes normalized airfoil coordinate files and manages a persistent directory of those files. The DAT classes share a Selig serialization format; STLExporter writes binary triangular surfaces. All three are independent of Qt.

## Operation and overview

| Item | Value |
| --- | --- |
| Role | `AirfoilIO` converts between `geometry::Airfoil` and normalized Selig-format text files; `AirfoilLib` manages a folder of DAT files; `STLExporter` serializes `geometry::Mesh` |
| Namespace | `airfoil::io` |
| Files | `airfoilio.h/.cpp`, `airfoillib.h/.cpp`, `stlexporter.h/.cpp` (3 headers, 3 sources) |
| Project dependencies | `core/geometry/airfoil.h` (and through it `core/math/vector2.h`); `AirfoilLib` delegates import and export to `AirfoilIO`; STL uses `core/geometry/mesh.h` and Vector3 |
| Standard headers | Filesystem paths and containers; stream, numeric, locale and parsing utilities for DAT I/O; algorithms, clocks, atomics and filesystem error handling for the library |
| Consumers | DAT and library tests; callers through the core API (GUI integration planned) |
| Build | Part of `AirfoilSimulator_core` |
| Tests | [I/O tests](../../../tests/io/README.md), including coordinate round trips and library operations |

## AirfoilIO — direct file access

### File format (Selig)

```text
NACA 2412                 ← line 1: name (trimmed of " \t\r\n" on import)
1 0                       ← upper TE
0.5 0.06                  ← ... upper surface, TE → LE
0 0                       ← LE, listed once
0.5 -0.06                 ← ... lower surface, LE → TE
1 0                       ← lower TE
```

- Rows are two numbers separated by whitespace. Blank lines are ignored. CRLF line endings are accepted.
- Numbers use the classic "C" locale (`.` decimal point), whatever the global locale. Scientific notation and signs are accepted.
- Not supported: Lednicer format (point-count header and two LE-first blocks), comment lines, comma separators, and a third column. Lednicer input is not explicitly detected, so an error may refer to geometry or leading-edge validation rather than the format.
- The physical chord is not stored in the file. It is passed to `importDAT`. Export writes normalized coordinates and never scales them by the chord.

### Data flow

```text
importDAT(path, chord)
  file checks → name line → parse rows → locate LE → snap LE to (0,0)
  → upper = rows[0..LE] reversed, lower = rows[LE..end]
  → geometry::Airfoil(name, chord, upper, lower)      // full geometric validation

exportDAT(path, airfoil)
  path and name checks → open (truncate) → classic locale, 17 digits
  → name, reverse(upper), lower[1..] → close and check stream state
```

### Exception contract

| Situation | Type |
| --- | --- |
| Non-finite or $\le 0$ chord (import); empty path, whitespace-only name, or name with `\r`/`\n` (export) | `std::invalid_argument` |
| Missing file (including an empty path on import), not a regular file, open, read or write failure, destination is a directory | `std::runtime_error` |
| Blank name, malformed row, fewer than 3 points, LE missing, duplicated, ambiguous or at either end | `std::runtime_error` |
| Parsed geometry violates an `Airfoil` invariant (TE midpoint, orientation, crossing, duplicates) | `std::invalid_argument` (from the `Airfoil` constructor) |

`AirfoilIO` is stateless. Each stream sets its own locale with `imbue`, so numeric conversion does not depend on the global C++ locale. The separator check uses `std::isspace`, which consults the active C locale. Direct I/O does not require a DAT filename suffix, does not impose the library's filename restrictions, and can follow symbolic links. Callers must coordinate access to the same underlying file, even through aliases. Direct export creates or truncates its destination; use `AirfoilLib::saveAirfoil` for staged, no-overwrite publication inside the library.

## Mathematical basis and formulas

### Point ordering

For a file sequence $\mathbf p_0, \ldots, \mathbf p_{K-1}$ with the LE at index $k$:

$$\text{upper} = (\mathbf p_k, \mathbf p_{k-1}, \ldots, \mathbf p_0), \qquad \text{lower} = (\mathbf p_k, \mathbf p_{k+1}, \ldots, \mathbf p_{K-1})$$

$1 \le k \le K-2$, so each surface has at least 2 points. Export is the inverse: $\text{upper}$ reversed, then $\text{lower}$ without its first point. For a closed TE, the shared endpoint (nominally $(1,0)$) appears on both the first and the last row.

### Leading-edge identification

With $\mathbf 0 = (0,0)$ and $\tau = 10^{-9}$:

1. If some $\mathbf p_i = \mathbf 0$ exactly, it is the LE, and it must be unique. Other points with $\lVert\mathbf p_j\rVert \le \tau$ are then treated as ordinary vertices.
2. Otherwise, the unique $\mathbf p_i$ with $\lVert\mathbf p_i\rVert \le \tau$ is the LE, snapped to $\mathbf 0$. More than one candidate is an error.
3. The LE may not be $\mathbf p_0$ or $\mathbf p_{K-1}$.

Snapping moves the point by at most $\tau$. No other normalization is applied: no translation, scaling or derotation. A file with no unique exact or near-origin LE candidate, or whose TE midpoint is not within $\tau$ of $(1,0)$ after import, is rejected.

### Numerical round trip

Export uses `std::numeric_limits<double>::max_digits10` (17 significant digits for IEEE-754 binary64). With correctly rounded conversions, this precision preserves the numerical value of a finite double:

For every finite binary64 value `v`, `parse(print17(v)) = v` when parsing is correctly rounded.

This is numerical equality, not a guarantee of identical bits or identical file bytes. Import trims the name and snaps the LE to positive zero; the file text may be reformatted, and physical chord length must be supplied separately. Padded names therefore need not round-trip unchanged. The tests rely on coordinate-value preservation. They compare coordinates with `EXPECT_EQ` after five repeated export/import cycles of 4415 and a matrix of designations and resolutions. Numbers may be printed in scientific form (for example `1e-10`), which the importer accepts.

### Edge cases

- A value that overflows (`1e999`) or the text `nan` or `inf` fails extraction in libstdc++. The `std::isfinite` checks guard other standard libraries.
- Missing separators (`0.5+0.06`, `0.5.06`) are rejected by the whitespace `peek()` check. Plain `operator>>` would otherwise split them into two numbers.
- `-0` is accepted and compares equal to `0`, so `-0 0` counts as an exact LE and is stored as `+0`.
- A UTF-8 byte order mark on line 1 is kept as part of the name. BOM removal is not currently implemented.

## File-by-file breakdown

### `airfoilio.h`

- Declares `io::AirfoilIO` with two static members, `importDAT(const std::filesystem::path&, double)` and `exportDAT(const std::filesystem::path&, const geometry::Airfoil&)`.
- Documents the format, the exception split, the locale and thread-safety notes, and the non-atomic write.

### `airfoilio.cpp`

| Function | Preconditions | Postconditions | Complexity | Failure modes |
| --- | --- | --- | --- | --- |
| `importDAT` | a readable regular file; chord finite and $> 0$ | `Airfoil` satisfying all invariants; trimmed name; LE exactly $(0,0)$ | $O(K)$ parse, plus $O(K^2)$ validation in `Airfoil` | see the exception contract; the file is never modified |
| `exportDAT` | a non-empty path that is not a directory; a single-line, non-blank name | the file holds name plus $m + n + 1$ rows ($m + 1$ upper points, $n$ lower points after the LE), each ending with `\n` | $O(m+n)$ | `invalid_argument` before opening (so an existing file is untouched); `runtime_error` on open or write failure, which can leave a partial file |

Implementation notes:

- The `exists` and `is_regular_file` checks before opening are advisory because the path can change in between. Opening the stream checks whether that open succeeded but does not eliminate the race.
- `file.bad() || !file.eof()` after the read loop distinguishes I/O errors from a normal end of file.
- `exportDAT` creates or truncates the file but does not create parent directories, which a test confirms.

## AirfoilLib — directory-based persistence

### Directory and filename contract

An `AirfoilLib` object contains one `std::filesystem::path directory`. Its constructor rejects an empty path or an existing non-directory, resolves the path with `std::filesystem::absolute`, and uses `create_directories` to create missing parents. It preserves existing contents. The resulting path is absolute, not necessarily canonical: root symlinks and lexical components such as `..` are not resolved away by the class. `getDirectory()` returns a const reference owned by the object.

There is no global library location, database, index, configuration file, or metadata sidecar. The application chooses the directory; it may reopen it in another session. All stored profiles use the DAT format above, and a physical chord must be supplied at every load.

`isFilenameValid` is a private, shared lexical validator used by listing, loading, saving and removal:

1. Reject an empty path, root component or parent path. Operations take a single filename, not a full path or a path to a subdirectory.
2. Reject `<>:"/\|?*` and UTF-8 code units below `0x20` (ASCII control characters, including embedded NUL).
3. Compare the final extension with `.dat` after ASCII-only case folding. `.dat` by itself has no extension according to `std::filesystem::path::extension()` and is rejected.
4. Take the part before the first dot, strip trailing ASCII spaces from that part for the reserved-name check, and compare it case-insensitively against `CON`, `PRN`, `AUX`, `NUL`, `CONIN$`, `CONOUT$` and `COM`/`LPT` followed by one digit 0–9 or superscript ¹, ² or ³. This is a deliberately conservative Windows-compatible rule enforced on every platform.

| Accepted examples | Rejected examples |
| --- | --- |
| `NACA2412.dat`, `NACA 2412.DAT`, `revision.2.DaT` | `../outside.dat`, `nested/foil.dat`, `C:foil.dat` |
| Unicode filename with a DAT suffix | `foil.dat.bak`, `foil.dat `, `.dat` |
| `CONCEPT.dat`, `COM10.dat` | `CON.dat`, `CON.backup.dat`, `LPT².dat` |

The rule validates the library's naming policy, not every filesystem constraint (length, encoding conversion, permissions, volume-specific aliases, etc.). It does not normalize Unicode, rename files, trim the actual filename, or reinterpret the airfoil name as a path.

### Data flow and save protocol

```text
listAirfoils()
  enumerate directory only -> ignore symlinks/non-regular files
  -> validate basename -> sort full paths -> return

loadAirfoil(filename, chord)
  validate filename -> directory / filename -> exact match in fresh sorted list
  -> AirfoilIO::importDAT(path, chord) -> validated Airfoil

saveAirfoil(filename, airfoil)
  validate filename -> symlink_status(destination) must be not_found
  -> exclusively create .airfoil-tmp-<clock>-<counter>/ in library
  -> exportDAT(temp/airfoil.dat, airfoil) -> close/check stream
  -> create_hard_link(temp/airfoil.dat, destination)  // publish; no overwrite
  -> remove temporary directory (best effort)

removeAirfoil(filename)
  validate filename -> symlink_status(path) must be regular
  -> remove(path) -> throw if nothing was removed
```

- Listing is nonrecursive and uncached; files are sorted using the native path ordering. It checks type and filename, not contents, so corrupt or empty files may be listed and then rejected on load.
- Loading compares full paths lexically using `std::ranges::find`, not filesystem identity or case-insensitive matching. Use the exact filename returned by `path.filename()`, even on a case-insensitive volume. Invalid chord validation occurs when the matched file is passed to `importDAT`.
- Temporary directories are named using a steady-clock count and a process-wide atomic counter. Exclusive `create_directory` is what resolves collisions, not the clock alone. There are up to 64 attempts; an existing candidate or a file-exists error is retried. Other filesystem errors propagate.
- The staging file is always named `airfoil.dat` inside its unique temporary directory. The final filename is supplied by the caller; the internal airfoil name remains in the DAT header.
- Publication creates a second directory entry for the same file inode/file object after export has returned successfully. No second copy of the bytes is necessary. The hard-link operation fails if the destination already exists, including a competing save that won after the initial status check. Removing the staging link does not remove the final name.
- On export or publication failure, cleanup is attempted and the original exception is rethrown. On success, cleanup is attempted after publication. Cleanup uses an error-code overload; errors are ignored, so residue is possible after cleanup failure or interruption. Temporary directories are not listed by `listAirfoils`.
- A filesystem that supports creating hard links is required; there is no copy/rename fallback. Writing to a staging file avoids publishing partial output from a failed export, but it is not a crash-durable transaction: no filesystem sync or recovery journal is implemented.
- Removal does not parse file contents; a malformed DAT can be removed. It normally rejects directories and symbolic links (even dangling links). Deletion is permanent at this API level; confirmation and undo belong to higher-level application workflows.

### AirfoilLib exception contract

| Operation | Failure | Exception |
| --- | --- | --- |
| Constructor | Empty directory path or existing non-directory | `std::invalid_argument` |
| Constructor, enumeration and filesystem operations | OS/filesystem errors, such as inaccessible or missing parent | `std::filesystem::filesystem_error` (derived from `std::runtime_error`) |
| Load, save, remove | Filename fails the lexical policy | `std::invalid_argument` |
| Load | Filename not present in the eligible file list | `std::runtime_error` |
| Load | Invalid chord, malformed DAT or invalid geometry | Propagates the corresponding `AirfoilIO::importDAT` exception |
| Save | Destination already exists or status is unavailable; cannot allocate a unique temporary directory after 64 attempts | `std::runtime_error` |
| Save | Invalid DAT name, write or hard-link failure | Propagates the export or filesystem exception after best-effort cleanup |
| Remove | Entry not a regular file according to `symlink_status`, or `remove` returns false | `std::runtime_error` |

Memory allocation and path encoding conversions can also throw. `getDirectory()` alone is `noexcept`; the other public methods can fail.

### Concurrency and trust boundary

Independent saves can compete, and on a filesystem with normal exclusive directory and hard-link creation semantics only one save can publish a given destination. Matching filename cases are determined by the filesystem at publication. The class does not lock the library against external edits, concurrent removals, root replacement, or changes by another process; a symlink/type check followed by opening or deleting a path is a time-of-check/time-of-use sequence. Use a trusted directory and coordinate incompatible operations. This is overwrite protection for ordinary application usage, not a sandbox for hostile filesystem actors.

### File-by-file breakdown

#### `airfoillib.h`

Declares the explicit directory constructor, getter, listing, load, save and remove methods, plus the two private validation/staging helpers. Their contracts use the same DAT format as `AirfoilIO`.

#### `airfoillib.cpp`

Let $D$ be the number of directory entries, $F$ the number of eligible DAT files, $L$ the length of a filename, and $K$ the total number of surface vertices. These bounds describe algorithmic work, excluding variable-length path comparisons and OS latency.

| Function | Responsibilities | Algorithmic cost |
| --- | --- | --- |
| `isFilenameValid` | Shared portable filename policy | $O(L)$ time and space |
| `createTemporaryDirectory` | Exclusive staging allocation; bounded retries | At most 64 creation attempts |
| Constructor | Absolute path and recursive directory creation | Depends on number of missing components and filesystem |
| `getDirectory` | Borrowed reference to stored path | $O(1)$ |
| `listAirfoils` | Filter immediate children, sort, return paths | $O(D+F\log F)$ path operations plus validation; $O(F)$ stored paths |
| `loadAirfoil` | Refresh listing, linear lookup, DAT import | Listing cost plus $O(F+K^2)$ |
| `saveAirfoil` | Validate, stage DAT, publish with a hard link and clean up | $O(L+K)$ plus filesystem calls |
| `removeAirfoil` | Validate, inspect entry without following symlink, remove | $O(L)$ plus filesystem calls |

See [library tests](../../../tests/io/README.md) for the covered behavior and [remaining limitations](../../../docs/technical-debt.md) for follow-up work.

## STLExporter — binary mesh export

### Physical meaning and units

A mesh describes the boundary of a solid using triangles. Each triangle has three points and a normal (a unit vector perpendicular to its surface). The order of its vertices determines the normal direction by the right-hand rule. STL repeats the three coordinates for every face; unlike Mesh, it does not store a shared vertex index table.

STL has no unit field. For each physical vertex v, the exporter multiplies its coordinates by scale s and rounds each component to a 32-bit IEEE 754 float. The default s = 1000 is appropriate for metres to millimetres. A point (0.1, 0.02, -0.075) m becomes (100, 20, -75) mm. A 0.004 m² section extruded 0.15 m encloses 0.0006 m³ = 600 cm³ = 600,000 mm³. Normals are directions, so they are not multiplied by s.

For the rounded vertices A, B and C, the cross product of B − A and C − A is perpendicular to the triangle and has magnitude twice its area. Dividing that cross product by its magnitude produces a unit normal. Recalculating it after rounding makes it correspond to the coordinates actually written.

### Binary layout

| Offset | Field | Bytes |
| --- | --- | ---: |
| 0 | ASCII description, zero padded | 80 |
| 80 | Unsigned little-endian triangle count | 4 |
| 84 + 50i | Normal X, Y, Z (three binary32 values) | 12 |
| 96 + 50i | Vertex A | 12 |
| 108 + 50i | Vertex B | 12 |
| 120 + 50i | Vertex C | 12 |
| 132 + 50i | Unsigned attribute field (zero) | 2 |

Here i is the zero-based triangle index. File size is 84 + 50T bytes for T triangles. A 12-triangle diamond wing occupies 684 bytes. A 1,188-triangle NACA wing occupies 59,484 bytes. Integers are written least-significant byte first (0x1234 becomes 34 12); bit_cast preserves the float bit pattern rather than converting its numerical value to an integer.

### API and validation

```cpp
STLExporter::exportBinary(path, mesh, 1000.0);
```

The class is stateless and non-instantiable. The caller supplies the destination and a valid Mesh. The exporter does not modify the input, create parent directories, require an STL suffix, or import STL files.

Before opening the file it checks the path, positive finite scale, nonempty triangle list, indexed edge incidence, winding consistency, positive finite signed volume and the uint32 triangle-count limit. It then scales and converts every vertex, including unused ones, and rejects triangles whose rounded cross-product magnitude is zero or nonfinite. Converted coordinates are stored in Vector3 doubles so cross products can be evaluated in double precision on the rounded values.

| Failure | Exception |
| --- | --- |
| Empty path, invalid scale, empty/open/inconsistently wound mesh, nonpositive or nonfinite signed volume | std::invalid_argument |
| Triangle count exceeds uint32 limit or scaled coordinate is nonfinite/outside float range | std::overflow_error |
| Rounded triangle has zero or nonfinite cross-product magnitude | std::domain_error |
| Cannot open, write or close destination | std::runtime_error |

Allocation and path-related exceptions may also propagate. Validation failures leave an existing destination untouched. Once opened, the destination is truncated; write or close failure may leave partial output. No atomic replacement or crash-durability guarantee is provided. Concurrent writes to the same path must be coordinated by the caller.

### File-by-file breakdown

- **stlexporter.h:** public exportBinary API and private serialization/conversion helpers.
- **stlexporter.cpp:** writeUInt16 and writeUInt32 extract bytes explicitly; writeFloat checks the float representation at compile time and bit-casts it; convertVector validates and rounds coordinates; writeVector3 emits three floats; exportBinary performs preflight validation and writes the header, count and faces in input order.

With V vertices and T triangles, conversion takes O(V) time and storage; face checks and serialization take O(T) time. The existing ordered-map edge checks dominate at O(T log T) time and O(T) temporary storage. Overall time is O(V + T log T) and auxiliary space is O(V + T).

### Limits

Positive total signed volume does not prove every disconnected shell is outward oriented. Indexed edge checks do not detect all non-manifold vertices or geometric intersections. Float rounding can merge nonadjacent vertices, reverse local orientation or collapse enclosed volume without making any individual triangle degenerate. The exporter does not revalidate the entire rounded solid or guarantee slicer acceptance. Mounting holes, minimum wall thickness, print orientation and infill are separate concerns.
