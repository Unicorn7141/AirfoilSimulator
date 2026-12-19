# `src/core/io` - DAT Import, Export, and Library

`AirfoilIO` reads and writes Selig DAT files. `AirfoilLib` manages DAT entries in a caller-selected directory and uses `AirfoilIO` to read and write coordinates.

## Operation and overview

| Item | Value |
| --- | --- |
| Role | Converts between `geometry::Airfoil` and chord-normalized Selig-format text files |
| Namespace | `airfoil::io` |
| Files | `airfoilio.h/.cpp` and `airfoillib.h/.cpp` |
| Project dependencies | `core/geometry/airfoil.h` (and through it `core/math/vector2.h`) |
| Consumers | The DAT tests and callers through the core API |
| Build | Part of `AirfoilSimulator_core` |
| Tests | [I/O tests](../../../tests/io/README.md), including coordinate round trips and library operations |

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

The class is stateless. Each stream sets its own locale with `imbue`, so numeric conversion does not depend on the global C++ locale. The separator check uses `std::isspace`, which consults the active C locale. Concurrent calls on independent files are not synchronized with other mutations; callers must coordinate access to the same underlying file, even through aliases.

## Directory-backed library

| Operation | Behavior |
| --- | --- |
| Construct | Resolve the supplied path to an absolute path and create missing directories. No default location is chosen. |
| List | Scan the top-level directory on each call, skip symlink entries and non-regular files, and return sorted absolute paths with valid DAT basenames. Contents are not parsed. |
| Load | Accept a basename present in the list, then parse it with the supplied physical chord length. |
| Save | Reject an existing destination, export into a private staging directory beside it, then publish with a hard link. If another save claims the same name first, the link fails rather than overwriting. Staging cleanup is best effort. |
| Remove | Delete the named regular DAT entry without reading its contents. Reject missing files, directories, and symlinks. |

The basename must end in `.dat` (ASCII case-insensitive), contain no parent or root path, and avoid prohibited characters, ASCII control characters, and Windows device names such as `CON` or `COM1`. Spaces, multiple dots, and Unicode can be used where supported by the filesystem. Case collisions follow the underlying filesystem.

Invalid arguments, missing entries, malformed DAT data, and filesystem failures can throw. Saving requires hard-link support; there is no overwrite or copy fallback. The library does not lock the directory against unrelated external changes, and listing is not a snapshot transaction. It does not validate DAT contents until load.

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

$$\operatorname{parse}\big(\operatorname{print}_{17}(v)\big) = v\quad\forall\, v \in \mathbb{F}_{64},\ \text{finite}$$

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

### `airfoillib.h`

Declares `airfoil::io::AirfoilLib`, a directory-backed interface for managing Selig DAT files. The object keeps one absolute directory path; it does not cache filenames or airfoils.

| API | Input and result |
| --- | --- |
| `AirfoilLib(path)` | Takes a caller-selected directory, resolves it to an absolute path, and creates missing directories. An empty path or an existing non-directory is rejected. |
| `getDirectory()` | Returns a const reference to the stored absolute path. The reference is tied to the object’s lifetime. |
| `listAirfoils()` | Returns sorted absolute paths for eligible entries. It is a fresh, non-recursive directory scan and does not parse DAT contents. |
| `loadAirfoil(filename, chordLength)` | Accepts a basename, not one of the absolute paths returned by listing. If iterating over listed paths, pass `path.filename()`. The caller provides the physical chord because DAT does not store it. |
| `saveAirfoil(filename, airfoil)` | Saves to a new DAT basename. The filename and the airfoil’s display name are separate. Existing files are not replaced. |
| `removeAirfoil(filename)` | Removes an existing regular DAT entry, even when its coordinate contents are invalid. It does not remove directories or symlinks. |

### `airfoillib.cpp`

Implements filename validation, filesystem operations, and delegation to `AirfoilIO`. It does not implement a second DAT parser.

- **Filename rules:** `isFilenameValid()` rejects parent and absolute paths, forbidden characters, ASCII control characters, non-DAT extensions, and Windows device names. Extension and reserved-name matching fold ASCII case; the filesystem decides whether differently cased filenames collide.
- **Load path:** Check the basename, confirm the corresponding path appears in the current listing, then pass it to `AirfoilIO::importDAT()`. Missing or excluded entries fail before parsing; file and geometry errors propagate from the importer.
- **Save path:** Check that the destination does not exist, exclusively create a staging directory inside the library, and finish exporting there. Publish the complete DAT with `std::filesystem::create_hard_link()`. That operation fails if another save has already claimed the destination. Staging cleanup is attempted on both success and failure. There is no copy fallback or crash recovery.
- **Remove path:** Read the final entry with `symlink_status()`, require a regular file, then remove it. Bad basenames throw `std::invalid_argument`; rejected targets and filesystem errors throw at runtime.
- **Limits:** Listing costs one directory scan plus sorting; loading currently repeats that scan before parsing. These checks are not locks and do not guarantee safety against concurrent external path replacement. Save requires a filesystem that supports hard links.
