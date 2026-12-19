///
/// Created by Harel on 19/12/2026.
///

#pragma once

#include <filesystem>
#include <vector>
#include <string>

#include "core/geometry/airfoil.h"

namespace airfoil::io {
    /// Directory-backed collection of normalized Selig-format DAT airfoils.
    ///
    /// The caller chooses the library directory. This class creates missing
    /// directories and manages files directly inside it; it does not select a
    /// global storage location, recurse into subdirectories, or maintain an index.
    ///
    /// Load/save/remove take individual DAT filenames, not full paths. Names
    /// returned by listAirfoils() are full paths; pass path.filename() back to
    /// these operations. Filenames are separate from Airfoil's display name.
    /// The physical chord is not serialized and must be supplied on load.
    ///
    /// Saves stage a complete DAT and publish it with a hard link, refusing to
    /// overwrite existing targets. The filesystem must support hard links.
    /// Cleanup is best-effort; this is not a crash-durable transaction.
    ///
    /// Use a trusted directory. Concurrent saves are protected against an
    /// ordinary name collision at publication, but filesystem status checks
    /// and later open/remove operations are not atomic with one another.
    /// Callers must coordinate incompatible mutations or external edits.
    class AirfoilLib {
    private:
        std::filesystem::path directory;

        /// Shared lexical policy: one non-empty DAT filename, no root/parent
        /// path, forbidden punctuation, ASCII control characters or reserved
        /// Windows device names. ASCII case folding is used for the extension
        /// and reserved-name check on every platform. The filename itself is
        /// unchanged; filesystem accessibility and length are not validated.
        [[nodiscard]] static bool isFilenameValid(const std::filesystem::path &filename);
        /// Exclusively creates a staging directory inside the library using
        /// a steady-clock count and process-wide atomic counter.
        /// @return Path of a directory created by this call, never a reused one.
        /// @throws std::filesystem::filesystem_error for non-collision errors.
        /// @throws std::runtime_error if all 64 candidate attempts are exhausted.
        [[nodiscard]] std::filesystem::path createTemporaryDirectory() const;

    public:
        /// Resolves m_directory to an absolute (not necessarily canonical) path
        /// and creates missing directories, preserving any existing contents.
        /// @param m_directory Caller-selected storage directory.
        /// @throws std::invalid_argument for an empty path or existing non-directory.
        /// @throws std::filesystem::filesystem_error if path resolution or creation fails.
        explicit AirfoilLib(std::filesystem::path m_directory);

        /// @return Borrowed const reference to the stored absolute directory path.
        [[nodiscard]] const std::filesystem::path &getDirectory() const noexcept;

        /// Enumerates immediate children and returns sorted full paths to regular
        /// DAT files with valid names. Symlinks and directories are excluded.
        /// File contents are not parsed; corrupt DAT files may appear in the list.
        /// @throws std::filesystem::filesystem_error if enumeration fails.
        [[nodiscard]] std::vector<std::filesystem::path> listAirfoils() const;

        /// Imports a matching library file with the caller-supplied physical chord.
        /// @param filename Exact basename from listAirfoils() (lexical path match).
        /// @param chordLength Finite, positive physical chord; not stored in DAT.
        /// @throws std::invalid_argument for invalid filename/chord or geometry.
        /// @throws std::runtime_error if not listed or the DAT cannot be read/parsed.
        /// Filesystem errors from enumeration and import also propagate.
        [[nodiscard]] geometry::Airfoil loadAirfoil(const std::filesystem::path &filename, double chordLength) const;

        /// Writes a complete normalized DAT to a uniquely created staging subdirectory
        /// and creates a hard link at filename. Never intentionally replaces an
        /// existing entry, including symlinks, directories and competing saves.
        /// Removes the staging directory on a best-effort basis.
        /// @param filename User-selected DAT basename, independent of display name.
        /// @param airfoil Valid geometry with a non-blank, single-line DAT name.
        /// @throws std::invalid_argument for an invalid filename or DAT name.
        /// @throws std::runtime_error for an occupied/unavailable destination,
        ///         exhausted staging attempts or export failure.
        /// Filesystem errors (including hard-link failure) propagate after any
        /// applicable cleanup. No fallback to a direct truncating write is used.
        void saveAirfoil(const std::filesystem::path &filename, const geometry::Airfoil &airfoil) const;
        /// Removes a regular DAT entry without parsing its contents. A symlink
        /// (even dangling), directory or missing entry fails the status check.
        /// This operation is permanent; the caller handles confirmation and undo.
        /// @throws std::invalid_argument for an invalid filename.
        /// @throws std::runtime_error if the target is not a regular file or
        ///         remove() reports that nothing was removed.
        /// Filesystem errors propagate. The type check and remove are separate.
        void removeAirfoil(const std::filesystem::path& filename) const;

    };
}
