///
/// Created by Harel on 19/12/2026.
///

#pragma once

#include <filesystem>
#include <vector>
#include <string>

#include "core/geometry/airfoil.h"

namespace airfoil::io {
    /// Directory-backed library of Selig DAT airfoils with no in-memory index.
    class AirfoilLib {
    private:
        std::filesystem::path directory;

        // Only a single portable DAT basename may be addressed by library operations.
        [[nodiscard]] static bool isFilenameValid(const std::filesystem::path &filename);
        // Reserve a private staging directory on the same filesystem as the target.
        [[nodiscard]] std::filesystem::path createTemporaryDirectory() const;

    public:
        /// Resolve the supplied path to an absolute path and create missing directories.
        explicit AirfoilLib(std::filesystem::path m_directory);

        /// Return the absolute library directory; the reference belongs to this object.
        [[nodiscard]] const std::filesystem::path &getDirectory() const noexcept;

        /// List sorted absolute paths to regular DAT entries, without following symlinks.
        /// This inspects names, not coordinate contents.
        [[nodiscard]] std::vector<std::filesystem::path> listAirfoils() const;

        /// Load a listed DAT basename using the caller-supplied physical chord length.
        [[nodiscard]] geometry::Airfoil loadAirfoil(const std::filesystem::path &filename, double chordLength) const;

        /// Publish an exported DAT under a new basename without replacing an existing entry.
        /// Requires hard-link support in the library filesystem.
        void saveAirfoil(const std::filesystem::path &filename, const geometry::Airfoil &airfoil) const;
        /// Remove an existing regular DAT file without following a symlink.
        void removeAirfoil(const std::filesystem::path& filename) const;

    };
}
