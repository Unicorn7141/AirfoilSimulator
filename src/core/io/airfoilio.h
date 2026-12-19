///
/// Created by Harel on 18/12/2026.
///

#pragma once

#include <filesystem>
#include "core/geometry/airfoil.h"

namespace airfoil::io {
    /// Reads and writes chord-normalized Selig-format .dat files:
    ///   line 1      airfoil name
    ///   lines 2..   "x y" pairs, upper TE -> LE -> lower TE, LE listed once.
    /// Coordinates are not scaled, normalized, or rotated; the physical chord is
    /// supplied separately and is not stored in the file. Lednicer-format files and
    /// comment lines are not supported.
    ///
    /// This low-level API accepts explicit filesystem paths without a filename
    /// policy. AirfoilLib uses the same parser/exporter and adds directory
    /// discovery, validated DAT basenames and no-overwrite publication.
    ///
    /// Exception split: file-system and parse failures throw std::runtime_error;
    /// geometry rejected by geometry::Airfoil propagates as std::invalid_argument.
    ///
    /// Thread safety: stateless, and numeric formatting uses the classic "C" locale
    /// per stream. The separator check uses std::isspace with the active C locale.
    /// Concurrent calls on the same underlying file are not synchronized.
    class AirfoilIO {
    public:
        /// @param filePath Existing regular file in Selig format.
        /// @param chordLength Physical chord for the result; finite and > 0.
        /// @return Airfoil with the trimmed first line as name, the upper surface
        ///         reversed to LE -> TE, and the LE snapped to exactly (0, 0).
        /// @throws std::invalid_argument for an invalid chordLength, or if the parsed
        ///         surfaces violate the Airfoil invariants.
        /// @throws std::runtime_error if the file is missing, not a regular file, or
        ///         unreadable; if the name is blank; if any non-blank row is not exactly
        ///         two whitespace-separated finite numbers; if fewer than 3 points are
        ///         present; or if the LE cannot be identified uniquely (exactly (0, 0),
        ///         or else a single point within 1e-9 of it) away from the file ends.
        static geometry::Airfoil importDAT(const std::filesystem::path& filePath, double chordLength);

        /// Writes the airfoil in Selig order with max_digits10 (17) significant digits,
        /// to preserve finite coordinate values with correctly rounded parsing. The
        /// importer trims names and snaps the LE; it does not preserve file bytes. Creates or
        /// truncates the file; parent directories are not created. The write is not
        /// atomic: a failure after opening can leave a truncated or partial file.
        /// AirfoilLib::saveAirfoil calls this routine on a staging path instead
        /// of the requested final destination.
        /// @throws std::invalid_argument if filePath is empty, or the name is
        ///         whitespace-only or contains '\r' or '\n' (checked before opening).
        /// @throws std::runtime_error if filePath is a directory, cannot be opened,
        ///         or the write fails.
        static void exportDAT(const std::filesystem::path& filePath, const geometry::Airfoil& airfoil);
    };
}
