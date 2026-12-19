///
/// Created by Harel on 19/12/2026.
///

#include "airfoillib.h"
#include "airfoilio.h"

#include <algorithm>
#include <stdexcept>
#include <utility>
#include <cctype>
#include <atomic>
#include <chrono>
#include <system_error>

namespace airfoil::io {
    bool AirfoilLib::isFilenameValid(const std::filesystem::path &filename) {
        // Accept an individual basename only, never a rooted or nested path.
        if (filename.empty()) return false;
        if (filename.has_root_path() || filename.has_parent_path()) return false;

        // Validate UTF-8 code units: ASCII forbidden characters and controls
        // can be detected without locale-dependent conversion of Unicode names.
        const auto name = filename.u8string();

        if (name.find_first_of(u8"<>:\"/\\|?*") != std::u8string::npos) return false;
        if (std::ranges::any_of(name, [](const char8_t c) {
            return c < 0x20;
        }))
            return false;

        // Fold only ASCII letters so non-ASCII UTF-8 bytes remain untouched.
        const auto toLower = [](const char8_t c) {
            return c >= u8'A' && c <= u8'Z'
                       ? static_cast<char8_t>(c + (u8'a' - u8'A'))
                       : c;
        };

        auto extension = filename.extension().u8string();
        std::ranges::transform(extension, extension.begin(), toLower);

        if (extension != u8".dat") return false;

        // Device names are reserved even when followed by multiple extensions.
        // Inspect everything before the first dot, not just path.stem().
        // Trailing spaces are ignored for this check; the filename is not changed.
        auto base = name.substr(0, name.find(u8'.'));

        while (!base.empty() && base.back() == u8' ')
            base.pop_back();

        std::ranges::transform(base, base.begin(), toLower);

        if (base == u8"con" || base == u8"prn" ||
            base == u8"aux" || base == u8"nul" ||
            base == u8"conin$" || base == u8"conout$")
            return false;

        // Reject single ASCII digits 0–9 and the three reserved superscript digits.
        // Longer non-device names (for example COM10.dat) remain valid.
        if (base.starts_with(u8"com") || base.starts_with(u8"lpt")) {
            const auto suffix = base.substr(3);

            if ((suffix.size() == 1 &&
                 suffix.front() >= u8'0' && suffix.front() <= u8'9') ||
                suffix == u8"¹" || suffix == u8"²" || suffix == u8"³")
                return false;
        }

        return true;
    }

    std::filesystem::path AirfoilLib::createTemporaryDirectory() const {
        // Keep staging on the destination filesystem so hard-link publication
        // does not cross volume boundaries.
        const auto timestamp = std::chrono::steady_clock::now()
                .time_since_epoch().count();

        static std::atomic<unsigned long long> counter{0};

        for (std::size_t attempt = 0; attempt < 64; ++attempt) {
            const auto candidate = directory /
                                   (".airfoil-tmp-" + std::to_string(timestamp) + "-" +
                                    std::to_string(counter.fetch_add(1)));

            std::error_code error;

            // Exclusive creation, rather than the generated name alone, establishes
            // ownership of the temporary directory. Retry only ordinary collisions.
            if (std::filesystem::create_directory(candidate, error))
                return candidate;

            if (error && error != std::errc::file_exists)
                throw std::filesystem::filesystem_error(
                    "AirfoilLib: could not create temporary directory",
                    candidate,
                    error
                );
        }

        throw std::runtime_error(
            "AirfoilLib: could not allocate a unique temporary directory");
    }

    AirfoilLib::AirfoilLib(std::filesystem::path m_directory) : directory(std::move(m_directory)) {
        if (directory.empty()) throw std::invalid_argument("AirfoilLib: directory is empty");

        // Resolve relative paths once. This is not symlink canonicalization.
        directory = std::filesystem::absolute(directory);

        if (std::filesystem::exists(directory) && !std::filesystem::is_directory(directory))
            throw std::invalid_argument("AirfoilLib: file already exists");

        // Create any missing parents; an existing directory is preserved.
        std::filesystem::create_directories(directory);
    }

    const std::filesystem::path &AirfoilLib::getDirectory() const noexcept { return directory; }

    std::vector<std::filesystem::path> AirfoilLib::listAirfoils() const {
        // Re-read the actual directory each time. Only inspect direct children;
        // the DAT parser is deliberately not invoked during discovery.
        std::vector<std::filesystem::path> files;
        for (const auto &entry: std::filesystem::directory_iterator{directory}) {
            if (entry.is_symlink() || !std::filesystem::is_regular_file(entry)) continue;
            if (!isFilenameValid(entry.path().filename())) continue;

            files.push_back(entry.path());
        }

        std::ranges::sort(files);

        return files;
    }

    geometry::Airfoil AirfoilLib::loadAirfoil(const std::filesystem::path &filename, const double chordLength) const {
        if (!isFilenameValid(filename)) throw std::invalid_argument("AirfoilLib: invalid filename");

        const auto filePath = directory / filename;
        // Reuse the discovery policy. Match the exact listed path lexically,
        // even on a volume that would open differently cased filenames.
        const auto files = listAirfoils();

        if (std::ranges::find(files, filePath) == files.end())
            throw std::runtime_error(
                "AirfoilLib: airfoil not found in library");

        // The listing is advisory: external edits can occur before import.
        // Delegate parsing and geometry/chord validation to AirfoilIO.
        return AirfoilIO::importDAT(filePath, chordLength);
    }

    void AirfoilLib::saveAirfoil(const std::filesystem::path &filename, const geometry::Airfoil &airfoil) const {
        if (!isFilenameValid(filename)) throw std::invalid_argument("AirfoilLib: invalid filename");

        const auto filePath = directory / filename;
        // symlink_status does not follow the final symlink, so dangling aliases
        // are treated as occupied too. This early check does not prevent races.
        const auto status = std::filesystem::symlink_status(filePath);

        if (status.type() != std::filesystem::file_type::not_found)
            throw std::runtime_error("AirfoilLib: destination already exists or is unavailable");

        const auto temporaryDirectory = createTemporaryDirectory();

        try {
            // Export reaches a successful close before any final name is published.
            const auto temporaryFile = temporaryDirectory / "airfoil.dat";
            AirfoilIO::exportDAT(temporaryFile, airfoil);

            // Create the final name without truncating or replacing an entry.
            // A concurrent writer that already published this name wins.
            // Both paths refer to one file until the staging link is removed.
            std::filesystem::create_hard_link(temporaryFile, filePath);
        } catch (...) {
            // Cleanup is best-effort: preserve the original export/link exception.
            std::error_code cleanupError;
            std::filesystem::remove_all(temporaryDirectory, cleanupError);
            throw;
        }
        // Removing the staging entry does not unlink the published destination.
        // Ignored cleanup errors can leave residue; there is no recovery journal.
        std::error_code cleanupError;
        std::filesystem::remove_all(temporaryDirectory, cleanupError);
    }

    void AirfoilLib::removeAirfoil(const std::filesystem::path &filename) const {
        if (!isFilenameValid(filename)) throw std::invalid_argument("AirfoilLib: invalid filename");

        const auto filePath = directory / filename;
        // Reject directories and symbolic links without following the final
        // component. The status check and delete are not a single operation:
        // the caller must coordinate other mutations of the same entry.
        const auto status = std::filesystem::symlink_status(filePath);

        if (!std::filesystem::is_regular_file(status))
            throw std::runtime_error("AirfoilLib: invalid file");

        if (!std::filesystem::remove(filePath))
            throw std::runtime_error("AirfoilLib: airfoil could not be removed");
    }
}
