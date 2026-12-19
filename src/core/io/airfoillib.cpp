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
        if (filename.empty()) return false;
        if (filename.has_root_path() || filename.has_parent_path()) return false;

        // Check the UTF-8 spelling against portable filename rules; keep other Unicode intact.
        const auto name = filename.u8string();

        if (name.find_first_of(u8"<>:\"/\\|?*") != std::u8string::npos) return false;
        if (std::ranges::any_of(name, [](const char8_t c) {
            return c < 0x20;
        }))
            return false;

        const auto toLower = [](const char8_t c) {
            return c >= u8'A' && c <= u8'Z'
                       ? static_cast<char8_t>(c + (u8'a' - u8'A'))
                       : c;
        };

        auto extension = filename.extension().u8string();
        std::ranges::transform(extension, extension.begin(), toLower);

        if (extension != u8".dat") return false;

        // Windows device names are reserved even when followed by extra extensions.
        auto base = name.substr(0, name.find(u8'.'));

        while (!base.empty() && base.back() == u8' ')
            base.pop_back();

        std::ranges::transform(base, base.begin(), toLower);

        if (base == u8"con" || base == u8"prn" ||
            base == u8"aux" || base == u8"nul" ||
            base == u8"conin$" || base == u8"conout$")
            return false;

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
        const auto timestamp = std::chrono::steady_clock::now()
                .time_since_epoch().count();

        static std::atomic<unsigned long long> counter{0};

        // Exclusive creation reserves only a directory this save owns.
        for (std::size_t attempt = 0; attempt < 64; ++attempt) {
            const auto candidate = directory /
                                   (".airfoil-tmp-" + std::to_string(timestamp) + "-" +
                                    std::to_string(counter.fetch_add(1)));

            std::error_code error;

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

        directory = std::filesystem::absolute(directory);

        if (std::filesystem::exists(directory) && !std::filesystem::is_directory(directory))
            throw std::invalid_argument("AirfoilLib: file already exists");

        std::filesystem::create_directories(directory);
    }

    const std::filesystem::path &AirfoilLib::getDirectory() const noexcept { return directory; }

    std::vector<std::filesystem::path> AirfoilLib::listAirfoils() const {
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
        // Reuse listing rules so load rejects names that listing excludes, such as symlinks.
        const auto files = listAirfoils();

        if (std::ranges::find(files, filePath) == files.end())
            throw std::runtime_error(
                "AirfoilLib: airfoil not found in library");

        return AirfoilIO::importDAT(filePath, chordLength);
    }

    void AirfoilLib::saveAirfoil(const std::filesystem::path &filename, const geometry::Airfoil &airfoil) const {
        if (!isFilenameValid(filename)) throw std::invalid_argument("AirfoilLib: invalid filename");

        const auto filePath = directory / filename;
        const auto status = std::filesystem::symlink_status(filePath);

        if (status.type() != std::filesystem::file_type::not_found)
            throw std::runtime_error("AirfoilLib: destination already exists or is unavailable");

        const auto temporaryDirectory = createTemporaryDirectory();

        try {
            const auto temporaryFile = temporaryDirectory / "airfoil.dat";
            // Finish the export before publishing. create_hard_link fails if the target exists,
            // including when another save claims it after the initial existence check.
            AirfoilIO::exportDAT(temporaryFile, airfoil);
            std::filesystem::create_hard_link(temporaryFile, filePath);
        } catch (...) {
            // Best-effort cleanup must not hide the original error.
            std::error_code cleanupError;
            std::filesystem::remove_all(temporaryDirectory, cleanupError);
            throw;
        }
        std::error_code cleanupError;
        std::filesystem::remove_all(temporaryDirectory, cleanupError);
    }

    void AirfoilLib::removeAirfoil(const std::filesystem::path &filename) const {
        if (!isFilenameValid(filename)) throw std::invalid_argument("AirfoilLib: invalid filename");

        const auto filePath = directory / filename;
        const auto status = std::filesystem::symlink_status(filePath);

        // Test the entry itself rather than following the final path component.
        if (!std::filesystem::is_regular_file(status))
            throw std::runtime_error("AirfoilLib: invalid file");

        if (!std::filesystem::remove(filePath))
            throw std::runtime_error("AirfoilLib: airfoil could not be removed");
    }
}
