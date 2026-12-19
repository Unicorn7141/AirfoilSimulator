///
/// Created by Harel on 19/12/2026
///
/// Public-API filesystem, regression and integration tests for AirfoilLib.
/// Each fixture creates an isolated directory below the OS temp directory.
/// Conditional skips describe unavailable filesystem capabilities, not passing
/// assertions; no test uses the application's actual library directory.
///

#include <gtest/gtest.h>

#include "core/io/airfoillib.h"
#include "core/io/airfoilio.h"
#include "core/geometry/naca4.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <future>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace {
    namespace fs = std::filesystem;
    using airfoil::geometry::Airfoil;
    using airfoil::geometry::NACA4;
    using airfoil::io::AirfoilIO;
    using airfoil::io::AirfoilLib;
    using airfoil::math::Vector2;

    constexpr double chord = 0.2;

    constexpr std::string_view diamondDAT =
        "Reference diamond\n"
        "1 0\n"
        "0.5 0.06\n"
        "0 0\n"
        "0.5 -0.06\n"
        "1 0\n";

    Airfoil makeDiamond(
        const std::string& name = "Reference diamond",
        double chordLength = chord,
        double halfThickness = 0.06
    ) {
        return {name, chordLength,
                {{0, 0}, {0.5, halfThickness}, {1, 0}},
                {{0, 0}, {0.5, -halfThickness}, {1, 0}}};
    }

    // Exclusive directory creation avoids collisions between parallel CTest
    // processes. Never reuse or delete a directory that we did not create.
    class TemporaryDirectory {
        fs::path directory;

    public:
        TemporaryDirectory() {
            const auto timestamp = std::chrono::steady_clock::now().time_since_epoch().count();
            static std::atomic<unsigned long long> counter{0};

            for (int attempt = 0; attempt < 128; ++attempt) {
                auto candidate = fs::temp_directory_path() /
                    ("airfoillib-test-" + std::to_string(timestamp) + "-" +
                     std::to_string(counter.fetch_add(1)));

                std::error_code ec;
                if (fs::create_directory(candidate, ec)) {
                    directory = std::move(candidate);
                    return;
                }
                if (ec && ec != std::errc::file_exists)
                    throw fs::filesystem_error("Unable to create test directory", candidate, ec);
            }
            throw std::runtime_error("Unable to allocate unique test directory");
        }

        TemporaryDirectory(const TemporaryDirectory&) = delete;
        TemporaryDirectory& operator=(const TemporaryDirectory&) = delete;

        ~TemporaryDirectory() {
            // Best-effort teardown of only the directory this fixture created.
            std::error_code ec;
            fs::remove_all(directory, ec);
        }

        const fs::path& path() const noexcept { return directory; }
    };

    // Independent fixtures: write known DAT bytes rather than using exportDAT
    // to construct the input for every load test.
    void writeFile(const fs::path& path, std::string_view bytes) {
        std::ofstream file(path, std::ios::binary | std::ios::trunc);
        if (!file) throw std::runtime_error("Test fixture: cannot open file");
        file.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
        file.close();
        if (!file) throw std::runtime_error("Test fixture: cannot write file");
    }

    std::string readFile(const fs::path& path) {
        std::ifstream file(path, std::ios::binary);
        if (!file) throw std::runtime_error("Test fixture: cannot read file");
        return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
    }

    std::vector<fs::path> allEntries(const fs::path& directory) {
        std::vector<fs::path> entries;
        for (const auto& entry : fs::directory_iterator(directory))
            entries.push_back(entry.path());
        std::ranges::sort(entries);
        return entries;
    }

    void expectSurfaceEqual(const std::vector<Vector2>& actual,
                            const std::vector<Vector2>& expected) {
        ASSERT_EQ(actual.size(), expected.size());
        for (std::size_t i = 0; i < expected.size(); ++i) {
            SCOPED_TRACE(i);
            // DAT max_digits10 should preserve the actual double values.
            EXPECT_EQ(actual[i].x, expected[i].x);
            EXPECT_EQ(actual[i].y, expected[i].y);
        }
    }

    void expectAirfoilEqual(const Airfoil& actual, const Airfoil& expected) {
        EXPECT_EQ(actual.getName(), expected.getName());
        EXPECT_EQ(actual.getChordLength(), expected.getChordLength());
        EXPECT_EQ(actual.getPointCount(), expected.getPointCount());
        expectSurfaceEqual(actual.getUpperSurface(), expected.getUpperSurface());
        expectSurfaceEqual(actual.getLowerSurface(), expected.getLowerSurface());
        EXPECT_DOUBLE_EQ(actual.getArea(), expected.getArea());
        EXPECT_DOUBLE_EQ(actual.getPerimeter(), expected.getPerimeter());
        EXPECT_DOUBLE_EQ(actual.getMaxThickness(), expected.getMaxThickness());
        EXPECT_DOUBLE_EQ(actual.getMaxCamber(), expected.getMaxCamber());
    }

    class AirfoilLibTest : public ::testing::Test {
    protected:
        TemporaryDirectory temp;
        const fs::path directory = temp.path() / "library";
        const AirfoilLib lib{directory};

        void putDAT(const fs::path& filename) const {
            writeFile(directory / filename, diamondDAT);
        }

        void expectOnlyEntries(std::vector<fs::path> expected) const {
            std::ranges::sort(expected);
            EXPECT_EQ(allEntries(directory), expected);
        }
    };

    // ============================================================
    // Constructor and getDirectory
    // ============================================================

    TEST_F(AirfoilLibTest, ConstructorCreatesMissingDirectory) {
        const auto path = temp.path() / "new-library";
        ASSERT_FALSE(fs::exists(path));
        const AirfoilLib created(path);
        EXPECT_TRUE(fs::is_directory(path));
        EXPECT_EQ(created.getDirectory(), fs::absolute(path));
        EXPECT_TRUE(created.listAirfoils().empty());
    }

    TEST_F(AirfoilLibTest, ConstructorCreatesNestedDirectories) {
        const auto nested = temp.path() / "first" / "second" / "third";
        const AirfoilLib created(nested);
        EXPECT_TRUE(fs::is_directory(nested));
        EXPECT_EQ(created.getDirectory(), fs::absolute(nested));
    }

    TEST_F(AirfoilLibTest, ConstructorDoesNotEraseExistingDirectoryContents) {
        putDAT("saved.dat");
        writeFile(directory / "notes.txt", "keep this");
        const AirfoilLib reopened(directory);
        EXPECT_EQ(readFile(directory / "saved.dat"), diamondDAT);
        EXPECT_EQ(readFile(directory / "notes.txt"), "keep this");
        EXPECT_EQ(reopened.listAirfoils(), (std::vector<fs::path>{directory / "saved.dat"}));
    }

    TEST_F(AirfoilLibTest, ConstructorAcceptsExistingEmptyDirectory) {
        const auto empty = temp.path() / "empty";
        ASSERT_TRUE(fs::create_directory(empty));
        const AirfoilLib created(empty);
        EXPECT_TRUE(created.listAirfoils().empty());
        EXPECT_EQ(created.getDirectory(), fs::absolute(empty));
    }

    TEST_F(AirfoilLibTest, ConstructorRejectsEmptyPath) {
        EXPECT_THROW((void)AirfoilLib(fs::path{}), std::invalid_argument);
    }

    TEST_F(AirfoilLibTest, ConstructorRejectsExistingRegularFile) {
        const auto file = temp.path() / "not-a-directory";
        writeFile(file, "do not overwrite");
        EXPECT_THROW((void)AirfoilLib(file), std::invalid_argument);
        EXPECT_EQ(readFile(file), "do not overwrite");
    }

    TEST_F(AirfoilLibTest, ConstructorRejectsFileInParentChain) {
        const auto file = temp.path() / "blocked";
        writeFile(file, "do not overwrite");
        EXPECT_THROW((void)AirfoilLib(file / "nested"), fs::filesystem_error);
        EXPECT_EQ(readFile(file), "do not overwrite");
    }

    TEST_F(AirfoilLibTest, ConstructorConvertsRelativePathToAbsolute) {
        std::error_code ec;
        // A relative path cannot cross Windows volume roots. Do not change the
        // process working directory just to force this fixture to run.
        const auto relative = fs::relative(directory, fs::current_path(), ec);
        if (ec || relative.empty() || relative.is_absolute())
            GTEST_SKIP() << "No relative path from the current drive to the temporary directory";
        const AirfoilLib relativeLib(relative);
        EXPECT_TRUE(relativeLib.getDirectory().is_absolute());
        EXPECT_TRUE(fs::equivalent(relativeLib.getDirectory(), directory));
    }

    TEST_F(AirfoilLibTest, GetDirectoryReturnsStableAbsolutePath) {
        EXPECT_TRUE(lib.getDirectory().is_absolute());
        EXPECT_EQ(lib.getDirectory(), fs::absolute(directory));
        const auto* first = &lib.getDirectory();
        EXPECT_EQ(first, &lib.getDirectory());
    }

    TEST_F(AirfoilLibTest, ConstructorAcceptsSpacesAndUnicodeInDirectory) {
        const auto path = temp.path() / fs::path(u8"airfoils \u05e9\u05dc\u05d5\u05dd \u7ffc");
        const AirfoilLib created(path);
        EXPECT_TRUE(fs::is_directory(path));
        EXPECT_TRUE(fs::equivalent(created.getDirectory(), path));
    }

    // ============================================================
    // listAirfoils
    // ============================================================

    TEST_F(AirfoilLibTest, ListEmptyLibrary) {
        EXPECT_TRUE(lib.listAirfoils().empty());
    }

    TEST_F(AirfoilLibTest, ListOnlyDATFilesCaseInsensitivelyAndSorted) {
        putDAT("zeta.dat");
        putDAT("alpha.DAT");
        putDAT("middle.DaT");
        putDAT("beta.dAt");
        writeFile(directory / "notes.txt", "ignored");
        writeFile(directory / "foil.dat.bak", diamondDAT);
        writeFile(directory / "no-extension", diamondDAT);
        writeFile(directory / ".dat", diamondDAT);

        std::vector<fs::path> expected{
            directory / "alpha.DAT", directory / "beta.dAt",
            directory / "middle.DaT", directory / "zeta.dat"
        };
        std::ranges::sort(expected);
        EXPECT_EQ(lib.listAirfoils(), expected);
        for (const auto& path : lib.listAirfoils())
            EXPECT_TRUE(path.is_absolute());
    }

    TEST_F(AirfoilLibTest, ListIgnoresDirectoriesAndDoesNotRecurse) {
        ASSERT_TRUE(fs::create_directory(directory / "fake.dat"));
        ASSERT_TRUE(fs::create_directory(directory / ".airfoil-tmp-stale"));
        writeFile(directory / "fake.dat" / "nested.dat", diamondDAT);
        writeFile(directory / ".airfoil-tmp-stale" / "airfoil.dat", diamondDAT);
        putDAT("visible.dat");
        EXPECT_EQ(lib.listAirfoils(), (std::vector<fs::path>{directory / "visible.dat"}));
    }

    TEST_F(AirfoilLibTest, ListAcceptsSpacesMultipleDotsAndUnicode) {
        const fs::path unicode(u8"\u05e0\u05e7\u05db\u05dc\u05d5\u05df \u7ffc.dat");
        putDAT("NACA 2412.dat");
        putDAT("revision.2.dat");
        putDAT(unicode);
        std::vector<fs::path> expected{
            directory / "NACA 2412.dat", directory / "revision.2.dat",
            directory / unicode
        };
        std::ranges::sort(expected);
        EXPECT_EQ(lib.listAirfoils(), expected);
    }

    TEST_F(AirfoilLibTest, ListReportsFilesEvenIfTheirContentsAreInvalid) {
        // Listing is a filename/type check, not geometry parsing.
        writeFile(directory / "broken.dat", "not an airfoil");
        writeFile(directory / "empty.DAT", "");
        std::vector<fs::path> expected{directory / "broken.dat", directory / "empty.DAT"};
        std::ranges::sort(expected);
        EXPECT_EQ(lib.listAirfoils(), expected);
    }

    TEST_F(AirfoilLibTest, ListRefreshesAfterExternalChanges) {
        putDAT("first.dat");
        EXPECT_EQ(lib.listAirfoils(), (std::vector<fs::path>{directory / "first.dat"}));
        ASSERT_TRUE(fs::remove(directory / "first.dat"));
        putDAT("second.dat");
        EXPECT_EQ(lib.listAirfoils(), (std::vector<fs::path>{directory / "second.dat"}));
    }

    TEST_F(AirfoilLibTest, ListFailsIfLibraryDirectoryDisappears) {
        ASSERT_TRUE(fs::remove(directory));
        EXPECT_THROW((void)lib.listAirfoils(), fs::filesystem_error);
    }

    TEST_F(AirfoilLibTest, ListExcludesFileSymlinks) {
        const auto target = temp.path() / "outside.dat";
        writeFile(target, diamondDAT);
        std::error_code ec;
        fs::create_symlink(target, directory / "alias.dat", ec);
        if (ec) GTEST_SKIP() << "Symlink creation unavailable: " << ec.message();
        putDAT("real.dat");
        EXPECT_EQ(lib.listAirfoils(), (std::vector<fs::path>{directory / "real.dat"}));
        EXPECT_TRUE(fs::is_symlink(directory / "alias.dat"));
    }

    TEST_F(AirfoilLibTest, ListExcludesDanglingSymlinks) {
        std::error_code ec;
        fs::create_symlink(temp.path() / "missing.dat", directory / "dangling.dat", ec);
        if (ec) GTEST_SKIP() << "Symlink creation unavailable: " << ec.message();
        EXPECT_TRUE(lib.listAirfoils().empty());
        EXPECT_TRUE(fs::is_symlink(directory / "dangling.dat"));
    }

    TEST_F(AirfoilLibTest, ListExcludesDirectorySymlinks) {
        const auto outside = temp.path() / "external-directory";
        ASSERT_TRUE(fs::create_directory(outside));
        writeFile(outside / "external.dat", diamondDAT);
        std::error_code ec;
        fs::create_directory_symlink(outside, directory / "folder.dat", ec);
        if (ec) GTEST_SKIP() << "Directory symlink creation unavailable: " << ec.message();
        EXPECT_TRUE(lib.listAirfoils().empty());
    }

#ifndef _WIN32
    TEST_F(AirfoilLibTest, ListExcludesWindowsReservedNamesOnNonWindowsFilesystems) {
        // These names can be materialized on POSIX but should not enter the
        // portable library. Don't attempt to create Windows device files.
        putDAT("CON.dat");
        putDAT("lpt3.backup.dat");
        putDAT("bad:name.dat");
        putDAT("valid.dat");
        EXPECT_EQ(lib.listAirfoils(), (std::vector<fs::path>{directory / "valid.dat"}));
    }
#endif

    // ============================================================
    // Filename validation via all three public operations
    // ============================================================

    class InvalidLibraryFilenameTest :
        public AirfoilLibTest,
        public ::testing::WithParamInterface<const char*> {};

    TEST_P(InvalidLibraryFilenameTest, LoadSaveAndRemoveRejectInvalidFilename) {
        const fs::path filename(GetParam());
        SCOPED_TRACE(GetParam());
        const auto foil = makeDiamond();
        EXPECT_THROW((void)lib.loadAirfoil(filename, chord), std::invalid_argument);
        EXPECT_THROW(lib.saveAirfoil(filename, foil), std::invalid_argument);
        EXPECT_THROW(lib.removeAirfoil(filename), std::invalid_argument);
        expectOnlyEntries({});
    }

    INSTANTIATE_TEST_SUITE_P(
        InvalidNames, InvalidLibraryFilenameTest,
        ::testing::Values(
            "", ".", "..", ".dat", "no_extension", "foil.txt", "foil.dat.bak",
            "foil.dat ", "foil.dat.", "../escape.dat", "nested/foil.dat",
            "./foil.dat", "nested/../foil.dat", "nested\\foil.dat",
            "..\\escape.dat", "C:foil.dat", "C:\\foil.dat",
            "bad<name.dat", "bad>name.dat", "bad:name.dat", "bad\"name.dat",
            "bad|name.dat", "bad?name.dat", "bad*name.dat",
            "bad\tname.dat", "bad\nname.dat", "bad\rname.dat", "bad\x01name.dat",
            "CON.dat", "con.DAT", "PRN.dat", "AUX.dat", "NUL.dat",
            "CONIN$.dat", "CONOUT$.dat", "COM0.dat", "COM1.dat", "cOm9.DaT",
            "LPT0.dat", "LPT1.dat", "lpt9.DAT",
            "CON.backup.dat", "AUX .dat", "lpt2 .backup.dat"
        )
    );

    TEST_F(AirfoilLibTest, RejectsAllASCIIControlCharacters) {
        const auto foil = makeDiamond();
        for (unsigned int code = 0; code < 32; ++code) {
            SCOPED_TRACE(code);
            const std::string name = std::string("foil") + static_cast<char>(code) + ".dat";
            const fs::path filename(name);
            EXPECT_THROW((void)lib.loadAirfoil(filename, chord), std::invalid_argument);
            EXPECT_THROW(lib.saveAirfoil(filename, foil), std::invalid_argument);
            EXPECT_THROW(lib.removeAirfoil(filename), std::invalid_argument);
        }
        expectOnlyEntries({});
    }

    TEST_F(AirfoilLibTest, RejectsSuperscriptDeviceNumbers) {
        const auto foil = makeDiamond();
        for (const auto* name : {u8"COM\u00b9.dat", u8"com\u00b2.DAT", u8"COM\u00b3.backup.dat",
                                 u8"LPT\u00b9.dat", u8"lpt\u00b2.DaT", u8"LPT\u00b3.dat"}) {
            const fs::path filename(name);
            SCOPED_TRACE(filename);
            EXPECT_THROW((void)lib.loadAirfoil(filename, chord), std::invalid_argument);
            EXPECT_THROW(lib.saveAirfoil(filename, foil), std::invalid_argument);
            EXPECT_THROW(lib.removeAirfoil(filename), std::invalid_argument);
        }
        expectOnlyEntries({});
    }

    TEST_F(AirfoilLibTest, RejectsAbsoluteAndTraversalPathsWithoutTouchingOutsideFiles) {
        const auto outside = temp.path() / "outside.dat";
        writeFile(outside, diamondDAT);
        const auto foil = makeDiamond("Replacement");
        for (const auto& filename : {outside, fs::path("../outside.dat")}) {
            SCOPED_TRACE(filename);
            EXPECT_THROW((void)lib.loadAirfoil(filename, chord), std::invalid_argument);
            EXPECT_THROW(lib.saveAirfoil(filename, foil), std::invalid_argument);
            EXPECT_THROW(lib.removeAirfoil(filename), std::invalid_argument);
            EXPECT_EQ(readFile(outside), diamondDAT);
        }
        expectOnlyEntries({});
    }

    TEST_F(AirfoilLibTest, AcceptsNonReservedNamesWithSimilarPrefixes) {
        const auto foil = makeDiamond();
        for (const auto* filename : {"CONCEPT.dat", "AUXILIARY.dat", "COM10.dat",
                                     "LPT10.DAT", "COM1-wing.dat", "NULled.dat"}) {
            SCOPED_TRACE(filename);
            ASSERT_NO_THROW(lib.saveAirfoil(filename, foil));
            expectAirfoilEqual(lib.loadAirfoil(filename, chord), foil);
            ASSERT_NO_THROW(lib.removeAirfoil(filename));
        }
        expectOnlyEntries({});
    }

    // ============================================================
    // loadAirfoil
    // ============================================================

    TEST_F(AirfoilLibTest, LoadKnownDATFixture) {
        putDAT("independent.dat");
        expectAirfoilEqual(lib.loadAirfoil("independent.dat", chord), makeDiamond());
    }

    TEST_F(AirfoilLibTest, LoadUsesChordLengthSuppliedByCaller) {
        putDAT("scale.dat");
        const auto small = lib.loadAirfoil("scale.dat", 0.2);
        const auto large = lib.loadAirfoil("scale.dat", 2.0);
        EXPECT_EQ(small.getChordLength(), 0.2);
        EXPECT_EQ(large.getChordLength(), 2.0);
        EXPECT_EQ(small.getUpperSurface(), large.getUpperSurface());
        EXPECT_EQ(small.getLowerSurface(), large.getLowerSurface());
        EXPECT_NEAR(large.getArea(), small.getArea() * 100.0, 1e-12);
        EXPECT_NEAR(large.getPerimeter(), small.getPerimeter() * 10.0, 1e-12);
        EXPECT_NEAR(large.getMaxThickness(), small.getMaxThickness() * 10.0, 1e-12);
    }

    TEST_F(AirfoilLibTest, LoadRejectsInvalidChordLengths) {
        putDAT("foil.dat");
        for (double length : {0.0, -0.0, -1.0,
                             std::numeric_limits<double>::infinity(),
                             -std::numeric_limits<double>::infinity(),
                             std::numeric_limits<double>::quiet_NaN()}) {
            SCOPED_TRACE(length);
            EXPECT_THROW((void)lib.loadAirfoil("foil.dat", length), std::invalid_argument);
        }
        EXPECT_EQ(readFile(directory / "foil.dat"), diamondDAT);
    }

    TEST_F(AirfoilLibTest, LoadRejectsMissingFile) {
        EXPECT_THROW((void)lib.loadAirfoil("missing.dat", chord), std::runtime_error);
        expectOnlyEntries({});
    }

    TEST_F(AirfoilLibTest, LoadRejectsDirectoryDisguisedAsDAT) {
        ASSERT_TRUE(fs::create_directory(directory / "folder.dat"));
        EXPECT_THROW((void)lib.loadAirfoil("folder.dat", chord), std::runtime_error);
    }

    TEST_F(AirfoilLibTest, LoadRejectsMalformedDATWithoutChangingIt) {
        constexpr std::string_view broken = "Broken\n1 0\n0.5+0.06\n0 0\n1 0\n";
        writeFile(directory / "broken.dat", broken);
        EXPECT_THROW((void)lib.loadAirfoil("broken.dat", chord), std::runtime_error);
        EXPECT_EQ(readFile(directory / "broken.dat"), broken);
    }

    TEST_F(AirfoilLibTest, LoadRejectsEmptyDAT) {
        writeFile(directory / "empty.dat", "");
        EXPECT_THROW((void)lib.loadAirfoil("empty.dat", chord), std::runtime_error);
        EXPECT_EQ(fs::file_size(directory / "empty.dat"), 0u);
    }

    TEST_F(AirfoilLibTest, LoadRejectsInvalidGeometry) {
        // Both surfaces overlap, despite correct coordinate syntax.
        writeFile(directory / "overlap.dat",
                  "Overlap\n1 0\n0.5 0.06\n0 0\n0.5 0.06\n1 0\n");
        EXPECT_THROW((void)lib.loadAirfoil("overlap.dat", chord), std::invalid_argument);
    }

    TEST_F(AirfoilLibTest, LoadRejectsSymlinkEvenWhenTargetIsValid) {
        const auto outside = temp.path() / "outside.dat";
        writeFile(outside, diamondDAT);
        std::error_code ec;
        fs::create_symlink(outside, directory / "link.dat", ec);
        if (ec) GTEST_SKIP() << "Symlink creation unavailable: " << ec.message();
        EXPECT_THROW((void)lib.loadAirfoil("link.dat", chord), std::runtime_error);
        EXPECT_EQ(readFile(outside), diamondDAT);
    }

    TEST_F(AirfoilLibTest, LoadRejectsDanglingSymlink) {
        std::error_code ec;
        fs::create_symlink(temp.path() / "missing.dat", directory / "link.dat", ec);
        if (ec) GTEST_SKIP() << "Symlink creation unavailable: " << ec.message();
        EXPECT_THROW((void)lib.loadAirfoil("link.dat", chord), std::runtime_error);
        EXPECT_TRUE(fs::is_symlink(directory / "link.dat"));
    }

    TEST_F(AirfoilLibTest, LoadWorksAfterReopeningLibrary) {
        putDAT("persisted.dat");
        const AirfoilLib reopened(directory);
        expectAirfoilEqual(reopened.loadAirfoil("persisted.dat", chord), makeDiamond());
    }

    // ============================================================
    // saveAirfoil
    // ============================================================

    TEST_F(AirfoilLibTest, SaveCreatesOnlyRequestedFileAndNoTemporaryArtifacts) {
        const auto foil = makeDiamond();
        ASSERT_NO_THROW(lib.saveAirfoil("custom.dat", foil));
        ASSERT_TRUE(fs::is_regular_file(directory / "custom.dat"));
        EXPECT_FALSE(fs::is_symlink(directory / "custom.dat"));
        expectOnlyEntries({directory / "custom.dat"});
        expectAirfoilEqual(lib.loadAirfoil("custom.dat", chord), foil);
    }

    TEST_F(AirfoilLibTest, SaveUsesFilenameNotAirfoilName) {
        const auto foil = makeDiamond("A completely different airfoil name");
        ASSERT_NO_THROW(lib.saveAirfoil("chosen.dat", foil));
        expectOnlyEntries({directory / "chosen.dat"});
        EXPECT_EQ(lib.loadAirfoil("chosen.dat", chord).getName(), foil.getName());
    }

    TEST_F(AirfoilLibTest, SaveCreatesAStandardDATWithOneLeadingEdge) {
        ASSERT_NO_THROW(lib.saveAirfoil("standard.dat", makeDiamond()));
        const auto exported = AirfoilIO::importDAT(directory / "standard.dat", chord);
        expectAirfoilEqual(exported, makeDiamond());
        // Independent format oracle: exactly one LE, and the two closed TE
        // endpoints are both present in the file.
        std::ifstream file(directory / "standard.dat");
        ASSERT_TRUE(file.is_open());
        std::string name;
        ASSERT_TRUE(static_cast<bool>(std::getline(file, name)));
        EXPECT_EQ(name, "Reference diamond");
        std::vector<Vector2> points;
        Vector2 point{};
        while (file >> point.x >> point.y) points.push_back(point);
        EXPECT_TRUE(file.eof());
        const std::vector<Vector2> expected{{1, 0}, {0.5, 0.06}, {0, 0}, {0.5, -0.06}, {1, 0}};
        EXPECT_EQ(points, expected);
    }

    TEST_F(AirfoilLibTest, SaveSupportsUppercaseMixedCaseAndUnicodeFilenames) {
        const auto foil = makeDiamond();
        const std::vector<fs::path> names{
            "UPPER.DAT", "mixed.DaT", "with spaces.dat",
            fs::path(u8"\u05db\u05e0\u05e3 \u7ffc.dat"), "version.1.2.dat"
        };
        std::vector<fs::path> expected;
        for (const auto& filename : names) {
            SCOPED_TRACE(filename);
            ASSERT_NO_THROW(lib.saveAirfoil(filename, foil));
            expectAirfoilEqual(lib.loadAirfoil(filename, chord), foil);
            expected.push_back(directory / filename);
        }
        expectOnlyEntries(expected);
    }

    TEST_F(AirfoilLibTest, SavePreservesFullDoublePrecision) {
        const Airfoil precise("High precision", chord,
            {{0, 0}, {0.12345678901234567, 0.05234567890123456}, {1, 0}},
            {{0, 0}, {0.6543210987654321, -0.02345678901234567}, {1, 0}});
        ASSERT_NO_THROW(lib.saveAirfoil("precise.dat", precise));
        expectAirfoilEqual(lib.loadAirfoil("precise.dat", chord), precise);
        expectOnlyEntries({directory / "precise.dat"});
    }

    TEST_F(AirfoilLibTest, SaveRejectsOverwriteAndPreservesExistingBytes) {
        putDAT("existing.dat");
        const auto before = readFile(directory / "existing.dat");
        EXPECT_THROW(lib.saveAirfoil("existing.dat", makeDiamond("Replacement", chord, 0.09)),
                     std::runtime_error);
        EXPECT_EQ(readFile(directory / "existing.dat"), before);
        expectOnlyEntries({directory / "existing.dat"});
    }

    TEST_F(AirfoilLibTest, SaveRejectsOverwriteOfEmptyFile) {
        writeFile(directory / "empty.dat", "");
        EXPECT_THROW(lib.saveAirfoil("empty.dat", makeDiamond()), std::runtime_error);
        EXPECT_EQ(fs::file_size(directory / "empty.dat"), 0u);
        expectOnlyEntries({directory / "empty.dat"});
    }

    TEST_F(AirfoilLibTest, SaveRejectsOverwriteOfCorruptedFile) {
        writeFile(directory / "corrupt.dat", "corrupted bytes");
        EXPECT_THROW(lib.saveAirfoil("corrupt.dat", makeDiamond()), std::runtime_error);
        EXPECT_EQ(readFile(directory / "corrupt.dat"), "corrupted bytes");
        expectOnlyEntries({directory / "corrupt.dat"});
    }

    TEST_F(AirfoilLibTest, SaveHonorsFilesystemCaseSensitivityForOverwrite) {
        putDAT("Case.dat");
        // NTFS is usually case-insensitive; POSIX is usually case-sensitive.
        // Detect behavior on this actual volume, don't infer it from the OS.
        if (!fs::exists(directory / "case.dat"))
            GTEST_SKIP() << "This volume treats differently cased names as distinct";
        EXPECT_THROW(lib.saveAirfoil("case.dat", makeDiamond("Replacement")), std::runtime_error);
        EXPECT_EQ(readFile(directory / "Case.dat"), diamondDAT);
        expectOnlyEntries({directory / "Case.dat"});
    }

    TEST_F(AirfoilLibTest, SaveRejectsDirectoryDestinationWithoutDeletingContents) {
        ASSERT_TRUE(fs::create_directory(directory / "folder.dat"));
        const auto sentinel = directory / "folder.dat" / "keep.txt";
        writeFile(sentinel, "do not delete");
        EXPECT_THROW(lib.saveAirfoil("folder.dat", makeDiamond()), std::runtime_error);
        EXPECT_EQ(readFile(sentinel), "do not delete");
        expectOnlyEntries({directory / "folder.dat"});
    }

    TEST_F(AirfoilLibTest, SaveRejectsExistingSymlinkAndPreservesTarget) {
        const auto outside = temp.path() / "outside.dat";
        writeFile(outside, diamondDAT);
        const auto link = directory / "alias.dat";
        std::error_code ec;
        fs::create_symlink(outside, link, ec);
        if (ec) GTEST_SKIP() << "Symlink creation unavailable: " << ec.message();
        EXPECT_THROW(lib.saveAirfoil("alias.dat", makeDiamond("Replacement")), std::runtime_error);
        EXPECT_TRUE(fs::is_symlink(link));
        EXPECT_EQ(readFile(outside), diamondDAT);
        expectOnlyEntries({link});
    }

    TEST_F(AirfoilLibTest, SaveDoesNotFollowDanglingSymlink) {
        const auto outside = temp.path() / "should-not-be-created.dat";
        const auto link = directory / "dangling.dat";
        std::error_code ec;
        fs::create_symlink(outside, link, ec);
        if (ec) GTEST_SKIP() << "Symlink creation unavailable: " << ec.message();
        EXPECT_THROW(lib.saveAirfoil("dangling.dat", makeDiamond()), std::runtime_error);
        EXPECT_TRUE(fs::is_symlink(link));
        EXPECT_FALSE(fs::exists(outside));
        expectOnlyEntries({link});
    }

    TEST_F(AirfoilLibTest, SaveCleansUpTemporaryDirectoryAfterExportFailure) {
        putDAT("unrelated.dat");
        for (const auto* name : {"   ", "\t\t", "two\nlines", "carriage\rreturn"}) {
            SCOPED_TRACE(name);
            const auto invalidForDAT = makeDiamond(name);
            EXPECT_THROW(lib.saveAirfoil("failed.dat", invalidForDAT), std::invalid_argument);
            EXPECT_FALSE(fs::exists(directory / "failed.dat"));
            expectOnlyEntries({directory / "unrelated.dat"});
            EXPECT_EQ(readFile(directory / "unrelated.dat"), diamondDAT);
        }

        // A failed attempt must not poison a later save under the same name.
        ASSERT_NO_THROW(lib.saveAirfoil("failed.dat", makeDiamond()));
        expectOnlyEntries({directory / "failed.dat", directory / "unrelated.dat"});
    }

    TEST_F(AirfoilLibTest, SaveDoesNotDeletePreexistingTemporaryLookingDirectories) {
        const auto old = directory / ".airfoil-tmp-existing";
        ASSERT_TRUE(fs::create_directory(old));
        const auto sentinel = old / "airfoil.dat";
        writeFile(sentinel, "another operation's file");

        ASSERT_NO_THROW(lib.saveAirfoil("new.dat", makeDiamond()));
        EXPECT_EQ(readFile(sentinel), "another operation's file");
        expectOnlyEntries({old, directory / "new.dat"});
        EXPECT_EQ(lib.listAirfoils(), (std::vector<fs::path>{directory / "new.dat"}));
    }

    TEST_F(AirfoilLibTest, SaveFailsIfLibraryDirectoryDisappears) {
        ASSERT_TRUE(fs::remove(directory));
        EXPECT_THROW(lib.saveAirfoil("missing.dat", makeDiamond()), std::runtime_error);
        EXPECT_FALSE(fs::exists(directory));
    }

    // ============================================================
    // removeAirfoil
    // ============================================================

    TEST_F(AirfoilLibTest, RemoveDeletesOnlySelectedAirfoil) {
        putDAT("first.dat");
        putDAT("second.dat");
        writeFile(directory / "notes.txt", "keep");
        ASSERT_NO_THROW(lib.removeAirfoil("first.dat"));
        EXPECT_FALSE(fs::exists(directory / "first.dat"));
        EXPECT_EQ(readFile(directory / "second.dat"), diamondDAT);
        EXPECT_EQ(readFile(directory / "notes.txt"), "keep");
        EXPECT_EQ(lib.listAirfoils(), (std::vector<fs::path>{directory / "second.dat"}));
    }

    TEST_F(AirfoilLibTest, RemoveRejectsMissingFile) {
        EXPECT_THROW(lib.removeAirfoil("missing.dat"), std::runtime_error);
        expectOnlyEntries({});
    }

    TEST_F(AirfoilLibTest, RemoveRejectsSecondDeletion) {
        putDAT("once.dat");
        ASSERT_NO_THROW(lib.removeAirfoil("once.dat"));
        EXPECT_THROW(lib.removeAirfoil("once.dat"), std::runtime_error);
        expectOnlyEntries({});
    }

    TEST_F(AirfoilLibTest, RemoveRejectsNonDATFileAndPreservesIt) {
        writeFile(directory / "notes.txt", "keep");
        EXPECT_THROW(lib.removeAirfoil("notes.txt"), std::invalid_argument);
        EXPECT_EQ(readFile(directory / "notes.txt"), "keep");
    }

    TEST_F(AirfoilLibTest, RemoveRejectsEmptyDirectoryDisguisedAsDAT) {
        ASSERT_TRUE(fs::create_directory(directory / "empty.dat"));
        EXPECT_THROW(lib.removeAirfoil("empty.dat"), std::runtime_error);
        EXPECT_TRUE(fs::is_directory(directory / "empty.dat"));
    }

    TEST_F(AirfoilLibTest, RemoveRejectsNonEmptyDirectoryDisguisedAsDAT) {
        ASSERT_TRUE(fs::create_directory(directory / "folder.dat"));
        const auto sentinel = directory / "folder.dat" / "keep.txt";
        writeFile(sentinel, "keep");
        EXPECT_THROW(lib.removeAirfoil("folder.dat"), std::runtime_error);
        EXPECT_EQ(readFile(sentinel), "keep");
    }

    TEST_F(AirfoilLibTest, RemoveCanDeleteEmptyOrMalformedDATFiles) {
        writeFile(directory / "empty.dat", "");
        writeFile(directory / "corrupt.dat", "broken");
        ASSERT_NO_THROW(lib.removeAirfoil("empty.dat"));
        ASSERT_NO_THROW(lib.removeAirfoil("corrupt.dat"));
        expectOnlyEntries({});
    }

    TEST_F(AirfoilLibTest, RemoveRejectsFileSymlinkAndPreservesTarget) {
        const auto outside = temp.path() / "outside.dat";
        writeFile(outside, diamondDAT);
        const auto link = directory / "alias.dat";
        std::error_code ec;
        fs::create_symlink(outside, link, ec);
        if (ec) GTEST_SKIP() << "Symlink creation unavailable: " << ec.message();
        EXPECT_THROW(lib.removeAirfoil("alias.dat"), std::runtime_error);
        EXPECT_TRUE(fs::is_symlink(link));
        EXPECT_EQ(readFile(outside), diamondDAT);
    }

    TEST_F(AirfoilLibTest, RemoveRejectsDanglingSymlink) {
        const auto link = directory / "dangling.dat";
        std::error_code ec;
        fs::create_symlink(temp.path() / "missing.dat", link, ec);
        if (ec) GTEST_SKIP() << "Symlink creation unavailable: " << ec.message();
        EXPECT_THROW(lib.removeAirfoil("dangling.dat"), std::runtime_error);
        EXPECT_TRUE(fs::is_symlink(link));
    }

    TEST_F(AirfoilLibTest, RemoveRejectsDirectorySymlinkAndPreservesTarget) {
        const auto outside = temp.path() / "external";
        ASSERT_TRUE(fs::create_directory(outside));
        writeFile(outside / "sentinel.txt", "keep");
        const auto link = directory / "alias.dat";
        std::error_code ec;
        fs::create_directory_symlink(outside, link, ec);
        if (ec) GTEST_SKIP() << "Directory symlink creation unavailable: " << ec.message();
        EXPECT_THROW(lib.removeAirfoil("alias.dat"), std::runtime_error);
        EXPECT_TRUE(fs::is_symlink(link));
        EXPECT_EQ(readFile(outside / "sentinel.txt"), "keep");
    }

    TEST_F(AirfoilLibTest, RemoveThenSaveSameFilename) {
        ASSERT_NO_THROW(lib.saveAirfoil("reusable.dat", makeDiamond()));
        ASSERT_NO_THROW(lib.removeAirfoil("reusable.dat"));
        const auto replacement = makeDiamond("Replacement", chord, 0.09);
        ASSERT_NO_THROW(lib.saveAirfoil("reusable.dat", replacement));
        expectAirfoilEqual(lib.loadAirfoil("reusable.dat", chord), replacement);
        expectOnlyEntries({directory / "reusable.dat"});
    }

    // ============================================================
    // Integration and concurrent save regression tests
    // ============================================================

    TEST_F(AirfoilLibTest, RoundTripGeneratedNACAClosedAndOpenTrailingEdges) {
        for (const std::string designation : {"0012", "2412", "4415"}) {
            for (bool closed : {true, false}) {
                SCOPED_TRACE(designation);
                SCOPED_TRACE(closed);
                const auto foil = NACA4::generate(designation, chord, 101, closed);
                const auto filename = designation + (closed ? "-closed.dat" : "-open.dat");
                ASSERT_NO_THROW(lib.saveAirfoil(filename, foil));
                const AirfoilLib reopened(directory);
                expectAirfoilEqual(reopened.loadAirfoil(filename, chord), foil);
                ASSERT_NO_THROW(reopened.removeAirfoil(filename));
                expectOnlyEntries({});
            }
        }
    }

    TEST_F(AirfoilLibTest, RoundTripNearLeadingEdgePreservesDistinctVertex) {
        const Airfoil foil("Near leading edge", chord,
            {{0, 0}, {1e-10, 1e-10}, {0.5, 0.06}, {1, 0}},
            {{0, 0}, {0.5, -0.06}, {1, 0}});
        ASSERT_NO_THROW(lib.saveAirfoil("near-le.dat", foil));
        expectAirfoilEqual(lib.loadAirfoil("near-le.dat", chord), foil);
    }

    TEST_F(AirfoilLibTest, AlternativeLibraryInstancesSeeSameOnDiskChanges) {
        const AirfoilLib second(directory);
        ASSERT_NO_THROW(lib.saveAirfoil("shared.dat", makeDiamond()));
        EXPECT_EQ(second.listAirfoils(), (std::vector<fs::path>{directory / "shared.dat"}));
        expectAirfoilEqual(second.loadAirfoil("shared.dat", chord), makeDiamond());
        ASSERT_NO_THROW(second.removeAirfoil("shared.dat"));
        EXPECT_TRUE(lib.listAirfoils().empty());
    }

    TEST_F(AirfoilLibTest, SeparateLibrariesDoNotInterfere) {
        const auto otherDirectory = temp.path() / "other";
        const AirfoilLib second(otherDirectory);
        const auto first = makeDiamond("First");
        const auto other = makeDiamond("Second", chord, 0.08);
        ASSERT_NO_THROW(lib.saveAirfoil("same.dat", first));
        ASSERT_NO_THROW(second.saveAirfoil("same.dat", other));
        expectAirfoilEqual(lib.loadAirfoil("same.dat", chord), first);
        expectAirfoilEqual(second.loadAirfoil("same.dat", chord), other);
        ASSERT_NO_THROW(lib.removeAirfoil("same.dat"));
        expectAirfoilEqual(second.loadAirfoil("same.dat", chord), other);
        expectOnlyEntries({});
    }

    TEST_F(AirfoilLibTest, ConcurrentDistinctSavesAllSucceedWithoutTemporaryResidue) {
        constexpr int count = 12;
        std::promise<void> start;
        const auto gate = start.get_future().share();
        std::vector<std::future<void>> results;
        results.reserve(count);

        // A shared start gate increases contention. Always open it if thread
        // launch fails so async future destruction cannot deadlock.
        try {
            for (int i = 0; i < count; ++i) {
                results.push_back(std::async(std::launch::async, [&, gate, i] {
                    gate.wait();
                    const auto suffix = std::to_string(i);
                    const auto foil = makeDiamond("Concurrent " + suffix, chord, 0.05 + i * 0.001);
                    lib.saveAirfoil("foil-" + suffix + ".dat", foil);
                }));
            }
        } catch (...) {
            start.set_value();
            throw;
        }

        start.set_value();
        for (int i = 0; i < count; ++i) {
            SCOPED_TRACE(i);
            EXPECT_NO_THROW(results[i].get());
        }

        std::vector<fs::path> expected;
        for (int i = 0; i < count; ++i) {
            const auto suffix = std::to_string(i);
            const auto filename = "foil-" + suffix + ".dat";
            expected.push_back(directory / filename);
            expectAirfoilEqual(lib.loadAirfoil(filename, chord),
                               makeDiamond("Concurrent " + suffix, chord, 0.05 + i * 0.001));
        }
        expectOnlyEntries(expected);
    }

    TEST_F(AirfoilLibTest, ConcurrentSameFilenameAllowsExactlyOneCompleteSave) {
        constexpr int count = 12;
        std::promise<void> start;
        const auto gate = start.get_future().share();
        std::vector<std::future<bool>> results;
        results.reserve(count);

        try {
            for (int i = 0; i < count; ++i) {
                results.push_back(std::async(std::launch::async, [&, gate, i] {
                    gate.wait();
                    const auto foil = makeDiamond("Candidate " + std::to_string(i),
                                                  chord, 0.05 + i * 0.001);
                    try {
                        lib.saveAirfoil("contended.dat", foil);
                        return true;
                    } catch (const std::runtime_error&) {
                        return false;
                    }
                }));
            }
        } catch (...) {
            start.set_value();
            throw;
        }

        start.set_value();

        int successes = 0;
        int winner = -1;
        for (int i = 0; i < count; ++i) {
            if (results[i].get()) {
                ++successes;
                winner = i;
            }
        }

        // A successful writer must leave one complete profile, not merely
        // a file with the expected name. Verify the winning candidate's data.
        ASSERT_EQ(successes, 1) << "Exactly one writer must win; overwriting is forbidden";
        expectAirfoilEqual(lib.loadAirfoil("contended.dat", chord),
                           makeDiamond("Candidate " + std::to_string(winner),
                                       chord, 0.05 + winner * 0.001));
        expectOnlyEntries({directory / "contended.dat"});
    }
}
