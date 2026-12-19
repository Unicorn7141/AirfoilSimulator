///
/// Created by Harel on 19/12/2026.
///

/// Unit tests for io::AirfoilIO: Selig import/export against independent fixtures,
/// strict row parsing, LE detection rules, locale independence, exact double round
/// trips, and error paths. Each test runs in its own exclusive temporary directory.

#include <gtest/gtest.h>

#include "core/io/airfoilio.h"
#include "core/geometry/naca4.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace {
    namespace fs = std::filesystem;
    using airfoil::geometry::Airfoil;
    using airfoil::geometry::NACA4;
    using airfoil::io::AirfoilIO;
    using airfoil::math::Vector2;

    constexpr double chord = 0.2;

    /// Independent reference: a diamond with diagonals 1.0 and 0.12.
    /// File order is upper TE -> LE -> lower TE.
    constexpr std::string_view diamondDAT =
        "Reference diamond\n"
        "1 0\n"
        "0.5 0.06\n"
        "0 0\n"
        "0.5 -0.06\n"
        "1 0\n";

    Airfoil makeDiamond() {
        return Airfoil(
            "Reference diamond", chord,
            {{0, 0}, {0.5, 0.06}, {1, 0}},
            {{0, 0}, {0.5, -0.06}, {1, 0}}
        );
    }

    void expectPointsEqual(const std::vector<Vector2>& actual,
                           const std::vector<Vector2>& expected) {
        ASSERT_EQ(actual.size(), expected.size());

        for (std::size_t i = 0; i < expected.size(); ++i) {
            SCOPED_TRACE(i);
            /// Exact equality: the DAT representation must round-trip doubles.
            EXPECT_EQ(actual[i].x, expected[i].x);
            EXPECT_EQ(actual[i].y, expected[i].y);
        }
    }

    void expectAirfoilsEqual(const Airfoil& actual, const Airfoil& expected) {
        EXPECT_EQ(actual.getName(), expected.getName());
        EXPECT_EQ(actual.getChordLength(), expected.getChordLength());
        EXPECT_EQ(actual.getPointCount(), expected.getPointCount());

        expectPointsEqual(actual.getUpperSurface(), expected.getUpperSurface());
        expectPointsEqual(actual.getLowerSurface(), expected.getLowerSurface());

        EXPECT_DOUBLE_EQ(actual.getLeadingEdge().x, expected.getLeadingEdge().x);
        EXPECT_DOUBLE_EQ(actual.getLeadingEdge().y, expected.getLeadingEdge().y);
        EXPECT_DOUBLE_EQ(actual.getTrailingEdge().x, expected.getTrailingEdge().x);
        EXPECT_DOUBLE_EQ(actual.getTrailingEdge().y, expected.getTrailingEdge().y);
        EXPECT_DOUBLE_EQ(actual.getArea(), expected.getArea());
        EXPECT_DOUBLE_EQ(actual.getPerimeter(), expected.getPerimeter());
        EXPECT_DOUBLE_EQ(actual.getMaxThickness(), expected.getMaxThickness());
        EXPECT_DOUBLE_EQ(actual.getMaxCamber(), expected.getMaxCamber());

        for (double x : {0.0, 0.001, 0.05, 0.15, 0.25, 0.4, 0.5, 0.75, 0.95, 1.0}) {
            SCOPED_TRACE(x);
            EXPECT_DOUBLE_EQ(actual.getThicknessAt(x), expected.getThicknessAt(x));
            EXPECT_DOUBLE_EQ(actual.getCamberAt(x), expected.getCamberAt(x));
        }
    }

    /// Force a decimal comma without depending on an installed system locale.
    class CommaDecimalPoint final : public std::numpunct<char> {
    protected:
        char do_decimal_point() const override { return ','; }
    };

    /// Changing the global C++ locale is scoped to the one locale test.
    /// It is restored even when a GoogleTest assertion returns early.
    class ScopedCommaLocale {
        std::locale original;

    public:
        ScopedCommaLocale()
            : original(std::locale::global(
                  std::locale(std::locale::classic(), new CommaDecimalPoint))) {}

        ~ScopedCommaLocale() { std::locale::global(original); }

        ScopedCommaLocale(const ScopedCommaLocale&) = delete;
        ScopedCommaLocale& operator=(const ScopedCommaLocale&) = delete;
    };

    class AirfoilIOTest : public ::testing::Test {
    protected:
        fs::path directory;

        void SetUp() override {
            /// Exclusively create a new directory. Never reuse or remove a
            /// pre-existing directory, even when tests execute in parallel.
            static std::atomic<unsigned long long> sequence{0};
            const auto base = fs::temp_directory_path();
            const auto ticks = std::chrono::high_resolution_clock::now()
                                   .time_since_epoch().count();

            for (int attempt = 0; attempt < 64; ++attempt) {
                const auto candidate = base /
                    ("airfoil-io-test-" + std::to_string(ticks) + "-" +
                     std::to_string(sequence.fetch_add(1)));

                std::error_code error;
                if (fs::create_directory(candidate, error)) {
                    directory = candidate;
                    return;
                }

                /// On a collision, retry without touching the existing path.
                if (error && error != std::errc::file_exists)
                    FAIL() << "Cannot create test directory: " << error.message();
            }
            FAIL() << "Could not create a unique temporary test directory";
        }

        void TearDown() override {
            if (!directory.empty()) {
                std::error_code error;
                fs::remove_all(directory, error);
                EXPECT_FALSE(error) << "Temporary directory cleanup: " << error.message();
            }
        }

        fs::path writeText(std::string_view contents,
                           const fs::path& filename = "input.dat") const {
            const auto path = directory / filename;
            /// Binary mode keeps deliberately supplied CRLF and EOF fixtures exact.
            std::ofstream file(path, std::ios::binary | std::ios::trunc);
            if (!file.is_open())
                throw std::runtime_error("Test fixture: cannot create input file");
            file.write(contents.data(), static_cast<std::streamsize>(contents.size()));
            file.close();
            if (!file)
                throw std::runtime_error("Test fixture: cannot write input file");
            return path;
        }

        std::string readText(const fs::path& path) const {
            /// Text mode normalizes Windows line endings for text assertions.
            std::ifstream file(path);
            if (!file.is_open())
                throw std::runtime_error("Test fixture: cannot read output file");
            std::string result{std::istreambuf_iterator<char>(file),
                               std::istreambuf_iterator<char>()};
            if (file.bad())
                throw std::runtime_error("Test fixture: output read failed");
            return result;
        }

        /// Independently verify exported ordering without using importDAT().
        void expectDATContents(const fs::path& path, std::string_view expectedName,
                               const std::vector<Vector2>& expectedPoints) const {
            std::ifstream file(path);
            ASSERT_TRUE(file.is_open());
            file.imbue(std::locale::classic());

            std::string line;
            ASSERT_TRUE(static_cast<bool>(std::getline(file, line)));
            EXPECT_EQ(line, expectedName);

            for (std::size_t i = 0; i < expectedPoints.size(); ++i) {
                SCOPED_TRACE(i);
                ASSERT_TRUE(static_cast<bool>(std::getline(file, line)));
                /// Check each row separately, not merely the token count.
                std::istringstream row(line);
                row.imbue(std::locale::classic());
                Vector2 point;
                ASSERT_TRUE(static_cast<bool>(row >> point.x >> point.y));
                row >> std::ws;
                EXPECT_TRUE(row.eof());
                EXPECT_EQ(point.x, expectedPoints[i].x);
                EXPECT_EQ(point.y, expectedPoints[i].y);
            }
            EXPECT_FALSE(static_cast<bool>(std::getline(file, line)))
                << "Unexpected additional coordinate/header";
            EXPECT_TRUE(file.eof());
            EXPECT_FALSE(file.bad());
        }
    };

    /// ============================================================
    /// Import: valid independent fixtures
    /// ============================================================

    TEST_F(AirfoilIOTest, ImportIndependentClosedDiamond) {
        const auto result = AirfoilIO::importDAT(writeText(diamondDAT), chord);
        expectAirfoilsEqual(result, makeDiamond());
        EXPECT_NEAR(result.getMaxThickness(), 0.024, 1e-14);
        EXPECT_NEAR(result.getMaxCamber(), 0.0, 1e-14);
        EXPECT_NEAR(result.getArea(), 0.06 * chord * chord, 1e-14);
        EXPECT_NEAR(result.getPerimeter(), 4.0 * std::hypot(0.5, 0.06) * chord, 1e-14);
    }

    TEST_F(AirfoilIOTest, ImportUnequalSurfaceCountsAndAsymmetricCoordinates) {
        const auto path = writeText(
            "Asymmetric\n1 0\n0.8 0.04\n0.3 0.07\n0 0\n0.6 -0.03\n1 0\n");
        const auto result = AirfoilIO::importDAT(path, chord);

        expectPointsEqual(result.getUpperSurface(),
                          {{0, 0}, {0.3, 0.07}, {0.8, 0.04}, {1, 0}});
        expectPointsEqual(result.getLowerSurface(),
                          {{0, 0}, {0.6, -0.03}, {1, 0}});
        EXPECT_EQ(result.getPointCount(), 7u);
    }

    TEST_F(AirfoilIOTest, ImportOpenTrailingEdge) {
        const auto path = writeText(
            "Open TE\n1 0.01\n0.5 0.06\n0 0\n0.5 -0.06\n1 -0.01\n");
        const auto result = AirfoilIO::importDAT(path, chord);
        EXPECT_EQ(result.getUpperSurface().back().y, 0.01);
        EXPECT_EQ(result.getLowerSurface().back().y, -0.01);
        EXPECT_EQ(result.getTrailingEdge().x, 1.0);
        EXPECT_NEAR(result.getThicknessAt(1.0), 0.02 * chord, 1e-14);
    }

    TEST_F(AirfoilIOTest, ImportTiltedOpenTrailingEdge) {
        const auto path = writeText(
            "Tilted TE\n1.001 0.01\n0.5 0.06\n0 0\n0.5 -0.06\n0.999 -0.01\n");
        const auto result = AirfoilIO::importDAT(path, chord);
        EXPECT_EQ(result.getUpperSurface().back().x, 1.001);
        EXPECT_EQ(result.getLowerSurface().back().x, 0.999);
        EXPECT_NEAR(result.getTrailingEdge().x, 1.0, 1e-14);
        EXPECT_NEAR(result.getTrailingEdge().y, 0.0, 1e-14);
    }

    TEST_F(AirfoilIOTest, ImportMinimalValidOpenTriangle) {
        const auto path = writeText("Triangle\n1 0.02\n0 0\n1 -0.02\n");
        const auto result = AirfoilIO::importDAT(path, chord);
        EXPECT_EQ(result.getUpperSurface().size(), 2u);
        EXPECT_EQ(result.getLowerSurface().size(), 2u);
        EXPECT_EQ(result.getPointCount(), 4u);
        EXPECT_NEAR(result.getArea(), 0.02 * chord * chord, 1e-14);
    }

    TEST_F(AirfoilIOTest, ImportTrimsNameAndAcceptsBlankLinesTabsAndCRLF) {
        const auto path = writeText(
            " \tReference diamond \t\r\n"
            "\r\n  1\t0  \r\n\t\r\n"
            "0.5 0.06\r\n 0 0\r\n"
            "\r\n0.5 -0.06  \r\n1 0\r\n\t\r\n");
        expectAirfoilsEqual(AirfoilIO::importDAT(path, chord), makeDiamond());
    }

    TEST_F(AirfoilIOTest, ImportAcceptsScientificNotationAndSignedNumbers) {
        const auto path = writeText(
            "Reference diamond\n+1e0 +0.0e0\n5e-1 +6E-2\n"
            "-0.0 +0\n.5 -6e-2\n1. 0e0\n");
        expectAirfoilsEqual(AirfoilIO::importDAT(path, chord), makeDiamond());
    }

    TEST_F(AirfoilIOTest, ImportAcceptsFinalRowWithoutNewline) {
        const std::string contents(diamondDAT.substr(0, diamondDAT.size() - 1));
        expectAirfoilsEqual(AirfoilIO::importDAT(writeText(contents), chord), makeDiamond());
    }

    TEST_F(AirfoilIOTest, ImportSnapsNearLeadingEdgeToExactOrigin) {
        const auto path = writeText(
            "Near origin\n1 0\n0.5 0.06\n3e-10 -4e-10\n0.5 -0.06\n1 0\n");
        const auto foil = AirfoilIO::importDAT(path, chord);
        EXPECT_EQ(foil.getUpperSurface().front().x, 0.0);
        EXPECT_EQ(foil.getUpperSurface().front().y, 0.0);
        EXPECT_EQ(foil.getLowerSurface().front().x, 0.0);
        EXPECT_EQ(foil.getLowerSurface().front().y, 0.0);
    }

    TEST_F(AirfoilIOTest, ImportDoesNotMistakeNegativeXForNominalLeadingEdge) {
        const auto path = writeText(
            "Negative nose\n1 0\n0.5 0.06\n-0.001 0.005\n"
            "0 0\n0.5 -0.06\n1 0\n");
        const auto foil = AirfoilIO::importDAT(path, chord);
        ASSERT_EQ(foil.getUpperSurface().size(), 4u);
        EXPECT_EQ(foil.getUpperSurface()[1].x, -0.001);
        EXPECT_EQ(foil.getLeadingEdge().x, 0.0);
        EXPECT_EQ(foil.getLeadingEdge().y, 0.0);
    }

    TEST_F(AirfoilIOTest, ImportChordIsIndependentOfNormalizedCoordinates) {
        const auto path = writeText(diamondDAT);
        const auto small = AirfoilIO::importDAT(path, 0.1);
        const auto large = AirfoilIO::importDAT(path, 2.0);

        expectPointsEqual(large.getUpperSurface(), small.getUpperSurface());
        expectPointsEqual(large.getLowerSurface(), small.getLowerSurface());
        EXPECT_EQ(large.getChordLength(), 2.0);
        EXPECT_NEAR(large.getArea(), small.getArea() * 400.0, 1e-12);
        EXPECT_NEAR(large.getPerimeter(), small.getPerimeter() * 20.0, 1e-12);
        EXPECT_NEAR(large.getMaxThickness(), small.getMaxThickness() * 20.0, 1e-12);
    }

    /// ============================================================
    /// Import: validation, malformed data, and unsupported geometry
    /// ============================================================

    TEST_F(AirfoilIOTest, ImportRejectsNonPositiveChord) {
        const auto path = writeText(diamondDAT);
        for (double invalid : {0.0, -0.0, -0.1, -100.0}) {
            SCOPED_TRACE(invalid);
            EXPECT_THROW((void)AirfoilIO::importDAT(path, invalid), std::invalid_argument);
        }
    }

    TEST_F(AirfoilIOTest, ImportRejectsNonFiniteChord) {
        const auto path = writeText(diamondDAT);
        for (double invalid : {std::numeric_limits<double>::infinity(),
                               -std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::quiet_NaN()}) {
            SCOPED_TRACE(invalid);
            EXPECT_THROW((void)AirfoilIO::importDAT(path, invalid), std::invalid_argument);
        }
    }

    TEST_F(AirfoilIOTest, ImportRejectsEmptyPath) {
        EXPECT_THROW((void)AirfoilIO::importDAT(fs::path{}, chord), std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsNonexistentFile) {
        EXPECT_THROW((void)AirfoilIO::importDAT(directory / "missing.dat", chord),
                     std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsDirectory) {
        EXPECT_THROW((void)AirfoilIO::importDAT(directory, chord), std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsEmptyFile) {
        EXPECT_THROW((void)AirfoilIO::importDAT(writeText(""), chord), std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsBlankName) {
        EXPECT_THROW((void)AirfoilIO::importDAT(
            writeText("\n1 0\n0.5 0.06\n0 0\n0.5 -0.06\n1 0\n"), chord),
            std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsWhitespaceOnlyName) {
        EXPECT_THROW((void)AirfoilIO::importDAT(
            writeText(" \t \r\n1 0\n0.5 0.06\n0 0\n0.5 -0.06\n1 0\n"), chord),
            std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsNameOnlyAndInsufficientCoordinates) {
        for (const char* contents : {"Only a name", "Name\n1 0\n",
                                      "Name\n1 0\n0 0\n"}) {
            SCOPED_TRACE(contents);
            EXPECT_THROW((void)AirfoilIO::importDAT(writeText(contents), chord),
                         std::runtime_error);
        }
    }

    TEST_F(AirfoilIOTest, ImportRejectsMissingCoordinateValues) {
        const auto path = writeText("Name\n1 0\n0.5\n0 0\n0.5 -0.06\n1 0\n");
        EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsNonNumericCoordinates) {
        for (const char* malformed : {"abc 0.06", "0.5 abc", "x y"}) {
            SCOPED_TRACE(malformed);
            const auto path = writeText(std::string("Name\n1 0\n") + malformed +
                                        "\n0 0\n0.5 -0.06\n1 0\n");
            EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::runtime_error);
        }
    }

    TEST_F(AirfoilIOTest, ImportRejectsNonFiniteCoordinatesAndOverflow) {
        for (const char* malformed : {"nan 0.06", "0.5 NaN", "inf 0.06",
                                      "0.5 -inf", "1e999 0.06", "0.5 1e999"}) {
            SCOPED_TRACE(malformed);
            const auto path = writeText(std::string("Name\n1 0\n") + malformed +
                                        "\n0 0\n0.5 -0.06\n1 0\n");
            EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::runtime_error);
        }
    }

    TEST_F(AirfoilIOTest, ImportRejectsThirdColumnAndTrailingGarbage) {
        for (const char* malformed : {"0.5 0.06 0.1", "0.5 0.06extra",
                                      "0.5 0.06 # unsupported comment"}) {
            SCOPED_TRACE(malformed);
            const auto path = writeText(std::string("Name\n1 0\n") + malformed +
                                        "\n0 0\n0.5 -0.06\n1 0\n");
            EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::runtime_error);
        }
    }

    TEST_F(AirfoilIOTest, ImportRejectsCommaSeparatedOrDecimalCommaValues) {
        for (const char* malformed : {"0.5,0.06", "0,5 0,06"}) {
            SCOPED_TRACE(malformed);
            const auto path = writeText(std::string("Name\n1 0\n") + malformed +
                                        "\n0 0\n0.5 -0.06\n1 0\n");
            EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::runtime_error);
        }
    }

    TEST_F(AirfoilIOTest, ImportRejectsMalformedLastRowRatherThanPartialImport) {
        const auto path = writeText(std::string(diamondDAT) + "garbage");
        EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsMissingNominalLeadingEdge) {
        const auto path = writeText("Name\n1 0\n0.5 0.06\n0.001 0\n0.5 -0.06\n1 0\n");
        EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsLeadingEdgeAtFirstRow) {
        const auto path = writeText("Name\n0 0\n0.5 -0.06\n1 0\n");
        EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsLeadingEdgeAtLastRow) {
        const auto path = writeText("Name\n1 0\n0.5 0.06\n0 0\n");
        EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsDuplicateExactLeadingEdge) {
        const auto path = writeText("Name\n1 0\n0.5 0.06\n0 0\n0 0\n0.5 -0.06\n1 0\n");
        EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsAmbiguousNearLeadingEdgeWithoutExactOrigin) {
        const auto path = writeText(
            "Name\n1 0\n0.5 0.06\n3e-10 4e-10\n4e-10 -3e-10\n0.5 -0.06\n1 0\n");
        EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsLeadingEdgeOutsideTolerance) {
        const auto path = writeText("Name\n1 0\n0.5 0.06\n2e-9 0\n0.5 -0.06\n1 0\n");
        EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::runtime_error);
    }

    TEST_F(AirfoilIOTest, ImportRejectsWrongTrailingEdgeMidpoint) {
        const auto path = writeText("Name\n0.9 0\n0.5 0.06\n0 0\n0.5 -0.06\n0.9 0\n");
        EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::invalid_argument);
    }

    TEST_F(AirfoilIOTest, ImportRejectsConsecutiveDuplicateSurfacePoints) {
        const auto path = writeText(
            "Name\n1 0\n0.5 0.06\n0.5 0.06\n0 0\n0.5 -0.06\n1 0\n");
        EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::invalid_argument);
    }

    TEST_F(AirfoilIOTest, ImportRejectsZeroAreaClosedProfile) {
        const auto path = writeText("Name\n1 0\n0 0\n1 0\n");
        EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::invalid_argument);
    }

    TEST_F(AirfoilIOTest, ImportRejectsSelfIntersectingProfile) {
        const auto path = writeText(
            "Crossing\n1 0\n0.8 -0.07\n0.2 0.07\n0 0\n"
            "0.2 -0.07\n0.8 0.07\n1 0\n");
        EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::invalid_argument);
    }

    TEST_F(AirfoilIOTest, ImportRejectsReversedSurfaceOrder) {
        const auto path = writeText(
            "Reversed\n1 0\n0.5 -0.06\n0 0\n0.5 0.06\n1 0\n");
        EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::invalid_argument);
    }

    /// ============================================================
    /// Export: independent file contents, precision and errors
    /// ============================================================

    TEST_F(AirfoilIOTest, ExportCreatesFileAndWritesExactSeligPointOrder) {
        const auto path = directory / "new file.dat";
        ASSERT_FALSE(fs::exists(path));
        AirfoilIO::exportDAT(path, makeDiamond());

        ASSERT_TRUE(fs::is_regular_file(path));
        expectDATContents(path, "Reference diamond",
                          {{1, 0}, {0.5, 0.06}, {0, 0}, {0.5, -0.06}, {1, 0}});
        const auto content = readText(path);
        ASSERT_FALSE(content.empty());
        EXPECT_EQ(content.back(), '\n');
    }

    TEST_F(AirfoilIOTest, ExportHandlesUnequalSurfaceCounts) {
        const Airfoil foil("Unequal", chord,
            {{0, 0}, {0.3, 0.07}, {0.8, 0.04}, {1, 0}},
            {{0, 0}, {0.6, -0.03}, {1, 0}});
        const auto path = directory / "unequal.dat";
        AirfoilIO::exportDAT(path, foil);

        expectDATContents(path, "Unequal",
            {{1, 0}, {0.8, 0.04}, {0.3, 0.07}, {0, 0}, {0.6, -0.03}, {1, 0}});
    }

    TEST_F(AirfoilIOTest, ExportPreservesBothOpenTrailingEdgePoints) {
        const Airfoil foil("Open TE", chord,
            {{0, 0}, {0.5, 0.06}, {1.001, 0.01}},
            {{0, 0}, {0.5, -0.06}, {0.999, -0.01}});
        const auto path = directory / "open.dat";
        AirfoilIO::exportDAT(path, foil);

        expectDATContents(path, "Open TE",
            {{1.001, 0.01}, {0.5, 0.06}, {0, 0}, {0.5, -0.06}, {0.999, -0.01}});
    }

    TEST_F(AirfoilIOTest, ExportPreservesEverySignificantDigitOfDouble) {
        /// These are adjacent representable doubles. Fifteen digits would
        /// incorrectly round both coordinates to their simpler neighbours.
        const double x = std::nextafter(0.5, 1.0);
        const double y = std::nextafter(0.0625, 1.0);
        const Airfoil foil("Precision", chord,
            {{0, 0}, {x, y}, {1, 0}},
            {{0, 0}, {0.5, -0.06}, {1, 0}});

        const auto path = directory / "precision.dat";
        AirfoilIO::exportDAT(path, foil);
        expectDATContents(path, "Precision",
                          {{1, 0}, {x, y}, {0, 0}, {0.5, -0.06}, {1, 0}});
        expectAirfoilsEqual(AirfoilIO::importDAT(path, chord), foil);
    }

    TEST_F(AirfoilIOTest, ExportDoesNotScaleCoordinatesByPhysicalChord) {
        auto small = makeDiamond();
        auto large = makeDiamond();
        small.setChordLength(0.1);
        large.setChordLength(2.0);

        const auto a = directory / "small.dat";
        const auto b = directory / "large.dat";
        AirfoilIO::exportDAT(a, small);
        AirfoilIO::exportDAT(b, large);
        EXPECT_EQ(readText(a), readText(b));
    }

    TEST_F(AirfoilIOTest, ExportOverwritesExistingFileWithoutTrailingOldContent) {
        const auto path = writeText(std::string(10000, 'X'), "existing.dat");
        AirfoilIO::exportDAT(path, makeDiamond());
        expectDATContents(path, "Reference diamond",
                          {{1, 0}, {0.5, 0.06}, {0, 0}, {0.5, -0.06}, {1, 0}});
        EXPECT_LT(fs::file_size(path), 10000u);
    }

    TEST_F(AirfoilIOTest, ExportRejectsEmptyPath) {
        EXPECT_THROW(AirfoilIO::exportDAT(fs::path{}, makeDiamond()), std::invalid_argument);
    }

    TEST_F(AirfoilIOTest, ExportRejectsDirectory) {
        EXPECT_THROW(AirfoilIO::exportDAT(directory, makeDiamond()), std::runtime_error);
        EXPECT_TRUE(fs::is_directory(directory));
    }

    TEST_F(AirfoilIOTest, ExportRejectsNonexistentParentWithoutCreatingIt) {
        const auto missingParent = directory / "not-created";
        EXPECT_THROW(AirfoilIO::exportDAT(missingParent / "output.dat", makeDiamond()),
                     std::runtime_error);
        EXPECT_FALSE(fs::exists(missingParent));
    }

    TEST_F(AirfoilIOTest, ExportRejectsWhitespaceOnlyNameBeforeCreatingFile) {
        auto foil = makeDiamond();
        foil.setName(" \t ");
        const auto path = directory / "invalid.dat";
        EXPECT_THROW(AirfoilIO::exportDAT(path, foil), std::invalid_argument);
        EXPECT_FALSE(fs::exists(path));
    }

    TEST_F(AirfoilIOTest, ExportRejectsNewlinesInNameBeforeOverwritingExistingFile) {
        constexpr std::string_view original = "DO NOT OVERWRITE";
        const auto path = writeText(original);
        auto foil = makeDiamond();
        for (const char* name : {"NACA\n2412", "NACA\r2412", "NACA\r\n2412"}) {
            SCOPED_TRACE(name);
            foil.setName(name);
            EXPECT_THROW(AirfoilIO::exportDAT(path, foil), std::invalid_argument);
            EXPECT_EQ(readText(path), original);
        }
    }

    TEST_F(AirfoilIOTest, ExportAndImportUseDecimalPointEvenInCommaLocale) {
        const ScopedCommaLocale locale;
        const auto path = directory / "locale.dat";
        const auto foil = makeDiamond();
        AirfoilIO::exportDAT(path, foil);
        EXPECT_EQ(readText(path).find(','), std::string::npos);
        expectAirfoilsEqual(AirfoilIO::importDAT(path, chord), foil);
        expectAirfoilsEqual(AirfoilIO::importDAT(writeText(diamondDAT), chord), foil);
    }

    /// ============================================================
    /// Round trips: exact coordinate preservation and geometry
    /// ============================================================

    TEST_F(AirfoilIOTest, RoundTripSymmetricClosed0012) {
        const auto original = NACA4::generate("0012", 0.15, 150, true);
        const auto path = directory / "0012-closed.dat";
        AirfoilIO::exportDAT(path, original);
        expectAirfoilsEqual(AirfoilIO::importDAT(path, original.getChordLength()), original);
    }

    TEST_F(AirfoilIOTest, RoundTripSymmetricOpen0012) {
        const auto original = NACA4::generate("0012", 0.15, 150, false);
        const auto path = directory / "0012-open.dat";
        AirfoilIO::exportDAT(path, original);
        expectAirfoilsEqual(AirfoilIO::importDAT(path, original.getChordLength()), original);
    }

    TEST_F(AirfoilIOTest, RoundTripCamberedClosed2412) {
        const auto original = NACA4::generate("2412", 0.1, 150, true);
        const auto path = directory / "2412-closed.dat";
        AirfoilIO::exportDAT(path, original);
        expectAirfoilsEqual(AirfoilIO::importDAT(path, original.getChordLength()), original);
    }

    TEST_F(AirfoilIOTest, RoundTripCamberedOpen2412) {
        const auto original = NACA4::generate("2412", 0.1, 150, false);
        const auto path = directory / "2412-open.dat";
        AirfoilIO::exportDAT(path, original);
        expectAirfoilsEqual(AirfoilIO::importDAT(path, original.getChordLength()), original);
    }

    TEST_F(AirfoilIOTest, RoundTripMultipleDesignationsResolutionsAndChords) {
        for (const char* designation : {"0006", "0018", "2412", "4415"}) {
            for (bool closed : {true, false}) {
                for (std::size_t count : {3u, 17u, 73u, 301u}) {
                    SCOPED_TRACE(::testing::Message() << designation << " closed="
                                                      << closed << " count=" << count);
                    const auto original = NACA4::generate(designation, 1.25, count, closed);
                    const auto path = directory / "matrix.dat";
                    AirfoilIO::exportDAT(path, original);
                    expectAirfoilsEqual(AirfoilIO::importDAT(path, 1.25), original);
                }
            }
        }
    }

    TEST_F(AirfoilIOTest, RepeatedRoundTripsDoNotAccumulateNumericalError) {
        const auto original = NACA4::generate("4415", 0.25, 101, false);
        auto current = original;
        const auto path = directory / "repeat.dat";

        for (int iteration = 0; iteration < 5; ++iteration) {
            SCOPED_TRACE(iteration);
            AirfoilIO::exportDAT(path, current);
            current = AirfoilIO::importDAT(path, original.getChordLength());
            expectAirfoilsEqual(current, original);
        }
    }

    TEST_F(AirfoilIOTest, RoundTripWithDifferentImportChordRetainsNormalizedShape) {
        const auto original = NACA4::generate("2412", 0.1, 101, true);
        const auto path = directory / "rescale.dat";
        AirfoilIO::exportDAT(path, original);
        const auto resized = AirfoilIO::importDAT(path, 0.4);
        expectPointsEqual(resized.getUpperSurface(), original.getUpperSurface());
        expectPointsEqual(resized.getLowerSurface(), original.getLowerSurface());
        EXPECT_EQ(resized.getChordLength(), 0.4);
        EXPECT_NEAR(resized.getArea(), original.getArea() * 16.0, 1e-12);
        EXPECT_NEAR(resized.getPerimeter(), original.getPerimeter() * 4.0, 1e-12);
    }

    /// ============================================================
    /// Strict regression requirements: deliberately not disabled.
    /// A failure here is a real limitation to investigate, not a
    /// reason to weaken the normal round-trip checks.
    /// ============================================================

    TEST_F(AirfoilIOTest, ImportRejectsCoordinatePairsWithoutWhitespaceSeparator) {
        /// Formatted extraction can read the two numbers even without a
        /// separating space. A strict DAT parser should require a delimiter.
        for (const char* malformed : {"0.5+0.06", "0.5.06"}) {
            SCOPED_TRACE(malformed);
            const auto path = writeText(std::string("Name\n1 0\n") + malformed +
                                        "\n0 0\n0.5 -0.06\n1 0\n");
            EXPECT_THROW((void)AirfoilIO::importDAT(path, chord), std::runtime_error);
        }
    }

    TEST_F(AirfoilIOTest, RoundTripExactLeadingEdgeWithDistinctNearbyVertex) {
        /// An exact origin unambiguously marks the nominal leading edge.
        /// A separate, valid nearby sample must not be mistaken for a second LE.
        const Airfoil original("Fine nose", chord,
            {{0, 0}, {1e-10, 2e-10}, {0.5, 0.06}, {1, 0}},
            {{0, 0}, {0.5, -0.06}, {1, 0}});
        const auto path = directory / "fine-nose.dat";
        AirfoilIO::exportDAT(path, original);
        ASSERT_NO_THROW({
            const auto imported = AirfoilIO::importDAT(path, chord);
            expectAirfoilsEqual(imported, original);
        });
    }
} /// namespace
