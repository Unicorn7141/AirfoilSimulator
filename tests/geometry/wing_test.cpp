///
/// Created by Harel on 19/12/2026.
///

///
/// Created by Harel on 19/12/2026.
///

#include <gtest/gtest.h>

#include "core/geometry/wing.h"
#include "core/geometry/airfoil.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>
#include <type_traits>

namespace {
    using airfoil::geometry::Airfoil;
    using airfoil::geometry::Wing;
    using airfoil::math::Vector2;
    using airfoil::math::Vector3;

    constexpr double tolerance = 1e-12;
    constexpr double defaultChord = 0.2;
    constexpr double defaultSpan = 0.5;

    constexpr double infinity =
            std::numeric_limits<double>::infinity();

    constexpr double quietNaN =
            std::numeric_limits<double>::quiet_NaN();

    // Symmetric diamond-shaped airfoil.
    // Normalized cross-sectional area: 0.1.
    Airfoil createAirfoil(const double chord = defaultChord) {
        return Airfoil(
            "Test Airfoil",
            chord,
            {
                {0.0, 0.0},
                {0.5, 0.1},
                {1.0, 0.0}
            },
            {
                {0.0, 0.0},
                {0.5, -0.1},
                {1.0, 0.0}
            }
        );
    }

    // Cambered airfoil with an open trailing edge.
    Airfoil createOpenAirfoil(const double chord = defaultChord) {
        return Airfoil(
            "Open Airfoil",
            chord,
            {
                {0.0, 0.0},
                {0.25, 0.12},
                {0.75, 0.08},
                {1.0, 0.02}
            },
            {
                {0.0, 0.0},
                {0.5, -0.04},
                {1.0, -0.02}
            }
        );
    }

    void expectVector3Near(
        const Vector3 &actual,
        const double x,
        const double y,
        const double z
    ) {
        EXPECT_NEAR(actual.x, x, tolerance);
        EXPECT_NEAR(actual.y, y, tolerance);
        EXPECT_NEAR(actual.z, z, tolerance);
    }

    class WingTest : public testing::Test {
    protected:
        Wing wing{createAirfoil(), defaultSpan};
    };
}

// ============================================================
// Constructor
// ============================================================

TEST_F(WingTest, ConstructsWithValidSpan) {
    EXPECT_NO_THROW(Wing(createAirfoil(), defaultSpan));
}

TEST_F(WingTest, AcceptsSmallPositiveSpan) {
    EXPECT_NO_THROW(Wing(createAirfoil(), 1e-9));
}

TEST_F(WingTest, AcceptsLargePositiveSpan) {
    EXPECT_NO_THROW(Wing(createAirfoil(), 1e9));
}

TEST_F(WingTest, RejectsZeroSpan) {
    EXPECT_THROW(
        Wing(createAirfoil(), 0.0),
        std::invalid_argument
    );
}

TEST_F(WingTest, RejectsNegativeZeroSpan) {
    EXPECT_THROW(
        Wing(createAirfoil(), -0.0),
        std::invalid_argument
    );
}

TEST_F(WingTest, RejectsNegativeSpan) {
    EXPECT_THROW(
        Wing(createAirfoil(), -1.0),
        std::invalid_argument
    );
}

TEST_F(WingTest, RejectsNaNSpan) {
    EXPECT_THROW(
        Wing(createAirfoil(), quietNaN),
        std::invalid_argument
    );
}

TEST_F(WingTest, RejectsPositiveInfiniteSpan) {
    EXPECT_THROW(
        Wing(createAirfoil(), infinity),
        std::invalid_argument
    );
}

TEST_F(WingTest, RejectsNegativeInfiniteSpan) {
    EXPECT_THROW(
        Wing(createAirfoil(), -infinity),
        std::invalid_argument
    );
}

TEST_F(WingTest, OwnsIndependentAirfoilCopy) {
    Airfoil original = createAirfoil();

    Wing independentWing(original, defaultSpan);

    original.setChordLength(0.8);
    original.setName("Modified Airfoil");

    EXPECT_DOUBLE_EQ(
        independentWing.getChordLength(),
        defaultChord
    );

    EXPECT_EQ(
        independentWing.getAirfoil().getName(),
        "Test Airfoil"
    );
}

// ============================================================
// Basic getters
// ============================================================

TEST_F(WingTest, ReturnsCorrectSpan) {
    EXPECT_DOUBLE_EQ(wing.getSpan(), defaultSpan);
}

TEST_F(WingTest, ReturnsCorrectChordLength) {
    EXPECT_DOUBLE_EQ(wing.getChordLength(), defaultChord);
}

TEST_F(WingTest, ReturnsCorrectAirfoilName) {
    EXPECT_EQ(wing.getAirfoil().getName(), "Test Airfoil");
}

TEST_F(WingTest, ReturnsCorrectAirfoilSurfaces) {
    const Airfoil expected = createAirfoil();

    EXPECT_EQ(
        wing.getAirfoil().getUpperSurface(),
        expected.getUpperSurface()
    );

    EXPECT_EQ(
        wing.getAirfoil().getLowerSurface(),
        expected.getLowerSurface()
    );
}

TEST_F(WingTest, AirfoilGetterReturnsConstReference) {
    using ReturnType = decltype(wing.getAirfoil());

    EXPECT_TRUE(
        (std::is_same_v<ReturnType, const Airfoil&>)
    );
}

TEST_F(WingTest, AirfoilGetterReturnsSameObject) {
    EXPECT_EQ(
        &wing.getAirfoil(),
        &wing.getAirfoil()
    );
}

// ============================================================
// Aspect ratio
// ============================================================

TEST_F(WingTest, CalculatesCorrectAspectRatio) {
    EXPECT_NEAR(wing.getAspectRatio(), 2.5, tolerance);
}

TEST_F(WingTest, CalculatesUnityAspectRatio) {
    const Wing squareWing(createAirfoil(0.2), 0.2);

    EXPECT_NEAR(
        squareWing.getAspectRatio(),
        1.0,
        tolerance
    );
}

TEST_F(WingTest, CalculatesAspectRatioBelowOne) {
    const Wing shortWing(createAirfoil(0.4), 0.2);

    EXPECT_NEAR(
        shortWing.getAspectRatio(),
        0.5,
        tolerance
    );
}

TEST_F(WingTest, CalculatesHighAspectRatio) {
    const Wing longWing(createAirfoil(0.1), 2.0);

    EXPECT_NEAR(
        longWing.getAspectRatio(),
        20.0,
        tolerance
    );
}

TEST_F(WingTest, AspectRatioIsIndependentOfUniformScaling) {
    const Wing scaledWing(
        createAirfoil(defaultChord * 3.0),
        defaultSpan * 3.0
    );

    EXPECT_NEAR(
        scaledWing.getAspectRatio(),
        wing.getAspectRatio(),
        tolerance
    );
}

TEST_F(WingTest, AspectRatioMatchesGeneralFormula) {
    const double expected =
            wing.getSpan() * wing.getSpan()
            / wing.getPlanformArea();

    EXPECT_NEAR(
        wing.getAspectRatio(),
        expected,
        tolerance
    );
}

// ============================================================
// Planform area
// ============================================================

TEST_F(WingTest, CalculatesCorrectPlanformArea) {
    EXPECT_NEAR(
        wing.getPlanformArea(),
        0.1,
        tolerance
    );
}

TEST_F(WingTest, PlanformAreaScalesLinearlyWithSpan) {
    const Wing longerWing(
        createAirfoil(),
        defaultSpan * 2.0
    );

    EXPECT_NEAR(
        longerWing.getPlanformArea(),
        wing.getPlanformArea() * 2.0,
        tolerance
    );
}

TEST_F(WingTest, PlanformAreaScalesLinearlyWithChord) {
    const Wing widerWing(
        createAirfoil(defaultChord * 2.0),
        defaultSpan
    );

    EXPECT_NEAR(
        widerWing.getPlanformArea(),
        wing.getPlanformArea() * 2.0,
        tolerance
    );
}

TEST_F(WingTest, PlanformAreaScalesQuadratically) {
    const Wing scaledWing(
        createAirfoil(defaultChord * 2.0),
        defaultSpan * 2.0
    );

    EXPECT_NEAR(
        scaledWing.getPlanformArea(),
        wing.getPlanformArea() * 4.0,
        tolerance
    );
}

TEST_F(WingTest, PlanformAreaIsIndependentOfAirfoilShape) {
    const Wing differentWing(
        createOpenAirfoil(),
        defaultSpan
    );

    EXPECT_NEAR(
        differentWing.getPlanformArea(),
        wing.getPlanformArea(),
        tolerance
    );
}

// ============================================================
// Volume
// ============================================================

TEST_F(WingTest, CalculatesCorrectVolume) {
    // Normalized area = 0.1.
    // Physical area = 0.1 * 0.2^2 = 0.004.
    // Volume = 0.004 * 0.5 = 0.002.

    EXPECT_NEAR(
        wing.getVolume(),
        0.002,
        tolerance
    );
}

TEST_F(WingTest, VolumeMatchesCrossSectionAreaTimesSpan) {
    EXPECT_NEAR(
        wing.getVolume(),
        wing.getAirfoil().getArea() * wing.getSpan(),
        tolerance
    );
}

TEST_F(WingTest, VolumeScalesLinearlyWithSpan) {
    const Wing longerWing(
        createAirfoil(),
        defaultSpan * 2.0
    );

    EXPECT_NEAR(
        longerWing.getVolume(),
        wing.getVolume() * 2.0,
        tolerance
    );
}

TEST_F(WingTest, VolumeScalesQuadraticallyWithChord) {
    const Wing widerWing(
        createAirfoil(defaultChord * 2.0),
        defaultSpan
    );

    EXPECT_NEAR(
        widerWing.getVolume(),
        wing.getVolume() * 4.0,
        tolerance
    );
}

TEST_F(WingTest, VolumeScalesCubicallyUnderUniformScaling) {
    const Wing scaledWing(
        createAirfoil(defaultChord * 2.0),
        defaultSpan * 2.0
    );

    EXPECT_NEAR(
        scaledWing.getVolume(),
        wing.getVolume() * 8.0,
        tolerance
    );
}

TEST_F(WingTest, VolumeDependsOnAirfoilShape) {
    const Wing differentWing(
        createOpenAirfoil(),
        defaultSpan
    );

    EXPECT_GT(
        std::abs(
            differentWing.getVolume() - wing.getVolume()
        ),
        tolerance
    );
}

TEST_F(WingTest, CalculatesVolumeWithOpenTrailingEdge) {
    const Airfoil openAirfoil(
        "Open trailing edge",
        0.4,
        {
            {0.0, 0.0},
            {0.3, 0.15},
            {0.8, 0.10},
            {1.0, 0.03}
        },
        {
            {0.0, 0.0},
            {0.4, -0.08},
            {1.0, -0.03}
        }
    );

    const Wing openWing(openAirfoil, 0.75);

    EXPECT_NEAR(openWing.getVolume(), 0.01764, tolerance);
}

// ============================================================
// setSpan
// ============================================================

TEST_F(WingTest, SetsValidSpan) {
    wing.setSpan(0.8);

    EXPECT_DOUBLE_EQ(wing.getSpan(), 0.8);
}

TEST_F(WingTest, SetsSmallPositiveSpan) {
    wing.setSpan(1e-9);

    EXPECT_DOUBLE_EQ(wing.getSpan(), 1e-9);
}

TEST_F(WingTest, SettingSpanPreservesAirfoil) {
    const Airfoil original = wing.getAirfoil();

    wing.setSpan(1.0);

    EXPECT_EQ(
        wing.getAirfoil().getName(),
        original.getName()
    );

    EXPECT_DOUBLE_EQ(
        wing.getChordLength(),
        original.getChordLength()
    );

    EXPECT_EQ(
        wing.getAirfoil().getUpperSurface(),
        original.getUpperSurface()
    );

    EXPECT_EQ(
        wing.getAirfoil().getLowerSurface(),
        original.getLowerSurface()
    );
}

TEST_F(WingTest, SettingSpanUpdatesAspectRatio) {
    wing.setSpan(1.0);

    EXPECT_NEAR(
        wing.getAspectRatio(),
        5.0,
        tolerance
    );
}

TEST_F(WingTest, SettingSpanUpdatesPlanformArea) {
    wing.setSpan(1.0);

    EXPECT_NEAR(
        wing.getPlanformArea(),
        0.2,
        tolerance
    );
}

TEST_F(WingTest, SettingSpanUpdatesVolume) {
    wing.setSpan(1.0);

    EXPECT_NEAR(
        wing.getVolume(),
        0.004,
        tolerance
    );
}

TEST_F(WingTest, SetSpanRejectsZero) {
    EXPECT_THROW(
        wing.setSpan(0.0),
        std::invalid_argument
    );
}

TEST_F(WingTest, SetSpanRejectsNegativeZero) {
    EXPECT_THROW(
        wing.setSpan(-0.0),
        std::invalid_argument
    );
}

TEST_F(WingTest, SetSpanRejectsNegativeValue) {
    EXPECT_THROW(
        wing.setSpan(-1.0),
        std::invalid_argument
    );
}

TEST_F(WingTest, SetSpanRejectsNaN) {
    EXPECT_THROW(
        wing.setSpan(quietNaN),
        std::invalid_argument
    );
}

TEST_F(WingTest, SetSpanRejectsPositiveInfinity) {
    EXPECT_THROW(
        wing.setSpan(infinity),
        std::invalid_argument
    );
}

TEST_F(WingTest, SetSpanRejectsNegativeInfinity) {
    EXPECT_THROW(
        wing.setSpan(-infinity),
        std::invalid_argument
    );
}

TEST_F(WingTest, InvalidSpanPreservesPreviousState) {
    const double originalSpan = wing.getSpan();
    const double originalArea = wing.getPlanformArea();
    const double originalVolume = wing.getVolume();
    const double originalRatio = wing.getAspectRatio();

    const std::vector<double> invalidSpans{
        0.0,
        -0.0,
        -1.0,
        quietNaN,
        infinity,
        -infinity
    };

    for (const double invalidSpan: invalidSpans) {
        EXPECT_THROW(
            wing.setSpan(invalidSpan),
            std::invalid_argument
        );

        EXPECT_DOUBLE_EQ(wing.getSpan(), originalSpan);
        EXPECT_DOUBLE_EQ(wing.getPlanformArea(), originalArea);
        EXPECT_DOUBLE_EQ(wing.getVolume(), originalVolume);
        EXPECT_DOUBLE_EQ(wing.getAspectRatio(), originalRatio);
    }
}

// ============================================================
// setAirfoil
// ============================================================

TEST_F(WingTest, ReplacesAirfoil) {
    wing.setAirfoil(createOpenAirfoil());

    EXPECT_EQ(
        wing.getAirfoil().getName(),
        "Open Airfoil"
    );
}

TEST_F(WingTest, SettingAirfoilPreservesSpan) {
    wing.setAirfoil(createAirfoil(0.4));

    EXPECT_DOUBLE_EQ(
        wing.getSpan(),
        defaultSpan
    );
}

TEST_F(WingTest, SettingAirfoilUpdatesChordLength) {
    wing.setAirfoil(createAirfoil(0.4));

    EXPECT_DOUBLE_EQ(
        wing.getChordLength(),
        0.4
    );
}

TEST_F(WingTest, SettingAirfoilUpdatesAspectRatio) {
    wing.setAirfoil(createAirfoil(0.4));

    EXPECT_NEAR(
        wing.getAspectRatio(),
        1.25,
        tolerance
    );
}

TEST_F(WingTest, SettingAirfoilUpdatesPlanformArea) {
    wing.setAirfoil(createAirfoil(0.4));

    EXPECT_NEAR(
        wing.getPlanformArea(),
        0.2,
        tolerance
    );
}

TEST_F(WingTest, SettingAirfoilUpdatesVolume) {
    wing.setAirfoil(createAirfoil(0.4));

    EXPECT_NEAR(
        wing.getVolume(),
        0.008,
        tolerance
    );
}

TEST_F(WingTest, SettingAirfoilUpdatesSurfaceCoordinates) {
    const Airfoil replacement = createOpenAirfoil();

    wing.setAirfoil(replacement);

    EXPECT_EQ(
        wing.getAirfoil().getUpperSurface(),
        replacement.getUpperSurface()
    );

    EXPECT_EQ(
        wing.getAirfoil().getLowerSurface(),
        replacement.getLowerSurface()
    );
}

TEST_F(WingTest, SettingAirfoilCreatesIndependentCopy) {
    Airfoil replacement = createAirfoil(0.4);

    wing.setAirfoil(replacement);

    replacement.setChordLength(0.8);
    replacement.setName("Modified Replacement");

    EXPECT_DOUBLE_EQ(wing.getChordLength(), 0.4);

    EXPECT_EQ(
        wing.getAirfoil().getName(),
        "Test Airfoil"
    );
}

TEST_F(WingTest, CanSetAirfoilFromOwnGetter) {
    const double originalVolume = wing.getVolume();

    wing.setAirfoil(wing.getAirfoil());

    EXPECT_DOUBLE_EQ(
        wing.getVolume(),
        originalVolume
    );

    EXPECT_DOUBLE_EQ(
        wing.getChordLength(),
        defaultChord
    );
}

TEST_F(WingTest, RepeatedAirfoilReplacement) {
    wing.setAirfoil(createAirfoil(0.4));
    wing.setAirfoil(createOpenAirfoil(0.6));
    wing.setAirfoil(createAirfoil(0.1));

    EXPECT_DOUBLE_EQ(
        wing.getChordLength(),
        0.1
    );

    EXPECT_EQ(
        wing.getAirfoil().getName(),
        "Test Airfoil"
    );

    EXPECT_DOUBLE_EQ(
        wing.getSpan(),
        defaultSpan
    );
}

// ============================================================
// Upper surface generation
// ============================================================

TEST_F(WingTest, UpperSurfaceHasCorrectPointCount) {
    const auto surface = wing.getUpperSurfaceAt(0.0);

    EXPECT_EQ(
        surface.size(),
        wing.getAirfoil().getUpperSurface().size()
    );
}

TEST_F(WingTest, UpperSurfaceAtCenterHasCorrectCoordinates) {
    const auto surface = wing.getUpperSurfaceAt(0.0);

    ASSERT_EQ(surface.size(), 3u);

    expectVector3Near(surface[0], 0.0, 0.0, 0.0);
    expectVector3Near(surface[1], 0.1, 0.02, 0.0);
    expectVector3Near(surface[2], 0.2, 0.0, 0.0);
}

TEST_F(WingTest, UpperSurfaceAtPositiveZ) {
    const auto surface = wing.getUpperSurfaceAt(0.1);

    ASSERT_EQ(surface.size(), 3u);

    expectVector3Near(surface[0], 0.0, 0.0, 0.1);
    expectVector3Near(surface[1], 0.1, 0.02, 0.1);
    expectVector3Near(surface[2], 0.2, 0.0, 0.1);
}

TEST_F(WingTest, UpperSurfaceAtNegativeZ) {
    const auto surface = wing.getUpperSurfaceAt(-0.1);

    ASSERT_EQ(surface.size(), 3u);

    expectVector3Near(surface[0], 0.0, 0.0, -0.1);
    expectVector3Near(surface[1], 0.1, 0.02, -0.1);
    expectVector3Near(surface[2], 0.2, 0.0, -0.1);
}

TEST_F(WingTest, UpperSurfaceAcceptsPositiveWingTip) {
    const auto surface =
            wing.getUpperSurfaceAt(defaultSpan / 2.0);

    ASSERT_FALSE(surface.empty());

    for (const auto &point: surface) {
        EXPECT_DOUBLE_EQ(point.z, defaultSpan / 2.0);
    }
}

TEST_F(WingTest, UpperSurfaceAcceptsNegativeWingTip) {
    const auto surface =
            wing.getUpperSurfaceAt(-defaultSpan / 2.0);

    ASSERT_FALSE(surface.empty());

    for (const auto &point: surface) {
        EXPECT_DOUBLE_EQ(point.z, -defaultSpan / 2.0);
    }
}

TEST_F(WingTest, UpperSurfacePreservesPointOrder) {
    const auto surface = wing.getUpperSurfaceAt(0.1);
    const auto &original = wing.getAirfoil().getUpperSurface();

    ASSERT_EQ(surface.size(), original.size());

    for (std::size_t i = 0; i < surface.size(); ++i) {
        expectVector3Near(
            surface[i],
            original[i].x * defaultChord,
            original[i].y * defaultChord,
            0.1
        );
    }
}

// ============================================================
// Lower surface generation
// ============================================================

TEST_F(WingTest, LowerSurfaceHasCorrectPointCount) {
    const auto surface = wing.getLowerSurfaceAt(0.0);

    EXPECT_EQ(
        surface.size(),
        wing.getAirfoil().getLowerSurface().size()
    );
}

TEST_F(WingTest, LowerSurfaceAtCenterHasCorrectCoordinates) {
    const auto surface = wing.getLowerSurfaceAt(0.0);

    ASSERT_EQ(surface.size(), 3u);

    expectVector3Near(surface[0], 0.0, 0.0, 0.0);
    expectVector3Near(surface[1], 0.1, -0.02, 0.0);
    expectVector3Near(surface[2], 0.2, 0.0, 0.0);
}

TEST_F(WingTest, LowerSurfaceAtPositiveZ) {
    const auto surface = wing.getLowerSurfaceAt(0.1);

    ASSERT_EQ(surface.size(), 3u);

    expectVector3Near(surface[0], 0.0, 0.0, 0.1);
    expectVector3Near(surface[1], 0.1, -0.02, 0.1);
    expectVector3Near(surface[2], 0.2, 0.0, 0.1);
}

TEST_F(WingTest, LowerSurfaceAtNegativeZ) {
    const auto surface = wing.getLowerSurfaceAt(-0.1);

    ASSERT_EQ(surface.size(), 3u);

    expectVector3Near(surface[0], 0.0, 0.0, -0.1);
    expectVector3Near(surface[1], 0.1, -0.02, -0.1);
    expectVector3Near(surface[2], 0.2, 0.0, -0.1);
}

TEST_F(WingTest, LowerSurfaceAcceptsPositiveWingTip) {
    const auto surface =
            wing.getLowerSurfaceAt(defaultSpan / 2.0);

    ASSERT_FALSE(surface.empty());

    for (const auto &point: surface) {
        EXPECT_DOUBLE_EQ(point.z, defaultSpan / 2.0);
    }
}

TEST_F(WingTest, LowerSurfaceAcceptsNegativeWingTip) {
    const auto surface =
            wing.getLowerSurfaceAt(-defaultSpan / 2.0);

    ASSERT_FALSE(surface.empty());

    for (const auto &point: surface) {
        EXPECT_DOUBLE_EQ(point.z, -defaultSpan / 2.0);
    }
}

TEST_F(WingTest, LowerSurfacePreservesPointOrder) {
    const auto surface = wing.getLowerSurfaceAt(0.1);
    const auto &original = wing.getAirfoil().getLowerSurface();

    ASSERT_EQ(surface.size(), original.size());

    for (std::size_t i = 0; i < surface.size(); ++i) {
        expectVector3Near(
            surface[i],
            original[i].x * defaultChord,
            original[i].y * defaultChord,
            0.1
        );
    }
}

// ============================================================
// Z-coordinate validation
// ============================================================

TEST_F(WingTest, UpperSurfaceRejectsZAbovePositiveTip) {
    EXPECT_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(0.3)),
        std::invalid_argument
    );
}

TEST_F(WingTest, UpperSurfaceRejectsZBelowNegativeTip) {
    EXPECT_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(-0.3)),
        std::invalid_argument
    );
}

TEST_F(WingTest, UpperSurfaceRejectsNaN) {
    EXPECT_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(quietNaN)),
        std::invalid_argument
    );
}

TEST_F(WingTest, UpperSurfaceRejectsPositiveInfinity) {
    EXPECT_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(infinity)),
        std::invalid_argument
    );
}

TEST_F(WingTest, UpperSurfaceRejectsNegativeInfinity) {
    EXPECT_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(-infinity)),
        std::invalid_argument
    );
}

TEST_F(WingTest, LowerSurfaceRejectsZAbovePositiveTip) {
    EXPECT_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(0.3)),
        std::invalid_argument
    );
}

TEST_F(WingTest, LowerSurfaceRejectsZBelowNegativeTip) {
    EXPECT_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(-0.3)),
        std::invalid_argument
    );
}

TEST_F(WingTest, LowerSurfaceRejectsNaN) {
    EXPECT_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(quietNaN)),
        std::invalid_argument
    );
}

TEST_F(WingTest, LowerSurfaceRejectsPositiveInfinity) {
    EXPECT_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(infinity)),
        std::invalid_argument
    );
}

TEST_F(WingTest, LowerSurfaceRejectsNegativeInfinity) {
    EXPECT_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(-infinity)),
        std::invalid_argument
    );
}

TEST_F(WingTest, RejectsImmediatelyOutsidePositiveBoundary) {
    const double z = std::nextafter(
        defaultSpan / 2.0,
        infinity
    );

    EXPECT_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(z)),
        std::invalid_argument
    );

    EXPECT_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(z)),
        std::invalid_argument
    );
}

TEST_F(WingTest, RejectsImmediatelyOutsideNegativeBoundary) {
    const double z = std::nextafter(
        -defaultSpan / 2.0,
        -infinity
    );

    EXPECT_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(z)),
        std::invalid_argument
    );

    EXPECT_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(z)),
        std::invalid_argument
    );
}

TEST_F(WingTest, AcceptsImmediatelyInsidePositiveBoundary) {
    const double z = std::nextafter(
        defaultSpan / 2.0,
        0.0
    );

    EXPECT_NO_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(z))
    );

    EXPECT_NO_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(z))
    );
}

TEST_F(WingTest, AcceptsImmediatelyInsideNegativeBoundary) {
    const double z = std::nextafter(
        -defaultSpan / 2.0,
        0.0
    );

    EXPECT_NO_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(z))
    );

    EXPECT_NO_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(z))
    );
}

TEST_F(WingTest, AcceptsNegativeZeroZ) {
    EXPECT_NO_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(-0.0))
    );

    EXPECT_NO_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(-0.0))
    );
}

// ============================================================
// Geometry consistency
// ============================================================

TEST_F(WingTest, UpperAndLowerSurfacesShareLeadingEdge) {
    const auto upper = wing.getUpperSurfaceAt(0.1);
    const auto lower = wing.getLowerSurfaceAt(0.1);

    ASSERT_FALSE(upper.empty());
    ASSERT_FALSE(lower.empty());

    EXPECT_EQ(upper.front(), lower.front());
}

TEST_F(WingTest, ClosedTrailingEdgeIsShared) {
    const auto upper = wing.getUpperSurfaceAt(0.1);
    const auto lower = wing.getLowerSurfaceAt(0.1);

    ASSERT_FALSE(upper.empty());
    ASSERT_FALSE(lower.empty());

    EXPECT_EQ(upper.back(), lower.back());
}

TEST_F(WingTest, OpenTrailingEdgeIsPreserved) {
    const Wing openWing(createOpenAirfoil(), defaultSpan);

    const auto upper = openWing.getUpperSurfaceAt(0.1);
    const auto lower = openWing.getLowerSurfaceAt(0.1);

    ASSERT_FALSE(upper.empty());
    ASSERT_FALSE(lower.empty());

    expectVector3Near(upper.back(), 0.2, 0.004, 0.1);
    expectVector3Near(lower.back(), 0.2, -0.004, 0.1);

    EXPECT_NE(upper.back(), lower.back());
}

TEST_F(WingTest, SupportsDifferentSurfacePointCounts) {
    const Wing openWing(createOpenAirfoil(), defaultSpan);

    const auto upper = openWing.getUpperSurfaceAt(0.0);
    const auto lower = openWing.getLowerSurfaceAt(0.0);

    EXPECT_EQ(upper.size(), 4u);
    EXPECT_EQ(lower.size(), 3u);
}

TEST_F(WingTest, CrossSectionsAreConstantAlongSpan) {
    const auto leftUpper =
            wing.getUpperSurfaceAt(-defaultSpan / 2.0);

    const auto rightUpper =
            wing.getUpperSurfaceAt(defaultSpan / 2.0);

    const auto leftLower =
            wing.getLowerSurfaceAt(-defaultSpan / 2.0);

    const auto rightLower =
            wing.getLowerSurfaceAt(defaultSpan / 2.0);

    ASSERT_EQ(leftUpper.size(), rightUpper.size());
    ASSERT_EQ(leftLower.size(), rightLower.size());

    for (std::size_t i = 0; i < leftUpper.size(); ++i) {
        EXPECT_DOUBLE_EQ(leftUpper[i].x, rightUpper[i].x);
        EXPECT_DOUBLE_EQ(leftUpper[i].y, rightUpper[i].y);

        EXPECT_NEAR(
            rightUpper[i].z - leftUpper[i].z,
            defaultSpan,
            tolerance
        );
    }

    for (std::size_t i = 0; i < leftLower.size(); ++i) {
        EXPECT_DOUBLE_EQ(leftLower[i].x, rightLower[i].x);
        EXPECT_DOUBLE_EQ(leftLower[i].y, rightLower[i].y);

        EXPECT_NEAR(
            rightLower[i].z - leftLower[i].z,
            defaultSpan,
            tolerance
        );
    }
}

TEST_F(WingTest, SymmetricAirfoilProducesMirroredSurfaces) {
    const auto upper = wing.getUpperSurfaceAt(0.1);
    const auto lower = wing.getLowerSurfaceAt(0.1);

    ASSERT_EQ(upper.size(), lower.size());

    for (std::size_t i = 0; i < upper.size(); ++i) {
        EXPECT_DOUBLE_EQ(upper[i].x, lower[i].x);
        EXPECT_DOUBLE_EQ(upper[i].y, -lower[i].y);
        EXPECT_DOUBLE_EQ(upper[i].z, lower[i].z);
    }
}

TEST_F(WingTest, SurfaceGenerationPreservesNormalizedCoordinates) {
    const auto originalUpper =
            wing.getAirfoil().getUpperSurface();

    const auto originalLower =
            wing.getAirfoil().getLowerSurface();

    static_cast<void>(wing.getUpperSurfaceAt(0.1));
    static_cast<void>(wing.getLowerSurfaceAt(-0.1));

    EXPECT_EQ(
        wing.getAirfoil().getUpperSurface(),
        originalUpper
    );

    EXPECT_EQ(
        wing.getAirfoil().getLowerSurface(),
        originalLower
    );
}

TEST_F(WingTest, GeneratedSurfacesAreIndependentCopies) {
    auto upper = wing.getUpperSurfaceAt(0.0);
    auto lower = wing.getLowerSurfaceAt(0.0);

    ASSERT_FALSE(upper.empty());
    ASSERT_FALSE(lower.empty());

    upper.front().x = 100.0;
    lower.front().y = -100.0;

    const auto regeneratedUpper =
            wing.getUpperSurfaceAt(0.0);

    const auto regeneratedLower =
            wing.getLowerSurfaceAt(0.0);

    ASSERT_FALSE(regeneratedUpper.empty());
    ASSERT_FALSE(regeneratedLower.empty());

    expectVector3Near(
        regeneratedUpper.front(),
        0.0, 0.0, 0.0
    );

    expectVector3Near(
        regeneratedLower.front(),
        0.0, 0.0, 0.0
    );
}

TEST_F(WingTest, RepeatedSurfaceGenerationIsDeterministic) {
    EXPECT_EQ(
        wing.getUpperSurfaceAt(0.1),
        wing.getUpperSurfaceAt(0.1)
    );

    EXPECT_EQ(
        wing.getLowerSurfaceAt(-0.1),
        wing.getLowerSurfaceAt(-0.1)
    );
}

TEST_F(WingTest, SurfaceGenerationUsesUpdatedChordLength) {
    wing.setAirfoil(createAirfoil(0.4));

    const auto upper = wing.getUpperSurfaceAt(0.1);
    const auto lower = wing.getLowerSurfaceAt(0.1);

    ASSERT_EQ(upper.size(), 3u);
    ASSERT_EQ(lower.size(), 3u);

    expectVector3Near(upper[1], 0.2, 0.04, 0.1);
    expectVector3Near(lower[1], 0.2, -0.04, 0.1);

    expectVector3Near(upper[2], 0.4, 0.0, 0.1);
    expectVector3Near(lower[2], 0.4, 0.0, 0.1);
}

TEST_F(WingTest, SurfaceGenerationUsesUpdatedAirfoilShape) {
    wing.setAirfoil(createOpenAirfoil());

    const auto upper = wing.getUpperSurfaceAt(0.0);
    const auto lower = wing.getLowerSurfaceAt(0.0);

    ASSERT_EQ(upper.size(), 4u);
    ASSERT_EQ(lower.size(), 3u);

    expectVector3Near(upper[1], 0.05, 0.024, 0.0);
    expectVector3Near(upper[2], 0.15, 0.016, 0.0);
    expectVector3Near(lower[1], 0.1, -0.008, 0.0);
}

TEST_F(WingTest, IncreasingSpanExtendsValidZRange) {
    EXPECT_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(0.4)),
        std::invalid_argument
    );

    EXPECT_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(0.4)),
        std::invalid_argument
    );

    wing.setSpan(1.0);

    EXPECT_NO_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(0.4))
    );

    EXPECT_NO_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(0.4))
    );
}

TEST_F(WingTest, DecreasingSpanRestrictsValidZRange) {
    EXPECT_NO_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(0.2))
    );

    EXPECT_NO_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(0.2))
    );

    wing.setSpan(0.2);

    EXPECT_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(0.2)),
        std::invalid_argument
    );

    EXPECT_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(0.2)),
        std::invalid_argument
    );
}

TEST_F(WingTest, ChangingSpanDoesNotChangeCrossSectionShape) {
    const auto originalUpper = wing.getUpperSurfaceAt(0.0);
    const auto originalLower = wing.getLowerSurfaceAt(0.0);

    wing.setSpan(1.0);

    EXPECT_EQ(
        wing.getUpperSurfaceAt(0.0),
        originalUpper
    );

    EXPECT_EQ(
        wing.getLowerSurfaceAt(0.0),
        originalLower
    );
}

// ============================================================
// Copy semantics
// ============================================================

TEST_F(WingTest, CopyConstructorPreservesGeometry) {
    const Wing copy = wing;

    EXPECT_DOUBLE_EQ(copy.getSpan(), wing.getSpan());
    EXPECT_DOUBLE_EQ(copy.getChordLength(), wing.getChordLength());
    EXPECT_DOUBLE_EQ(copy.getVolume(), wing.getVolume());

    EXPECT_EQ(
        copy.getUpperSurfaceAt(0.0),
        wing.getUpperSurfaceAt(0.0)
    );

    EXPECT_EQ(
        copy.getLowerSurfaceAt(0.0),
        wing.getLowerSurfaceAt(0.0)
    );
}

TEST_F(WingTest, CopiedWingCanBeModifiedIndependently) {
    Wing copy = wing;

    copy.setSpan(1.0);
    copy.setAirfoil(createAirfoil(0.4));

    EXPECT_DOUBLE_EQ(wing.getSpan(), defaultSpan);
    EXPECT_DOUBLE_EQ(wing.getChordLength(), defaultChord);

    EXPECT_DOUBLE_EQ(copy.getSpan(), 1.0);
    EXPECT_DOUBLE_EQ(copy.getChordLength(), 0.4);
}

TEST_F(WingTest, CopyAssignmentPreservesGeometry) {
    Wing copy(createOpenAirfoil(0.4), 1.0);

    copy = wing;

    EXPECT_DOUBLE_EQ(copy.getSpan(), wing.getSpan());
    EXPECT_DOUBLE_EQ(copy.getChordLength(), wing.getChordLength());

    EXPECT_EQ(
        copy.getUpperSurfaceAt(0.0),
        wing.getUpperSurfaceAt(0.0)
    );

    EXPECT_EQ(
        copy.getLowerSurfaceAt(0.0),
        wing.getLowerSurfaceAt(0.0)
    );
}

// ============================================================
// Exception guarantees
// ============================================================

TEST_F(WingTest, BasicGettersAreNoexcept) {
    EXPECT_TRUE(noexcept(wing.getAirfoil()));
    EXPECT_TRUE(noexcept(wing.getSpan()));
    EXPECT_TRUE(noexcept(wing.getChordLength()));
    EXPECT_TRUE(noexcept(wing.getAspectRatio()));
    EXPECT_TRUE(noexcept(wing.getPlanformArea()));
    EXPECT_TRUE(noexcept(wing.getVolume()));
}

TEST_F(WingTest, AirfoilSupportsNonThrowingMoveAssignment) {
    EXPECT_TRUE(
        std::is_nothrow_move_assignable_v<Airfoil>
    );
}

TEST_F(WingTest, InvalidSurfaceRequestPreservesWingState) {
    const double originalSpan = wing.getSpan();
    const double originalChord = wing.getChordLength();
    const double originalVolume = wing.getVolume();

    const auto originalUpper =
            wing.getUpperSurfaceAt(0.0);

    const auto originalLower =
            wing.getLowerSurfaceAt(0.0);

    EXPECT_THROW(
        static_cast<void>(wing.getUpperSurfaceAt(infinity)),
        std::invalid_argument
    );

    EXPECT_THROW(
        static_cast<void>(wing.getLowerSurfaceAt(quietNaN)),
        std::invalid_argument
    );

    EXPECT_DOUBLE_EQ(wing.getSpan(), originalSpan);
    EXPECT_DOUBLE_EQ(wing.getChordLength(), originalChord);
    EXPECT_DOUBLE_EQ(wing.getVolume(), originalVolume);

    EXPECT_EQ(
        wing.getUpperSurfaceAt(0.0),
        originalUpper
    );

    EXPECT_EQ(
        wing.getLowerSurfaceAt(0.0),
        originalLower
    );
}
