//
// Created by Harel on 17/12/2026.
//

// Unit tests for geometry::Airfoil using hand-computable piecewise-linear profiles
// (diamond, triangle, tilted TE): invariant enforcement, setter exception safety,
// vertical-envelope thickness and camber, area, perimeter, and chord scaling.

#include <gtest/gtest.h>
#include "core/geometry/airfoil.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

using airfoil::geometry::Airfoil;
using airfoil::math::Vector2;

namespace {
    constexpr double tolerance = 1e-12;
    constexpr double chord = 0.2; // metres
    using Surface = std::vector<Vector2>;

    // Piecewise-linear profiles with independently calculable geometry.
    // Both surfaces run from leading edge to trailing edge.
    const Surface upper{{0, 0}, {0.5, 0.125}, {1, 0}};
    const Surface lower{{0, 0}, {0.5, -0.125}, {1, 0}};
    const Surface openUpper{{0, 0}, {1, 0.125}};
    const Surface openLower{{0, 0}, {1, -0.125}};
    const Surface tiltedUpper{{0, 0}, {1.125, 0.125}};
    const Surface tiltedLower{{0, 0}, {0.875, -0.125}};

    Airfoil symmetric(double c = chord) {
        return Airfoil("Symmetric", c, upper, lower);
    }

    Airfoil openProfile() {
        return Airfoil("Open TE", chord, openUpper, openLower);
    }

    Airfoil negativeCamber() {
        return Airfoil("Negative camber", chord, upper,
                       {{0, 0}, {0.25, -0.25}, {1, 0}});
    }

    void expectPoint(const Vector2 &actual, const Vector2 &expected) {
        EXPECT_NEAR(actual.x, expected.x, tolerance);
        EXPECT_NEAR(actual.y, expected.y, tolerance);
    }

    void expectInvalid(const Surface &u, const Surface &l) {
        EXPECT_THROW((void)Airfoil("Invalid", chord, u, l), std::invalid_argument);
    }
}

// ============================================================
// Construction and getters
// ============================================================

TEST(AirfoilTest, ConstructorStoresInput) {
    const Airfoil foil = symmetric();
    EXPECT_EQ(foil.getName(), "Symmetric");
    EXPECT_DOUBLE_EQ(foil.getChordLength(), chord);
    EXPECT_EQ(foil.getUpperSurface(), upper);
    EXPECT_EQ(foil.getLowerSurface(), lower);
}

TEST(AirfoilTest, RejectsEmptyName) {
    EXPECT_THROW((void)Airfoil("", chord, upper, lower), std::invalid_argument);
}

TEST(AirfoilTest, RejectsInvalidChordLengths) {
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (double c: {0.0, -0.0, -1.0, inf, -inf, nan}) {
        SCOPED_TRACE(c);
        EXPECT_THROW((void)symmetric(c), std::invalid_argument);
    }
}

TEST(AirfoilTest, AcceptsPositiveChordLengths) {
    for (double c: {0.001, 0.2, 1.0, 10.0}) {
        SCOPED_TRACE(c);
        EXPECT_DOUBLE_EQ(symmetric(c).getChordLength(), c);
    }
}

TEST(AirfoilTest, ConstructorCopiesSurfaces) {
    auto u = upper;
    auto l = lower;
    const Airfoil foil("Copy", chord, u, l);
    u[1].y = 0.25;
    l[1].y = -0.25;
    EXPECT_EQ(foil.getUpperSurface(), upper);
    EXPECT_EQ(foil.getLowerSurface(), lower);
}

TEST(AirfoilTest, PointCountIncludesSharedEndpoints) {
    EXPECT_EQ(symmetric().getPointCount(), 6u);
    EXPECT_EQ(openProfile().getPointCount(), 4u);
}

// ============================================================
// Geometry validation through the public constructor
// ============================================================

TEST(AirfoilTest, RejectsEmptyAndSinglePointSurfaces) {
    expectInvalid({}, lower);
    expectInvalid(upper, {});
    expectInvalid({{0, 0}}, lower);
    expectInvalid(upper, {{0, 0}});
}

TEST(AirfoilTest, RejectsNonFiniteCoordinates) {
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (double value: {inf, -inf, nan}) {
        SCOPED_TRACE(value);
        auto u = upper;
        auto l = lower;
        u[1].x = value;
        expectInvalid(u, lower);
        u = upper;
        u[1].y = value;
        expectInvalid(u, lower);
        l[1].x = value;
        expectInvalid(upper, l);
        l = lower;
        l[1].y = value;
        expectInvalid(upper, l);
        u = upper;
        u.back().y = value;
        expectInvalid(u, lower);
    }
}

TEST(AirfoilTest, RejectsIncorrectLeadingEdge) {
    auto u = upper;
    auto l = lower;
    u.front().x = 0.125;
    l.front().y = -0.125;
    expectInvalid(u, lower);
    expectInvalid(upper, l);
}

TEST(AirfoilTest, RejectsIncorrectTrailingEdgeMidpoint) {
    auto u = upper;
    auto l = lower;
    u.back().x = l.back().x = 0.875;
    expectInvalid(u, l);
    u = upper;
    l = lower;
    u.back().y = l.back().y = 0.125;
    expectInvalid(u, l);
}

TEST(AirfoilTest, RejectsProfileThatDoesNotReachFullChord) {
    auto u = upper;
    auto l = lower;
    u.back().x = l.back().x = 1.0 - 1e-10;
    // Midpoint is within tolerance, but x = 1 is outside the boundary.
    expectInvalid(u, l);
}

TEST(AirfoilTest, AcceptsTrailingEdgeWithinToleranceAndFullChordCoverage) {
    auto u = upper;
    auto l = lower;
    u.back().x = l.back().x = 1.0 + 1e-10;
    const Airfoil foil("Tolerance", chord, u, l);
    expectPoint(foil.getTrailingEdge(), {1.0 + 1e-10, 0});
    EXPECT_NO_THROW((void)foil.getThicknessAt(1.0));
}

TEST(AirfoilTest, RejectsConsecutiveDuplicatePoints) {
    auto u = upper;
    auto l = lower;
    u.insert(u.begin() + 1, upper[1]);
    l.insert(l.begin() + 1, lower[1]);
    expectInvalid(u, lower);
    expectInvalid(upper, l);
}

TEST(AirfoilTest, RejectsBoundaryWithFewerThanThreeVertices) {
    const Surface line{{0, 0}, {1, 0}};
    expectInvalid(line, line);
}

TEST(AirfoilTest, RejectsZeroAreaProfile) {
    expectInvalid({{0, 0}, {0.5, 0}, {1, 0}}, {{0, 0}, {1, 0}});
}

TEST(AirfoilTest, RejectsSwappedUpperAndLowerSurfaces) {
    expectInvalid(lower, upper);
}

TEST(AirfoilTest, RejectsCrossingSurfaces) {
    expectInvalid({{0, 0}, {0.25, 0.125}, {0.75, -0.25}, {1, 0}}, lower);
}

TEST(AirfoilTest, RejectsSelfIntersectionWithinSurface) {
    expectInvalid({
                      {0, 0}, {0.75, 0.25}, {0.25, 0.25},
                      {0.75, 0.125}, {1, 0}
                  }, lower);
}

TEST(AirfoilTest, RejectsNonAdjacentEndpointTouchingSegment) {
    expectInvalid({
                      {0, 0}, {0.5, 0.25}, {0.75, 0.25},
                      {0.25, 0.125}, {1, 0}
                  }, lower);
}

TEST(AirfoilTest, RejectsAdjacentCollinearBacktracking) {
    expectInvalid({{0, 0}, {0.5, 0.25}, {0.25, 0.125}, {1, 0}}, lower);
}

TEST(AirfoilTest, RejectsOverlapAtClosingLeadingEdge) {
    expectInvalid({{0, 0}, {0.5, 0.25}, {1, 0}},
                  {{0, 0}, {0.125, 0.0625}, {0.5, -0.125}, {1, 0}});
}

TEST(AirfoilTest, RejectsOverlapAtClosedTrailingEdge) {
    expectInvalid(upper, {{0, 0}, {0.5, -0.125}, {0.75, 0.0625}, {1, 0}});
}

TEST(AirfoilTest, AcceptsStraightContinuationBetweenSegments) {
    const Airfoil foil("Collinear continuation", chord,
                       {{0, 0}, {0.25, 0.0625}, {0.5, 0.125}, {1, 0}}, lower);
    EXPECT_NEAR(foil.getArea(), 0.005, tolerance);
}

// ============================================================
// Setters and preservation of valid state
// ============================================================

TEST(AirfoilTest, SetNameUpdatesName) {
    Airfoil foil = symmetric();
    foil.setName("Renamed");
    EXPECT_EQ(foil.getName(), "Renamed");
}

TEST(AirfoilTest, SetNameRejectsEmptyAndPreservesName) {
    Airfoil foil = symmetric();
    EXPECT_THROW(foil.setName(""), std::invalid_argument);
    EXPECT_EQ(foil.getName(), "Symmetric");
}

TEST(AirfoilTest, SetChordLengthPreservesNormalizedGeometry) {
    Airfoil foil = symmetric();
    foil.setChordLength(0.4);
    EXPECT_DOUBLE_EQ(foil.getChordLength(), 0.4);
    EXPECT_EQ(foil.getUpperSurface(), upper);
    EXPECT_EQ(foil.getLowerSurface(), lower);
    expectPoint(foil.getLeadingEdge(), {0, 0});
    expectPoint(foil.getTrailingEdge(), {1, 0});
}

TEST(AirfoilTest, SetChordLengthRejectsInvalidValuesAndPreservesChord) {
    Airfoil foil = symmetric();
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (double c: {0.0, -0.0, -1.0, inf, -inf, nan}) {
        SCOPED_TRACE(c);
        EXPECT_THROW(foil.setChordLength(c), std::invalid_argument);
        EXPECT_DOUBLE_EQ(foil.getChordLength(), chord);
    }
}

TEST(AirfoilTest, SetSurfacesUpdatesBothSurfacesAndGeometry) {
    Airfoil foil = symmetric();
    foil.setSurfaces(openUpper, openLower);
    EXPECT_EQ(foil.getUpperSurface(), openUpper);
    EXPECT_EQ(foil.getLowerSurface(), openLower);
    EXPECT_EQ(foil.getPointCount(), 4u);
    EXPECT_NEAR(foil.getThicknessAt(1.0), 0.05, tolerance);
    EXPECT_EQ(foil.getName(), "Symmetric");
    EXPECT_DOUBLE_EQ(foil.getChordLength(), chord);
}

TEST(AirfoilTest, SetSurfacesRejectsInvalidGeometryAndPreservesState) {
    Airfoil foil = symmetric();
    const double area = foil.getArea();
    const double perimeter = foil.getPerimeter();
    EXPECT_THROW(foil.setSurfaces(openUpper, Surface{}), std::invalid_argument);
    EXPECT_EQ(foil.getUpperSurface(), upper);
    EXPECT_EQ(foil.getLowerSurface(), lower);
    EXPECT_THROW(foil.setSurfaces(lower, upper), std::invalid_argument);
    EXPECT_EQ(foil.getUpperSurface(), upper);
    EXPECT_EQ(foil.getLowerSurface(), lower);
    EXPECT_DOUBLE_EQ(foil.getArea(), area);
    EXPECT_DOUBLE_EQ(foil.getPerimeter(), perimeter);
}

TEST(AirfoilTest, SetSurfacesAcceptsReferencesToItsOwnSurfaces) {
    Airfoil foil = symmetric();
    foil.setSurfaces(foil.getUpperSurface(), foil.getLowerSurface());
    EXPECT_EQ(foil.getUpperSurface(), upper);
    EXPECT_EQ(foil.getLowerSurface(), lower);
}

TEST(AirfoilTest, SetSurfacesCopiesInputVectors) {
    Airfoil foil = symmetric();
    auto u = openUpper;
    auto l = openLower;
    foil.setSurfaces(u, l);
    u.back().y = 0.25;
    l.back().y = -0.25;
    EXPECT_EQ(foil.getUpperSurface(), openUpper);
    EXPECT_EQ(foil.getLowerSurface(), openLower);
}

// ============================================================
// Leading and trailing edges
// ============================================================

TEST(AirfoilTest, LeadingEdgeIsNormalizedOrigin) {
    expectPoint(symmetric().getLeadingEdge(), {0, 0});
}

TEST(AirfoilTest, ClosedTrailingEdgeIsNormalizedEndpoint) {
    expectPoint(symmetric().getTrailingEdge(), {1, 0});
}

TEST(AirfoilTest, OpenTrailingEdgeIsMidpointOfEndpoints) {
    expectPoint(openProfile().getTrailingEdge(), {1, 0});
}

TEST(AirfoilTest, TiltedTrailingEdgeIsMidpointOfEndpoints) {
    const Airfoil foil("Tilted TE", chord, tiltedUpper, tiltedLower);
    expectPoint(foil.getTrailingEdge(), {1, 0});
}

// ============================================================
// Thickness and vertical intersections
// ============================================================

TEST(AirfoilTest, ThicknessAtStoredVertex) {
    EXPECT_NEAR(symmetric().getThicknessAt(0.5), 0.05, tolerance);
}

TEST(AirfoilTest, ThicknessInterpolatesBetweenVertices) {
    const Airfoil foil = symmetric();
    EXPECT_NEAR(foil.getThicknessAt(0.25), 0.025, tolerance);
    EXPECT_NEAR(foil.getThicknessAt(0.75), 0.025, tolerance);
}

TEST(AirfoilTest, ClosedProfileThicknessAtChordEndpoints) {
    const Airfoil foil = symmetric();
    EXPECT_NEAR(foil.getThicknessAt(0.0), 0.0, tolerance);
    EXPECT_NEAR(foil.getThicknessAt(1.0), 0.0, tolerance);
}

TEST(AirfoilTest, OpenTrailingEdgeHasNonzeroThickness) {
    const Airfoil foil = openProfile();
    EXPECT_NEAR(foil.getThicknessAt(0.0), 0.0, tolerance);
    EXPECT_NEAR(foil.getThicknessAt(0.5), 0.025, tolerance);
    EXPECT_NEAR(foil.getThicknessAt(1.0), 0.05, tolerance);
}

TEST(AirfoilTest, ThicknessIncludesTiltedTrailingEdgeConnection) {
    const Airfoil foil("Tilted TE", chord, tiltedUpper, tiltedLower);
    // At x = 1, upper intersection y = 1/9; closing intersection y = 0.
    EXPECT_NEAR(foil.getThicknessAt(1.0), chord / 9.0, tolerance);
    EXPECT_NEAR(foil.getCamberAt(1.0), chord / 18.0, tolerance);
}

TEST(AirfoilTest, VerticalSegmentContributesBothEndpoints) {
    const Airfoil foil("Vertical segment", chord,
                       {
                           {0, 0}, {0.25, 0.125}, {0.25, 0.25},
                           {0.75, 0.125}, {1, 0}
                       }, lower);
    // At x = 0.25, normalized bounds are [-0.0625, 0.25].
    EXPECT_NEAR(foil.getThicknessAt(0.25), 0.0625, tolerance);
}

TEST(AirfoilTest, SupportsNonMonotonicLeadingEdgeCoordinates) {
    const Airfoil foil("Overhanging nose", chord,
                       {{0, 0}, {-0.125, 0.125}, {0.25, 0.25}, {1, 0}}, lower);
    // At x = 0, the nominal LE is at y = 0; the upper overhang is at y = 1/6.
    expectPoint(foil.getLeadingEdge(), {0, 0});
    EXPECT_NEAR(foil.getThicknessAt(0.0), chord / 6.0, tolerance);
}

TEST(AirfoilTest, ThicknessRejectsInvalidQueryCoordinates) {
    const Airfoil foil = symmetric();
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (double x: {-0.001, 1.001, inf, -inf, nan}) {
        SCOPED_TRACE(x);
        EXPECT_THROW((void)foil.getThicknessAt(x), std::invalid_argument);
    }
}

TEST(AirfoilTest, MaximumThicknessOfSymmetricProfile) {
    EXPECT_NEAR(symmetric().getMaxThickness(), 0.05, tolerance);
}

TEST(AirfoilTest, MaximumThicknessCanOccurAtLowerSurfaceVertex) {
    // The maximum is at x = 0.25, absent from the upper surface.
    EXPECT_NEAR(negativeCamber().getMaxThickness(), 0.0625, tolerance);
}

TEST(AirfoilTest, MaximumThicknessCanOccurAtTrailingEdge) {
    EXPECT_NEAR(openProfile().getMaxThickness(), 0.05, tolerance);
}

// ============================================================
// Camber (signed vertical-envelope midpoint)
// ============================================================

TEST(AirfoilTest, SymmetricProfileHasZeroCamber) {
    const Airfoil foil = symmetric();
    for (double x: {0.0, 0.125, 0.25, 0.5, 0.75, 1.0}) {
        SCOPED_TRACE(x);
        EXPECT_NEAR(foil.getCamberAt(x), 0.0, tolerance);
    }
    EXPECT_NEAR(foil.getMaxCamber(), 0.0, tolerance);
}

TEST(AirfoilTest, PositiveCamberAtVertexAndInterpolatedPosition) {
    const Airfoil foil("Positive camber", chord,
                       {{0, 0}, {0.5, 0.25}, {1, 0}}, lower);
    EXPECT_NEAR(foil.getCamberAt(0.5), 0.0125, tolerance);
    EXPECT_NEAR(foil.getCamberAt(0.25), 0.00625, tolerance);
    EXPECT_NEAR(foil.getMaxCamber(), 0.0125, tolerance);
}

TEST(AirfoilTest, NegativeCamberPreservesSign) {
    const Airfoil foil = negativeCamber();
    EXPECT_NEAR(foil.getCamberAt(0.25), -0.01875, tolerance);
    EXPECT_NEAR(foil.getMaxCamber(), -0.01875, tolerance);
}

TEST(AirfoilTest, MaximumCamberSelectsLargestAbsoluteMagnitude) {
    const Airfoil foil("Mixed camber", chord,
                       {{0, 0}, {0.25, 0.125}, {0.75, 0.0625}, {1, 0}},
                       {{0, 0}, {0.25, -0.0625}, {0.75, -0.25}, {1, 0}});
    EXPECT_NEAR(foil.getCamberAt(0.25), 0.00625, tolerance);
    EXPECT_NEAR(foil.getCamberAt(0.75), -0.01875, tolerance);
    EXPECT_NEAR(foil.getMaxCamber(), -0.01875, tolerance);
}

TEST(AirfoilTest, SymmetricOpenProfileCamberAtEndpoints) {
    const Airfoil foil = openProfile();
    EXPECT_NEAR(foil.getCamberAt(0.0), 0.0, tolerance);
    EXPECT_NEAR(foil.getCamberAt(1.0), 0.0, tolerance);
}

TEST(AirfoilTest, CamberRejectsInvalidQueryCoordinates) {
    const Airfoil foil = symmetric();
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (double x: {-0.001, 1.001, inf, -inf, nan}) {
        SCOPED_TRACE(x);
        EXPECT_THROW((void)foil.getCamberAt(x), std::invalid_argument);
    }
}

// ============================================================
// Area, perimeter and physical scaling
// ============================================================

TEST(AirfoilTest, AreaOfClosedDiamondProfile) {
    // Normalized diagonals: 1 and 0.25; normalized area = 0.125.
    EXPECT_NEAR(symmetric().getArea(), 0.005, tolerance);
}

TEST(AirfoilTest, AreaIncludesOpenTrailingEdge) {
    // Triangle: normalized base 0.25, height 1.
    EXPECT_NEAR(openProfile().getArea(), 0.005, tolerance);
}

TEST(AirfoilTest, PerimeterOfClosedDiamondProfile) {
    const double expected = 4.0 * std::hypot(0.5, 0.125) * chord;
    EXPECT_NEAR(symmetric().getPerimeter(), expected, tolerance);
}

TEST(AirfoilTest, PerimeterIncludesOpenTrailingEdge) {
    const double expected = (2.0 * std::hypot(1.0, 0.125) + 0.25) * chord;
    EXPECT_NEAR(openProfile().getPerimeter(), expected, tolerance);
}

TEST(AirfoilTest, PerimeterIncludesTiltedTrailingEdge) {
    const Airfoil foil("Tilted TE", chord, tiltedUpper, tiltedLower);
    const double expected = (std::hypot(1.125, 0.125) +
                             std::hypot(0.875, 0.125) +
                             std::hypot(0.25, 0.25)) * chord;
    EXPECT_NEAR(foil.getPerimeter(), expected, tolerance);
}

TEST(AirfoilTest, ChordScalingIsLinearForLengthsAndQuadraticForArea) {
    Airfoil foil = negativeCamber();
    const double thickness = foil.getThicknessAt(0.25);
    const double maxThickness = foil.getMaxThickness();
    const double camber = foil.getCamberAt(0.25);
    const double maxCamber = foil.getMaxCamber();
    const double area = foil.getArea();
    const double perimeter = foil.getPerimeter();

    foil.setChordLength(2.0 * chord);
    EXPECT_NEAR(foil.getThicknessAt(0.25), 2.0 * thickness, tolerance);
    EXPECT_NEAR(foil.getMaxThickness(), 2.0 * maxThickness, tolerance);
    EXPECT_NEAR(foil.getCamberAt(0.25), 2.0 * camber, tolerance);
    EXPECT_NEAR(foil.getMaxCamber(), 2.0 * maxCamber, tolerance);
    EXPECT_NEAR(foil.getArea(), 4.0 * area, tolerance);
    EXPECT_NEAR(foil.getPerimeter(), 2.0 * perimeter, tolerance);
}
