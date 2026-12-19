///
/// Created by Harel on 16/12/2026.
///
/// Unit tests for core/math/vector3.h: arithmetic, right-handed cross products,
/// angles, principal-axis rotations, and Rodrigues arbitrary-axis rotation invariants.

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <stdexcept>

#include "core/math/vector3.h"

using airfoil::math::Vector3;

namespace {
    constexpr double EPSILON = 1e-12;

    void expectVectorNear(
        const Vector3 &actual,
        const Vector3 &expected
    ) {
        EXPECT_NEAR(actual.x, expected.x, EPSILON);
        EXPECT_NEAR(actual.y, expected.y, EPSILON);
        EXPECT_NEAR(actual.z, expected.z, EPSILON);
    }
}

/// Verify constexpr arithmetic.
static_assert(
    Vector3{1.0, 2.0, 3.0} + Vector3{4.0, 5.0, 6.0}
    == Vector3{5.0, 7.0, 9.0}
);

TEST(Vector3Test, DefaultInitialization) {
    const Vector3 v;

    expectVectorNear(v, {});
}

TEST(Vector3Test, Addition) {
    const Vector3 a{1.0, 2.0, 3.0};
    const Vector3 b{4.0, 5.0, 6.0};

    expectVectorNear(a + b, {5.0, 7.0, 9.0});
}

TEST(Vector3Test, Subtraction) {
    const Vector3 a{1.0, 2.0, 3.0};
    const Vector3 b{4.0, 5.0, 6.0};

    expectVectorNear(a - b, {-3.0, -3.0, -3.0});
}

TEST(Vector3Test, UnaryNegation) {
    const Vector3 v{1.0, -2.0, 3.0};

    expectVectorNear(-v, {-1.0, 2.0, -3.0});
}

TEST(Vector3Test, ScalarMultiplication) {
    const Vector3 v{1.0, 2.0, 3.0};

    expectVectorNear(v * 2.0, {2.0, 4.0, 6.0});
    expectVectorNear(v * -2.0, {-2.0, -4.0, -6.0});
    expectVectorNear(v * 0.0, {});
}

TEST(Vector3Test, ScalarLeftMultiplication) {
    const Vector3 v{1.0, 2.0, 3.0};

    expectVectorNear(2.0 * v, {2.0, 4.0, 6.0});
}

TEST(Vector3Test, ScalarDivision) {
    const Vector3 v{2.0, 4.0, 6.0};

    expectVectorNear(v / 2.0, {1.0, 2.0, 3.0});
    expectVectorNear(v / 0.5, {4.0, 8.0, 12.0});
}

TEST(Vector3Test, DivisionByZero) {
    const Vector3 v{1.0, 2.0, 3.0};

    EXPECT_THROW((void)(v / 0.0), std::invalid_argument);
    EXPECT_THROW((void)(v / -0.0), std::invalid_argument);
}

TEST(Vector3Test, CompoundAddition) {
    Vector3 a{1.0, 2.0, 3.0};
    const Vector3 b{4.0, 5.0, 6.0};

    Vector3 &result = (a += b);

    expectVectorNear(a, {5.0, 7.0, 9.0});
    EXPECT_EQ(&result, &a);
}

TEST(Vector3Test, CompoundSubtraction) {
    Vector3 a{1.0, 2.0, 3.0};
    const Vector3 b{4.0, 5.0, 6.0};

    Vector3 &result = (a -= b);

    expectVectorNear(a, {-3.0, -3.0, -3.0});
    EXPECT_EQ(&result, &a);
}

TEST(Vector3Test, CompoundMultiplication) {
    Vector3 v{1.0, 2.0, 3.0};

    Vector3 &result = (v *= 2.0);

    expectVectorNear(v, {2.0, 4.0, 6.0});
    EXPECT_EQ(&result, &v);
}

TEST(Vector3Test, CompoundDivision) {
    Vector3 v{2.0, 4.0, 6.0};

    Vector3 &result = (v /= 2.0);

    expectVectorNear(v, {1.0, 2.0, 3.0});
    EXPECT_EQ(&result, &v);
}

TEST(Vector3Test, CompoundDivisionByZero) {
    Vector3 v{1.0, 2.0, 3.0};

    EXPECT_THROW(v /= 0.0, std::invalid_argument);

    expectVectorNear(v, {1.0, 2.0, 3.0});
}

TEST(Vector3Test, Equality) {
    const Vector3 a{1.0, 2.0, 3.0};
    const Vector3 b{1.0, 2.0, 3.0};
    const Vector3 c{1.0, 2.0, 4.0};

    EXPECT_EQ(a, b);
    EXPECT_NE(a, c);
}

TEST(Vector3Test, Magnitude) {
    const Vector3 v{2.0, 3.0, 6.0};

    EXPECT_NEAR(v.magnitude(), 7.0, EPSILON);
    EXPECT_DOUBLE_EQ(Vector3{}.magnitude(), 0.0);
}

TEST(Vector3Test, MagnitudeSquared) {
    const Vector3 v{2.0, 3.0, 6.0};

    EXPECT_DOUBLE_EQ(v.magnitudeSquared(), 49.0);
}

TEST(Vector3Test, MagnitudeLargeComponents) {
    const Vector3 v{2e200, 3e200, 6e200};

    EXPECT_TRUE(std::isfinite(v.magnitude()));
    EXPECT_NEAR(v.magnitude() / 1e200, 7.0, EPSILON);
}

TEST(Vector3Test, Normalization) {
    const Vector3 v{2.0, 3.0, 6.0};
    const Vector3 normalized = v.normalized();

    expectVectorNear(
        normalized,
        {2.0 / 7.0, 3.0 / 7.0, 6.0 / 7.0}
    );

    EXPECT_NEAR(normalized.magnitude(), 1.0, EPSILON);
}

TEST(Vector3Test, NormalizationOfZero) {
    EXPECT_THROW(
        (void)Vector3{}.normalized(),
        std::invalid_argument
    );
}

TEST(Vector3Test, DotProduct) {
    const Vector3 a{1.0, 2.0, 3.0};
    const Vector3 b{4.0, 5.0, 6.0};

    EXPECT_DOUBLE_EQ(a.dot(b), 32.0);
}

TEST(Vector3Test, DotProductOfPerpendicularVectors) {
    const Vector3 a{1.0, 0.0, 0.0};
    const Vector3 b{0.0, 1.0, 0.0};

    EXPECT_DOUBLE_EQ(a.dot(b), 0.0);
}

TEST(Vector3Test, CrossProduct) {
    const Vector3 a{1.0, 2.0, 3.0};
    const Vector3 b{4.0, 5.0, 6.0};

    expectVectorNear(a.cross(b), {-3.0, 6.0, -3.0});
}

TEST(Vector3Test, CrossProductRightHandRule) {
    const Vector3 x{1.0, 0.0, 0.0};
    const Vector3 y{0.0, 1.0, 0.0};
    const Vector3 z{0.0, 0.0, 1.0};

    expectVectorNear(x.cross(y), z);
    expectVectorNear(y.cross(z), x);
    expectVectorNear(z.cross(x), y);
}

TEST(Vector3Test, CrossProductAnticommutativity) {
    const Vector3 a{1.0, 2.0, 3.0};
    const Vector3 b{4.0, 5.0, 6.0};

    expectVectorNear(a.cross(b), -b.cross(a));
}

TEST(Vector3Test, CrossProductParallelVectors) {
    const Vector3 a{1.0, 2.0, 3.0};
    const Vector3 b{2.0, 4.0, 6.0};

    expectVectorNear(a.cross(b), {});
    expectVectorNear(a.cross(a), {});
}

TEST(Vector3Test, CrossProductPerpendicularToInputs) {
    const Vector3 a{1.0, 2.0, 3.0};
    const Vector3 b{4.0, 5.0, 6.0};
    const Vector3 cross = a.cross(b);

    EXPECT_NEAR(cross.dot(a), 0.0, EPSILON);
    EXPECT_NEAR(cross.dot(b), 0.0, EPSILON);
}

TEST(Vector3Test, Distance) {
    const Vector3 a{1.0, 2.0, 3.0};
    const Vector3 b{3.0, 5.0, 9.0};

    EXPECT_NEAR(a.distanceTo(b), 7.0, EPSILON);
    EXPECT_NEAR(b.distanceTo(a), 7.0, EPSILON);
    EXPECT_DOUBLE_EQ(a.distanceTo(a), 0.0);
}

TEST(Vector3Test, AngleBetweenIdenticalVectors) {
    const Vector3 v{1.0, 2.0, 3.0};

    EXPECT_NEAR(v.angleTo(v), 0.0, EPSILON);
}

TEST(Vector3Test, AngleBetweenPerpendicularVectors) {
    const Vector3 a{1.0, 0.0, 0.0};
    const Vector3 b{0.0, 0.0, 1.0};

    EXPECT_NEAR(
        a.angleTo(b),
        std::numbers::pi / 2.0,
        EPSILON
    );
}

TEST(Vector3Test, AngleBetweenOppositeVectors) {
    const Vector3 v{1.0, 2.0, 3.0};

    EXPECT_NEAR(v.angleTo(-v), std::numbers::pi, EPSILON);
}

TEST(Vector3Test, AngleBetweenVectorsFortyFiveDegrees) {
    const Vector3 a{1.0, 0.0, 0.0};
    const Vector3 b{1.0, 1.0, 0.0};

    EXPECT_NEAR(
        a.angleTo(b),
        std::numbers::pi / 4.0,
        EPSILON
    );
}

TEST(Vector3Test, AngleBetweenVectorsIsSymmetric) {
    const Vector3 a{1.0, 2.0, 3.0};
    const Vector3 b{4.0, 5.0, 6.0};

    EXPECT_NEAR(a.angleTo(b), b.angleTo(a), EPSILON);
}

TEST(Vector3Test, AngleBetweenZeroVectors) {
    const Vector3 zero{};
    const Vector3 v{1.0, 2.0, 3.0};

    EXPECT_THROW((void)zero.angleTo(v), std::invalid_argument);
    EXPECT_THROW((void)v.angleTo(zero), std::invalid_argument);
    EXPECT_THROW((void)zero.angleTo(zero), std::invalid_argument);
}

TEST(Vector3Test, RotationX) {
    const Vector3 v{1.0, 2.0, 3.0};

    expectVectorNear(
        v.rotatedX(std::numbers::pi / 2.0),
        {1.0, -3.0, 2.0}
    );
}

TEST(Vector3Test, RotationY) {
    const Vector3 v{1.0, 2.0, 3.0};

    expectVectorNear(
        v.rotatedY(std::numbers::pi / 2.0),
        {3.0, 2.0, -1.0}
    );
}

TEST(Vector3Test, RotationZ) {
    const Vector3 v{1.0, 2.0, 3.0};

    expectVectorNear(
        v.rotatedZ(std::numbers::pi / 2.0),
        {-2.0, 1.0, 3.0}
    );
}

TEST(Vector3Test, RotationNegativeAngles) {
    const Vector3 v{1.0, 2.0, 3.0};
    constexpr double angle = -std::numbers::pi / 2.0;

    expectVectorNear(v.rotatedX(angle), {1.0, 3.0, -2.0});
    expectVectorNear(v.rotatedY(angle), {-3.0, 2.0, 1.0});
    expectVectorNear(v.rotatedZ(angle), {2.0, -1.0, 3.0});
}

TEST(Vector3Test, RotationZero) {
    const Vector3 v{1.0, 2.0, 3.0};

    expectVectorNear(v.rotatedX(0.0), v);
    expectVectorNear(v.rotatedY(0.0), v);
    expectVectorNear(v.rotatedZ(0.0), v);
}

TEST(Vector3Test, RotationFullCircle) {
    const Vector3 v{1.0, 2.0, 3.0};
    constexpr double angle = 2.0 * std::numbers::pi;

    expectVectorNear(v.rotatedX(angle), v);
    expectVectorNear(v.rotatedY(angle), v);
    expectVectorNear(v.rotatedZ(angle), v);
}

TEST(Vector3Test, RotationPreservesMagnitude) {
    const Vector3 v{1.0, 2.0, 3.0};

    EXPECT_NEAR(v.rotatedX(0.75).magnitude(), v.magnitude(), EPSILON);
    EXPECT_NEAR(v.rotatedY(0.75).magnitude(), v.magnitude(), EPSILON);
    EXPECT_NEAR(v.rotatedZ(0.75).magnitude(), v.magnitude(), EPSILON);
}

TEST(Vector3Test, ArbitraryRotationMatchesPrincipalAxes) {
    const Vector3 v{1.0, 2.0, 3.0};

    constexpr double angle = 0.75;

    expectVectorNear(
        v.rotated({1.0, 0.0, 0.0}, angle),
        v.rotatedX(angle)
    );

    expectVectorNear(
        v.rotated({0.0, 1.0, 0.0}, angle),
        v.rotatedY(angle)
    );

    expectVectorNear(
        v.rotated({0.0, 0.0, 1.0}, angle),
        v.rotatedZ(angle)
    );
}

TEST(Vector3Test, ArbitraryRotationNonUnitAxis) {
    const Vector3 v{1.0, 0.0, 0.0};

    expectVectorNear(
        v.rotated({0.0, 0.0, 5.0}, std::numbers::pi / 2.0),
        {0.0, 1.0, 0.0}
    );
}

TEST(Vector3Test, ArbitraryRotationDiagonalAxis) {
    const Vector3 v{1.0, 0.0, 0.0};

    expectVectorNear(
        v.rotated(
            {1.0, 1.0, 1.0},
            2.0 * std::numbers::pi / 3.0
        ),
        {0.0, 1.0, 0.0}
    );
}

TEST(Vector3Test, ArbitraryRotationPreservesMagnitude) {
    const Vector3 v{1.0, 2.0, 3.0};
    const Vector3 axis{2.0, 3.0, 4.0};

    EXPECT_NEAR(
        v.rotated(axis, 0.75).magnitude(),
        v.magnitude(),
        EPSILON
    );
}

TEST(Vector3Test, ArbitraryRotationPreservesAxisComponent) {
    const Vector3 v{1.0, 2.0, 3.0};
    const Vector3 axis{2.0, 3.0, 4.0};

    const Vector3 k = axis.normalized();
    const Vector3 rotated = v.rotated(axis, 0.75);

    EXPECT_NEAR(rotated.dot(k), v.dot(k), EPSILON);
}

TEST(Vector3Test, ArbitraryRotationRoundTrip) {
    const Vector3 v{1.0, 2.0, 3.0};
    const Vector3 axis{2.0, 3.0, 4.0};

    expectVectorNear(
        v.rotated(axis, 0.75).rotated(axis, -0.75),
        v
    );
}

TEST(Vector3Test, ArbitraryRotationParallelToAxis) {
    const Vector3 v{1.0, 2.0, 3.0};

    expectVectorNear(v.rotated(v, 0.75), v);
}

TEST(Vector3Test, ArbitraryRotationZeroAngle) {
    const Vector3 v{1.0, 2.0, 3.0};

    expectVectorNear(
        v.rotated({2.0, 3.0, 4.0}, 0.0),
        v
    );
}

TEST(Vector3Test, ArbitraryRotationZeroAxis) {
    const Vector3 v{1.0, 2.0, 3.0};

    EXPECT_THROW(
        (void)v.rotated({}, std::numbers::pi / 2.0),
        std::invalid_argument
    );
}