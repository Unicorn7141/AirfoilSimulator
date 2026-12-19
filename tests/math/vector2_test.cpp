///
/// Created by Harel on 16/12/2026.
///

/// Unit tests for core/math/vector2.h: arithmetic, zero-division and zero-vector
/// exceptions, dot/cross products, polar and relative angles, and rotation invariants.

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <stdexcept>

#include "core/math/vector2.h"

using airfoil::math::Vector2;

namespace {
    constexpr double EPSILON = 1e-12;

    void expectVectorNear(
        const Vector2 &actual,
        const Vector2 &expected
    ) {
        EXPECT_NEAR(actual.x, expected.x, EPSILON);
        EXPECT_NEAR(actual.y, expected.y, EPSILON);
    }
}

/// Verify constexpr arithmetic.
static_assert(
    Vector2{1.0, 2.0} + Vector2{3.0, 4.0}
    == Vector2{4.0, 6.0}
);

TEST(Vector2Test, DefaultInitialization) {
    const Vector2 v;

    EXPECT_DOUBLE_EQ(v.x, 0.0);
    EXPECT_DOUBLE_EQ(v.y, 0.0);
}

TEST(Vector2Test, Addition) {
    const Vector2 a{3.0, 4.0};
    const Vector2 b{1.0, 2.0};

    expectVectorNear(a + b, {4.0, 6.0});
}

TEST(Vector2Test, Subtraction) {
    const Vector2 a{3.0, 4.0};
    const Vector2 b{1.0, 2.0};

    expectVectorNear(a - b, {2.0, 2.0});
}

TEST(Vector2Test, UnaryNegation) {
    const Vector2 v{3.0, -4.0};

    expectVectorNear(-v, {-3.0, 4.0});
}

TEST(Vector2Test, ScalarMultiplication) {
    const Vector2 v{3.0, 4.0};

    expectVectorNear(v * 2.0, {6.0, 8.0});
    expectVectorNear(v * -2.0, {-6.0, -8.0});
    expectVectorNear(v * 0.0, {});
}

TEST(Vector2Test, ScalarLeftMultiplication) {
    const Vector2 v{3.0, 4.0};

    expectVectorNear(2.0 * v, {6.0, 8.0});
}

TEST(Vector2Test, ScalarDivision) {
    const Vector2 v{3.0, 4.0};

    expectVectorNear(v / 2.0, {1.5, 2.0});
    expectVectorNear(v / 0.25, {12.0, 16.0});
}

TEST(Vector2Test, DivisionByZero) {
    const Vector2 v{3.0, 4.0};

    EXPECT_THROW((void)(v / 0.0), std::invalid_argument);
    EXPECT_THROW((void)(v / -0.0), std::invalid_argument);
}

TEST(Vector2Test, CompoundAddition) {
    Vector2 a{3.0, 4.0};
    const Vector2 b{1.0, 2.0};

    Vector2 &result = (a += b);

    expectVectorNear(a, {4.0, 6.0});
    EXPECT_EQ(&result, &a);
}

TEST(Vector2Test, CompoundSubtraction) {
    Vector2 a{3.0, 4.0};
    const Vector2 b{1.0, 2.0};

    Vector2 &result = (a -= b);

    expectVectorNear(a, {2.0, 2.0});
    EXPECT_EQ(&result, &a);
}

TEST(Vector2Test, CompoundMultiplication) {
    Vector2 v{3.0, 4.0};

    Vector2 &result = (v *= 2.0);

    expectVectorNear(v, {6.0, 8.0});
    EXPECT_EQ(&result, &v);
}

TEST(Vector2Test, CompoundDivision) {
    Vector2 v{3.0, 4.0};

    Vector2 &result = (v /= 2.0);

    expectVectorNear(v, {1.5, 2.0});
    EXPECT_EQ(&result, &v);
}

TEST(Vector2Test, CompoundDivisionByZero) {
    Vector2 v{3.0, 4.0};

    EXPECT_THROW(v /= 0.0, std::invalid_argument);

    expectVectorNear(v, {3.0, 4.0});
}

TEST(Vector2Test, Equality) {
    const Vector2 a{3.0, 4.0};
    const Vector2 b{3.0, 4.0};
    const Vector2 c{3.0, 5.0};

    EXPECT_EQ(a, b);
    EXPECT_NE(a, c);
}

TEST(Vector2Test, Magnitude) {
    const Vector2 v{3.0, 4.0};

    EXPECT_DOUBLE_EQ(v.magnitude(), 5.0);
    EXPECT_DOUBLE_EQ(Vector2{}.magnitude(), 0.0);
}

TEST(Vector2Test, MagnitudeSquared) {
    const Vector2 v{3.0, 4.0};

    EXPECT_DOUBLE_EQ(v.magnitudeSquared(), 25.0);
}

TEST(Vector2Test, MagnitudeLargeComponents) {
    const Vector2 v{3e200, 4e200};

    EXPECT_TRUE(std::isfinite(v.magnitude()));
    EXPECT_NEAR(v.magnitude() / 1e200, 5.0, EPSILON);
}

TEST(Vector2Test, Normalization) {
    const Vector2 v{3.0, 4.0};
    const Vector2 normalized = v.normalized();

    expectVectorNear(normalized, {0.6, 0.8});

    EXPECT_NEAR(normalized.magnitude(), 1.0, EPSILON);
}

TEST(Vector2Test, NormalizationOfZero) {
    EXPECT_THROW(
        (void)Vector2{}.normalized(),
        std::invalid_argument
    );
}

TEST(Vector2Test, DotProduct) {
    const Vector2 a{1.0, 2.0};
    const Vector2 b{3.0, 4.0};

    EXPECT_DOUBLE_EQ(a.dot(b), 11.0);
}

TEST(Vector2Test, DotProductOfPerpendicularVectors) {
    const Vector2 a{1.0, 0.0};
    const Vector2 b{0.0, 1.0};

    EXPECT_DOUBLE_EQ(a.dot(b), 0.0);
}

TEST(Vector2Test, CrossProduct) {
    const Vector2 a{1.0, 2.0};
    const Vector2 b{3.0, 4.0};

    EXPECT_DOUBLE_EQ(a.cross(b), -2.0);
    EXPECT_DOUBLE_EQ(b.cross(a), 2.0);
    EXPECT_DOUBLE_EQ(a.cross(a), 0.0);
}

TEST(Vector2Test, Distance) {
    const Vector2 a{1.0, 2.0};
    const Vector2 b{4.0, 6.0};

    EXPECT_DOUBLE_EQ(a.distanceTo(b), 5.0);
    EXPECT_DOUBLE_EQ(b.distanceTo(a), 5.0);
    EXPECT_DOUBLE_EQ(a.distanceTo(a), 0.0);
}

TEST(Vector2Test, Perpendicular) {
    const Vector2 v{3.0, 4.0};
    const Vector2 perpendicular = v.perpendicular();

    expectVectorNear(perpendicular, {-4.0, 3.0});

    EXPECT_DOUBLE_EQ(v.dot(perpendicular), 0.0);
    EXPECT_NEAR(
        v.magnitude(),
        perpendicular.magnitude(),
        EPSILON
    );
}

TEST(Vector2Test, Angle) {
    const Vector2 positiveX{1.0, 0.0};
    const Vector2 positiveY{0.0, 1.0};
    const Vector2 negativeX{-1.0, 0.0};
    const Vector2 negativeY{0.0, -1.0};

    EXPECT_NEAR(positiveX.angle(), 0.0, EPSILON);
    EXPECT_NEAR(positiveY.angle(), std::numbers::pi / 2.0, EPSILON);
    EXPECT_NEAR(negativeX.angle(), std::numbers::pi, EPSILON);
    EXPECT_NEAR(negativeY.angle(), -std::numbers::pi / 2.0, EPSILON);
}

TEST(Vector2Test, AngleOfZero) {
    EXPECT_THROW(
        (void)Vector2{}.angle(),
        std::invalid_argument
    );
}

TEST(Vector2Test, AngleBetweenVectors) {
    const Vector2 a{1.0, 0.0};
    const Vector2 b{1.0, 1.0};
    const Vector2 c{0.0, 1.0};
    const Vector2 d{-1.0, 0.0};

    EXPECT_NEAR(a.angleTo(a), 0.0, EPSILON);
    EXPECT_NEAR(a.angleTo(b), std::numbers::pi / 4.0, EPSILON);
    EXPECT_NEAR(a.angleTo(c), std::numbers::pi / 2.0, EPSILON);
    EXPECT_NEAR(a.angleTo(d), std::numbers::pi, EPSILON);
}

TEST(Vector2Test, AngleBetweenVectorsIsUnsigned) {
    const Vector2 a{1.0, 0.0};
    const Vector2 b{0.0, -1.0};

    EXPECT_NEAR(a.angleTo(b), std::numbers::pi / 2.0, EPSILON);
    EXPECT_NEAR(a.angleTo(b), b.angleTo(a), EPSILON);
}

TEST(Vector2Test, AngleBetweenZeroVectors) {
    const Vector2 zero{};
    const Vector2 v{1.0, 2.0};

    EXPECT_THROW((void)zero.angleTo(v), std::invalid_argument);
    EXPECT_THROW((void)v.angleTo(zero), std::invalid_argument);
    EXPECT_THROW((void)zero.angleTo(zero), std::invalid_argument);
}

TEST(Vector2Test, RotationZero) {
    const Vector2 v{3.0, 4.0};

    expectVectorNear(v.rotated(0.0), v);
}

TEST(Vector2Test, RotationNinetyDegrees) {
    const Vector2 v{3.0, 4.0};

    expectVectorNear(
        v.rotated(std::numbers::pi / 2.0),
        {-4.0, 3.0}
    );
}

TEST(Vector2Test, RotationNegativeNinetyDegrees) {
    const Vector2 v{3.0, 4.0};

    expectVectorNear(
        v.rotated(-std::numbers::pi / 2.0),
        {4.0, -3.0}
    );
}

TEST(Vector2Test, RotationOneEightyDegrees) {
    const Vector2 v{3.0, 4.0};

    expectVectorNear(
        v.rotated(std::numbers::pi),
        {-3.0, -4.0}
    );
}

TEST(Vector2Test, RotationFullCircle) {
    const Vector2 v{3.0, 4.0};

    expectVectorNear(
        v.rotated(2.0 * std::numbers::pi),
        v
    );
}

TEST(Vector2Test, RotationPreservesMagnitude) {
    const Vector2 v{3.0, 4.0};

    EXPECT_NEAR(
        v.rotated(0.75).magnitude(),
        v.magnitude(),
        EPSILON
    );
}

TEST(Vector2Test, RotationRoundTrip) {
    const Vector2 v{3.0, 4.0};

    expectVectorNear(
        v.rotated(0.75).rotated(-0.75),
        v
    );
}