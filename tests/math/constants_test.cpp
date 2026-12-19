///
/// Created by Harel on 16/12/2026.
///

/// Unit tests for core/math/constants.h: constant values against std::numbers,
/// degree/radian conversions at reference angles, and round-trip accuracy.

#include <gtest/gtest.h>

#include <numbers>

#include "core/math/constants.h"

using namespace airfoil::math;

namespace {
    constexpr double EPSILON = 1e-12;
}

/// Verify compile-time evaluation.
static_assert(degreesToRadians(0.0) == 0.0);
static_assert(radiansToDegrees(0.0) == 0.0);

TEST(ConstantsTest, Pi) {
    EXPECT_DOUBLE_EQ(constants::PI, std::numbers::pi);
}

TEST(ConstantsTest, TwoPi) {
    EXPECT_DOUBLE_EQ(constants::TWO_PI, 2.0 * std::numbers::pi);
}

TEST(ConstantsTest, HalfPi) {
    EXPECT_DOUBLE_EQ(constants::HALF_PI, std::numbers::pi / 2.0);
}

TEST(ConstantsTest, InversePi) {
    EXPECT_DOUBLE_EQ(constants::INV_PI, 1.0 / std::numbers::pi);
}

TEST(ConstantsTest, DegreesToRadiansFactor) {
    EXPECT_DOUBLE_EQ(constants::DEG_TO_RAD, std::numbers::pi / 180.0);
}

TEST(ConstantsTest, RadiansToDegreesFactor) {
    EXPECT_DOUBLE_EQ(constants::RAD_TO_DEG, 180.0 / std::numbers::pi);
}

TEST(ConstantsTest, DegreesToRadiansZero) {
    EXPECT_DOUBLE_EQ(degreesToRadians(0.0), 0.0);
}

TEST(ConstantsTest, DegreesToRadiansThirty) {
    EXPECT_NEAR(degreesToRadians(30.0), std::numbers::pi / 6.0, EPSILON);
}

TEST(ConstantsTest, DegreesToRadiansFortyFive) {
    EXPECT_NEAR(degreesToRadians(45.0), std::numbers::pi / 4.0, EPSILON);
}

TEST(ConstantsTest, DegreesToRadiansNinety) {
    EXPECT_NEAR(degreesToRadians(90.0), std::numbers::pi / 2.0, EPSILON);
}

TEST(ConstantsTest, DegreesToRadiansOneEighty) {
    EXPECT_NEAR(degreesToRadians(180.0), std::numbers::pi, EPSILON);
}

TEST(ConstantsTest, DegreesToRadiansTwoSeventy) {
    EXPECT_NEAR(degreesToRadians(270.0), 1.5 * std::numbers::pi, EPSILON);
}

TEST(ConstantsTest, DegreesToRadiansThreeSixty) {
    EXPECT_NEAR(degreesToRadians(360.0), 2.0 * std::numbers::pi, EPSILON);
}

TEST(ConstantsTest, DegreesToRadiansNegative) {
    EXPECT_NEAR(degreesToRadians(-90.0), -std::numbers::pi / 2.0, EPSILON);
}

TEST(ConstantsTest, RadiansToDegreesZero) {
    EXPECT_DOUBLE_EQ(radiansToDegrees(0.0), 0.0);
}

TEST(ConstantsTest, RadiansToDegreesHalfPi) {
    EXPECT_NEAR(radiansToDegrees(std::numbers::pi / 2.0), 90.0, EPSILON);
}

TEST(ConstantsTest, RadiansToDegreesPi) {
    EXPECT_NEAR(radiansToDegrees(std::numbers::pi), 180.0, EPSILON);
}

TEST(ConstantsTest, RadiansToDegreesTwoPi) {
    EXPECT_NEAR(radiansToDegrees(2.0 * std::numbers::pi), 360.0, EPSILON);
}

TEST(ConstantsTest, RadiansToDegreesNegative) {
    EXPECT_NEAR(radiansToDegrees(-std::numbers::pi), -180.0, EPSILON);
}

TEST(ConstantsTest, DegreesRoundTrip) {
    constexpr double degrees = 37.5;

    EXPECT_NEAR(
        radiansToDegrees(degreesToRadians(degrees)),
        degrees,
        EPSILON
    );
}

TEST(ConstantsTest, RadiansRoundTrip) {
    constexpr double radians = 1.2345;

    EXPECT_NEAR(
        degreesToRadians(radiansToDegrees(radians)),
        radians,
        EPSILON
    );
}