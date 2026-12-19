// Unit tests for geometry::NACA4: designation rules, argument validation, cosine
// spacing, symmetry of 00xx sections, 2412 camber recovery, open-TE gap, and scaling.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include "core/geometry/naca4.h"

namespace {
using airfoil::geometry::NACA4;

TEST(NACA4Test, ValidatesDesignations) {
    for (const char* code : {"0012", "2412", "4415"}) {
        EXPECT_TRUE(NACA4::isDesignationValid(code)) << code;
    }
    for (const char* code : {"", "241", "24125", "24A2", "2400", "2012", "0412"}) {
        EXPECT_FALSE(NACA4::isDesignationValid(code)) << code;
    }
}

TEST(NACA4Test, RejectsInvalidInputs) {
    EXPECT_THROW((void)NACA4::generate("24A2", 0.1), std::invalid_argument);
    EXPECT_THROW((void)NACA4::generate("0012", 0.1, 2), std::invalid_argument);
    for (double chord : {0.0, -0.1, std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
        EXPECT_THROW((void)NACA4::generate("0012", chord), std::invalid_argument);
    }
}

TEST(NACA4Test, DefaultGeometryHas150PointsPerSurfaceAndClosedEdges) {
    const auto foil = NACA4::generate("2412", 0.1);
    for (const auto* surface : {&foil.getUpperSurface(), &foil.getLowerSurface()}) {
        ASSERT_EQ(surface->size(), 150u);
        EXPECT_DOUBLE_EQ(surface->front().x, 0.0);
        EXPECT_DOUBLE_EQ(surface->front().y, 0.0);
        EXPECT_DOUBLE_EQ(surface->back().x, 1.0);
        EXPECT_DOUBLE_EQ(surface->back().y, 0.0);
    }
    EXPECT_DOUBLE_EQ(foil.getChordLength(), 0.1);
}

TEST(NACA4Test, Symmetric0012HasMirroredSurfaces) {
    const auto foil = NACA4::generate("0012", 0.1, 101);
    const auto& upper = foil.getUpperSurface();
    const auto& lower = foil.getLowerSurface();
    ASSERT_EQ(upper.size(), lower.size());
    for (std::size_t i = 0; i < upper.size(); ++i) {
        EXPECT_NEAR(upper[i].x, lower[i].x, 1e-12) << i;
        EXPECT_NEAR(upper[i].y, -lower[i].y, 1e-12) << i;
    }
    EXPECT_NEAR(foil.getMaxThickness(), 0.012, 2e-5);
}

TEST(NACA4Test, Symmetric0012UsesCosineSpacing) {
    const auto foil = NACA4::generate("0012", 0.1, 5);
    const auto& upper = foil.getUpperSurface();
    ASSERT_EQ(upper.size(), 5u);
    EXPECT_NEAR(upper[1].x, 0.1464466094, 1e-9);
    EXPECT_NEAR(upper[2].x, 0.5, 1e-9);
    EXPECT_NEAR(upper[3].x, 0.8535533906, 1e-9);
}

TEST(NACA4Test, PairedMidpointsRecover2412Camber) {
    const auto foil = NACA4::generate("2412", 0.1, 150);
    const auto& upper = foil.getUpperSurface();
    const auto& lower = foil.getLowerSurface();
    ASSERT_EQ(upper.size(), lower.size());
    double maxCamber = 0.0;
    double xAtMax = 0.0;
    // Averaging each pair cancels the normal thickness offset.
    for (std::size_t i = 0; i < upper.size(); ++i) {
        const auto midpoint = (upper[i] + lower[i]) / 2.0;
        if (midpoint.y > maxCamber) {
            maxCamber = midpoint.y;
            xAtMax = midpoint.x;
        }
    }
    EXPECT_NEAR(maxCamber, 0.02, 2e-6);
    EXPECT_NEAR(xAtMax, 0.4, 0.006);
}

TEST(NACA4Test, OpenCamberedTrailingEdgeUsesEndpointDistance) {
    constexpr double chord = 0.1; // metres
    const auto foil = NACA4::generate("2412", chord, 150, false);
    const auto& upper = foil.getUpperSurface().back();
    const auto& lower = foil.getLowerSurface().back();
    // The endpoint gap differs from a vertical slice at x/c = 1.
    EXPECT_NEAR(std::hypot(upper.x - lower.x, upper.y - lower.y) * chord, 0.000252, 1e-9);
    EXPECT_NEAR((upper.x + lower.x) / 2.0, 1.0, 1e-12);
    EXPECT_NEAR((upper.y + lower.y) / 2.0, 0.0, 1e-12);
    EXPECT_GT(upper.x, 1.0);
    EXPECT_LT(lower.x, 1.0);
}

TEST(NACA4Test, PhysicalDimensionsScaleWithChord) {
    const auto small = NACA4::generate("2412", 0.1);
    const auto large = NACA4::generate("2412", 0.2);
    ASSERT_GT(small.getArea(), 0.0);
    ASSERT_GT(small.getPerimeter(), 0.0);
    EXPECT_NEAR(large.getMaxThickness(), 2.0 * small.getMaxThickness(), 1e-12);
    EXPECT_NEAR(large.getMaxCamber(), 2.0 * small.getMaxCamber(), 1e-12);
    EXPECT_NEAR(large.getArea(), 4.0 * small.getArea(), 1e-12);
    EXPECT_NEAR(large.getPerimeter(), 2.0 * small.getPerimeter(), 1e-12);
}
} // namespace
