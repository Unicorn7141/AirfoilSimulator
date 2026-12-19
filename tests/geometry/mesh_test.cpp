///
/// Created by Harel on 19/12/2026.
///

#include <gtest/gtest.h>

#include "core/geometry/mesh.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace {

    using airfoil::geometry::Mesh;
    using airfoil::geometry::Triangle;
    using airfoil::geometry::BoundingBox;
    using airfoil::math::Vector3;

    constexpr double tolerance = 1e-12;
    constexpr double infinity = std::numeric_limits<double>::infinity();
    constexpr double quietNaN = std::numeric_limits<double>::quiet_NaN();

    void expectVector(
        const Vector3 &actual,
        const Vector3 &expected,
        const double epsilon = tolerance
    ) {
        EXPECT_NEAR(actual.x, expected.x, epsilon);
        EXPECT_NEAR(actual.y, expected.y, epsilon);
        EXPECT_NEAR(actual.z, expected.z, epsilon);
    }

    void expectTriangle(
        const Triangle &actual,
        const Triangle &expected
    ) {
        EXPECT_EQ(actual.a, expected.a);
        EXPECT_EQ(actual.b, expected.b);
        EXPECT_EQ(actual.c, expected.c);
    }

    Mesh makeTriangle() {
        Mesh mesh;

        mesh.addVertex({0.0, 0.0, 0.0});
        mesh.addVertex({2.0, 0.0, 0.0});
        mesh.addVertex({0.0, 3.0, 0.0});

        mesh.addTriangle({0, 1, 2});

        return mesh;
    }

    Mesh makeSquare() {
        Mesh mesh;

        mesh.addVertex({0.0, 0.0, 0.0});
        mesh.addVertex({1.0, 0.0, 0.0});
        mesh.addVertex({1.0, 1.0, 0.0});
        mesh.addVertex({0.0, 1.0, 0.0});

        mesh.addTriangle({0, 1, 2});
        mesh.addTriangle({0, 2, 3});

        return mesh;
    }

    Mesh makeTetrahedron(const bool reverseWinding = false) {
        Mesh mesh;

        mesh.addVertex({0.0, 0.0, 0.0});
        mesh.addVertex({1.0, 0.0, 0.0});
        mesh.addVertex({0.0, 1.0, 0.0});
        mesh.addVertex({0.0, 0.0, 1.0});

        const Triangle faces[] = {
            {0, 2, 1},
            {0, 1, 3},
            {0, 3, 2},
            {1, 2, 3}
        };

        for (auto face : faces) {
            if (reverseWinding)
                std::swap(face.b, face.c);

            mesh.addTriangle(face);
        }

        return mesh;
    }

    Mesh makeCube(
        const double side = 1.0,
        const Vector3 &origin = {0.0, 0.0, 0.0},
        const bool reverseWinding = false,
        const int omittedTriangle = -1,
        const int reversedTriangle = -1
    ) {
        Mesh mesh;

        mesh.reserve(8, 12);

        const Vector3 points[] = {
            {0.0,  0.0,  0.0},
            {side, 0.0,  0.0},
            {side, side, 0.0},
            {0.0,  side, 0.0},

            {0.0,  0.0,  side},
            {side, 0.0,  side},
            {side, side, side},
            {0.0,  side, side}
        };

        for (const auto &point : points)
            mesh.addVertex(point + origin);

        const Triangle faces[] = {
            // Bottom: -Z
            {0, 2, 1},
            {0, 3, 2},

            // Top: +Z
            {4, 5, 6},
            {4, 6, 7},

            // Front: -Y
            {0, 1, 5},
            {0, 5, 4},

            // Back: +Y
            {3, 7, 6},
            {3, 6, 2},

            // Left: -X
            {0, 4, 7},
            {0, 7, 3},

            // Right: +X
            {1, 2, 6},
            {1, 6, 5}
        };

        for (int i = 0; i < 12; ++i) {
            if (i == omittedTriangle)
                continue;

            auto face = faces[i];

            if (reverseWinding != (i == reversedTriangle))
                std::swap(face.b, face.c);

            mesh.addTriangle(face);
        }

        return mesh;
    }

}


// ============================================================
// Construction
// ============================================================

TEST(MeshTest, DefaultConstructorCreatesEmptyMesh) {
    const Mesh mesh;

    EXPECT_TRUE(mesh.isEmpty());
    EXPECT_EQ(mesh.getVertexCount(), 0u);
    EXPECT_EQ(mesh.getTriangleCount(), 0u);
}

TEST(MeshTest, DefaultConstructorCreatesEmptyContainers) {
    const Mesh mesh;

    EXPECT_TRUE(mesh.getVertices().empty());
    EXPECT_TRUE(mesh.getTriangles().empty());
}

TEST(MeshTest, DefaultConstructorCreatesZeroSurfaceArea) {
    const Mesh mesh;

    EXPECT_DOUBLE_EQ(mesh.getSurfaceArea(), 0.0);
}

TEST(MeshTest, DefaultConstructorCreatesZeroSignedVolume) {
    const Mesh mesh;

    EXPECT_DOUBLE_EQ(mesh.getSignedVolume(), 0.0);
}

TEST(MeshTest, EmptyMeshIsNotWatertight) {
    const Mesh mesh;

    EXPECT_FALSE(mesh.isWatertight());
}

TEST(MeshTest, EmptyMeshHasConsistentWinding) {
    const Mesh mesh;

    EXPECT_TRUE(mesh.hasConsistentWinding());
}


// ============================================================
// Vertex insertion
// ============================================================

TEST(MeshTest, AddsFirstVertex) {
    Mesh mesh;

    EXPECT_EQ(mesh.addVertex({1.0, 2.0, 3.0}), 0u);
    EXPECT_EQ(mesh.getVertexCount(), 1u);
    EXPECT_FALSE(mesh.isEmpty());

    expectVector(mesh.getVertices().front(), {1.0, 2.0, 3.0});
}

TEST(MeshTest, ReturnsSequentialVertexIndices) {
    Mesh mesh;

    EXPECT_EQ(mesh.addVertex({0.0, 0.0, 0.0}), 0u);
    EXPECT_EQ(mesh.addVertex({1.0, 0.0, 0.0}), 1u);
    EXPECT_EQ(mesh.addVertex({0.0, 1.0, 0.0}), 2u);
    EXPECT_EQ(mesh.addVertex({0.0, 0.0, 1.0}), 3u);

    EXPECT_EQ(mesh.getVertexCount(), 4u);
}

TEST(MeshTest, AcceptsNegativeCoordinates) {
    Mesh mesh;

    mesh.addVertex({-1.0, -2.0, -3.0});

    expectVector(mesh.getVertices().front(), {-1.0, -2.0, -3.0});
}

TEST(MeshTest, AcceptsZeroCoordinates) {
    Mesh mesh;

    EXPECT_NO_THROW(mesh.addVertex({0.0, 0.0, 0.0}));
    EXPECT_EQ(mesh.getVertexCount(), 1u);
}

TEST(MeshTest, AcceptsDuplicateVertices) {
    Mesh mesh;

    EXPECT_EQ(mesh.addVertex({1.0, 2.0, 3.0}), 0u);
    EXPECT_EQ(mesh.addVertex({1.0, 2.0, 3.0}), 1u);

    EXPECT_EQ(mesh.getVertexCount(), 2u);

    expectVector(mesh.getVertices()[0], mesh.getVertices()[1]);
}

TEST(MeshTest, PreservesVertexInsertionOrder) {
    Mesh mesh;

    mesh.addVertex({3.0, 2.0, 1.0});
    mesh.addVertex({6.0, 5.0, 4.0});
    mesh.addVertex({9.0, 8.0, 7.0});

    ASSERT_EQ(mesh.getVertexCount(), 3u);

    expectVector(mesh.getVertices()[0], {3.0, 2.0, 1.0});
    expectVector(mesh.getVertices()[1], {6.0, 5.0, 4.0});
    expectVector(mesh.getVertices()[2], {9.0, 8.0, 7.0});
}


// ============================================================
// Vertex validation
// ============================================================

TEST(MeshTest, RejectsNaNXCoordinate) {
    Mesh mesh;

    EXPECT_THROW(
        mesh.addVertex({quietNaN, 0.0, 0.0}),
        std::invalid_argument
    );
}

TEST(MeshTest, RejectsNaNYCoordinate) {
    Mesh mesh;

    EXPECT_THROW(
        mesh.addVertex({0.0, quietNaN, 0.0}),
        std::invalid_argument
    );
}

TEST(MeshTest, RejectsNaNZCoordinate) {
    Mesh mesh;

    EXPECT_THROW(
        mesh.addVertex({0.0, 0.0, quietNaN}),
        std::invalid_argument
    );
}

TEST(MeshTest, RejectsPositiveInfinityInEveryCoordinate) {
    Mesh mesh;

    EXPECT_THROW(mesh.addVertex({infinity, 0.0, 0.0}), std::invalid_argument);
    EXPECT_THROW(mesh.addVertex({0.0, infinity, 0.0}), std::invalid_argument);
    EXPECT_THROW(mesh.addVertex({0.0, 0.0, infinity}), std::invalid_argument);

    EXPECT_TRUE(mesh.isEmpty());
}

TEST(MeshTest, RejectsNegativeInfinityInEveryCoordinate) {
    Mesh mesh;

    EXPECT_THROW(mesh.addVertex({-infinity, 0.0, 0.0}), std::invalid_argument);
    EXPECT_THROW(mesh.addVertex({0.0, -infinity, 0.0}), std::invalid_argument);
    EXPECT_THROW(mesh.addVertex({0.0, 0.0, -infinity}), std::invalid_argument);

    EXPECT_TRUE(mesh.isEmpty());
}

TEST(MeshTest, FailedVertexInsertionPreservesExistingGeometry) {
    auto mesh = makeTriangle();

    EXPECT_THROW(
        mesh.addVertex({0.0, quietNaN, 0.0}),
        std::invalid_argument
    );

    EXPECT_EQ(mesh.getVertexCount(), 3u);
    EXPECT_EQ(mesh.getTriangleCount(), 1u);
    EXPECT_NEAR(mesh.getSurfaceArea(), 3.0, tolerance);

    expectTriangle(mesh.getTriangles().front(), {0, 1, 2});
}


// ============================================================
// Triangle insertion
// ============================================================

TEST(MeshTest, AddsValidTriangle) {
    Mesh mesh;

    mesh.addVertex({0.0, 0.0, 0.0});
    mesh.addVertex({1.0, 0.0, 0.0});
    mesh.addVertex({0.0, 1.0, 0.0});

    EXPECT_EQ(mesh.addTriangle({0, 1, 2}), 0u);
    EXPECT_EQ(mesh.getTriangleCount(), 1u);

    expectTriangle(mesh.getTriangles().front(), {0, 1, 2});
}

TEST(MeshTest, ReturnsSequentialTriangleIndices) {
    Mesh mesh;

    mesh.addVertex({0.0, 0.0, 0.0});
    mesh.addVertex({1.0, 0.0, 0.0});
    mesh.addVertex({1.0, 1.0, 0.0});
    mesh.addVertex({0.0, 1.0, 0.0});

    EXPECT_EQ(mesh.addTriangle({0, 1, 2}), 0u);
    EXPECT_EQ(mesh.addTriangle({0, 2, 3}), 1u);

    EXPECT_EQ(mesh.getTriangleCount(), 2u);
}

TEST(MeshTest, PreservesTriangleInsertionOrder) {
    const auto mesh = makeSquare();

    ASSERT_EQ(mesh.getTriangleCount(), 2u);

    expectTriangle(mesh.getTriangles()[0], {0, 1, 2});
    expectTriangle(mesh.getTriangles()[1], {0, 2, 3});
}

TEST(MeshTest, AcceptsReversedTriangleWinding) {
    auto mesh = makeTriangle();

    EXPECT_NO_THROW(mesh.addTriangle({0, 2, 1}));
    EXPECT_EQ(mesh.getTriangleCount(), 2u);
}

TEST(MeshTest, AcceptsDuplicateTriangles) {
    auto mesh = makeTriangle();

    EXPECT_EQ(mesh.addTriangle({0, 1, 2}), 1u);
    EXPECT_EQ(mesh.getTriangleCount(), 2u);
}

TEST(MeshTest, AcceptsSmallNondegenerateTriangle) {
    Mesh mesh;

    mesh.addVertex({0.0, 0.0, 0.0});
    mesh.addVertex({1e-6, 0.0, 0.0});
    mesh.addVertex({0.0, 1e-6, 0.0});

    EXPECT_NO_THROW(mesh.addTriangle({0, 1, 2}));
    EXPECT_NEAR(mesh.getTriangleArea(0), 5e-13, 1e-25);
}


// ============================================================
// Triangle validation
// ============================================================

TEST(MeshTest, RejectsTriangleWithoutVertices) {
    Mesh mesh;

    EXPECT_THROW(mesh.addTriangle({0, 1, 2}), std::out_of_range);
}

TEST(MeshTest, RejectsOutOfBoundsFirstIndex) {
    auto mesh = makeTriangle();

    EXPECT_THROW(mesh.addTriangle({3, 1, 2}), std::out_of_range);
}

TEST(MeshTest, RejectsOutOfBoundsSecondIndex) {
    auto mesh = makeTriangle();

    EXPECT_THROW(mesh.addTriangle({0, 3, 2}), std::out_of_range);
}

TEST(MeshTest, RejectsOutOfBoundsThirdIndex) {
    auto mesh = makeTriangle();

    EXPECT_THROW(mesh.addTriangle({0, 1, 3}), std::out_of_range);
}

TEST(MeshTest, RejectsMaximumSizeTIndex) {
    auto mesh = makeTriangle();

    EXPECT_THROW(
        mesh.addTriangle({
            0,
            1,
            std::numeric_limits<std::size_t>::max()
        }),
        std::out_of_range
    );
}

TEST(MeshTest, RejectsRepeatedVertexIndices) {
    auto mesh = makeTriangle();

    EXPECT_THROW(mesh.addTriangle({0, 0, 2}), std::invalid_argument);
    EXPECT_THROW(mesh.addTriangle({0, 1, 1}), std::invalid_argument);
    EXPECT_THROW(mesh.addTriangle({0, 1, 0}), std::invalid_argument);
    EXPECT_THROW(mesh.addTriangle({0, 0, 0}), std::invalid_argument);

    EXPECT_EQ(mesh.getTriangleCount(), 1u);
}

TEST(MeshTest, RejectsCollinearVertices) {
    Mesh mesh;

    mesh.addVertex({0.0, 0.0, 0.0});
    mesh.addVertex({1.0, 1.0, 1.0});
    mesh.addVertex({2.0, 2.0, 2.0});

    EXPECT_THROW(mesh.addTriangle({0, 1, 2}), std::invalid_argument);
    EXPECT_EQ(mesh.getTriangleCount(), 0u);
}

TEST(MeshTest, RejectsCoincidentVerticesWithDistinctIndices) {
    Mesh mesh;

    mesh.addVertex({0.0, 0.0, 0.0});
    mesh.addVertex({0.0, 0.0, 0.0});
    mesh.addVertex({1.0, 0.0, 0.0});

    EXPECT_THROW(mesh.addTriangle({0, 1, 2}), std::invalid_argument);
}

TEST(MeshTest, RejectsNonfiniteCrossProductMagnitude) {
    Mesh mesh;

    mesh.addVertex({0.0, 0.0, 0.0});
    mesh.addVertex({1e200, 0.0, 0.0});
    mesh.addVertex({0.0, 1e200, 0.0});

    EXPECT_THROW(mesh.addTriangle({0, 1, 2}), std::invalid_argument);
}

TEST(MeshTest, ValidatesBoundsBeforeRepeatedIndices) {
    Mesh mesh;

    EXPECT_THROW(mesh.addTriangle({0, 0, 0}), std::out_of_range);
}

TEST(MeshTest, FailedTriangleInsertionPreservesGeometry) {
    auto mesh = makeTriangle();

    EXPECT_THROW(mesh.addTriangle({0, 0, 1}), std::invalid_argument);
    EXPECT_THROW(mesh.addTriangle({0, 1, 99}), std::out_of_range);

    EXPECT_EQ(mesh.getVertexCount(), 3u);
    EXPECT_EQ(mesh.getTriangleCount(), 1u);
    EXPECT_NEAR(mesh.getSurfaceArea(), 3.0, tolerance);

    expectTriangle(mesh.getTriangles().front(), {0, 1, 2});
}


// ============================================================
// Triangle normals
// ============================================================

TEST(MeshTest, CalculatesPositiveZNormal) {
    const auto mesh = makeTriangle();

    expectVector(mesh.getTriangleNormal(0), {0.0, 0.0, 1.0});
}

TEST(MeshTest, CalculatesNegativeZNormal) {
    auto mesh = makeTriangle();

    mesh.addTriangle({0, 2, 1});

    expectVector(mesh.getTriangleNormal(1), {0.0, 0.0, -1.0});
}

TEST(MeshTest, CalculatesPositiveXNormal) {
    Mesh mesh;

    mesh.addVertex({0.0, 0.0, 0.0});
    mesh.addVertex({0.0, 2.0, 0.0});
    mesh.addVertex({0.0, 0.0, 3.0});

    mesh.addTriangle({0, 1, 2});

    expectVector(mesh.getTriangleNormal(0), {1.0, 0.0, 0.0});
}

TEST(MeshTest, CalculatesPositiveYNormal) {
    Mesh mesh;

    mesh.addVertex({0.0, 0.0, 0.0});
    mesh.addVertex({0.0, 0.0, 2.0});
    mesh.addVertex({3.0, 0.0, 0.0});

    mesh.addTriangle({0, 1, 2});

    expectVector(mesh.getTriangleNormal(0), {0.0, 1.0, 0.0});
}

TEST(MeshTest, CalculatesNormalForInclinedTriangle) {
    Mesh mesh;

    mesh.addVertex({1.0, 0.0, 0.0});
    mesh.addVertex({0.0, 1.0, 0.0});
    mesh.addVertex({0.0, 0.0, 1.0});

    mesh.addTriangle({0, 1, 2});

    const double component = 1.0 / std::sqrt(3.0);

    expectVector(
        mesh.getTriangleNormal(0),
        {component, component, component}
    );
}

TEST(MeshTest, TriangleNormalHasUnitMagnitude) {
    const auto mesh = makeTetrahedron();

    for (std::size_t i = 0; i < mesh.getTriangleCount(); ++i)
        EXPECT_NEAR(mesh.getTriangleNormal(i).magnitude(), 1.0, tolerance);
}

TEST(MeshTest, TriangleNormalIsPerpendicularToBothEdges) {
    const auto mesh = makeTetrahedron();

    for (std::size_t i = 0; i < mesh.getTriangleCount(); ++i) {
        const auto &triangle = mesh.getTriangles()[i];

        const auto &a = mesh.getVertices()[triangle.a];
        const auto &b = mesh.getVertices()[triangle.b];
        const auto &c = mesh.getVertices()[triangle.c];

        const auto normal = mesh.getTriangleNormal(i);

        EXPECT_NEAR(normal.dot(b - a), 0.0, tolerance);
        EXPECT_NEAR(normal.dot(c - a), 0.0, tolerance);
    }
}

TEST(MeshTest, RejectsInvalidTriangleNormalIndex) {
    const auto mesh = makeTriangle();

    EXPECT_THROW(
        static_cast<void>(mesh.getTriangleNormal(1)),
        std::out_of_range
    );
}

TEST(MeshTest, RejectsNormalQueryOnEmptyMesh) {
    const Mesh mesh;

    EXPECT_THROW(
        static_cast<void>(mesh.getTriangleNormal(0)),
        std::out_of_range
    );
}


// ============================================================
// Triangle and surface areas
// ============================================================

TEST(MeshTest, CalculatesTriangleArea) {
    const auto mesh = makeTriangle();

    EXPECT_NEAR(mesh.getTriangleArea(0), 3.0, tolerance);
}

TEST(MeshTest, CalculatesTriangleAreaInYZPlane) {
    Mesh mesh;

    mesh.addVertex({0.0, 0.0, 0.0});
    mesh.addVertex({0.0, 2.0, 0.0});
    mesh.addVertex({0.0, 0.0, 4.0});

    mesh.addTriangle({0, 1, 2});

    EXPECT_NEAR(mesh.getTriangleArea(0), 4.0, tolerance);
}

TEST(MeshTest, CalculatesInclinedTriangleArea) {
    const auto mesh = makeTetrahedron();

    EXPECT_NEAR(
        mesh.getTriangleArea(3),
        std::sqrt(3.0) / 2.0,
        tolerance
    );
}

TEST(MeshTest, TriangleAreaIsIndependentOfWinding) {
    auto mesh = makeTriangle();

    mesh.addTriangle({0, 2, 1});

    EXPECT_NEAR(
        mesh.getTriangleArea(0),
        mesh.getTriangleArea(1),
        tolerance
    );
}

TEST(MeshTest, RejectsInvalidTriangleAreaIndex) {
    const auto mesh = makeTriangle();

    EXPECT_THROW(
        static_cast<void>(mesh.getTriangleArea(1)),
        std::out_of_range
    );
}

TEST(MeshTest, RejectsAreaQueryOnEmptyMesh) {
    const Mesh mesh;

    EXPECT_THROW(
        static_cast<void>(mesh.getTriangleArea(0)),
        std::out_of_range
    );
}

TEST(MeshTest, VerticesWithoutTrianglesHaveZeroSurfaceArea) {
    Mesh mesh;

    mesh.addVertex({1.0, 2.0, 3.0});
    mesh.addVertex({4.0, 5.0, 6.0});

    EXPECT_DOUBLE_EQ(mesh.getSurfaceArea(), 0.0);
}

TEST(MeshTest, CalculatesSingleTriangleSurfaceArea) {
    const auto mesh = makeTriangle();

    EXPECT_NEAR(mesh.getSurfaceArea(), 3.0, tolerance);
}

TEST(MeshTest, CalculatesSquareSurfaceArea) {
    const auto mesh = makeSquare();

    EXPECT_NEAR(mesh.getSurfaceArea(), 1.0, tolerance);
}

TEST(MeshTest, CalculatesTetrahedronSurfaceArea) {
    const auto mesh = makeTetrahedron();

    const double expected = 1.5 + std::sqrt(3.0) / 2.0;

    EXPECT_NEAR(mesh.getSurfaceArea(), expected, tolerance);
}

TEST(MeshTest, CalculatesCubeSurfaceArea) {
    const auto mesh = makeCube();

    EXPECT_NEAR(mesh.getSurfaceArea(), 6.0, tolerance);
}

TEST(MeshTest, CalculatesScaledCubeSurfaceArea) {
    const auto mesh = makeCube(2.5);

    EXPECT_NEAR(mesh.getSurfaceArea(), 37.5, tolerance);
}

TEST(MeshTest, CountsDuplicateTriangleAreasIndependently) {
    auto mesh = makeTriangle();

    mesh.addTriangle({0, 1, 2});

    EXPECT_NEAR(mesh.getSurfaceArea(), 6.0, tolerance);
}


// ============================================================
// Signed and unsigned volume
// ============================================================

TEST(MeshTest, CalculatesPositiveSignedTetrahedronVolume) {
    const auto mesh = makeTetrahedron();

    EXPECT_NEAR(mesh.getSignedVolume(), 1.0 / 6.0, tolerance);
}

TEST(MeshTest, CalculatesNegativeSignedTetrahedronVolume) {
    const auto mesh = makeTetrahedron(true);

    EXPECT_NEAR(mesh.getSignedVolume(), -1.0 / 6.0, tolerance);
}

TEST(MeshTest, CalculatesPositiveSignedCubeVolume) {
    const auto mesh = makeCube();

    EXPECT_NEAR(mesh.getSignedVolume(), 1.0, tolerance);
}

TEST(MeshTest, CalculatesNegativeSignedCubeVolume) {
    const auto mesh = makeCube(1.0, {0.0, 0.0, 0.0}, true);

    EXPECT_NEAR(mesh.getSignedVolume(), -1.0, tolerance);
}

TEST(MeshTest, CalculatesScaledCubeVolume) {
    const auto mesh = makeCube(2.5);

    EXPECT_NEAR(mesh.getSignedVolume(), 15.625, tolerance);
    EXPECT_NEAR(mesh.getVolume(), 15.625, tolerance);
}

TEST(MeshTest, SignedVolumeIsTranslationInvariantForClosedMesh) {
    const auto mesh = makeCube(2.0, {-5.0, 7.0, 3.0});

    EXPECT_NEAR(mesh.getSignedVolume(), 8.0, tolerance);
}

TEST(MeshTest, ReturnsPositiveVolumeForOutwardWinding) {
    const auto mesh = makeCube();

    EXPECT_NEAR(mesh.getVolume(), 1.0, tolerance);
}

TEST(MeshTest, ReturnsPositiveVolumeForInwardWinding) {
    const auto mesh = makeCube(1.0, {0.0, 0.0, 0.0}, true);

    EXPECT_NEAR(mesh.getVolume(), 1.0, tolerance);
}

TEST(MeshTest, RejectsVolumeQueryOnEmptyMesh) {
    const Mesh mesh;

    EXPECT_THROW(
        static_cast<void>(mesh.getVolume()),
        std::domain_error
    );
}

TEST(MeshTest, RejectsVolumeQueryOnOpenMesh) {
    const auto mesh = makeSquare();

    EXPECT_THROW(
        static_cast<void>(mesh.getVolume()),
        std::domain_error
    );
}

TEST(MeshTest, RejectsVolumeQueryWithMissingTriangle) {
    const auto mesh = makeCube(
        1.0,
        {0.0, 0.0, 0.0},
        false,
        0
    );

    EXPECT_THROW(
        static_cast<void>(mesh.getVolume()),
        std::domain_error
    );
}

TEST(MeshTest, RejectsVolumeQueryWithInconsistentWinding) {
    const auto mesh = makeCube(
        1.0,
        {0.0, 0.0, 0.0},
        false,
        -1,
        0
    );

    ASSERT_TRUE(mesh.isWatertight());
    ASSERT_FALSE(mesh.hasConsistentWinding());

    EXPECT_THROW(
        static_cast<void>(mesh.getVolume()),
        std::domain_error
    );
}


// ============================================================
// Bounding box
// ============================================================

TEST(MeshTest, RejectsBoundsQueryOnEmptyMesh) {
    const Mesh mesh;

    EXPECT_THROW(
        static_cast<void>(mesh.getBounds()),
        std::domain_error
    );
}

TEST(MeshTest, CalculatesSingleVertexBounds) {
    Mesh mesh;

    mesh.addVertex({2.0, -3.0, 4.0});

    const auto bounds = mesh.getBounds();

    expectVector(bounds.min, {2.0, -3.0, 4.0});
    expectVector(bounds.max, {2.0, -3.0, 4.0});
}

TEST(MeshTest, CalculatesBoundsAcrossAllAxes) {
    Mesh mesh;

    mesh.addVertex({-2.0, 3.0, 1.0});
    mesh.addVertex({4.0, -1.0, 5.0});
    mesh.addVertex({1.0, 2.0, -3.0});

    const auto bounds = mesh.getBounds();

    expectVector(bounds.min, {-2.0, -1.0, -3.0});
    expectVector(bounds.max, {4.0, 3.0, 5.0});
    expectVector(bounds.max - bounds.min, {6.0, 4.0, 8.0});
}

TEST(MeshTest, CalculatesBoundsWithOnlyPositiveCoordinates) {
    Mesh mesh;

    mesh.addVertex({1.0, 2.0, 3.0});
    mesh.addVertex({4.0, 5.0, 6.0});

    const auto bounds = mesh.getBounds();

    expectVector(bounds.min, {1.0, 2.0, 3.0});
    expectVector(bounds.max, {4.0, 5.0, 6.0});
}

TEST(MeshTest, CalculatesBoundsWithOnlyNegativeCoordinates) {
    Mesh mesh;

    mesh.addVertex({-1.0, -2.0, -3.0});
    mesh.addVertex({-4.0, -5.0, -6.0});

    const auto bounds = mesh.getBounds();

    expectVector(bounds.min, {-4.0, -5.0, -6.0});
    expectVector(bounds.max, {-1.0, -2.0, -3.0});
}

TEST(MeshTest, CalculatesTranslatedCubeBounds) {
    const auto mesh = makeCube(2.0, {3.0, -5.0, 7.0});

    const auto bounds = mesh.getBounds();

    expectVector(bounds.min, {3.0, -5.0, 7.0});
    expectVector(bounds.max, {5.0, -3.0, 9.0});
}

TEST(MeshTest, BoundsIncludeUnreferencedVertices) {
    auto mesh = makeCube();

    mesh.addVertex({10.0, -20.0, 30.0});

    const auto bounds = mesh.getBounds();

    expectVector(bounds.min, {0.0, -20.0, 0.0});
    expectVector(bounds.max, {10.0, 1.0, 30.0});
}


// ============================================================
// Watertightness
// ============================================================

TEST(MeshTest, VerticesWithoutTrianglesAreNotWatertight) {
    Mesh mesh;

    mesh.addVertex({0.0, 0.0, 0.0});
    mesh.addVertex({1.0, 0.0, 0.0});
    mesh.addVertex({0.0, 1.0, 0.0});

    EXPECT_FALSE(mesh.isWatertight());
}

TEST(MeshTest, SingleTriangleIsNotWatertight) {
    const auto mesh = makeTriangle();

    EXPECT_FALSE(mesh.isWatertight());
}

TEST(MeshTest, OpenSquareIsNotWatertight) {
    const auto mesh = makeSquare();

    EXPECT_FALSE(mesh.isWatertight());
}

TEST(MeshTest, ClosedTetrahedronIsWatertight) {
    const auto mesh = makeTetrahedron();

    EXPECT_TRUE(mesh.isWatertight());
}

TEST(MeshTest, ClosedCubeIsWatertight) {
    const auto mesh = makeCube();

    EXPECT_TRUE(mesh.isWatertight());
}

TEST(MeshTest, CubeWithMissingTriangleIsNotWatertight) {
    const auto mesh = makeCube(
        1.0,
        {0.0, 0.0, 0.0},
        false,
        5
    );

    EXPECT_FALSE(mesh.isWatertight());
}

TEST(MeshTest, RejectsEdgeSharedByThreeTriangles) {
    auto mesh = makeTetrahedron();

    mesh.addVertex({0.0, -1.0, 0.0});
    mesh.addTriangle({0, 1, 4});

    EXPECT_FALSE(mesh.isWatertight());
}

TEST(MeshTest, WatertightnessIsIndependentOfWinding) {
    const auto mesh = makeCube(
        1.0,
        {0.0, 0.0, 0.0},
        false,
        -1,
        3
    );

    EXPECT_TRUE(mesh.isWatertight());
    EXPECT_FALSE(mesh.hasConsistentWinding());
}


// ============================================================
// Winding consistency
// ============================================================

TEST(MeshTest, SingleTriangleHasConsistentWinding) {
    const auto mesh = makeTriangle();

    EXPECT_TRUE(mesh.hasConsistentWinding());
}

TEST(MeshTest, OpenSquareHasConsistentWinding) {
    const auto mesh = makeSquare();

    EXPECT_TRUE(mesh.hasConsistentWinding());
}

TEST(MeshTest, OutwardFacingCubeHasConsistentWinding) {
    const auto mesh = makeCube();

    EXPECT_TRUE(mesh.hasConsistentWinding());
}

TEST(MeshTest, InwardFacingCubeHasConsistentWinding) {
    const auto mesh = makeCube(1.0, {0.0, 0.0, 0.0}, true);

    EXPECT_TRUE(mesh.hasConsistentWinding());
}

TEST(MeshTest, ReversedCubeTriangleCausesInconsistentWinding) {
    const auto mesh = makeCube(
        1.0,
        {0.0, 0.0, 0.0},
        false,
        -1,
        7
    );

    EXPECT_FALSE(mesh.hasConsistentWinding());
}

TEST(MeshTest, RejectsDuplicateDirectedEdges) {
    auto mesh = makeTriangle();

    mesh.addTriangle({0, 1, 2});

    EXPECT_FALSE(mesh.hasConsistentWinding());
}


// ============================================================
// Reservation and clearing
// ============================================================

TEST(MeshTest, ReserveDoesNotInsertGeometry) {
    Mesh mesh;

    mesh.reserve(100, 200);

    EXPECT_TRUE(mesh.isEmpty());
    EXPECT_EQ(mesh.getVertexCount(), 0u);
    EXPECT_EQ(mesh.getTriangleCount(), 0u);

    EXPECT_GE(mesh.getVertices().capacity(), 100u);
    EXPECT_GE(mesh.getTriangles().capacity(), 200u);
}

TEST(MeshTest, ReservePreservesExistingGeometry) {
    auto mesh = makeCube();

    mesh.reserve(100, 200);

    EXPECT_EQ(mesh.getVertexCount(), 8u);
    EXPECT_EQ(mesh.getTriangleCount(), 12u);

    EXPECT_NEAR(mesh.getSurfaceArea(), 6.0, tolerance);
    EXPECT_NEAR(mesh.getVolume(), 1.0, tolerance);

    EXPECT_TRUE(mesh.isWatertight());
    EXPECT_TRUE(mesh.hasConsistentWinding());
}

TEST(MeshTest, ClearResetsMeshAndRetainsCapacity) {
    auto mesh = makeCube();

    mesh.reserve(100, 200);

    const auto vertexCapacity = mesh.getVertices().capacity();
    const auto triangleCapacity = mesh.getTriangles().capacity();

    mesh.clear();

    EXPECT_TRUE(mesh.isEmpty());
    EXPECT_EQ(mesh.getVertexCount(), 0u);
    EXPECT_EQ(mesh.getTriangleCount(), 0u);

    EXPECT_EQ(mesh.getVertices().capacity(), vertexCapacity);
    EXPECT_EQ(mesh.getTriangles().capacity(), triangleCapacity);

    EXPECT_DOUBLE_EQ(mesh.getSurfaceArea(), 0.0);
    EXPECT_DOUBLE_EQ(mesh.getSignedVolume(), 0.0);

    EXPECT_FALSE(mesh.isWatertight());
    EXPECT_TRUE(mesh.hasConsistentWinding());

    EXPECT_THROW(
        static_cast<void>(mesh.getBounds()),
        std::domain_error
    );

    EXPECT_THROW(
        static_cast<void>(mesh.getVolume()),
        std::domain_error
    );
}

TEST(MeshTest, CanReuseMeshAfterClear) {
    auto mesh = makeCube();

    mesh.clear();

    EXPECT_EQ(mesh.addVertex({0.0, 0.0, 0.0}), 0u);
    EXPECT_EQ(mesh.addVertex({2.0, 0.0, 0.0}), 1u);
    EXPECT_EQ(mesh.addVertex({0.0, 3.0, 0.0}), 2u);

    EXPECT_EQ(mesh.addTriangle({0, 1, 2}), 0u);

    EXPECT_NEAR(mesh.getSurfaceArea(), 3.0, tolerance);
}

TEST(MeshTest, ClearingEmptyMeshIsSafe) {
    Mesh mesh;

    EXPECT_NO_THROW(mesh.clear());
    EXPECT_NO_THROW(mesh.clear());

    EXPECT_TRUE(mesh.isEmpty());
}


// ============================================================
// Copy semantics
// ============================================================

TEST(MeshTest, CopyConstructorPreservesGeometry) {
    const auto original = makeCube();

    const Mesh copy(original);

    EXPECT_EQ(copy.getVertexCount(), original.getVertexCount());
    EXPECT_EQ(copy.getTriangleCount(), original.getTriangleCount());

    EXPECT_NEAR(copy.getSurfaceArea(), original.getSurfaceArea(), tolerance);
    EXPECT_NEAR(copy.getVolume(), original.getVolume(), tolerance);

    for (std::size_t i = 0; i < original.getVertexCount(); ++i)
        expectVector(copy.getVertices()[i], original.getVertices()[i]);

    for (std::size_t i = 0; i < original.getTriangleCount(); ++i)
        expectTriangle(copy.getTriangles()[i], original.getTriangles()[i]);
}

TEST(MeshTest, CopyIsIndependentOfOriginal) {
    auto original = makeCube();

    auto copy = original;

    copy.clear();

    EXPECT_TRUE(copy.isEmpty());

    EXPECT_EQ(original.getVertexCount(), 8u);
    EXPECT_EQ(original.getTriangleCount(), 12u);
    EXPECT_NEAR(original.getVolume(), 1.0, tolerance);
}

TEST(MeshTest, CopyAssignmentPreservesGeometry) {
    const auto original = makeCube();

    Mesh copy;

    copy = original;

    EXPECT_EQ(copy.getVertexCount(), 8u);
    EXPECT_EQ(copy.getTriangleCount(), 12u);

    EXPECT_NEAR(copy.getSurfaceArea(), 6.0, tolerance);
    EXPECT_NEAR(copy.getVolume(), 1.0, tolerance);

    EXPECT_TRUE(copy.isWatertight());
    EXPECT_TRUE(copy.hasConsistentWinding());
}


// ============================================================
// API contracts
// ============================================================

TEST(MeshTest, GeometryGettersReturnConstReferences) {
    using VerticesReturnType =
        decltype(std::declval<const Mesh &>().getVertices());

    using TrianglesReturnType =
        decltype(std::declval<const Mesh &>().getTriangles());

    EXPECT_TRUE(std::is_lvalue_reference_v<VerticesReturnType>);
    EXPECT_TRUE(std::is_lvalue_reference_v<TrianglesReturnType>);

    EXPECT_TRUE(
        std::is_const_v<std::remove_reference_t<VerticesReturnType>>
    );

    EXPECT_TRUE(
        std::is_const_v<std::remove_reference_t<TrianglesReturnType>>
    );
}

TEST(MeshTest, NonthrowingFunctionsHaveNoexceptSpecification) {
    Mesh mesh;

    EXPECT_TRUE(noexcept(mesh.getVertices()));
    EXPECT_TRUE(noexcept(mesh.getTriangles()));
    EXPECT_TRUE(noexcept(mesh.getVertexCount()));
    EXPECT_TRUE(noexcept(mesh.getTriangleCount()));
    EXPECT_TRUE(noexcept(mesh.isEmpty()));
    EXPECT_TRUE(noexcept(mesh.getSurfaceArea()));
    EXPECT_TRUE(noexcept(mesh.getSignedVolume()));
    EXPECT_TRUE(noexcept(mesh.clear()));
}

TEST(MeshTest, PotentiallyThrowingFunctionsAreNotNoexcept) {
    Mesh mesh;

    EXPECT_FALSE(noexcept(mesh.addVertex(Vector3{})));
    EXPECT_FALSE(noexcept(mesh.addTriangle(Triangle{})));
    EXPECT_FALSE(noexcept(mesh.getTriangleNormal(0)));
    EXPECT_FALSE(noexcept(mesh.getTriangleArea(0)));
    EXPECT_FALSE(noexcept(mesh.getVolume()));
    EXPECT_FALSE(noexcept(mesh.getBounds()));
    EXPECT_FALSE(noexcept(mesh.isWatertight()));
    EXPECT_FALSE(noexcept(mesh.hasConsistentWinding()));
    EXPECT_FALSE(noexcept(mesh.reserve(10, 10)));
}