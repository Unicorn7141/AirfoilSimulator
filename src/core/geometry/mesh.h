///
/// Created by Harel on 19/12/2026.
///


#pragma once //AIRFOILSIMULATOR_MESH_H

#include "core/math/vector3.h"

#include <cstddef>
#include <vector>

namespace airfoil::geometry {
    // Three zero-based vertex indices in oriented winding order.
    struct Triangle {
        std::size_t a;
        std::size_t b;
        std::size_t c;
    };

    // Axis-aligned bounds in the same length unit as the vertices.
    struct BoundingBox {
        math::Vector3 min;
        math::Vector3 max;
    };

    // Indexed triangular geometry; edge checks alone do not prove solid validity.
    class Mesh {
    private:
        std::vector<math::Vector3> vertices;
        std::vector<Triangle> triangles;

        // Internal helper: triangle indices must already be valid.
        [[nodiscard]] math::Vector3 calculateTriangleCrossProduct(const Triangle &triangle) const noexcept;

        [[nodiscard]] double getTriangleArea(const Triangle &triangle) const noexcept;

    public:
        // Both owned vectors default-construct empty.
        Mesh() = default;

        // Append finite coordinates and return the new vertex index.
        std::size_t addVertex(const math::Vector3 &vertex);

        // Validate indices and cross magnitude before appending; return face index.
        std::size_t addTriangle(const Triangle &triangle);

        // Borrowed storage; mutations may invalidate element references.
        [[nodiscard]] const std::vector<math::Vector3> &getVertices() const noexcept;

        [[nodiscard]] const std::vector<Triangle> &getTriangles() const noexcept;

        [[nodiscard]] std::size_t getVertexCount() const noexcept;

        [[nodiscard]] std::size_t getTriangleCount() const noexcept;

        [[nodiscard]] bool isEmpty() const noexcept;

        // Unit normal follows the stored winding; invalid index throws.
        [[nodiscard]] math::Vector3 getTriangleNormal(std::size_t index) const;

        // Area of the indexed face; invalid index throws.
        [[nodiscard]] double getTriangleArea(std::size_t index) const;

        // Sum of all stored face areas, including duplicates.
        [[nodiscard]] double getSurfaceArea() const noexcept;

        // Raw oriented tetrahedral sum; meaningful as volume for valid closed geometry.
        [[nodiscard]] double getSignedVolume() const noexcept;

        // Absolute signed volume after edge checks and finite-result validation.
        [[nodiscard]] double getVolume() const;

        // Includes unused vertices; throws if no vertices exist.
        [[nodiscard]] BoundingBox getBounds() const;

        // Nonempty faces with exactly two incidences per unordered indexed edge.
        [[nodiscard]] bool isWatertight() const;

        // No repeated directed edges; empty and open meshes may pass.
        [[nodiscard]] bool hasConsistentWinding() const;

        // Reserve capacity without inserting geometry.
        void reserve(std::size_t vertexCount, std::size_t triangleCount);
        // Remove geometry while retaining allocated capacity.
        void clear() noexcept;
    };
}
