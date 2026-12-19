///
/// Created by Harel on 19/12/2026.
///


#pragma once //AIRFOILSIMULATOR_MESH_H

#include "core/math/vector3.h"

#include <cstddef>
#include <vector>

namespace airfoil::geometry {
    struct Triangle {
        std::size_t a;
        std::size_t b;
        std::size_t c;
    };

    struct BoundingBox {
        math::Vector3 min;
        math::Vector3 max;
    };

    class Mesh {
    private:
        std::vector<math::Vector3> vertices;
        std::vector<Triangle> triangles;

        [[nodiscard]] math::Vector3 calculateTriangleCrossProduct(const Triangle &triangle) const noexcept;

        [[nodiscard]] double getTriangleArea(const Triangle &triangle) const noexcept;

    public:
        Mesh() = default;

        std::size_t addVertex(const math::Vector3 &vertex);

        std::size_t addTriangle(const Triangle &triangle);

        [[nodiscard]] const std::vector<math::Vector3> &getVertices() const noexcept;

        [[nodiscard]] const std::vector<Triangle> &getTriangles() const noexcept;

        [[nodiscard]] std::size_t getVertexCount() const noexcept;

        [[nodiscard]] std::size_t getTriangleCount() const noexcept;

        [[nodiscard]] bool isEmpty() const noexcept;

        [[nodiscard]] math::Vector3 getTriangleNormal(std::size_t index) const;

        [[nodiscard]] double getTriangleArea(std::size_t index) const;

        [[nodiscard]] double getSurfaceArea() const noexcept;

        [[nodiscard]] double getSignedVolume() const noexcept;

        [[nodiscard]] double getVolume() const;

        [[nodiscard]] BoundingBox getBounds() const;

        [[nodiscard]] bool isWatertight() const;

        [[nodiscard]] bool hasConsistentWinding() const;

        void reserve(std::size_t vertexCount, std::size_t triangleCount);
        void clear() noexcept;
    };
}
