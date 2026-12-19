///
/// Created by Harel on 19/12/2026.
///


#include "mesh.h"

#include <stdexcept>
#include <cmath>
#include <map>
#include <utility>
#include <algorithm>
#include <ranges>

namespace airfoil::geometry {
    math::Vector3 Mesh::calculateTriangleCrossProduct(const Triangle &triangle) const noexcept {
        const auto &a = vertices[triangle.a];
        const auto &b = vertices[triangle.b];
        const auto &c = vertices[triangle.c];

        // Right-hand rule: magnitude equals twice the face area.
        return (b - a).cross(c - a);
    }

    double Mesh::getTriangleArea(const Triangle &triangle) const noexcept {
        return 0.5 * calculateTriangleCrossProduct(triangle).magnitude();
    }

    std::size_t Mesh::addVertex(const math::Vector3 &vertex) {
        if (!std::isfinite(vertex.x)) throw std::invalid_argument("Mesh: x coordinate must be finite");
        if (!std::isfinite(vertex.y)) throw std::invalid_argument("Mesh: y coordinate must be finite");
        if (!std::isfinite(vertex.z)) throw std::invalid_argument("Mesh: z coordinate must be finite");

        vertices.push_back(vertex);

        return vertices.size() - 1;
    }

    std::size_t Mesh::addTriangle(const Triangle &triangle) {
        if (triangle.a >= vertices.size() || triangle.b >= vertices.size() || triangle.c >= vertices.size())
            throw std::out_of_range("Mesh: triangle indices out of bounds");

        if (triangle.a == triangle.b || triangle.c == triangle.b || triangle.a == triangle.c)
            throw std::invalid_argument("Mesh: triangle indices must be distinct");

        // Reject degenerate or nonfinite computed cross products before insertion.
        const auto normal = calculateTriangleCrossProduct(triangle);
        const auto magnitude = normal.magnitude();

        if (!std::isfinite(magnitude) || magnitude == 0.0)
            throw std::invalid_argument("Mesh: triangle must have finite and positive area");

        triangles.push_back(triangle);

        return triangles.size() - 1;
    }

    const std::vector<math::Vector3> &Mesh::getVertices() const noexcept { return vertices; }

    const std::vector<Triangle> &Mesh::getTriangles() const noexcept { return triangles; }

    std::size_t Mesh::getVertexCount() const noexcept { return vertices.size(); }

    std::size_t Mesh::getTriangleCount() const noexcept { return triangles.size(); }

    bool Mesh::isEmpty() const noexcept { return vertices.empty() && triangles.empty(); }

    math::Vector3 Mesh::getTriangleNormal(const std::size_t index) const {
        const auto &triangle = triangles.at(index);
        const auto normal = calculateTriangleCrossProduct(triangle);

        return normal / normal.magnitude();
    }

    double Mesh::getTriangleArea(const std::size_t index) const { return getTriangleArea(triangles.at(index)); }

    double Mesh::getSurfaceArea() const noexcept {
        double area = 0.0;

        for (const auto &triangle: triangles) {
            area += getTriangleArea(triangle);
        }

        return area;
    }

    double Mesh::getSignedVolume() const noexcept {
        double volume = 0.0;

        for (const auto &triangle: triangles) {
            const auto &a = vertices[triangle.a];
            const auto &b = vertices[triangle.b];
            const auto &c = vertices[triangle.c];

            // Six times the signed volume of the tetrahedron with the origin.
            volume += a.dot(b.cross(c));
        }

        return volume / 6.0;
    }

    double Mesh::getVolume() const {
        if (!isWatertight()) throw std::domain_error("Mesh: volume requires a watertight mesh");
        if (!hasConsistentWinding()) throw std::domain_error("Mesh: volume requires consistent winding");

        const auto volume = getSignedVolume();
        if (!std::isfinite(volume)) throw std::overflow_error("Mesh: volume must be finite");

        return std::abs(volume);
    }

    BoundingBox Mesh::getBounds() const {
        if (vertices.empty()) throw std::domain_error("Mesh: cannot calculate bounds without vertices");

        // Seed with an actual vertex rather than assuming the origin is inside.
        BoundingBox bounds{.min = vertices.front(), .max = vertices.front()};

        for (const auto& vertex : vertices) {
            bounds.min.x = std::min(bounds.min.x, vertex.x);
            bounds.min.y = std::min(bounds.min.y, vertex.y);
            bounds.min.z = std::min(bounds.min.z, vertex.z);

            bounds.max.x = std::max(bounds.max.x, vertex.x);
            bounds.max.y = std::max(bounds.max.y, vertex.y);
            bounds.max.z = std::max(bounds.max.z, vertex.z);
        }

        return bounds;
    }

    bool Mesh::isWatertight() const {
        if (triangles.empty()) return false;

        std::map<std::pair<std::size_t, std::size_t>, std::size_t> edgeCounts;
        for (const auto &[ta, tb, tc]: triangles) {
            // Canonicalize endpoints so opposite directions share one key.
            ++edgeCounts[std::minmax(ta, tb)];
            ++edgeCounts[std::minmax(tb, tc)];
            ++edgeCounts[std::minmax(tc, ta)];
        }

        return std::ranges::all_of(edgeCounts | std::views::values, [](const std::size_t count) {
            return count == 2;
        });
    }

    bool Mesh::hasConsistentWinding() const {
        std::map<std::pair<std::size_t, std::size_t>, std::size_t> edgeCounts;

        for (const auto &[ta, tb, tc]: triangles) {
            // Preserve direction: adjacent consistently wound faces use opposite edges.
            ++edgeCounts[{ta, tb}];
            ++edgeCounts[{tb, tc}];
            ++edgeCounts[{tc, ta}];
        }

        return std::ranges::all_of(edgeCounts | std::views::values, [](const std::size_t count) {
            return count <= 1;
        });
    }

    void Mesh::reserve(const std::size_t vertexCount, const std::size_t triangleCount) {
        vertices.reserve(vertexCount);
        triangles.reserve(triangleCount);
    }

    void Mesh::clear() noexcept {
        triangles.clear();
        vertices.clear();
    }
}
