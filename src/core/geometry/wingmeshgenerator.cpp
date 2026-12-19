///
/// Created by Harel on 19/12/2026.
///


#include "wingmeshgenerator.h"
#include "core/math/vector2.h"

#include <algorithm>
#include <numeric>
#include <vector>
#include <cstddef>
#include <stdexcept>
#include <cmath>

namespace airfoil::geometry {
    std::vector<math::Vector2> WingMeshGenerator::generateBoundary(const Airfoil &airfoil) {
        const auto &upper = airfoil.getUpperSurface();
        const auto &lower = airfoil.getLowerSurface();

        std::vector<math::Vector2> boundary;
        boundary.reserve(upper.size() + lower.size());

        boundary.insert(boundary.begin(), upper.begin(), upper.end());

        const bool closedTE = upper.back().x == lower.back().x && upper.back().y == lower.back().y;
        auto it = lower.rbegin();
        if (closedTE) ++it;

        for (; it != lower.rend() - 1; ++it) { boundary.push_back(*it); }

        return boundary;
    }

    bool WingMeshGenerator::isConvex(const math::Vector2 &a, const math::Vector2 &b, const math::Vector2 &c) noexcept {
        const auto ab = b - a;
        const auto bc = c - b;
        const double cross = ab.x * bc.y - ab.y * bc.x;

        return cross < 0.0;
    }

    bool WingMeshGenerator::isPointInTriangle(const math::Vector2 &point, const math::Vector2 &a,
                                              const math::Vector2 &b, const math::Vector2 &c) noexcept {
        const auto ab = b - a;
        const auto bc = c - b;
        const auto ca = a - c;

        const auto ap = point - a;
        const auto bp = point - b;
        const auto cp = point - c;

        const double crossAB = ab.x * ap.y - ab.y * ap.x;
        const double crossBC = bc.x * bp.y - bc.y * bp.x;
        const double crossCA = ca.x * cp.y - ca.y * cp.x;

        return crossAB <= 0.0 && crossBC <= 0.0 && crossCA <= 0.0;
    }

    bool WingMeshGenerator::isEar(const std::vector<math::Vector2> &boundary, const std::vector<std::size_t> &indices,
                                  const std::size_t i) noexcept {
        const std::size_t n = indices.size();

        const std::size_t prev = indices[(i + n - 1) % n];
        const std::size_t curr = indices[i];
        const std::size_t next = indices[(i + 1) % n];

        const auto &a = boundary[prev];
        const auto &b = boundary[curr];
        const auto &c = boundary[next];

        if (!isConvex(a, b, c)) return false;

        return std::ranges::all_of(indices, [&](const std::size_t index) noexcept {
            if (index == prev || index == curr || index == next) return true;
            return !isPointInTriangle(boundary[index], a, b, c);
        });
    }

    std::vector<Triangle> WingMeshGenerator::triangulateBoundary(const std::vector<math::Vector2> &boundary) {
        std::vector<std::size_t> indices(boundary.size());
        std::iota(indices.begin(), indices.end(), std::size_t{0});

        std::vector<Triangle> triangles;
        triangles.reserve(boundary.size() - 2);

        while (indices.size() > 3) {
            bool earFound = false;
            const std::size_t n = indices.size();

            for (std::size_t i = 0; i < n; ++i) {
                if (!isEar(boundary, indices, i)) continue;

                const std::size_t prev = indices[(i + n - 1) % n];
                const std::size_t curr = indices[i];
                const std::size_t next = indices[(i + 1) % n];

                triangles.push_back({.a = prev, .b = curr, .c = next});

                indices.erase(indices.begin() + static_cast<std::ptrdiff_t>(i));
                earFound = true;
                break;
            }

            if (!earFound) throw std::runtime_error("WingMeshGenerator: failed to triangulate boundary");
        }

        if (!isConvex(boundary[indices[0]], boundary[indices[1]], boundary[indices[2]]))
            throw std::runtime_error("WingMeshGenerator: invalid final triangle");

        triangles.push_back({.a = indices[0], .b = indices[1], .c = indices[2]});

        return triangles;
    }

    Mesh WingMeshGenerator::generate(const Wing &wing) {
        const auto boundary = generateBoundary(wing.getAirfoil());
        const double chord = wing.getChordLength();
        const double halfSpan = wing.getSpan() / 2.0;
        const std::size_t n = boundary.size();

        Mesh mesh;
        mesh.reserve(2 * n, 4 * n - 4);

        for (const auto &[x, y]: boundary) mesh.addVertex({.x = x * chord, .y = y * chord, .z = -halfSpan});
        for (const auto &[x, y]: boundary) mesh.addVertex({.x = x * chord, .y = y * chord, .z = halfSpan});

        for (std::size_t i = 0; i < n; ++i) {
            const std::size_t j = (i + 1) % n;

            const std::size_t a = i;
            const std::size_t b = j;
            const std::size_t c = i + n;
            const std::size_t d = j + n;

            mesh.addTriangle({.a = a, .b = c, .c = b});
            mesh.addTriangle({.a = b, .b = c, .c = d});
        }

        const auto capTriangles = triangulateBoundary(boundary);
        for (const auto &[a, b, c]: capTriangles) {
            mesh.addTriangle({.a = a, .b = b, .c = c});
            mesh.addTriangle({.a = a + n, .b = c + n, .c = b + n});
        }

        if (!mesh.isWatertight())
            throw std::runtime_error("WingMeshGenerator: generated mesh is not watertight");

        if (!mesh.hasConsistentWinding())
            throw std::runtime_error("WingMeshGenerator: generated mesh has inconsistent winding");

        const double volume = mesh.getSignedVolume();
        if (!std::isfinite(volume) || volume <= 0.0)
            throw std::runtime_error("WingMeshGenerator: generated mesh has invalid signed volume");

        return mesh;
    }
}
