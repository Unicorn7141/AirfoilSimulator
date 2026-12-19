///
/// Created by Harel on 19/12/2026.
///


#pragma once //AIRFOILSIMULATOR_WINGMESHGENERATOR_H

#include <vector>

#include "wing.h"
#include "mesh.h"
#include "airfoil.h"
#include "core/math/vector2.h"

namespace airfoil::geometry {
    // Stateless conversion of a valid constant-section Wing into a closed indexed surface.
    class WingMeshGenerator {
    private:
        // Preserve normalized boundary vertices in clockwise order, sharing exact LE/TE endpoints.
        [[nodiscard]] static std::vector<math::Vector2> generateBoundary(const Airfoil &airfoil);

        // Strict clockwise turn; collinear triples cannot form a positive-area ear.
        [[nodiscard]] static bool isConvex(const math::Vector2 &a, const math::Vector2 &b,
                                           const math::Vector2 &c) noexcept;

        // Inclusive containment for a clockwise triangle, including points on its edges.
        [[nodiscard]] static bool isPointInTriangle(const math::Vector2 &point, const math::Vector2 &a,
                                                    const math::Vector2 &b, const math::Vector2 &c) noexcept;

        // i is a position in the active index list, not an original boundary index.
        [[nodiscard]] static bool isEar(const std::vector<math::Vector2> &boundary,
                                        const std::vector<std::size_t> &indices, std::size_t i) noexcept;

        // Clip ears from a simple clockwise polygon while retaining original vertex indices.
        [[nodiscard]] static std::vector<Triangle> triangulateBoundary(const std::vector<math::Vector2> &boundary);

    public:
        WingMeshGenerator() = delete;

        // Return an independent outward-oriented mesh in the wing's physical length unit.
        // Requires a valid, non-moved-from Wing; triangulation or mesh validation can throw.
        [[nodiscard]] static Mesh generate(const Wing &wing);
    };
}
