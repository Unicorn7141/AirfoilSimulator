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
    class WingMeshGenerator {
    private:
        [[nodiscard]] static std::vector<math::Vector2> generateBoundary(const Airfoil &airfoil);

        [[nodiscard]] static bool isConvex(const math::Vector2 &a, const math::Vector2 &b,
                                           const math::Vector2 &c) noexcept;

        [[nodiscard]] static bool isPointInTriangle(const math::Vector2 &point, const math::Vector2 &a,
                                                    const math::Vector2 &b, const math::Vector2 &c) noexcept;

        [[nodiscard]] static bool isEar(const std::vector<math::Vector2> &boundary,
                                        const std::vector<std::size_t> &indices, std::size_t i) noexcept;

        [[nodiscard]] static std::vector<Triangle> triangulateBoundary(const std::vector<math::Vector2> &boundary);

    public:
        WingMeshGenerator() = delete;

        [[nodiscard]] static Mesh generate(const Wing &wing);
    };
}
