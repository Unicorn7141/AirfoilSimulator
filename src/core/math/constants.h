//
// Created by harel on 16/12/2026.
//

#pragma once

#include <numbers>

namespace airfoil::math::constants {
    inline constexpr double PI = std::numbers::pi;
    inline constexpr double TWO_PI = PI * 2.0;
    inline constexpr double HALF_PI = PI / 2.0;
    inline constexpr double INV_PI = 1.0 / PI;
    inline constexpr double RAD_TO_DEG = 180.0 / PI;
    inline constexpr double DEG_TO_RAD = PI / 180.0;
}

namespace airfoil::math {
    [[nodiscard]] constexpr double degreesToRadians(const double degrees) noexcept {
        return degrees * constants::DEG_TO_RAD;
    }

    [[nodiscard]] constexpr double radiansToDegrees(const double radians) noexcept {
        return radians * constants::RAD_TO_DEG;
    }
}
