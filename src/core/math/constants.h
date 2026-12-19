///
/// Created by Harel on 16/12/2026.
///

#pragma once

#include <numbers>

/// Double-precision mathematical constants shared by the core library.
/// All angles inside the core are in radians; convert at API boundaries only.
namespace airfoil::math::constants {
    inline constexpr double PI = std::numbers::pi;
    inline constexpr double TWO_PI = PI * 2.0;
    inline constexpr double HALF_PI = PI / 2.0;
    inline constexpr double INV_PI = 1.0 / PI;
    inline constexpr double RAD_TO_DEG = 180.0 / PI;
    inline constexpr double DEG_TO_RAD = PI / 180.0;
}

namespace airfoil::math {
    /// Converts degrees to radians. No range reduction is applied (370 degrees maps past 2*pi).
    [[nodiscard]] constexpr double degreesToRadians(const double degrees) noexcept {
        return degrees * constants::DEG_TO_RAD;
    }

    /// Converts radians to degrees. No range reduction is applied.
    [[nodiscard]] constexpr double radiansToDegrees(const double radians) noexcept {
        return radians * constants::RAD_TO_DEG;
    }
}
