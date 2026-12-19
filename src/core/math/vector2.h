///
/// Created by Harel on 16/12/2026.
///

#pragma once

#include <cmath>
#include <stdexcept>

namespace airfoil::math {
    /// Double-precision 2D vector in a right-handed Cartesian frame (+x right, +y up).
    /// Positive angles and rotations are counter-clockwise.
    ///
    /// Trivially copyable aggregate with no shared state: distinct objects may be used
    /// from different threads, and concurrent const access to one object is safe.
    ///
    /// Equality is exact: no tolerance is applied, NaN never compares equal, and
    /// -0.0 == 0.0. Zero-vector checks in this type rely on that exact comparison.
    struct Vector2 {
        double x{0.0};
        double y{0.0};

        [[nodiscard]] constexpr Vector2 operator+(const Vector2 &other) const noexcept {
            return {.x = x + other.x, .y = y + other.y};
        }

        [[nodiscard]] constexpr Vector2 operator-(const Vector2 &other) const noexcept {
            return {.x = x - other.x, .y = y - other.y};
        }

        [[nodiscard]] constexpr Vector2 operator*(const double scalar) const noexcept {
            return {.x = x * scalar, .y = y * scalar};
        }


        /// @throws std::invalid_argument if scalar compares equal to 0.0 (including -0.0).
        ///         Tiny non-zero divisors are accepted and may overflow to infinity.
        [[nodiscard]] constexpr Vector2 operator/(const double scalar) const {
            if (scalar == 0.0) throw std::invalid_argument("Vector2: division by zero");
            return {.x = x / scalar, .y = y / scalar};
        }

        constexpr Vector2 &operator+=(const Vector2 &other) noexcept {
            x += other.x;
            y += other.y;
            return *this;
        }

        constexpr Vector2 &operator-=(const Vector2 &other) noexcept {
            x -= other.x;
            y -= other.y;
            return *this;
        }

        constexpr Vector2 &operator*=(const double scalar) noexcept {
            x *= scalar;
            y *= scalar;
            return *this;
        }

        /// @throws std::invalid_argument if scalar compares equal to 0.0; *this is unchanged.
        constexpr Vector2 &operator/=(const double scalar) {
            if (scalar == 0.0) throw std::invalid_argument("Vector2: division by zero");
            x /= scalar;
            y /= scalar;
            return *this;
        }

        [[nodiscard]] constexpr bool operator==(const Vector2 &other) const noexcept = default;


        [[nodiscard]] constexpr Vector2 operator-() const noexcept {
            return {.x = -x, .y = -y};
        }

        [[nodiscard]] constexpr double dot(const Vector2 &other) const noexcept {
            return x * other.x + y * other.y;
        }

        /// Scalar 2D cross product (z-component of the 3D cross product).
        /// @return Positive when other lies counter-clockwise of *this, negative when
        ///         clockwise, zero when parallel. Equals twice the signed triangle area.
        [[nodiscard]] constexpr double cross(const Vector2 &other) const noexcept {
            return x * other.y - y * other.x;
        }

        [[nodiscard]] double distanceTo(const Vector2 &other) const noexcept {
            return (other - *this).magnitude();
        }

        /// @return *this rotated by +90 degrees (counter-clockwise). Not normalized.
        [[nodiscard]] constexpr Vector2 perpendicular() const noexcept {
            return {.x = -y, .y = x};
        }

        /// Polar angle measured counter-clockwise from +x.
        /// @return Radians in [-pi, pi]; the sign of a zero y component selects -pi or +pi.
        /// @throws std::invalid_argument for the exact zero vector.
        [[nodiscard]] double angle() const {
            if (x == 0.0 && y == 0.0) throw std::invalid_argument("Vector2: angle of zero is undefined");
            return std::atan2(y, x);
        }

        /// Unsigned angle between two vectors.
        /// atan2(|a x b|, a . b) stays accurate near 0 and pi, where
        /// acos(a . b / (|a||b|)) loses precision.
        /// @return Radians in [0, pi].
        /// @throws std::invalid_argument if either vector is the exact zero vector.
        [[nodiscard]] double angleTo(const Vector2 &other) const {
            if ((x == 0.0 && y == 0.0) || (other.x == 0.0 && other.y == 0.0)) {
                throw std::invalid_argument("Vector2: angle of zero vector is undefined");
            }

            return std::atan2(std::abs(cross(other)), dot(other));
        }

        /// Euclidean length. std::hypot avoids intermediate overflow and underflow.
        [[nodiscard]] double magnitude() const noexcept {
            return std::hypot(x, y);
        }

        /// No overflow protection: components beyond about 1e154 overflow to infinity.
        [[nodiscard]] constexpr double magnitudeSquared() const noexcept {
            return x * x + y * y;
        }

        /// @throws std::invalid_argument for the exact zero vector (via operator/).
        ///         Non-finite components yield NaN or infinite results without throwing.
        [[nodiscard]] Vector2 normalized() const {
            return *this / magnitude();
        }

        /// Counter-clockwise rotation about the origin.
        /// @param radians Rotation angle; negative values rotate clockwise.
        [[nodiscard]] Vector2 rotated(const double radians) const noexcept {
            const double cosine = std::cos(radians);
            const double sine = std::sin(radians);

            return {
                .x = x * cosine - y * sine,
                .y = x * sine + y * cosine
            };
        }
    };

    [[nodiscard]] constexpr Vector2 operator*(const double scalar, const Vector2 &other) noexcept {
        return other * scalar;
    }
}
