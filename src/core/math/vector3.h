///
/// Created by Harel on 16/12/2026.
///

#pragma once

#include <cmath>
#include <stdexcept>

namespace airfoil::math {
    /// Double-precision 3D vector in a right-handed Cartesian frame
    /// (x cross y = z). Rotations follow the right-hand rule: a positive angle turns
    /// counter-clockwise when viewed from the tip of the rotation axis.
    ///
    /// Trivially copyable aggregate with no shared state: distinct objects may be used
    /// from different threads, and concurrent const access to one object is safe.
    ///
    /// Equality is exact: no tolerance is applied, NaN never compares equal, and
    /// -0.0 == 0.0. Zero-vector checks in this type rely on that exact comparison.
    struct Vector3 {
        double x{0.0};
        double y{0.0};
        double z{0.0};

        /// Euclidean length. Three-argument std::hypot avoids intermediate overflow and underflow.
        [[nodiscard]] double magnitude() const noexcept {
            return std::hypot(x, y, z);
        }

        /// No overflow protection: components beyond about 1e154 overflow to infinity.
        [[nodiscard]] constexpr double magnitudeSquared() const noexcept {
            return x * x + y * y + z * z;
        }

        [[nodiscard]] constexpr Vector3 operator+(const Vector3 &other) const noexcept {
            return {.x = x + other.x, .y = y + other.y, .z = z + other.z};
        }

        [[nodiscard]] constexpr Vector3 operator-(const Vector3 &other) const noexcept {
            return {.x = x - other.x, .y = y - other.y, .z = z - other.z};
        }

        [[nodiscard]] constexpr Vector3 operator-() const noexcept {
            return {.x = -x, .y = -y, .z = -z};
        }

        [[nodiscard]] constexpr Vector3 operator*(const double scalar) const noexcept {
            return {.x = x * scalar, .y = y * scalar, .z = z * scalar};
        }

        /// @throws std::invalid_argument if scalar compares equal to 0.0 (including -0.0).
        ///         Tiny non-zero divisors are accepted and may overflow to infinity.
        [[nodiscard]] constexpr Vector3 operator/(const double scalar) const {
            if (scalar == 0.0) throw std::invalid_argument{"Vector3: division by zero"};
            return {.x = x / scalar, .y = y / scalar, .z = z / scalar};
        }

        constexpr Vector3 &operator+=(const Vector3 &other) noexcept {
            x += other.x;
            y += other.y;
            z += other.z;
            return *this;
        }

        constexpr Vector3 &operator-=(const Vector3 &other) noexcept {
            x -= other.x;
            y -= other.y;
            z -= other.z;
            return *this;
        }

        constexpr Vector3 &operator*=(const double scalar) noexcept {
            x *= scalar;
            y *= scalar;
            z *= scalar;
            return *this;
        }

        /// @throws std::invalid_argument if scalar compares equal to 0.0; *this is unchanged.
        constexpr Vector3 &operator/=(const double scalar) {
            if (scalar == 0.0) throw std::invalid_argument{"Vector3: division by zero"};
            x /= scalar;
            y /= scalar;
            z /= scalar;
            return *this;
        }

        [[nodiscard]] constexpr bool operator==(const Vector3 &other) const noexcept = default;

        /// @throws std::invalid_argument for the exact zero vector (via operator/).
        ///         Non-finite components yield NaN or infinite results without throwing.
        [[nodiscard]] Vector3 normalized() const {
            return *this / magnitude();
        }

        [[nodiscard]] constexpr double dot(const Vector3 &other) const noexcept {
            return x * other.x + y * other.y + z * other.z;
        }

        /// Right-handed cross product; anticommutative (a x b = -(b x a)).
        [[nodiscard]] constexpr Vector3 cross(const Vector3 &other) const noexcept {
            return {
                .x = y * other.z - z * other.y,
                .y = z * other.x - x * other.z,
                .z = x * other.y - y * other.x
            };
        }

        [[nodiscard]] double distanceTo(const Vector3 &other) const noexcept {
            return (other - *this).magnitude();
        }

        /// Unsigned angle between two vectors, computed as atan2(|a x b|, a . b) for
        /// accuracy near 0 and pi.
        /// @return Radians in [0, pi].
        /// @throws std::invalid_argument if either vector is the exact zero vector.
        [[nodiscard]] double angleTo(const Vector3 &other) const {
            if (*this == Vector3{} || other == Vector3{}) {
                throw std::invalid_argument{"Vector3: angle of zero vector is undefined"};
            }

            return std::atan2(cross(other).magnitude(), dot(other));
        }

        /// Right-hand rotation about +x (a positive angle turns +y toward +z).
        [[nodiscard]] Vector3 rotatedX(const double radians) const noexcept {
            const double cosine = std::cos(radians);
            const double sine = std::sin(radians);

            return {
                .x = x,
                .y = y * cosine - z * sine,
                .z = z * cosine + y * sine
            };
        }

        /// Right-hand rotation about +y (a positive angle turns +z toward +x).
        [[nodiscard]] Vector3 rotatedY(const double radians) const noexcept {
            const double cosine = std::cos(radians);
            const double sine = std::sin(radians);

            return {
                .x = x * cosine + z * sine,
                .y = y,
                .z = z * cosine - x * sine
            };
        }

        /// Right-hand rotation about +z (a positive angle turns +x toward +y).
        [[nodiscard]] Vector3 rotatedZ(const double radians) const noexcept {
            const double cosine = std::cos(radians);
            const double sine = std::sin(radians);

            return {
                .x = x * cosine - y * sine,
                .y = y * cosine + x * sine,
                .z = z
            };
        }

        /// Right-hand rotation about an axis through the origin (Rodrigues' formula):
        /// v' = v cos(t) + (k x v) sin(t) + k (k . v)(1 - cos(t)), with k = axis / |axis|.
        /// @param axis Rotation axis; any non-zero length (normalized internally).
        /// @param radians Rotation angle.
        /// @throws std::invalid_argument if axis is the exact zero vector.
        [[nodiscard]] Vector3 rotated(const Vector3 &axis, const double radians) const {
            const Vector3 k = axis.normalized();
            const double cosine = std::cos(radians);
            const double sine = std::sin(radians);

            const Vector3 term1 = *this * cosine;
            const Vector3 term2 = k.cross(*this) * sine;
            const Vector3 term3 = k * k.dot(*this) * (1.0 - cosine);

            return term1 + term2 + term3;
        }
    };

    [[nodiscard]] constexpr Vector3 operator*(const double scalar, const Vector3 &other) noexcept {
        return other * scalar;
    }
}
