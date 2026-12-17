//
// Created by Harel on 16/12/2026.
//

#pragma once

#include <cmath>
#include <stdexcept>

namespace airfoil::math {
    struct Vector3 {
        double x{0.0};
        double y{0.0};
        double z{0.0};

        [[nodiscard]] double magnitude() const noexcept {
            return std::hypot(x, y, z);
        }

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

        constexpr Vector3 &operator/=(const double scalar) {
            if (scalar == 0.0) throw std::invalid_argument{"Vector3: division by zero"};
            x /= scalar;
            y /= scalar;
            z /= scalar;
            return *this;
        }

        [[nodiscard]] constexpr bool operator==(const Vector3 &other) const noexcept = default;

        [[nodiscard]] Vector3 normalized() const {
            return *this / magnitude();
        }

        [[nodiscard]] constexpr double dot(const Vector3 &other) const noexcept {
            return x * other.x + y * other.y + z * other.z;
        }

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

        [[nodiscard]] double angleTo(const Vector3 &other) const {
            if (*this == Vector3{} || other == Vector3{}) {
                throw std::invalid_argument{"Vector3: angle of zero vector is undefined"};
            }

            return std::atan2(cross(other).magnitude(), dot(other));
        }

        [[nodiscard]] Vector3 rotatedX(const double radians) const noexcept {
            const double cosine = std::cos(radians);
            const double sine = std::sin(radians);

            return {
                .x = x,
                .y = y * cosine - z * sine,
                .z = z * cosine + y * sine
            };
        }

        [[nodiscard]] Vector3 rotatedY(const double radians) const noexcept {
            const double cosine = std::cos(radians);
            const double sine = std::sin(radians);

            return {
                .x = x * cosine + z * sine,
                .y = y,
                .z = z * cosine - x * sine
            };
        }

        [[nodiscard]] Vector3 rotatedZ(const double radians) const noexcept {
            const double cosine = std::cos(radians);
            const double sine = std::sin(radians);

            return {
                .x = x * cosine - y * sine,
                .y = y * cosine + x * sine,
                .z = z
            };
        }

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
