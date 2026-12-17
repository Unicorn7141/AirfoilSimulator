//
// Created by Harel on 16/12/2026.
//

#pragma once

#include <cmath>
#include <stdexcept>

namespace airfoil::math {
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

        [[nodiscard]] constexpr double cross(const Vector2 &other) const noexcept {
            return x * other.y - y * other.x;
        }

        [[nodiscard]] double distanceTo(const Vector2 &other) const noexcept {
            return (other - *this).magnitude();
        }

        [[nodiscard]] constexpr Vector2 perpendicular() const noexcept {
            return {.x = -y, .y = x};
        }

        [[nodiscard]] double angle() const {
            if (x == 0.0 && y == 0.0) throw std::invalid_argument("Vector2: angle of zero is undefined");
            return std::atan2(y, x);
        }

        [[nodiscard]] double angleTo(const Vector2 &other) const {
            if ((x == 0.0 && y == 0.0) || (other.x == 0.0 && other.y == 0.0)) {
                throw std::invalid_argument("Vector2: angle of zero vector is undefined");
            }

            return std::atan2(std::abs(cross(other)), dot(other));
        }

        [[nodiscard]] double magnitude() const noexcept {
            return std::hypot(x, y);
        }

        [[nodiscard]] constexpr double magnitudeSquared() const noexcept {
            return x * x + y * y;
        }

        [[nodiscard]] Vector2 normalized() const {
            return *this / magnitude();
        }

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
