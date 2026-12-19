///
/// Created by Harel on 17/12/2026.
///

#include "naca4.h"
#include "core/math/constants.h"

#include <algorithm>
#include <stdexcept>
#include <cmath>
#include <vector>

namespace airfoil::geometry {
    NACA4::Parameters NACA4::parseDesignation(const std::string &designation) {
        if (!isDesignationValid(designation)) throw std::invalid_argument("NACA4: invalid designation");

        /// Digits are validated above, so c - '0' is in [0, 9].
        const auto maxCamber = (designation.at(0) - '0') / 100.0;
        const auto camberPosition = (designation.at(1) - '0') / 10.0;
        const auto maxThickness = ((designation.at(2) - '0') * 10 + (designation.at(3) - '0')) / 100.0;

        return Parameters{
            .maxCamber = maxCamber,
            .camberPosition = camberPosition,
            .maxThickness = maxThickness,
        };
    }

    double NACA4::getThicknessAt(const double x, const double maxThickness, const bool closedTrailingEdge) noexcept {
        /// With a4 = -0.1036 the coefficients sum to exactly 0 at x = 1, but the
        /// floating-point evaluation leaves a tiny residual, hence the exact return.
        /// With a4 = -0.1015 the sum is 0.0021, so y_t(1) = 0.0105 * t.
        const double a4 = closedTrailingEdge ? -0.1036 : -0.1015;
        if (closedTrailingEdge && x == 1.0) return 0.0;

        const double yt = 5.0 * maxThickness * (
                              0.2969 * std::sqrt(x)
                              - 0.1260 * x
                              - 0.3516 * std::pow(x, 2)
                              + 0.2843 * std::pow(x, 3)
                              + a4 * std::pow(x, 4)
                          );
        return yt;
    }

    bool NACA4::isDesignationValid(const std::string &designation) noexcept {
        if (designation.size() != 4) return false;
        for (const char c: designation) {
            if (c >= '0' && c <= '9') continue;
            return false;
        }
        /// Zero thickness would give a degenerate (zero-area) profile.
        if ((designation.at(2) - '0') * 10 + (designation.at(3) - '0') == 0) return false;

        /// M and P must be both zero or both non-zero: camber with p = 0 would divide
        /// by zero in the camber formulas, and p != 0 without camber is meaningless.
        if ((designation.at(1) - '0' == 0) != (designation.at(0) - '0' == 0)) return false;
        return true;
    }

    double NACA4::getCamberAt(const double x, const Parameters &parameters) noexcept {
        const auto maxCamber = parameters.maxCamber;
        const auto camberPosition = parameters.camberPosition;
        /// Symmetric section; also guards the p = 0 division below.
        if (maxCamber == 0.0) return 0.0;
        /// Forward arc (0 <= x <= p) and aft arc (p < x <= 1); continuous with zero
        /// slope at x = p, where y_c = m.
        if (x <= camberPosition)
            return maxCamber / std::pow(camberPosition, 2) * (2 * camberPosition * x - std::pow(x, 2));

        return maxCamber / std::pow(1 - camberPosition, 2) * (
                   1 - 2 * camberPosition + 2 * camberPosition * x - std::pow(x, 2));
    }

    double NACA4::getCamberSlopeAt(const double x, const Parameters &parameters) noexcept {
        const auto maxCamber = parameters.maxCamber;
        const auto camberPosition = parameters.camberPosition;
        if (maxCamber == 0.0) return 0.0;
        if (x <= camberPosition)
            return 2 * maxCamber / std::pow(camberPosition, 2) * (camberPosition - x);
        return 2 * maxCamber / std::pow(1 - camberPosition, 2) * (camberPosition - x);
    }

    Airfoil NACA4::generate(const std::string &designation, double chordLength, std::size_t pointsPerSurface,
                            bool closedTrailingEdge) {
        if (!std::isfinite(chordLength) || chordLength <= 0.0)
            throw std::invalid_argument(
                "NACA4: chord length must be finite and positive");
        if (pointsPerSurface < 3) throw std::invalid_argument("NACA4: there must be at least 3 points per surface");

        const Parameters parameters = NACA4::parseDesignation(designation);
        std::vector<math::Vector2> upperSurface;
        std::vector<math::Vector2> lowerSurface;

        upperSurface.reserve(pointsPerSurface);
        lowerSurface.reserve(pointsPerSurface);

        for (std::size_t i = 0; i < pointsPerSurface; ++i) {
            /// Cosine spacing: x = (1 - cos(beta)) / 2 with beta uniform in [0, pi],
            /// clustering samples at the LE and TE where curvature is highest.
            /// The intended final station is x = 1; floating-point rounding applies.
            const auto beta = i * math::constants::PI / (pointsPerSurface - 1.0);
            const auto x = (1.0 - std::cos(beta)) / 2.0;

            const auto yt = getThicknessAt(x, parameters.maxThickness, closedTrailingEdge);
            const auto yc = getCamberAt(x, parameters);
            const auto slope = getCamberSlopeAt(x, parameters);
            const auto theta = std::atan(slope);

            const math::Vector2 camberPoint{.x = x, .y = yc};

            /// Unit normal to the camber line, pointing to the upper side. The
            /// thickness is applied perpendicular to the camber line, so upper x
            /// values are not the sample x (they can be < 0 near the LE and > 1 at
            /// an open, cambered TE).
            const math::Vector2 normal{.x = -std::sin(theta), .y = std::cos(theta)};

            const math::Vector2 displacement = normal * yt;

            const math::Vector2 upperPoint = camberPoint + displacement;
            const math::Vector2 lowerPoint = camberPoint - displacement;

            upperSurface.push_back(upperPoint);
            lowerSurface.push_back(lowerPoint);
        }

        /// y_t(0) = y_c(0) = 0 already; these assignments make the Airfoil invariant
        /// (LE exactly at the origin) independent of rounding.
        upperSurface.front() = {.x = 0.0, .y = 0.0};
        lowerSurface.front() = {.x = 0.0, .y = 0.0};

        /// Removes rounding in y_c(1), so a closed TE becomes the exact shared point
        /// that Airfoil recognizes as closed. An open TE keeps both endpoints, whose
        /// midpoint is the camber point near (1, 0).
        if (closedTrailingEdge) {
            upperSurface.back() = {.x = 1.0, .y = 0.0};
            lowerSurface.back() = {.x = 1.0, .y = 0.0};
        }

        return {"NACA " + designation, chordLength, upperSurface, lowerSurface};
    }
}
