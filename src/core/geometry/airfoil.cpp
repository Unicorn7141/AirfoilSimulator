//
// Created by Harel on 17/12/2026.
//

#include "airfoil.h"

#include <cmath>
#include <stdexcept>
#include <algorithm>
#include <utility>
#include <limits>

namespace airfoil::geometry {
    bool Airfoil::isChordLengthValid(const double chordLength) noexcept {
        return (chordLength > 0.0 && std::isfinite(chordLength));
    }

    bool Airfoil::areSurfacesValid(const std::vector<math::Vector2> &upperSurface,
                                   const std::vector<math::Vector2> &lowerSurface) {
        if (upperSurface.size() < 2 || lowerSurface.size() < 2) return false;

        constexpr math::Vector2 origin{.x = 0.0, .y = 0.0};
        const math::Vector2 &upperEnd = upperSurface.back();
        const math::Vector2 &lowerEnd = lowerSurface.back();
        constexpr double tolerance = 1e-9;
        const math::Vector2 midpoint = (upperEnd + lowerEnd) / 2.0;

        for (const auto &[x, y]: upperSurface) if (!std::isfinite(x) || !std::isfinite(y)) return false;
        for (const auto &[x, y]: lowerSurface) if (!std::isfinite(x) || !std::isfinite(y)) return false;
        if (upperSurface.front() != origin || lowerSurface.front() != origin) return false;
        if (constexpr math::Vector2 expected{.x = 1.0, .y = 0.0}; midpoint.distanceTo(expected) > tolerance)
            return
                    false;
        for (std::size_t i = 1; i < upperSurface.size(); ++i)
            if (upperSurface.at(i) == upperSurface.at(i - 1))
                return false;
        for (std::size_t i = 1; i < lowerSurface.size(); ++i)
            if (lowerSurface.at(i) == lowerSurface.at(i - 1))
                return false;

        std::vector<math::Vector2> boundary = upperSurface;
        for (std::size_t i = lowerSurface.size() - 1; i > 0; --i) {
            if (lowerSurface.at(i) == upperEnd && i == (lowerSurface.size() - 1)) continue;
            boundary.push_back(lowerSurface.at(i));
        }

        if (boundary.size() < 3) return false;

        if (std::ranges::none_of(boundary, [](const math::Vector2 &point) {
            return point.x >= 1.0;
        }))
            return false;

        const std::size_t n = boundary.size();

        for (std::size_t i = 0; i < n; ++i) {
            const math::Vector2 &a = boundary.at(i);
            const math::Vector2 &b = boundary.at((i + 1) % n);

            for (std::size_t j = i + 1; j < n; ++j) {
                const math::Vector2 &c = boundary.at(j);
                const math::Vector2 &d = boundary.at((j + 1) % n);

                const bool adjacent = (j == i + 1);
                const bool closingAdjacent = (i == 0 && j == n - 1);

                if (adjacent) {
                    if (isPointOnSegment(a, b, d) || isPointOnSegment(c, d, a)) return false;
                    continue;
                }
                if (closingAdjacent) {
                    if (isPointOnSegment(a, b, c) || isPointOnSegment(c, d, b)) return false;
                    continue;
                }

                if (segmentsIntersect(a, b, c, d)) return false;
            }
        }

        double signedArea = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            const math::Vector2 &a = boundary.at(i);
            const math::Vector2 &b = boundary.at((i + 1) % n);

            signedArea += a.cross(b);
        }

        signedArea /= 2.0;


        return (signedArea < 0.0) && std::isfinite(signedArea);
    }

    bool Airfoil::segmentsIntersect(const math::Vector2 &a, const math::Vector2 &b, const math::Vector2 &c,
                                    const math::Vector2 &d) noexcept {
        const double o1 = (b - a).cross(c - a);
        const double o2 = (b - a).cross(d - a);
        const double o3 = (d - c).cross(a - c);
        const double o4 = (d - c).cross(b - c);
        const bool oppositeAB = (o1 > 0.0 && o2 < 0.0) || (o1 < 0.0 && o2 > 0.0);
        const bool oppositeCD = (o3 > 0.0 && o4 < 0.0) || (o3 < 0.0 && o4 > 0.0);

        if (oppositeAB && oppositeCD) return true;


        if (o1 == 0.0 && isPointOnSegment(a, b, c)) return true;
        if (o2 == 0.0 && isPointOnSegment(a, b, d)) return true;
        if (o3 == 0.0 && isPointOnSegment(c, d, a)) return true;
        if (o4 == 0.0 && isPointOnSegment(c, d, b)) return true;

        return false;
    }

    bool Airfoil::isPointOnSegment(const math::Vector2 &a, const math::Vector2 &b, const math::Vector2 &p) noexcept {
        if ((b - a).cross(p - a) != 0.0) return false;
        const double minX = std::min(a.x, b.x);
        const double maxX = std::max(a.x, b.x);

        const double minY = std::min(a.y, b.y);
        const double maxY = std::max(a.y, b.y);

        const bool withinX = p.x >= minX && p.x <= maxX;
        const bool withinY = p.y >= minY && p.y <= maxY;

        return withinX && withinY;
    }

    std::pair<double, double> Airfoil::getVerticalBoundsAt(const double x) const {
        if (!std::isfinite(x) || x < 0.0 || x > 1.0)
            throw std::invalid_argument("Airfoil: x must be finite and within [0, 1]");

        double maxY = -std::numeric_limits<double>::infinity();
        double minY = std::numeric_limits<double>::infinity();

        const auto processSegment = [&](const math::Vector2 &a, const math::Vector2 &b) {
            if (x < std::min(a.x, b.x) || x > std::max(a.x, b.x)) return;
            if (a.x == b.x) {
                minY = std::min({minY, a.y, b.y});
                maxY = std::max({maxY, a.y, b.y});
                return;
            }
            const double t = (x - a.x) / (b.x - a.x);
            const double y = a.y + t * (b.y - a.y);

            maxY = std::max(maxY, y);
            minY = std::min(minY, y);
        };

        for (std::size_t i = 0; i + 1 < upperSurface.size(); ++i)
            processSegment(
                upperSurface.at(i), upperSurface.at(i + 1));

        for (std::size_t i = 0; i + 1 < lowerSurface.size(); ++i)
            processSegment(
                lowerSurface.at(i), lowerSurface.at(i + 1));

        processSegment(upperSurface.back(), lowerSurface.back());

        if (!std::isfinite(minY) || !std::isfinite(maxY)) throw std::domain_error("Airfoil: no valid bounds at x");

        return {minY, maxY};
    }

    Airfoil::Airfoil(
        std::string m_name,
        const double m_chordLength,
        const std::vector<math::Vector2> &m_upperSurface,
        const std::vector<math::Vector2> &m_lowerSurface
    ) : name(std::move(m_name)),
        chordLength(m_chordLength),
        upperSurface(m_upperSurface),
        lowerSurface(m_lowerSurface) {
        if (name.empty()) throw std::invalid_argument("Airfoil: name cannot be empty");
        if (!isChordLengthValid(m_chordLength)) throw std::invalid_argument("Airfoil: invalid chord length");
        if (!areSurfacesValid(m_upperSurface, m_lowerSurface))
            throw std::invalid_argument(
                "Airfoil: invalid surface geometry");
    }

    const std::string &Airfoil::getName() const noexcept { return name; }
    double Airfoil::getChordLength() const noexcept { return chordLength; }
    const std::vector<math::Vector2> &Airfoil::getUpperSurface() const noexcept { return upperSurface; }
    const std::vector<math::Vector2> &Airfoil::getLowerSurface() const noexcept { return lowerSurface; }
    std::size_t Airfoil::getPointCount() const noexcept { return upperSurface.size() + lowerSurface.size(); }

    void Airfoil::setName(const std::string &m_name) {
        if (m_name.empty()) throw std::invalid_argument("Airfoil: name must not be empty");
        name = m_name;
    }

    void Airfoil::setChordLength(const double m_chordLength) {
        if (!isChordLengthValid(m_chordLength)) throw std::invalid_argument("Airfoil: invalid chord length");
        chordLength = m_chordLength;
    }

    void Airfoil::setSurfaces(const std::vector<math::Vector2> &m_upperSurface,
                              const std::vector<math::Vector2> &m_lowerSurface) {
        if (!areSurfacesValid(m_upperSurface, m_lowerSurface))
            throw std::invalid_argument("Airfoil: invalid upper and/or lower surface geometry");
        auto newUpperSurface = m_upperSurface;
        auto newLowerSurface = m_lowerSurface;

        upperSurface.swap(newUpperSurface);
        lowerSurface.swap(newLowerSurface);
    }

    math::Vector2 Airfoil::getLeadingEdge() const noexcept {
        return upperSurface.front();
    }

    math::Vector2 Airfoil::getTrailingEdge() const noexcept {
        return (upperSurface.back() + lowerSurface.back()) / 2.0;
    }

    double Airfoil::getThicknessAt(const double x) const {
        const auto [minY, maxY] = getVerticalBoundsAt(x);

        return (maxY - minY) * chordLength;
    }

    double Airfoil::getMaxThickness() const {
        double maxThickness = 0.0;

        for (const auto &[x, _]: upperSurface) {
            if (x < 0.0 || x > 1.0) continue;
            const double thickness = getThicknessAt(x);
            maxThickness = std::max(maxThickness, thickness);
        }
        for (const auto &[x, _]: lowerSurface) {
            if (x < 0.0 || x > 1.0) continue;
            const double thickness = getThicknessAt(x);
            maxThickness = std::max(maxThickness, thickness);
        }

        maxThickness = std::max({maxThickness, getThicknessAt(0.0), getThicknessAt(1.0)});

        return maxThickness;
    }

    double Airfoil::getCamberAt(const double x) const {
        const auto [minY, maxY] = getVerticalBoundsAt(x);
        return ((maxY + minY) / 2.0) * chordLength;
    }

    double Airfoil::getMaxCamber() const {
        double maxCamber = 0.0;
        const auto compareMagnitude = [](const double a, const double b) {
            return std::abs(a) < std::abs(b);
        };

        for (const auto &[x, _]: upperSurface) {
            if (x < 0.0 || x > 1.0) continue;
            const double camber = getCamberAt(x);
            maxCamber = std::max(maxCamber, camber, compareMagnitude);
        }
        for (const auto &[x, _]: lowerSurface) {
            if (x < 0.0 || x > 1.0) continue;
            const double camber = getCamberAt(x);
            maxCamber = std::max(maxCamber, camber, compareMagnitude);
        }


        maxCamber = std::max({maxCamber, getCamberAt(0.0), getCamberAt(1.0)}, compareMagnitude);

        return maxCamber;
    }

    double Airfoil::getArea() const noexcept {
        double signedArea = 0.0;

        for (std::size_t i = 0; i + 1 < upperSurface.size(); ++i) {
            const auto &a = upperSurface.at(i);
            const auto &b = upperSurface.at(i + 1);

            signedArea += a.cross(b);
        }

        for (std::size_t i = lowerSurface.size() - 1; i > 0; --i) {
            const auto &a = lowerSurface.at(i);
            const auto &b = lowerSurface.at(i - 1);

            signedArea += a.cross(b);
        }

        signedArea += upperSurface.back().cross(lowerSurface.back());

        return std::abs(signedArea / 2.0) * chordLength * chordLength;
    }

    double Airfoil::getPerimeter() const noexcept {
        double perimeter = 0.0;

        for (std::size_t i = 0; i + 1 < upperSurface.size(); ++i) {
            const auto &a = upperSurface.at(i);
            const auto &b = upperSurface.at(i + 1);

            perimeter += a.distanceTo(b);
        }

        for (std::size_t i = 0; i + 1 < lowerSurface.size(); ++i) {
            const auto &a = lowerSurface.at(i);
            const auto &b = lowerSurface.at(i + 1);

            perimeter += a.distanceTo(b);
        }

        perimeter += upperSurface.back().distanceTo(lowerSurface.back());

        return perimeter * chordLength;
    }
}
