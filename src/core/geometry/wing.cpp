///
/// Created by Harel on 19/12/2026.
///


#include "wing.h"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace airfoil::geometry {
    Wing::Wing(Airfoil m_airfoil, const double m_span) : airfoil(std::move(m_airfoil)),
                                                         span(m_span) {
        if (!std::isfinite(span) || span <= 0) throw std::invalid_argument("Wing: span must be finite and positive");
    }

    const Airfoil &Wing::getAirfoil() const noexcept {
        return airfoil;
    }

    double Wing::getSpan() const noexcept {
        return span;
    }

    double Wing::getChordLength() const noexcept {
        return airfoil.getChordLength();
    }

    double Wing::getAspectRatio() const noexcept {
        return span / getChordLength();
    }

    double Wing::getPlanformArea() const noexcept {
        return span * getChordLength();
    }

    double Wing::getVolume() const noexcept {
        // Airfoil area is already scaled by chord squared.
        return span * airfoil.getArea();
    }

    std::vector<math::Vector3> Wing::getUpperSurfaceAt(const double z) const {
        return generateSurfaceAt(airfoil.getUpperSurface(), z);
    }

    std::vector<math::Vector3> Wing::getLowerSurfaceAt(const double z) const {
        return generateSurfaceAt(airfoil.getLowerSurface(), z);
    }

    void Wing::setAirfoil(Airfoil m_airfoil) noexcept {
        airfoil = std::move(m_airfoil);
    }

    void Wing::setSpan(const double m_span) {
        if (!std::isfinite(m_span) || m_span <= 0)
            throw std::invalid_argument("Wing: span must be finite and positive");

        span = m_span;
    }

    std::vector<math::Vector3> Wing::generateSurfaceAt(const std::vector<math::Vector2> &points, const double z) const {
        if (!std::isfinite(z) || z < -span / 2.0 || z > span / 2.0)
            throw std::invalid_argument("Wing: z must be finite and within [-span/2, span/2]");

        // X and Y are normalized in Airfoil; Z is already a physical station.
        const auto chord = getChordLength();
        std::vector<math::Vector3> surface;
        surface.reserve(points.size());

        for (const auto &[x, y]: points) {
            surface.emplace_back(x * chord, y * chord, z);
        }

        return surface;
    }
}
