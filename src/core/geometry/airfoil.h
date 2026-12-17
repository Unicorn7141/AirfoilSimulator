//
// Created by Harel on 17/12/2026.
//

#pragma once

#include <string>
#include <vector>
#include <cstddef>
#include <utility>

#include "core/math/vector2.h"

namespace airfoil::geometry {
    class Airfoil {
    private:
        std::string name;
        double chordLength;
        std::vector<math::Vector2> upperSurface;
        std::vector<math::Vector2> lowerSurface;

        // Helper functions
        [[nodiscard]] static bool isChordLengthValid(double chordLength) noexcept;

        [[nodiscard]] static bool areSurfacesValid(const std::vector<math::Vector2> &upperSurface,
                                                   const std::vector<math::Vector2> &lowerSurface);

        [[nodiscard]] static bool segmentsIntersect(const math::Vector2 &a, const math::Vector2 &b,
                                                    const math::Vector2 &c, const math::Vector2 &d) noexcept;

        [[nodiscard]] static bool isPointOnSegment(const math::Vector2 &a, const math::Vector2 &b,
                                                   const math::Vector2 &p) noexcept;

        [[nodiscard]] std::pair<double, double> getVerticalBoundsAt(double x) const;

    public:
        Airfoil(std::string m_name, double m_chordLength, const std::vector<math::Vector2> &m_upperSurface,
                const std::vector<math::Vector2> &m_lowerSurface);

        // Getters
        [[nodiscard]] const std::string &getName() const noexcept;

        [[nodiscard]] double getChordLength() const noexcept;

        [[nodiscard]] const std::vector<math::Vector2> &getUpperSurface() const noexcept;

        [[nodiscard]] const std::vector<math::Vector2> &getLowerSurface() const noexcept;

        [[nodiscard]] std::size_t getPointCount() const noexcept;

        // Setters
        void setName(const std::string &m_name);

        void setChordLength(double m_chordLength);

        void setSurfaces(const std::vector<math::Vector2> &m_upperSurface,
                         const std::vector<math::Vector2> &m_lowerSurface);

        // Geometry
        [[nodiscard]] math::Vector2 getLeadingEdge() const noexcept;

        [[nodiscard]] math::Vector2 getTrailingEdge() const noexcept;

        [[nodiscard]] double getThicknessAt(double x) const;

        [[nodiscard]] double getMaxThickness() const;

        [[nodiscard]] double getCamberAt(double x) const;

        [[nodiscard]] double getMaxCamber() const;

        [[nodiscard]] double getArea() const noexcept;

        [[nodiscard]] double getPerimeter() const noexcept;
    };
}
