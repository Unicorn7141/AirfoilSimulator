///
/// Created by Harel on 19/12/2026.
///

#pragma once //AIRFOILSIMULATOR_WING_H

#include "core/geometry/airfoil.h"
#include "core/math/vector3.h"

#include <vector>

namespace airfoil::geometry {
    class Wing {
    private:
        Airfoil airfoil;
        double span;


        [[nodiscard]] std::vector<math::Vector3> generateSurfaceAt(const std::vector<math::Vector2> &points,
                                                                   double z) const;

    public:
        Wing(Airfoil m_airfoil, double m_span);

        [[nodiscard]] const Airfoil &getAirfoil() const noexcept;

        [[nodiscard]] double getSpan() const noexcept;

        [[nodiscard]] double getChordLength() const noexcept;

        [[nodiscard]] double getAspectRatio() const noexcept;

        [[nodiscard]] double getPlanformArea() const noexcept;

        [[nodiscard]] double getVolume() const noexcept;

        [[nodiscard]] std::vector<math::Vector3> getUpperSurfaceAt(double z) const;

        [[nodiscard]] std::vector<math::Vector3> getLowerSurfaceAt(double z) const;

        void setAirfoil(Airfoil m_airfoil) noexcept;

        void setSpan(double m_span);
    };
}
