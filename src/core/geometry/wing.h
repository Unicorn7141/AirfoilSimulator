///
/// Created by Harel on 19/12/2026.
///

#pragma once //AIRFOILSIMULATOR_WING_H

#include "core/geometry/airfoil.h"
#include "core/math/vector3.h"

#include <vector>

namespace airfoil::geometry {
    /// Constant-section straight wing, centered at Z = 0.
    /// X is chordwise, Y vertical, Z spanwise; chord and span share a length unit.
    /// Requires a valid, non-moved-from Airfoil. Moved-from Wing objects are
    /// suitable for reassignment or destruction only.
    class Wing {
    private:
        Airfoil airfoil;
        double span;


        [[nodiscard]] std::vector<math::Vector3> generateSurfaceAt(const std::vector<math::Vector2> &points,
                                                                   double z) const;

    public:
        /// Owns the supplied section; throws invalid_argument for nonfinite or nonpositive span.
        Wing(Airfoil m_airfoil, double m_span);

        /// Reference to the owned section; its surface storage may change on replacement.
        [[nodiscard]] const Airfoil &getAirfoil() const noexcept;

        [[nodiscard]] double getSpan() const noexcept;

        [[nodiscard]] double getChordLength() const noexcept;

        /// Dimensionless span / chord.
        [[nodiscard]] double getAspectRatio() const noexcept;

        /// Nominal rectangular planform area in squared length units.
        [[nodiscard]] double getPlanformArea() const noexcept;

        /// Solid extrusion volume in cubed length units.
        [[nodiscard]] double getVolume() const noexcept;

        /// Independent physical section points in LE-to-TE order.
        /// Both surface queries reject nonfinite or out-of-span stations.
        [[nodiscard]] std::vector<math::Vector3> getUpperSurfaceAt(double z) const;

        [[nodiscard]] std::vector<math::Vector3> getLowerSurfaceAt(double z) const;

        /// Replaces the owned section; preserves span.
        void setAirfoil(Airfoil m_airfoil) noexcept;

        /// Rejects nonfinite or nonpositive span without changing state.
        void setSpan(double m_span);
    };
}
