//
// Created by Harel on 17/12/2026.
//

#pragma once

#include <string>
#include <cstddef>

#include "core/geometry/airfoil.h"

namespace airfoil::geometry {
    /// Generator for NACA four-digit airfoil sections (designation "MPTT").
    /// Non-instantiable; all members are static and stateless, so every function
    /// is safe to call concurrently.
    class NACA4 {
    private:
        /// Section parameters as fractions of chord.
        struct Parameters {
            double maxCamber;      ///< m = M / 100
            double camberPosition; ///< p = P / 10
            double maxThickness;   ///< t = TT / 100
        };

        /// @throws std::invalid_argument if isDesignationValid(designation) is false.
        [[nodiscard]] static Parameters parseDesignation(
            const std::string &designation
        );

        /// Half-thickness y_t(x) of the standard NACA thickness distribution.
        /// @param x Normalized station; expected in [0, 1] (std::sqrt of a negative x gives NaN).
        /// @param closedTrailingEdge Selects a4 = -0.1036 (zero thickness at x = 1)
        ///        or the original a4 = -0.1015 (finite TE thickness).
        [[nodiscard]] static double getThicknessAt(
            double x,
            double maxThickness,
            bool closedTrailingEdge
        ) noexcept;

        /// Mean camber line y_c(x); identically 0 when m == 0.
        /// Precondition: if m != 0 then 0 < p < 1 (guaranteed by parseDesignation).
        [[nodiscard]] static double getCamberAt(
            double x,
            const Parameters &parameters
        ) noexcept;

        /// Camber-line slope dy_c/dx; same preconditions as getCamberAt().
        [[nodiscard]] static double getCamberSlopeAt(
            double x,
            const Parameters &parameters
        ) noexcept;

    public:
        NACA4() = delete;

        /// Accepts exactly four ASCII digits where TT != 00 and either both M and P are
        /// zero (symmetric section) or both are non-zero (cambered section).
        /// Examples: "0012", "2412" are valid; "2012", "0412", "2400", "24A2" are not.
        [[nodiscard]] static bool isDesignationValid(
            const std::string &designation
        ) noexcept;

        /// Builds a normalized NACA four-digit profile with cosine spacing.
        /// @param designation Four-digit code; see isDesignationValid().
        /// @param chordLength Physical chord; finite and > 0.
        /// @param pointsPerSurface Samples per surface including both ends; >= 3.
        /// @param closedTrailingEdge If true, both surfaces end exactly at (1, 0); if
        ///        false, the TE is open with a total gap of about 0.021 * t (chord-normalized).
        /// @return Airfoil named "NACA " + designation, with the LE forced to exactly (0, 0).
        /// @throws std::invalid_argument for an invalid designation, chord, or point
        ///         count, or (in principle) if the Airfoil constructor rejects the
        ///         geometry.
        /// @throws std::length_error or std::bad_alloc for an unallocatable pointsPerSurface.
        [[nodiscard]] static Airfoil generate(
            const std::string &designation,
            double chordLength,
            std::size_t pointsPerSurface = 150,
            bool closedTrailingEdge = true
        );
    };
}
