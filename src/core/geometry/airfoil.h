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
    /// Validated 2D airfoil profile stored in chord-normalized coordinates.
    ///
    /// Coordinate convention: x runs from the leading edge (LE) toward the trailing
    /// edge (TE), y points up. Stored coordinates are unitless (divided by chord);
    /// physical results multiply by chordLength (lengths scale by c, area by c^2).
    /// The unit of chordLength (the tests use metres) is the unit of every result.
    ///
    /// Class invariants, enforced by the constructor and setSurfaces():
    ///  - name is non-empty (whitespace-only names and embedded newlines are accepted).
    ///    DAT export, including AirfoilLib saves, applies stricter display-name
    ///    rules. A library filename is separate from this name.
    ///  - chordLength is finite and > 0.
    ///  - Each surface has >= 2 points, all coordinates are finite, and no two
    ///    consecutive points on one surface are exactly equal.
    ///  - Both surfaces are ordered LE -> TE and both start at exactly (0, 0).
    ///  - The TE midpoint (upper.back() + lower.back()) / 2 is within 1e-9 of (1, 0).
    ///  - At least one vertex has x >= 1.0, so every station x in [0, 1] is covered.
    ///  - The closed boundary upper (LE -> TE), TE closing segment, lower (TE -> LE)
    ///    is a simple polygon (no crossings, touching, or collinear backtracking)
    ///    with clockwise orientation (negative signed area). Orientation does not enforce
    ///    pointwise ordering on non-x-monotone profiles.
    ///  - The TE is "closed" when upper.back() == lower.back() exactly; otherwise a
    ///    straight closing segment joins the two endpoints (open or blunt TE).
    ///
    /// Moved-from objects need not satisfy these invariants: only assign to or
    /// destroy them. Geometry queries on empty surfaces may terminate or have
    /// undefined behavior.
    ///
    /// Thread safety: const members only read state and may run concurrently; any
    /// setter concurrent with another access to the same object is a data race.
    class Airfoil {
    private:
        std::string name;
        double chordLength;
        std::vector<math::Vector2> upperSurface;
        std::vector<math::Vector2> lowerSurface;

        // Helper functions

        /// @return true if chordLength is finite and strictly positive.
        [[nodiscard]] static bool isChordLengthValid(double chordLength) noexcept;

        /// Checks every surface invariant listed on the class. Uses floating-point orientation
        /// comparisons without a tolerance, except for the 1e-9 TE-midpoint test.
        /// Complexity: O(n^2) in the total point count (all-pairs segment test).
        /// @return true if the surfaces form a valid profile.
        [[nodiscard]] static bool areSurfacesValid(const std::vector<math::Vector2> &upperSurface,
                                                   const std::vector<math::Vector2> &lowerSurface);

        /// Closed-segment intersection test for [a, b] and [c, d], including touching
        /// endpoints and collinear overlap. Floating-point orientation tests, no tolerance.
        [[nodiscard]] static bool segmentsIntersect(const math::Vector2 &a, const math::Vector2 &b,
                                                    const math::Vector2 &c, const math::Vector2 &d) noexcept;

        /// @return true if the computed cross product is zero and p lies inside the
        ///         bounding box (endpoints included). No tolerance.
        [[nodiscard]] static bool isPointOnSegment(const math::Vector2 &a, const math::Vector2 &b,
                                                   const math::Vector2 &p) noexcept;

        /// Vertical envelope of the whole closed boundary at a normalized station.
        /// Every segment spanning x contributes, including the TE closing segment;
        /// a vertical segment at x contributes both endpoints.
        /// @param x Normalized chordwise station in [0, 1].
        /// @return {minY, maxY} in normalized units.
        /// @throws std::invalid_argument if x is non-finite or outside [0, 1].
        /// @throws std::domain_error if the computed vertical bounds are missing or non-finite.
        [[nodiscard]] std::pair<double, double> getVerticalBoundsAt(double x) const;

    public:
        /// Copies both surfaces and validates them.
        /// @param m_name Display name; must be non-empty.
        /// @param m_chordLength Physical chord; finite and > 0.
        /// @param m_upperSurface Upper surface, normalized, LE -> TE.
        /// @param m_lowerSurface Lower surface, normalized, LE -> TE.
        /// @throws std::invalid_argument if any class invariant is violated.
        Airfoil(std::string m_name, double m_chordLength, const std::vector<math::Vector2> &m_upperSurface,
                const std::vector<math::Vector2> &m_lowerSurface);

        // Getters
        [[nodiscard]] const std::string &getName() const noexcept;

        [[nodiscard]] double getChordLength() const noexcept;

        /// @return Normalized upper surface, LE -> TE. References and iterators to elements
        ///         may be invalidated when surfaces are replaced.
        [[nodiscard]] const std::vector<math::Vector2> &getUpperSurface() const noexcept;

        /// @return Normalized lower surface, LE -> TE. Same lifetime considerations as getUpperSurface().
        [[nodiscard]] const std::vector<math::Vector2> &getLowerSurface() const noexcept;

        /// @return upper.size() + lower.size(). The shared LE is counted twice, and so
        ///         is a closed TE.
        [[nodiscard]] std::size_t getPointCount() const noexcept;

        // Setters

        /// @throws std::invalid_argument if m_name is empty; the name is unchanged.
        void setName(const std::string &m_name);

        /// Rescales all physical results; normalized coordinates are unchanged.
        /// @throws std::invalid_argument if the value is non-finite or <= 0; state is unchanged.
        void setChordLength(double m_chordLength);

        /// Replaces both surfaces with the strong exception guarantee. Safe to pass
        /// this object's own surfaces (inputs are copied before the swap).
        /// @throws std::invalid_argument if the new surfaces are invalid; state is unchanged.
        void setSurfaces(const std::vector<math::Vector2> &m_upperSurface,
                         const std::vector<math::Vector2> &m_lowerSurface);

        // Geometry

        /// @return Normalized LE; always exactly (0, 0) by invariant.
        [[nodiscard]] math::Vector2 getLeadingEdge() const noexcept;

        /// @return Normalized midpoint of the two surface endpoints (within 1e-9 of (1, 0)).
        [[nodiscard]] math::Vector2 getTrailingEdge() const noexcept;

        /// Vertical thickness: (maxY - minY) * chordLength at station x. This is the
        /// vertical extent of the whole boundary, not the thickness measured normal
        /// to the camber line, and it spans every crossing on non-x-monotone profiles.
        /// @param x Normalized station in [0, 1].
        /// @return Thickness in chord units.
        /// @throws std::invalid_argument if x is non-finite or outside [0, 1].
        [[nodiscard]] double getThicknessAt(double x) const;

        /// Maximum of getThicknessAt() over every vertex abscissa in [0, 1] plus x = 0
        /// and x = 1. Exact in ideal arithmetic for a simple piecewise-linear boundary.
        /// Complexity: O(n^2).
        [[nodiscard]] double getMaxThickness() const;

        /// Signed midpoint of the vertical envelope, ((maxY + minY) / 2) * chordLength.
        /// For NACA sections this differs slightly from the analytic mean camber line.
        /// @param x Normalized station in [0, 1].
        /// @throws std::invalid_argument if x is non-finite or outside [0, 1].
        [[nodiscard]] double getCamberAt(double x) const;

        /// @return The signed getCamberAt() value with the largest magnitude over the
        ///         same stations as getMaxThickness(); 0.0 if all are zero. On equal
        ///         magnitudes the first value scanned is kept. Discontinuous envelopes can
        /// make a larger magnitude occur between sampled stations. Complexity: O(n^2).
        [[nodiscard]] double getMaxCamber() const;

        /// Enclosed area via the shoelace formula over the closed boundary, in chord
        /// units squared. Relies on the class invariants (see the moved-from note).
        [[nodiscard]] double getArea() const noexcept;

        /// Length of the closed boundary, including any open-TE gap, in chord units.
        [[nodiscard]] double getPerimeter() const noexcept;
    };
}
