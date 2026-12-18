//
// Created by Harel on 17/12/2026.
//

#pragma once

#include <string>
#include <cstddef>

#include "core/geometry/airfoil.h"

//
// Created by Harel on 17/12/2026.
//

#pragma once

#include <string>
#include <cstddef>

#include "core/geometry/airfoil.h"

namespace airfoil::geometry {
    class NACA4 {
    private:
        struct Parameters {
            double maxCamber;
            double camberPosition;
            double maxThickness;
        };

        [[nodiscard]] static Parameters parseDesignation(
            const std::string &designation
        );

        [[nodiscard]] static double getThicknessAt(
            double x,
            double maxThickness,
            bool closedTrailingEdge
        ) noexcept;

        [[nodiscard]] static double getCamberAt(
            double x,
            const Parameters &parameters
        ) noexcept;

        [[nodiscard]] static double getCamberSlopeAt(
            double x,
            const Parameters &parameters
        ) noexcept;

    public:
        NACA4() = delete;

        [[nodiscard]] static bool isDesignationValid(
            const std::string &designation
        ) noexcept;

        [[nodiscard]] static Airfoil generate(
            const std::string &designation,
            double chordLength,
            std::size_t pointsPerSurface = 150,
            bool closedTrailingEdge = true
        );
    };
}
