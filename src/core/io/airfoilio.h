//
// Created by Harel on 18/12/2026.
//

#pragma once

#include <filesystem>
#include "core/geometry/airfoil.h"

namespace airfoil::io {
    class AirfoilIO {
    public:
        static geometry::Airfoil importDAT(const std::filesystem::path& filePath, double chordLength);
        static void exportDAT(const std::filesystem::path& filePath, const geometry::Airfoil& airfoil);
    };
}
