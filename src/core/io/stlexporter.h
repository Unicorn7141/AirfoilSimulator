///
/// Created by Harel on 19/12/2026.
///


#pragma once //AIRFOILSIMULATOR_STLEXPORTER_H

#include <filesystem>
#include <ostream>
#include <cstdint>

#include "core/geometry/mesh.h"

namespace airfoil::io {
    class STLExporter {
    private:
        static void writeUInt16(std::ostream &stream, std::uint16_t value);

        static void writeUInt32(std::ostream &stream, std::uint32_t value);

        static void writeFloat(std::ostream &stream, float value);

        static math::Vector3 convertVector(const math::Vector3 &vector, double scale);

        static void writeVector3(std::ostream &stream, const math::Vector3 &vector);

    public:
        STLExporter() = delete;

        static void exportBinary(const std::filesystem::path &path, const geometry::Mesh &mesh, double scale = 1000.0);
    };
}
