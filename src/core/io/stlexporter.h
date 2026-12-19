///
/// Created by Harel on 19/12/2026.
///


#pragma once //AIRFOILSIMULATOR_STLEXPORTER_H

#include <filesystem>
#include <ostream>
#include <cstdint>

#include "core/geometry/mesh.h"

namespace airfoil::io {
    /// Stateless binary STL writer for validated indexed triangular meshes.
    class STLExporter {
    private:
        /// Emit two bytes in little-endian order, independent of native byte order.
        static void writeUInt16(std::ostream &stream, std::uint16_t value);

        /// Emit four bytes in little-endian order.
        static void writeUInt32(std::ostream &stream, std::uint32_t value);

        /// Preserve the IEEE 754 binary32 bit pattern when serializing a float.
        static void writeFloat(std::ostream &stream, float value);

        /// Scale and range-check coordinates, then retain their float-rounded values as doubles.
        static math::Vector3 convertVector(const math::Vector3 &vector, double scale);

        /// Write three float components; the caller must ensure they are representable.
        static void writeVector3(std::ostream &stream, const math::Vector3 &vector);

    public:
        STLExporter() = delete;

        /// Write a nonempty, edge-closed, consistently wound mesh with positive finite signed volume.
        /// Scale defaults to metres-to-millimetres conversion; STL itself has no units.
        /// Validation precedes opening; existing files are truncated and I/O failure may leave partial output.
        /// Throws invalid_argument, overflow_error, domain_error or runtime_error for validation/I/O failures.
        /// Does not guarantee geometric manifoldness or printability.
        static void exportBinary(const std::filesystem::path &path, const geometry::Mesh &mesh, double scale = 1000.0);
    };
}
