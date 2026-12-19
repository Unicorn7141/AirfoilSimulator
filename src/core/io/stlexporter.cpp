///
/// Created by Harel on 19/12/2026.
///


#include "stlexporter.h"

#include <algorithm>
#include <fstream>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <cmath>
#include <array>
#include <bit>
#include <vector>
#include <iterator>
#include <string_view>

namespace airfoil::io {
    void STLExporter::writeUInt16(std::ostream &stream, const std::uint16_t value) {
        // STL integers are little-endian: emit the least significant byte first.
        std::array<unsigned char, 2> bytes{};
        bytes[0] = value & 0xFFu;
        bytes[1] = (value >> 8u) & 0xFFu;
        stream.write(reinterpret_cast<const char *>(bytes.data()), bytes.size());
    }

    void STLExporter::writeUInt32(std::ostream &stream, const std::uint32_t value) {
        std::array<unsigned char, 4> bytes{};
        bytes[0] = static_cast<unsigned char>(value & 0xFFu);
        bytes[1] = static_cast<unsigned char>((value >> 8u) & 0xFFu);
        bytes[2] = static_cast<unsigned char>((value >> 16u) & 0xFFu);
        bytes[3] = static_cast<unsigned char>((value >> 24u) & 0xFFu);
        stream.write(reinterpret_cast<const char *>(bytes.data()), bytes.size());
    }

    void STLExporter::writeFloat(std::ostream &stream, const float value) {
        static_assert(sizeof(float) == sizeof(std::uint32_t));
        static_assert(std::numeric_limits<float>::is_iec559);

        // A numeric cast would discard the float encoding; bit_cast preserves it.
        writeUInt32(stream, std::bit_cast<std::uint32_t>(value));
    }

    math::Vector3 STLExporter::convertVector(const math::Vector3 &vector, const double scale) {
        const std::array coordinates{
            vector.x * scale,
            vector.y * scale,
            vector.z * scale,
        };
        // Check before narrowing: scaling can overflow even when the original coordinates are finite.
        constexpr double maxFloat = std::numeric_limits<float>::max();
        if (!std::ranges::all_of(coordinates, [&](const double coordinate) {
            return std::isfinite(coordinate) && std::abs(coordinate) <= maxFloat;
        }))
            throw std::overflow_error("STLExporter: coordinates exceed float range");

        // Keep rounded binary32 coordinates in doubles for subsequent geometric calculations.
        return {
            static_cast<float>(coordinates[0]),
            static_cast<float>(coordinates[1]),
            static_cast<float>(coordinates[2])
        };
    }

    void STLExporter::writeVector3(std::ostream &stream, const math::Vector3 &vector) {
        writeFloat(stream, static_cast<float>(vector.x));
        writeFloat(stream, static_cast<float>(vector.y));
        writeFloat(stream, static_cast<float>(vector.z));
    }

    void STLExporter::exportBinary(const std::filesystem::path &path, const geometry::Mesh &mesh, const double scale) {
        // Complete geometry and representation checks before truncating any destination.
        if (path.empty()) throw std::invalid_argument("STLExporter: path is empty");
        if (!std::isfinite(scale) || scale <= 0.0)
            throw std::invalid_argument(
                "STLExporter: scale must be finite and positive");
        if (mesh.getTriangleCount() == 0) throw std::invalid_argument("STLExporter: mesh is empty");
        if (!mesh.isWatertight()) throw std::invalid_argument("STLExporter: mesh is not watertight");
        if (!mesh.hasConsistentWinding()) throw std::invalid_argument("STLExporter: mesh has inconsistent winding");

        const auto volume = mesh.getSignedVolume();
        if (!std::isfinite(volume) || volume <= 0.0)
            throw std::invalid_argument("STLExporter: signed volume must be finite and positive");
        if (mesh.getTriangleCount() > std::numeric_limits<std::uint32_t>::max())
            throw std::overflow_error("STLExporter: triangle count exceeds maximum");

        const auto &vertices = mesh.getVertices();
        const auto &triangles = mesh.getTriangles();

        // Convert each indexed vertex once so adjacent faces share identical rounded coordinates.
        std::vector<math::Vector3> convertedVertices;
        convertedVertices.reserve(vertices.size());

        std::ranges::transform(vertices, std::back_inserter(convertedVertices), [scale](const math::Vector3 &vertex) {
            return convertVector(vertex, scale);
        });

        // Float rounding can collapse a previously valid triangle; this is not a full solid validity check.
        if (!std::ranges::all_of(triangles, [&convertedVertices](const geometry::Triangle &triangle) {
            const auto &a = convertedVertices[triangle.a];
            const auto &b = convertedVertices[triangle.b];
            const auto &c = convertedVertices[triangle.c];

            const auto cross = (b - a).cross(c - a);
            const double magnitude = cross.magnitude();

            return std::isfinite(magnitude) && magnitude > 0.0;
        }))
            throw std::domain_error("STLExporter: triangle degenerates after float conversion");

        std::ofstream file(path, std::ios::binary | std::ios::trunc);
        if (!file.is_open()) throw std::runtime_error("STLExporter: failed to open output file");

        // Binary STL starts with an 80-byte header and a four-byte face count.
        std::array<char, 80> header{};
        constexpr std::string_view description = "Generated by AirfoilSimulator";

        std::ranges::copy(description, header.begin());

        file.write(header.data(), header.size());
        writeUInt32(file, static_cast<std::uint32_t>(triangles.size()));

        for (const auto &[a, b, c]: triangles) {
            const auto &vertexA = convertedVertices[a];
            const auto &vertexB = convertedVertices[b];
            const auto &vertexC = convertedVertices[c];

            const auto cross = (vertexB - vertexA).cross(vertexC - vertexA);
            // Compute the unit normal from the actual rounded coordinates, not the original mesh.
            const auto normal = cross / cross.magnitude();

            writeVector3(file, normal);
            writeVector3(file, vertexA);
            writeVector3(file, vertexB);
            writeVector3(file, vertexC);
            // No proprietary per-face attributes: each record occupies exactly 50 bytes.
            writeUInt16(file, 0);
        }

        // Closing flushes buffered output; inspect the stream afterwards for late failures.
        file.close();

        if (!file) throw std::runtime_error("STLExporter: failed to write output file");
    }
}
