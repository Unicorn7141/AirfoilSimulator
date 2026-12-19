///
/// Created by Harel on 19/12/2026.
///

#include <gtest/gtest.h>

#include "core/io/stlexporter.h"
#include "core/geometry/airfoil.h"
#include "core/geometry/naca4.h"
#include "core/geometry/wing.h"
#include "core/geometry/mesh.h"
#include "core/geometry/wingmeshgenerator.h"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
    using namespace airfoil::geometry;
    using namespace airfoil::io;
    using airfoil::math::Vector3;

    namespace fs = std::filesystem;

    constexpr double infinity =
        std::numeric_limits<double>::infinity();

    constexpr double quietNaN =
        std::numeric_limits<double>::quiet_NaN();

    constexpr double tolerance = 1e-6;

    struct STLTriangle {
        Vector3 normal;
        Vector3 a;
        Vector3 b;
        Vector3 c;
        std::uint16_t attribute;
    };

    struct STLData {
        std::array<unsigned char, 80> header;
        std::uint32_t triangleCount;
        std::vector<STLTriangle> triangles;
    };

    std::uint16_t readUInt16(std::istream &stream) {
        std::uint16_t value = 0;

        for (unsigned int i = 0; i < 2; ++i) {
            const int byte = stream.get();

            if (byte == std::char_traits<char>::eof())
                throw std::runtime_error("Unexpected end of STL file");

            value |= static_cast<std::uint16_t>(
                static_cast<std::uint16_t>(byte) << (8u * i)
            );
        }

        return value;
    }

    std::uint32_t readUInt32(std::istream &stream) {
        std::uint32_t value = 0;

        for (unsigned int i = 0; i < 4; ++i) {
            const int byte = stream.get();

            if (byte == std::char_traits<char>::eof())
                throw std::runtime_error("Unexpected end of STL file");

            value |= static_cast<std::uint32_t>(byte) << (8u * i);
        }

        return value;
    }

    float readFloat(std::istream &stream) {
        return std::bit_cast<float>(readUInt32(stream));
    }

    Vector3 readVector3(std::istream &stream) {
        return {
            readFloat(stream),
            readFloat(stream),
            readFloat(stream)
        };
    }

    STLData readSTL(const fs::path &path) {
        std::ifstream stream(path, std::ios::binary);

        if (!stream.is_open())
            throw std::runtime_error("Failed to open STL file");

        STLData data{};

        stream.read(
            reinterpret_cast<char *>(data.header.data()),
            static_cast<std::streamsize>(data.header.size())
        );

        if (!stream)
            throw std::runtime_error("Invalid STL header");

        data.triangleCount = readUInt32(stream);

        const auto expectedSize =
            std::uintmax_t{84} +
            std::uintmax_t{50} * data.triangleCount;

        if (fs::file_size(path) != expectedSize)
            throw std::runtime_error("Invalid STL file size");

        data.triangles.reserve(data.triangleCount);

        for (std::uint32_t i = 0; i < data.triangleCount; ++i) {
            data.triangles.push_back({
                .normal = readVector3(stream),
                .a = readVector3(stream),
                .b = readVector3(stream),
                .c = readVector3(stream),
                .attribute = readUInt16(stream)
            });
        }

        return data;
    }

    std::vector<unsigned char> readBytes(const fs::path &path) {
        std::ifstream stream(path, std::ios::binary);

        if (!stream.is_open())
            throw std::runtime_error("Failed to open file");

        return {
            std::istreambuf_iterator<char>(stream),
            std::istreambuf_iterator<char>()
        };
    }

    Mesh makeTetrahedron(
        const double size = 1.0,
        const Vector3 &offset = {0.0, 0.0, 0.0},
        const bool reverseWinding = false
    ) {
        Mesh mesh;

        mesh.addVertex(offset);
        mesh.addVertex(offset + Vector3{size, 0.0, 0.0});
        mesh.addVertex(offset + Vector3{0.0, size, 0.0});
        mesh.addVertex(offset + Vector3{0.0, 0.0, size});

        const std::array<Triangle, 4> faces{{
            {0, 2, 1},
            {0, 1, 3},
            {0, 3, 2},
            {1, 2, 3}
        }};

        for (auto face : faces) {
            if (reverseWinding)
                std::swap(face.b, face.c);

            mesh.addTriangle(face);
        }

        return mesh;
    }

    Mesh makeOpenMesh() {
        Mesh mesh;

        mesh.addVertex({0.0, 0.0, 0.0});
        mesh.addVertex({1.0, 0.0, 0.0});
        mesh.addVertex({0.0, 1.0, 0.0});

        mesh.addTriangle({0, 1, 2});

        return mesh;
    }

    Mesh makeInconsistentMesh() {
        Mesh mesh;

        mesh.addVertex({0.0, 0.0, 0.0});
        mesh.addVertex({1.0, 0.0, 0.0});
        mesh.addVertex({0.0, 1.0, 0.0});
        mesh.addVertex({0.0, 0.0, 1.0});

        mesh.addTriangle({0, 1, 2});
        mesh.addTriangle({0, 1, 3});
        mesh.addTriangle({0, 3, 2});
        mesh.addTriangle({1, 2, 3});

        return mesh;
    }

    Mesh makeDiamondWing(
        const double chord = 0.2,
        const double span = 0.15
    ) {
        const Airfoil airfoil(
            "Diamond",
            chord,
            {{0.0, 0.0}, {0.5, 0.1}, {1.0, 0.0}},
            {{0.0, 0.0}, {0.5, -0.1}, {1.0, 0.0}}
        );

        return WingMeshGenerator::generate(Wing(airfoil, span));
    }

    void expectVectorNear(
        const Vector3 &actual,
        const Vector3 &expected,
        const double epsilon = tolerance
    ) {
        EXPECT_NEAR(actual.x, expected.x, epsilon);
        EXPECT_NEAR(actual.y, expected.y, epsilon);
        EXPECT_NEAR(actual.z, expected.z, epsilon);
    }

    double calculateSignedVolume(const STLData &data) {
        double volume = 0.0;

        for (const auto &triangle : data.triangles)
            volume += triangle.a.dot(
                triangle.b.cross(triangle.c)
            );

        return volume / 6.0;
    }

    void verifyExport(
        const STLData &data,
        const Mesh &mesh,
        const double scale
    ) {
        ASSERT_EQ(data.triangleCount, mesh.getTriangleCount());
        ASSERT_EQ(data.triangles.size(), mesh.getTriangleCount());

        const auto &vertices = mesh.getVertices();
        const auto &triangles = mesh.getTriangles();

        const auto convert = [scale](const Vector3 &vertex) {
            return Vector3{
                static_cast<float>(vertex.x * scale),
                static_cast<float>(vertex.y * scale),
                static_cast<float>(vertex.z * scale)
            };
        };

        for (std::size_t i = 0; i < triangles.size(); ++i) {
            SCOPED_TRACE(i);

            const auto &[a, b, c] = triangles[i];
            const auto &actual = data.triangles[i];

            expectVectorNear(actual.a, convert(vertices[a]), 0.0);
            expectVectorNear(actual.b, convert(vertices[b]), 0.0);
            expectVectorNear(actual.c, convert(vertices[c]), 0.0);

            const auto cross =
                (actual.b - actual.a).cross(actual.c - actual.a);

            ASSERT_GT(cross.magnitude(), 0.0);

            const auto expectedNormal = cross / cross.magnitude();

            expectVectorNear(actual.normal, expectedNormal);

            EXPECT_NEAR(actual.normal.magnitude(), 1.0, tolerance);
            EXPECT_EQ(actual.attribute, 0u);
        }
    }

    class STLExporterTest : public testing::Test {
    protected:
        fs::path directory;
        fs::path output;

        void SetUp() override {
            const auto timestamp =
                std::chrono::steady_clock::now()
                    .time_since_epoch().count();

            const auto base = fs::temp_directory_path();

            for (unsigned int i = 0; i < 100; ++i) {
                const auto candidate = base / (
                    "AirfoilSimulator_STL_" +
                    std::to_string(timestamp) + "_" +
                    std::to_string(i)
                );

                if (fs::create_directory(candidate)) {
                    directory = candidate;
                    break;
                }
            }

            ASSERT_FALSE(directory.empty());

            output = directory / "test.stl";
        }

        void TearDown() override {
            if (!directory.empty()) {
                std::error_code error;
                fs::remove_all(directory, error);
            }
        }
    };
}

// ------------------------------------------------------------
// Basic export
// ------------------------------------------------------------

TEST_F(STLExporterTest, CreatesOutputFile) {
    STLExporter::exportBinary(output, makeTetrahedron());

    EXPECT_TRUE(fs::exists(output));
    EXPECT_TRUE(fs::is_regular_file(output));
}

TEST_F(STLExporterTest, ExportsCorrectFileSize) {
    STLExporter::exportBinary(output, makeTetrahedron());

    EXPECT_EQ(fs::file_size(output), 284u);
}

TEST_F(STLExporterTest, ExportsCorrectTriangleCount) {
    STLExporter::exportBinary(output, makeTetrahedron());

    EXPECT_EQ(readSTL(output).triangleCount, 4u);
}

TEST_F(STLExporterTest, WritesExpectedHeader) {
    STLExporter::exportBinary(output, makeTetrahedron());

    const auto data = readSTL(output);

    const std::string description = "Generated by AirfoilSimulator";

    EXPECT_TRUE(std::equal(
        description.begin(),
        description.end(),
        data.header.begin()
    ));
}

TEST_F(STLExporterTest, ZeroPadsHeader) {
    STLExporter::exportBinary(output, makeTetrahedron());

    const auto data = readSTL(output);
    const std::string description = "Generated by AirfoilSimulator";

    EXPECT_TRUE(std::ranges::all_of(
        data.header.begin() + description.size(),
        data.header.end(),
        [](const unsigned char byte) {
            return byte == 0;
        }
    ));
}

TEST_F(STLExporterTest, WritesLittleEndianTriangleCount) {
    STLExporter::exportBinary(output, makeTetrahedron());

    const auto bytes = readBytes(output);

    ASSERT_GE(bytes.size(), 84u);

    EXPECT_EQ(bytes[80], 0x04);
    EXPECT_EQ(bytes[81], 0x00);
    EXPECT_EQ(bytes[82], 0x00);
    EXPECT_EQ(bytes[83], 0x00);
}

TEST_F(STLExporterTest, WritesLittleEndianFloatRepresentation) {
    STLExporter::exportBinary(output, makeTetrahedron(), 1.0);

    const auto bytes = readBytes(output);

    ASSERT_GE(bytes.size(), 134u);

    // First triangle's normal is (0, 0, -1).
    // IEEE 754 representation of -1.0f is 0xBF800000.
    EXPECT_EQ(bytes[92], 0x00);
    EXPECT_EQ(bytes[93], 0x00);
    EXPECT_EQ(bytes[94], 0x80);
    EXPECT_EQ(bytes[95], 0xBF);
}

TEST_F(STLExporterTest, WritesZeroAttributeByteCounts) {
    STLExporter::exportBinary(output, makeTetrahedron());

    const auto data = readSTL(output);

    EXPECT_TRUE(std::ranges::all_of(
        data.triangles,
        [](const STLTriangle &triangle) {
            return triangle.attribute == 0;
        }
    ));
}

TEST_F(STLExporterTest, ProducesDeterministicOutput) {
    const auto mesh = makeTetrahedron();
    const auto secondOutput = directory / "second.stl";

    STLExporter::exportBinary(output, mesh);
    STLExporter::exportBinary(secondOutput, mesh);

    EXPECT_EQ(readBytes(output), readBytes(secondOutput));
}

// ------------------------------------------------------------
// Geometry and normals
// ------------------------------------------------------------

TEST_F(STLExporterTest, PreservesTriangleOrder) {
    const auto mesh = makeTetrahedron();

    STLExporter::exportBinary(output, mesh, 1.0);

    verifyExport(readSTL(output), mesh, 1.0);
}

TEST_F(STLExporterTest, PreservesTriangleWinding) {
    STLExporter::exportBinary(output, makeTetrahedron(), 1.0);

    EXPECT_NEAR(
        calculateSignedVolume(readSTL(output)),
        1.0 / 6.0,
        tolerance
    );
}

TEST_F(STLExporterTest, WritesUnitNormals) {
    STLExporter::exportBinary(output, makeTetrahedron());

    const auto data = readSTL(output);

    EXPECT_TRUE(std::ranges::all_of(
        data.triangles,
        [](const STLTriangle &triangle) {
            return std::abs(
                triangle.normal.magnitude() - 1.0
            ) <= tolerance;
        }
    ));
}

TEST_F(STLExporterTest, WritesOutwardNormals) {
    STLExporter::exportBinary(output, makeTetrahedron(), 1.0);

    const auto data = readSTL(output);
    const Vector3 center{0.25, 0.25, 0.25};

    for (const auto &triangle : data.triangles) {
        const auto faceCenter =
            (triangle.a + triangle.b + triangle.c) / 3.0;

        EXPECT_GT(
            triangle.normal.dot(faceCenter - center),
            0.0
        );
    }
}

TEST_F(STLExporterTest, NormalsArePerpendicularToEdges) {
    STLExporter::exportBinary(output, makeTetrahedron(), 1.0);

    const auto data = readSTL(output);

    for (const auto &triangle : data.triangles) {
        EXPECT_NEAR(
            triangle.normal.dot(triangle.b - triangle.a),
            0.0,
            tolerance
        );

        EXPECT_NEAR(
            triangle.normal.dot(triangle.c - triangle.a),
            0.0,
            tolerance
        );
    }
}

TEST_F(STLExporterTest, PreservesNegativeCoordinates) {
    const auto mesh = makeTetrahedron(
        1.0,
        {-2.0, -3.0, -4.0}
    );

    STLExporter::exportBinary(output, mesh, 1.0);

    verifyExport(readSTL(output), mesh, 1.0);
}

TEST_F(STLExporterTest, PreservesTranslatedGeometry) {
    const auto mesh = makeTetrahedron(
        2.0,
        {10.0, 20.0, 30.0}
    );

    STLExporter::exportBinary(output, mesh, 1.0);

    verifyExport(readSTL(output), mesh, 1.0);
}

TEST_F(STLExporterTest, DoesNotModifyOriginalMesh) {
    const auto mesh = makeTetrahedron();

    const auto originalVertices = mesh.getVertices();
    const auto originalVolume = mesh.getSignedVolume();
    const auto originalCount = mesh.getTriangleCount();

    STLExporter::exportBinary(output, mesh);

    ASSERT_EQ(mesh.getVertexCount(), originalVertices.size());

    for (std::size_t i = 0; i < originalVertices.size(); ++i)
        expectVectorNear(
            mesh.getVertices()[i],
            originalVertices[i],
            0.0
        );

    EXPECT_DOUBLE_EQ(mesh.getSignedVolume(), originalVolume);
    EXPECT_EQ(mesh.getTriangleCount(), originalCount);
}

// ------------------------------------------------------------
// Scaling
// ------------------------------------------------------------

TEST_F(STLExporterTest, DefaultScaleIsOneThousand) {
    const auto mesh = makeTetrahedron();

    STLExporter::exportBinary(output, mesh);

    verifyExport(readSTL(output), mesh, 1000.0);
}

TEST_F(STLExporterTest, SupportsUnitScale) {
    const auto mesh = makeTetrahedron();

    STLExporter::exportBinary(output, mesh, 1.0);

    verifyExport(readSTL(output), mesh, 1.0);
}

TEST_F(STLExporterTest, SupportsFractionalScale) {
    const auto mesh = makeTetrahedron();

    STLExporter::exportBinary(output, mesh, 0.125);

    verifyExport(readSTL(output), mesh, 0.125);
}

TEST_F(STLExporterTest, SupportsLargeScale) {
    const auto mesh = makeTetrahedron();

    STLExporter::exportBinary(output, mesh, 1e20);

    verifyExport(readSTL(output), mesh, 1e20);
}

TEST_F(STLExporterTest, SupportsSmallScale) {
    const auto mesh = makeTetrahedron();

    STLExporter::exportBinary(output, mesh, 1e-20);

    verifyExport(readSTL(output), mesh, 1e-20);
}

TEST_F(STLExporterTest, VolumeScalesCubically) {
    const auto mesh = makeTetrahedron();
    constexpr double scale = 8.0;

    STLExporter::exportBinary(output, mesh, scale);

    EXPECT_NEAR(
        calculateSignedVolume(readSTL(output)),
        mesh.getVolume() * scale * scale * scale,
        tolerance
    );
}

TEST_F(STLExporterTest, ScalingDoesNotScaleNormals) {
    const auto mesh = makeTetrahedron();
    const auto secondOutput = directory / "scaled.stl";

    STLExporter::exportBinary(output, mesh, 1.0);
    STLExporter::exportBinary(secondOutput, mesh, 1024.0);

    const auto first = readSTL(output);
    const auto second = readSTL(secondOutput);

    ASSERT_EQ(first.triangleCount, second.triangleCount);

    for (std::size_t i = 0; i < first.triangles.size(); ++i)
        expectVectorNear(
            first.triangles[i].normal,
            second.triangles[i].normal,
            0.0
        );
}

// ------------------------------------------------------------
// Invalid arguments and meshes
// ------------------------------------------------------------

TEST_F(STLExporterTest, RejectsEmptyPath) {
    EXPECT_THROW(
        STLExporter::exportBinary(fs::path{}, makeTetrahedron()),
        std::invalid_argument
    );
}

TEST_F(STLExporterTest, RejectsZeroScale) {
    EXPECT_THROW(
        STLExporter::exportBinary(output, makeTetrahedron(), 0.0),
        std::invalid_argument
    );

    EXPECT_FALSE(fs::exists(output));
}

TEST_F(STLExporterTest, RejectsNegativeScale) {
    EXPECT_THROW(
        STLExporter::exportBinary(output, makeTetrahedron(), -1.0),
        std::invalid_argument
    );
}

TEST_F(STLExporterTest, RejectsNaNScale) {
    EXPECT_THROW(
        STLExporter::exportBinary(output, makeTetrahedron(), quietNaN),
        std::invalid_argument
    );
}

TEST_F(STLExporterTest, RejectsPositiveInfiniteScale) {
    EXPECT_THROW(
        STLExporter::exportBinary(output, makeTetrahedron(), infinity),
        std::invalid_argument
    );
}

TEST_F(STLExporterTest, RejectsNegativeInfiniteScale) {
    EXPECT_THROW(
        STLExporter::exportBinary(output, makeTetrahedron(), -infinity),
        std::invalid_argument
    );
}

TEST_F(STLExporterTest, RejectsEmptyMesh) {
    EXPECT_THROW(
        STLExporter::exportBinary(output, Mesh{}),
        std::invalid_argument
    );

    EXPECT_FALSE(fs::exists(output));
}

TEST_F(STLExporterTest, RejectsVertexOnlyMesh) {
    Mesh mesh;

    mesh.addVertex({0.0, 0.0, 0.0});

    EXPECT_THROW(
        STLExporter::exportBinary(output, mesh),
        std::invalid_argument
    );
}

TEST_F(STLExporterTest, RejectsOpenMesh) {
    const auto mesh = makeOpenMesh();

    ASSERT_FALSE(mesh.isWatertight());

    EXPECT_THROW(
        STLExporter::exportBinary(output, mesh),
        std::invalid_argument
    );
}

TEST_F(STLExporterTest, RejectsInconsistentWinding) {
    const auto mesh = makeInconsistentMesh();

    ASSERT_TRUE(mesh.isWatertight());
    ASSERT_FALSE(mesh.hasConsistentWinding());

    EXPECT_THROW(
        STLExporter::exportBinary(output, mesh),
        std::invalid_argument
    );
}

TEST_F(STLExporterTest, RejectsInwardWinding) {
    const auto mesh = makeTetrahedron(
        1.0,
        {0.0, 0.0, 0.0},
        true
    );

    ASSERT_TRUE(mesh.isWatertight());
    ASSERT_TRUE(mesh.hasConsistentWinding());
    ASSERT_LT(mesh.getSignedVolume(), 0.0);

    EXPECT_THROW(
        STLExporter::exportBinary(output, mesh),
        std::invalid_argument
    );
}

TEST_F(STLExporterTest, RejectsZeroVolumeMesh) {
    Mesh mesh;

    mesh.addVertex({0.0, 0.0, 0.0});
    mesh.addVertex({1.0, 0.0, 0.0});
    mesh.addVertex({0.0, 1.0, 0.0});

    mesh.addTriangle({0, 1, 2});
    mesh.addTriangle({0, 2, 1});

    ASSERT_TRUE(mesh.isWatertight());
    ASSERT_TRUE(mesh.hasConsistentWinding());
    ASSERT_DOUBLE_EQ(mesh.getSignedVolume(), 0.0);

    EXPECT_THROW(
        STLExporter::exportBinary(output, mesh),
        std::invalid_argument
    );
}

// ------------------------------------------------------------
// Numerical precision
// ------------------------------------------------------------

TEST_F(STLExporterTest, RejectsCoordinatesExceedingFloatRange) {
    const auto mesh = makeTetrahedron();

    EXPECT_THROW(
        STLExporter::exportBinary(
            output,
            mesh,
            static_cast<double>(
                std::numeric_limits<float>::max()
            ) * 2.0
        ),
        std::overflow_error
    );

    EXPECT_FALSE(fs::exists(output));
}

TEST_F(STLExporterTest, RejectsScaledDoubleOverflow) {
    const auto mesh = makeTetrahedron(2.0);

    EXPECT_THROW(
        STLExporter::exportBinary(
            output,
            mesh,
            std::numeric_limits<double>::max()
        ),
        std::overflow_error
    );
}

TEST_F(STLExporterTest, RejectsTriangleCollapseFromUnderflow) {
    const auto mesh = makeTetrahedron();

    EXPECT_THROW(
        STLExporter::exportBinary(output, mesh, 1e-100),
        std::domain_error
    );

    EXPECT_FALSE(fs::exists(output));
}

TEST_F(STLExporterTest, RejectsTriangleCollapseFromRounding) {
    const auto mesh = makeTetrahedron(
        1.0,
        {1e8, 0.0, 0.0}
    );

    ASSERT_GT(mesh.getSignedVolume(), 0.0);

    EXPECT_THROW(
        STLExporter::exportBinary(output, mesh, 1.0),
        std::domain_error
    );
}

TEST_F(STLExporterTest, PreservesRepresentableSmallCoordinates) {
    const auto mesh = makeTetrahedron();

    STLExporter::exportBinary(output, mesh, 1e-30);

    verifyExport(readSTL(output), mesh, 1e-30);
}

TEST_F(STLExporterTest, CorrectlyRoundsCoordinatesToFloat) {
    const auto mesh = makeTetrahedron(0.123456789123);

    STLExporter::exportBinary(output, mesh, 1.0);

    verifyExport(readSTL(output), mesh, 1.0);
}

TEST_F(STLExporterTest, RecalculatesNormalsAfterFloatConversion) {
    Mesh mesh;

    mesh.addVertex({1e7, 0.0, 0.0});
    mesh.addVertex({1e7 + 1.4, 0.0, 0.0});
    mesh.addVertex({1e7, 2.3, 0.0});
    mesh.addVertex({1e7, 0.0, 3.7});

    mesh.addTriangle({0, 2, 1});
    mesh.addTriangle({0, 1, 3});
    mesh.addTriangle({0, 3, 2});
    mesh.addTriangle({1, 2, 3});

    STLExporter::exportBinary(output, mesh, 1.0);

    verifyExport(readSTL(output), mesh, 1.0);
}

// ------------------------------------------------------------
// Filesystem behavior
// ------------------------------------------------------------

TEST_F(STLExporterTest, OverwritesExistingFile) {
    {
        std::ofstream stream(output, std::ios::binary);
        stream << "Old file contents";
    }

    STLExporter::exportBinary(output, makeTetrahedron());

    EXPECT_EQ(fs::file_size(output), 284u);
    EXPECT_EQ(readSTL(output).triangleCount, 4u);
}

TEST_F(STLExporterTest, TruncatesLargerExistingFile) {
    STLExporter::exportBinary(output, makeDiamondWing());

    ASSERT_EQ(fs::file_size(output), 684u);

    STLExporter::exportBinary(output, makeTetrahedron());

    EXPECT_EQ(fs::file_size(output), 284u);
}

TEST_F(STLExporterTest, RejectsDirectoryAsDestination) {
    EXPECT_THROW(
        STLExporter::exportBinary(directory, makeTetrahedron()),
        std::runtime_error
    );
}

TEST_F(STLExporterTest, RejectsMissingParentDirectory) {
    const auto path = directory / "missing" / "test.stl";

    EXPECT_THROW(
        STLExporter::exportBinary(path, makeTetrahedron()),
        std::runtime_error
    );

    EXPECT_FALSE(fs::exists(path));
}

TEST_F(STLExporterTest, RejectsRegularFileAsParentDirectory) {
    const auto parent = directory / "parent";

    {
        std::ofstream stream(parent);
        stream << "Not a directory";
    }

    EXPECT_THROW(
        STLExporter::exportBinary(
            parent / "test.stl",
            makeTetrahedron()
        ),
        std::runtime_error
    );
}

TEST_F(STLExporterTest, SupportsPathsContainingSpaces) {
    const auto path = directory / "airfoil wing model.stl";

    STLExporter::exportBinary(path, makeTetrahedron());

    EXPECT_TRUE(fs::exists(path));
    EXPECT_EQ(readSTL(path).triangleCount, 4u);
}

TEST_F(STLExporterTest, SupportsExistingSubdirectory) {
    const auto subdirectory = directory / "exports";

    fs::create_directory(subdirectory);

    const auto path = subdirectory / "wing.stl";

    STLExporter::exportBinary(path, makeTetrahedron());

    EXPECT_TRUE(fs::exists(path));
}

TEST_F(STLExporterTest, InvalidMeshDoesNotOverwriteExistingFile) {
    {
        std::ofstream stream(output, std::ios::binary);
        stream << "Preserve this file";
    }

    const auto original = readBytes(output);

    EXPECT_THROW(
        STLExporter::exportBinary(output, Mesh{}),
        std::invalid_argument
    );

    EXPECT_EQ(readBytes(output), original);
}

TEST_F(STLExporterTest, InvalidScaleDoesNotOverwriteExistingFile) {
    {
        std::ofstream stream(output, std::ios::binary);
        stream << "Preserve this file";
    }

    const auto original = readBytes(output);

    EXPECT_THROW(
        STLExporter::exportBinary(output, makeTetrahedron(), 0.0),
        std::invalid_argument
    );

    EXPECT_EQ(readBytes(output), original);
}

TEST_F(STLExporterTest, FloatOverflowDoesNotOverwriteExistingFile) {
    {
        std::ofstream stream(output, std::ios::binary);
        stream << "Preserve this file";
    }

    const auto original = readBytes(output);

    EXPECT_THROW(
        STLExporter::exportBinary(output, makeTetrahedron(), 1e100),
        std::overflow_error
    );

    EXPECT_EQ(readBytes(output), original);
}

TEST_F(STLExporterTest, TriangleCollapseDoesNotOverwriteExistingFile) {
    {
        std::ofstream stream(output, std::ios::binary);
        stream << "Preserve this file";
    }

    const auto original = readBytes(output);

    EXPECT_THROW(
        STLExporter::exportBinary(output, makeTetrahedron(), 1e-100),
        std::domain_error
    );

    EXPECT_EQ(readBytes(output), original);
}

// ------------------------------------------------------------
// Wing integration
// ------------------------------------------------------------

TEST_F(STLExporterTest, ExportsDiamondWing) {
    const auto mesh = makeDiamondWing();

    STLExporter::exportBinary(output, mesh);

    const auto data = readSTL(output);

    EXPECT_EQ(data.triangleCount, 12u);
    EXPECT_EQ(fs::file_size(output), 684u);

    verifyExport(data, mesh, 1000.0);
}

TEST_F(STLExporterTest, DiamondWingHasCorrectPhysicalDimensions) {
    STLExporter::exportBinary(output, makeDiamondWing());

    const auto data = readSTL(output);

    Vector3 minimum{infinity, infinity, infinity};
    Vector3 maximum{-infinity, -infinity, -infinity};

    for (const auto &triangle : data.triangles) {
        for (const auto &vertex : {
            triangle.a,
            triangle.b,
            triangle.c
        }) {
            minimum.x = std::min(minimum.x, vertex.x);
            minimum.y = std::min(minimum.y, vertex.y);
            minimum.z = std::min(minimum.z, vertex.z);

            maximum.x = std::max(maximum.x, vertex.x);
            maximum.y = std::max(maximum.y, vertex.y);
            maximum.z = std::max(maximum.z, vertex.z);
        }
    }

    expectVectorNear(minimum, {0.0, -20.0, -75.0});
    expectVectorNear(maximum, {200.0, 20.0, 75.0});
    expectVectorNear(maximum - minimum, {200.0, 40.0, 150.0});
}

TEST_F(STLExporterTest, DiamondWingHasCorrectVolume) {
    STLExporter::exportBinary(output, makeDiamondWing());

    // Cross-sectional area: 4,000 mm².
    // Span: 150 mm.
    // Volume: 600,000 mm³.
    EXPECT_NEAR(
        calculateSignedVolume(readSTL(output)),
        600000.0,
        tolerance
    );
}

TEST_F(STLExporterTest, ExportsNACA2412ClosedTrailingEdge) {
    const auto airfoil = NACA4::generate("2412", 0.2, 150, true);
    const auto mesh = WingMeshGenerator::generate(Wing(airfoil, 0.15));

    STLExporter::exportBinary(output, mesh);

    const auto data = readSTL(output);

    EXPECT_EQ(data.triangleCount, 1188u);
    EXPECT_EQ(fs::file_size(output), 59484u);

    verifyExport(data, mesh, 1000.0);
}

TEST_F(STLExporterTest, ExportsNACA2412OpenTrailingEdge) {
    const auto airfoil = NACA4::generate("2412", 0.2, 150, false);
    const auto mesh = WingMeshGenerator::generate(Wing(airfoil, 0.15));

    STLExporter::exportBinary(output, mesh);

    const auto data = readSTL(output);

    EXPECT_EQ(data.triangleCount, 1192u);
    EXPECT_EQ(fs::file_size(output), 59684u);

    verifyExport(data, mesh, 1000.0);
}

TEST_F(STLExporterTest, NACA2412PreservesPhysicalVolume) {
    const auto airfoil = NACA4::generate("2412", 0.2, 150, true);
    const Wing wing(airfoil, 0.15);

    const auto mesh = WingMeshGenerator::generate(wing);

    STLExporter::exportBinary(output, mesh);

    const double expectedVolume = wing.getVolume() * 1e9;

    EXPECT_NEAR(
        calculateSignedVolume(readSTL(output)),
        expectedVolume,
        expectedVolume * 1e-6
    );
}

// ------------------------------------------------------------
// Parameterized NACA integration tests
// ------------------------------------------------------------

struct NACAExportParameters {
    std::string designation;
    double chord;
    double span;
    std::size_t points;
    bool closedTrailingEdge;
};

class STLExporterNACATest :
    public STLExporterTest,
    public testing::WithParamInterface<NACAExportParameters> {
};

TEST_P(STLExporterNACATest, ExportsValidWingGeometry) {
    const auto &parameters = GetParam();

    const auto airfoil = NACA4::generate(
        parameters.designation,
        parameters.chord,
        parameters.points,
        parameters.closedTrailingEdge
    );

    const Wing wing(airfoil, parameters.span);
    const auto mesh = WingMeshGenerator::generate(wing);

    STLExporter::exportBinary(output, mesh);

    const auto data = readSTL(output);

    const std::size_t boundaryCount =
        2 * parameters.points -
        (parameters.closedTrailingEdge ? 2 : 1);

    const std::size_t expectedTriangles = 4 * boundaryCount - 4;

    EXPECT_EQ(data.triangleCount, expectedTriangles);
    EXPECT_EQ(fs::file_size(output), 84 + 50 * expectedTriangles);

    verifyExport(data, mesh, 1000.0);

    const double expectedVolume = wing.getVolume() * 1e9;

    EXPECT_NEAR(
        calculateSignedVolume(data),
        expectedVolume,
        expectedVolume * 1e-6
    );
}

INSTANTIATE_TEST_SUITE_P(
    AirfoilProfiles,
    STLExporterNACATest,
    testing::Values(
        NACAExportParameters{"0012", 0.2, 0.15, 50, true},
        NACAExportParameters{"0012", 0.2, 0.15, 50, false},
        NACAExportParameters{"0015", 0.2, 0.15, 100, true},
        NACAExportParameters{"0015", 0.2, 0.15, 100, false},
        NACAExportParameters{"2412", 0.2, 0.15, 150, true},
        NACAExportParameters{"2412", 0.2, 0.15, 150, false},
        NACAExportParameters{"4412", 0.2, 0.15, 100, true},
        NACAExportParameters{"4412", 0.2, 0.15, 100, false},
        NACAExportParameters{"2412", 0.05, 0.1, 50, true},
        NACAExportParameters{"2412", 0.05, 0.1, 50, false},
        NACAExportParameters{"2412", 1.0, 2.0, 200, true},
        NACAExportParameters{"2412", 1.0, 2.0, 200, false}
    )
);

// ------------------------------------------------------------
// Parameterized scale tests
// ------------------------------------------------------------

class STLExporterScaleTest :
    public STLExporterTest,
    public testing::WithParamInterface<double> {
};

TEST_P(STLExporterScaleTest, PreservesScaledGeometry) {
    const auto mesh = makeDiamondWing();
    const double scale = GetParam();

    STLExporter::exportBinary(output, mesh, scale);

    const auto data = readSTL(output);

    verifyExport(data, mesh, scale);

    const double expectedVolume =
        mesh.getVolume() * scale * scale * scale;

    EXPECT_NEAR(
        calculateSignedVolume(data),
        expectedVolume,
        expectedVolume * 1e-6
    );
}

INSTANTIATE_TEST_SUITE_P(
    ValidScales,
    STLExporterScaleTest,
    testing::Values(
        1e-20,
        1e-10,
        0.001,
        0.01,
        0.1,
        0.5,
        1.0,
        2.0,
        10.0,
        100.0,
        1000.0,
        10000.0,
        1e10,
        1e20
    )
);