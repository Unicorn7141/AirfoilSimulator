//
// Created by Harel on 18/12/2026.
//

#include "airfoilio.h"

#include <fstream>
#include <ranges>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <algorithm>
#include <cmath>
#include <locale>
#include <iomanip>
#include <limits>
#include <cctype>

namespace airfoil::io {
    geometry::Airfoil AirfoilIO::importDAT(const std::filesystem::path &filePath, double chordLength) {
        if (!std::isfinite(chordLength) || chordLength <= 0.0)
            throw std::invalid_argument("AirfoilIO: chord length must be finite and greater than zero");

        if (!std::filesystem::exists(filePath))
            throw std::runtime_error("AirfoilIO: file does not exist");

        if (!std::filesystem::is_regular_file(filePath))
            throw std::runtime_error("AirfoilIO: path is not a regular file");

        std::ifstream file(filePath);

        if (!file.is_open())
            throw std::runtime_error("AirfoilIO: could not open file");

        std::string name;
        if (!std::getline(file, name) || name.find_first_not_of(" \t\r\n") == std::string::npos)
            throw std::runtime_error("AirfoilIO: missing or invalid airfoil name");

        name = name.substr(
            name.find_first_not_of(" \t\r\n"),
            name.find_last_not_of(" \t\r\n") -
            name.find_first_not_of(" \t\r\n") + 1
        );

        std::vector<math::Vector2> coordinates;
        std::string line;

        while (std::getline(file, line)) {
            if (line.find_first_not_of(" \t\r\n") == std::string::npos)
                continue;

            std::istringstream stream(line);
            stream.imbue(std::locale::classic());

            math::Vector2 point{};

            if (!(stream >> point.x) || !std::isfinite(point.x))
                throw std::runtime_error("AirfoilIO: invalid x coordinate");

            const auto separator = stream.peek();

            if (separator == std::char_traits<char>::eof() || !std::isspace(static_cast<unsigned char>(separator)))
                throw std::runtime_error("AirfoilIO: missing coordinate separator");

            if (!(stream >> point.y) || !std::isfinite(point.y))
                throw std::runtime_error("AirfoilIO: invalid y coordinate");

            stream >> std::ws;

            if (!stream.eof())
                throw std::runtime_error("AirfoilIO: unexpected content after coordinate pair");

            coordinates.push_back(point);
        }

        if (file.bad() || !file.eof())
            throw std::runtime_error("AirfoilIO: error while reading file");

        if (coordinates.size() < 3)
            throw std::runtime_error("AirfoilIO: insufficient coordinates");

        constexpr double tolerance = 1e-9;
        constexpr math::Vector2 leadingEdge{.x = 0.0, .y = 0.0};

        auto leadingEdgeIt = std::ranges::find(coordinates, leadingEdge);

        if (std::ranges::count(coordinates, leadingEdge) > 1)
            throw std::runtime_error("AirfoilIO: multiple exact leading edge points");

        if (leadingEdgeIt == coordinates.end()) {
            const auto isNearLeadingEdge = [&](const math::Vector2 &point) {
                return point.distanceTo(leadingEdge) <= tolerance;
            };

            leadingEdgeIt = std::ranges::find_if(coordinates, isNearLeadingEdge);

            if (std::ranges::count_if(coordinates, isNearLeadingEdge) > 1)
                throw std::runtime_error("AirfoilIO: ambiguous leading edge points");
        }
         if (leadingEdgeIt == coordinates.end()) throw std::runtime_error("AirfoilIO: leading edge does not exist");
        if (leadingEdgeIt == coordinates.begin()) throw std::runtime_error("AirfoilIO: missing upper surface");
        if (leadingEdgeIt == coordinates.end() - 1) throw std::runtime_error("AirfoilIO: missing lower surface");

        *leadingEdgeIt = leadingEdge;

        std::vector upperSurface(coordinates.begin(), leadingEdgeIt + 1);
        std::ranges::reverse(upperSurface);

        std::vector lowerSurface(leadingEdgeIt, coordinates.end());

        return {name, chordLength, upperSurface, lowerSurface};
    }

    void AirfoilIO::exportDAT(const std::filesystem::path &filePath, const geometry::Airfoil &airfoil) {
        if (filePath.empty())
            throw std::invalid_argument("AirfoilIO: destination path is empty");

        if (std::filesystem::is_directory(filePath))
            throw std::runtime_error("AirfoilIO: destination path is a directory");

        const auto &name = airfoil.getName();
        if (name.find_first_not_of(" \t\r\n") == std::string::npos || name.find_first_of("\r\n") != std::string::npos)
            throw std::invalid_argument("AirfoilIO: invalid airfoil name");

        std::ofstream file(filePath);
        if (!file.is_open())
            throw std::runtime_error("AirfoilIO: could not open output file");

        file.imbue(std::locale::classic());
        file << std::setprecision(std::numeric_limits<double>::max_digits10);
        file << name << "\n";

        const auto &upperSurface = airfoil.getUpperSurface();
        const auto &lowerSurface = airfoil.getLowerSurface();

        for (const auto& [x, y]: std::views::reverse(upperSurface))
            file << x << ' ' << y << '\n';

        for (std::size_t i = 1; i < lowerSurface.size(); ++i)
            file << lowerSurface[i].x << ' ' << lowerSurface[i].y << '\n';

        file.close();
        if (!file)
            throw std::runtime_error("AirfoilIO: failed to write file");
    }
}
