///
/// Created by Harel on 18/12/2026.
///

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

        /// An empty path reports "does not exist". These checks are advisory (the file
        /// can change before it is opened); is_open() checks that the stream opened,
        /// not that the earlier type check is still current.
        if (!std::filesystem::exists(filePath))
            throw std::runtime_error("AirfoilIO: file does not exist");

        if (!std::filesystem::is_regular_file(filePath))
            throw std::runtime_error("AirfoilIO: path is not a regular file");

        std::ifstream file(filePath);

        if (!file.is_open())
            throw std::runtime_error("AirfoilIO: could not open file");

        /// The first line is always the name, even if it looks numeric. A UTF-8 BOM
        /// is not stripped and would become part of the name.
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
            /// Blank lines (including a lone '\r' from CRLF files) are skipped.
            if (line.find_first_not_of(" \t\r\n") == std::string::npos)
                continue;

            std::istringstream stream(line);
            /// Always parse '.' as the decimal point, whatever the global locale.
            stream.imbue(std::locale::classic());

            math::Vector2 point{};

            /// libstdc++ extraction fails on overflow and on "nan"/"inf" text; isfinite()
            /// guards against standard libraries that accept them.
            if (!(stream >> point.x) || !std::isfinite(point.x))
                throw std::runtime_error("AirfoilIO: invalid x coordinate");

            /// Require whitespace between the numbers: formatted extraction alone
            /// would split "0.5+0.06" or "0.5.06" into two values.
            const auto separator = stream.peek();

            if (separator == std::char_traits<char>::eof() || !std::isspace(static_cast<unsigned char>(separator)))
                throw std::runtime_error("AirfoilIO: missing coordinate separator");

            if (!(stream >> point.y) || !std::isfinite(point.y))
                throw std::runtime_error("AirfoilIO: invalid y coordinate");

            /// Only trailing whitespace may follow; a third column or text is rejected.
            stream >> std::ws;

            if (!stream.eof())
                throw std::runtime_error("AirfoilIO: unexpected content after coordinate pair");

            coordinates.push_back(point);
        }

        if (file.bad() || !file.eof())
            throw std::runtime_error("AirfoilIO: error while reading file");

        if (coordinates.size() < 3)
            throw std::runtime_error("AirfoilIO: insufficient coordinates");

        /// Leading-edge search: an exact (0, 0) is authoritative and must be unique;
        /// other points within the tolerance are then ignored. Only without an exact
        /// origin is a single near-origin point accepted and snapped.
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
        /// Each surface needs at least one point besides the shared LE.
        if (leadingEdgeIt == coordinates.begin()) throw std::runtime_error("AirfoilIO: missing upper surface");
        if (leadingEdgeIt == coordinates.end() - 1) throw std::runtime_error("AirfoilIO: missing lower surface");

        /// Snap to the exact origin required by the Airfoil invariant.
        *leadingEdgeIt = leadingEdge;

        /// Both surfaces include the shared LE; the upper one is reversed from file
        /// order (TE -> LE) to LE -> TE.
        std::vector upperSurface(coordinates.begin(), leadingEdgeIt + 1);
        std::ranges::reverse(upperSurface);

        std::vector lowerSurface(leadingEdgeIt, coordinates.end());

        /// Remaining geometric validation (TE midpoint, orientation, simplicity, ...)
        /// is done by the constructor, which throws std::invalid_argument.
        return {name, chordLength, upperSurface, lowerSurface};
    }

    void AirfoilIO::exportDAT(const std::filesystem::path &filePath, const geometry::Airfoil &airfoil) {
        if (filePath.empty())
            throw std::invalid_argument("AirfoilIO: destination path is empty");

        if (std::filesystem::is_directory(filePath))
            throw std::runtime_error("AirfoilIO: destination path is a directory");

        /// Validate before opening so an existing file is never truncated for a name
        /// that cannot be written as a single line.
        const auto &name = airfoil.getName();
        if (name.find_first_not_of(" \t\r\n") == std::string::npos || name.find_first_of("\r\n") != std::string::npos)
            throw std::invalid_argument("AirfoilIO: invalid airfoil name");

        // Direct export creates or truncates this path. AirfoilLib supplies a
        // unique staging file here, then separately publishes the final name.
        std::ofstream file(filePath);
        if (!file.is_open())
            throw std::runtime_error("AirfoilIO: could not open output file");

        /// Classic locale uses '.' decimals. max_digits10 preserves finite numerical
        /// coordinate values with correctly rounded decimal parsing.
        file.imbue(std::locale::classic());
        file << std::setprecision(std::numeric_limits<double>::max_digits10);
        file << name << "\n";

        const auto &upperSurface = airfoil.getUpperSurface();
        const auto &lowerSurface = airfoil.getLowerSurface();

        /// Selig order: upper TE -> LE (including the LE), then lower after the LE -> TE.
        /// A closed TE point appears on both the first and the last row, as Selig expects.
        for (const auto& [x, y]: std::views::reverse(upperSurface))
            file << x << ' ' << y << '\n';

        for (std::size_t i = 1; i < lowerSurface.size(); ++i)
            file << lowerSurface[i].x << ' ' << lowerSurface[i].y << '\n';

        /// close() flushes; a failed flush or close sets failbit, so this catches
        /// late write errors such as a full disk.
        file.close();
        if (!file)
            throw std::runtime_error("AirfoilIO: failed to write file");
    }
}
