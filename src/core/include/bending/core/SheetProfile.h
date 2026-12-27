#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <variant>
#include <vector>

namespace bending::core {

inline constexpr std::size_t maximumSheetProfileBends = 60;
inline constexpr double sheetProfileMinimumStraightMm = 1.e-7;

struct SheetProfileBend {
    double angleDeg = 90; // Internal angle between adjoining flanges.
    bool turnLeft = true; // Relative to the direction along the profile.
    double insideRadiusMm = 2;
    bool operator==(const SheetProfileBend &) const = default;
};

[[nodiscard]] double sheetProfileOutsideSetbackMm(double thicknessMm,
                                                  const SheetProfileBend &bend) noexcept;

struct SheetProfileRadiusPolicy {
    double commonRadiusMm = 2.;
    bool followsDie = false;
    std::vector<bool> followsCommon;
    bool operator==(const SheetProfileRadiusPolicy &) const = default;
};

[[nodiscard]] bool
validSheetProfileRadiusPolicy(const SheetProfileRadiusPolicy &policy,
                              const std::vector<SheetProfileBend> &bends) noexcept;

struct SheetProfile {
    double thicknessMm = 2;
    double lengthMm = 300;        // Along the bend axes.
    std::vector<double> flangeMm; // Outside dimensions along each flange.
    std::vector<SheetProfileBend> bends;
    // Editor settings. Geometry uses the resolved radii in bends.
    std::optional<SheetProfileRadiusPolicy> radiusPolicy{};
    bool operator==(const SheetProfile &) const = default;
};

struct ProfilePoint {
    double x = 0;
    double y = 0;
};

struct ProfileEdge {
    ProfilePoint start;
    ProfilePoint end;
    std::optional<ProfilePoint> arcMiddle;
};

struct SheetProfileGeometry {
    std::vector<ProfileEdge> boundary;         // Closed perimeter of the section, in order.
    std::vector<ProfilePoint> dimensionPoints; // Virtual mid-thickness corners and free ends.
    std::vector<std::array<ProfilePoint, 2>> outsideDimensions; // Actual dimension witnesses.
    std::vector<ProfilePoint> bendCentres; // Centres of the analytic inner and outer arcs.
    double areaMm2 = 0;
};

enum class SheetProfileErrorCode { InvalidInputs, InvalidBend, ShortFlange, Intersection };

enum class SheetProfileElementKind { Flange, Bend };

struct SheetProfileElement {
    SheetProfileElementKind kind;
    std::size_t index;
};

struct SheetProfileError {
    SheetProfileErrorCode code;
    std::size_t index = 0;
    std::optional<std::array<SheetProfileElement, 2>> intersectingElements{};
};

[[nodiscard]] std::variant<SheetProfileGeometry, SheetProfileError>
buildSheetProfile(const SheetProfile &profile);

} // namespace bending::core
