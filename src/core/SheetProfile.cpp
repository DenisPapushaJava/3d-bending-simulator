#include "bending/core/SheetProfile.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace bending::core {
namespace {
constexpr double toleranceMm = 1.e-7;
constexpr double angleTolerance = 1.e-12;
constexpr double radiansPerDegree = std::numbers::pi / 180.;

ProfilePoint operator+(ProfilePoint a, ProfilePoint b) {
    return {a.x + b.x, a.y + b.y};
}
ProfilePoint operator-(ProfilePoint a, ProfilePoint b) {
    return {a.x - b.x, a.y - b.y};
}
ProfilePoint operator*(ProfilePoint a, double s) {
    return {a.x * s, a.y * s};
}
double dot(ProfilePoint a, ProfilePoint b) {
    return a.x * b.x + a.y * b.y;
}
double cross(ProfilePoint a, ProfilePoint b) {
    return a.x * b.y - a.y * b.x;
}
double length(ProfilePoint a) {
    return std::hypot(a.x, a.y);
}
ProfilePoint direction(double heading) {
    return {std::cos(heading), std::sin(heading)};
}
ProfilePoint normal(double heading) {
    return {-std::sin(heading), std::cos(heading)};
}

bool validLength(double value) {
    return std::isfinite(value) && value >= .001 && value <= 100000.;
}

struct Arc {
    ProfilePoint centre;
    double radius;
    double sign;
};
struct BoundaryEdge {
    ProfileEdge edge;
    std::optional<Arc> arc;
    SheetProfileElement owner;
};
struct Bounds {
    double lowX;
    double highX;
    double lowY;
    double highY;
};
Bounds bounds(const BoundaryEdge &edge) {
    if (const auto &arc = edge.arc) {
        return {arc->centre.x - arc->radius, arc->centre.x + arc->radius,
                arc->centre.y - arc->radius, arc->centre.y + arc->radius};
    }
    return {
        std::min(edge.edge.start.x, edge.edge.end.x), std::max(edge.edge.start.x, edge.edge.end.x),
        std::min(edge.edge.start.y, edge.edge.end.y), std::max(edge.edge.start.y, edge.edge.end.y)};
}
bool separated(const Bounds &a, const Bounds &b) {
    return a.highX + toleranceMm < b.lowX || b.highX + toleranceMm < a.lowX ||
           a.highY + toleranceMm < b.lowY || b.highY + toleranceMm < a.lowY;
}

BoundaryEdge line(ProfilePoint start, ProfilePoint end, std::size_t flange) {
    return {{start, end, {}}, {}, {SheetProfileElementKind::Flange, flange}};
}

bool onArc(const BoundaryEdge &edge, ProfilePoint point) {
    // Both orientation tests define the angular sector because every bend sweeps < 180°.
    const auto &arc = *edge.arc;
    const auto radial = point - arc.centre;
    const auto start = edge.edge.start - arc.centre;
    const auto end = edge.edge.end - arc.centre;
    const double limit = -toleranceMm * arc.radius;
    return arc.sign * cross(start, radial) >= limit && arc.sign * cross(radial, end) >= limit;
}

bool linesIntersect(const ProfileEdge &a, const ProfileEdge &b) {
    const auto first = a.end - a.start;
    const auto second = b.end - b.start;
    const auto delta = b.start - a.start;
    const double firstLength = length(first);
    const double secondLength = length(second);
    const auto u = first * (1. / firstLength);
    const auto v = second * (1. / secondLength);
    const auto determinant = cross(u, v);
    if (std::abs(determinant) <= angleTolerance) {
        if (std::abs(cross(u, delta)) > toleranceMm)
            return false;
        const double b0 = dot(delta, u);
        const double b1 = dot(b.end - a.start, u);
        return std::max(b0, b1) >= -toleranceMm && std::min(b0, b1) <= firstLength + toleranceMm;
    }
    const double x = cross(delta, v) / determinant;
    const double y = cross(delta, u) / determinant;
    return x >= -toleranceMm && x <= firstLength + toleranceMm && y >= -toleranceMm &&
           y <= secondLength + toleranceMm;
}

bool lineIntersectsArc(const ProfileEdge &edge, const BoundaryEdge &curved) {
    const auto &arc = *curved.arc;
    const auto v = edge.end - edge.start;
    const double edgeLength = length(v);
    const auto u = v * (1. / edgeLength);
    const auto delta = arc.centre - edge.start;
    const double offset = std::abs(cross(delta, u));
    if (offset > arc.radius + toleranceMm)
        return false;
    const double foot = dot(delta, u);
    const double reach = std::sqrt(std::max(0., (arc.radius - offset) * (arc.radius + offset)));
    for (double at : {foot - reach, foot + reach}) {
        if (at >= -toleranceMm && at <= edgeLength + toleranceMm &&
            onArc(curved, edge.start + u * at))
            return true;
    }
    return false;
}

bool arcsIntersect(const BoundaryEdge &a, const BoundaryEdge &b) {
    const auto &first = *a.arc;
    const auto &second = *b.arc;
    const auto delta = second.centre - first.centre;
    const double spacing = length(delta);
    const double radiusDifference = std::abs(first.radius - second.radius);
    if (spacing > first.radius + second.radius + toleranceMm ||
        spacing < radiusDifference - toleranceMm)
        return false;
    if (spacing <= toleranceMm) {
        return onArc(a, b.edge.start) || onArc(a, b.edge.end) || onArc(b, a.edge.start) ||
               onArc(b, a.edge.end);
    }
    const auto u = delta * (1. / spacing);
    const auto v = ProfilePoint{-u.y, u.x};
    const double along =
        (spacing + (first.radius - second.radius) * (first.radius + second.radius) / spacing) / 2.;
    const double across = std::sqrt(std::max(0., (first.radius - along) * (first.radius + along)));
    const auto foot = first.centre + u * along;
    for (const auto point : {foot + v * across, foot - v * across}) {
        if (onArc(a, point) && onArc(b, point))
            return true;
    }
    return false;
}

bool intersects(const BoundaryEdge &a, const BoundaryEdge &b) {
    if (a.arc && b.arc)
        return arcsIntersect(a, b);
    if (a.arc)
        return lineIntersectsArc(b.edge, a);
    if (b.arc)
        return lineIntersectsArc(a.edge, b);
    return linesIntersect(a.edge, b.edge);
}

std::optional<std::array<SheetProfileElement, 2>>
firstIntersection(const std::vector<BoundaryEdge> &boundary) {
    std::vector<Bounds> boxes;
    boxes.reserve(boundary.size());
    for (const auto &edge : boundary)
        boxes.push_back(bounds(edge));
    for (std::size_t i = 0; i < boundary.size(); ++i) {
        // Neighbours share their intended tangent point or a square free end.
        // A tangent line and its adjoining arc cannot meet again.
        for (std::size_t j = i + 2; j < boundary.size(); ++j) {
            if (i == 0 && j == boundary.size() - 1)
                continue;
            if (!separated(boxes[i], boxes[j]) && intersects(boundary[i], boundary[j]))
                return std::array{boundary[i].owner, boundary[j].owner};
        }
    }
    return {};
}
} // namespace

bool validSheetProfileRadiusPolicy(const SheetProfileRadiusPolicy &policy,
                                   const std::vector<SheetProfileBend> &bends) noexcept {
    if (!validLength(policy.commonRadiusMm) || policy.followsCommon.size() != bends.size())
        return false;
    for (std::size_t index = 0; index < bends.size(); ++index)
        if (policy.followsCommon[index] && bends[index].insideRadiusMm != policy.commonRadiusMm)
            return false;
    return true;
}

double sheetProfileOutsideSetbackMm(double thicknessMm, const SheetProfileBend &bend) noexcept {
    const double sweep = (180. - bend.angleDeg) * radiansPerDegree;
    return (bend.insideRadiusMm + thicknessMm) * std::tan(sweep / 2.);
}

std::variant<SheetProfileGeometry, SheetProfileError>
buildSheetProfile(const SheetProfile &profile) {
    const auto count = profile.bends.size();
    const double halfThickness = profile.thicknessMm / 2.;
    if (count > maximumSheetProfileBends || profile.flangeMm.size() != count + 1 ||
        !validLength(profile.thicknessMm) || !validLength(profile.lengthMm))
        return SheetProfileError{SheetProfileErrorCode::InvalidInputs};

    std::vector<double> outsideSetbacks(count);
    for (std::size_t i = 0; i < count; ++i) {
        const auto &bend = profile.bends[i];
        if (!(bend.angleDeg >= 1. && bend.angleDeg <= 179.) || !validLength(bend.insideRadiusMm))
            return SheetProfileError{SheetProfileErrorCode::InvalidBend, i};
        outsideSetbacks[i] = sheetProfileOutsideSetbackMm(profile.thicknessMm, bend);
    }

    SheetProfileGeometry result;
    result.dimensionPoints.push_back({});
    result.outsideDimensions.reserve(count + 1);
    result.bendCentres.reserve(count);
    std::vector<BoundaryEdge> right, left;
    right.reserve(count * 2 + 1);
    left.reserve(count * 2 + 1);
    ProfilePoint from{};
    double heading = 0.;
    for (std::size_t i = 0; i <= count; ++i) {
        const double flange = profile.flangeMm[i];
        if (!validLength(flange))
            return SheetProfileError{SheetProfileErrorCode::InvalidInputs, i};
        const double straight = flange - (i == 0 ? 0. : outsideSetbacks[i - 1]) -
                                (i == count ? 0. : outsideSetbacks[i]);
        if (straight <= sheetProfileMinimumStraightMm)
            return SheetProfileError{SheetProfileErrorCode::ShortFlange, i};
        result.areaMm2 += straight * profile.thicknessMm;
        const auto tangent = direction(heading);
        const auto offset = normal(heading) * halfThickness;
        const auto to = from + tangent * straight;
        const auto side = [&](std::size_t bend) {
            return count == 0 || profile.bends[bend].turnLeft ? -1. : 1.;
        };
        const auto startWitness = from + offset * side(i == 0 ? 0 : i - 1) -
                                  tangent * (i == 0 ? 0. : outsideSetbacks[i - 1]);
        const auto endWitness = to + offset * side(i != count || count == 0 ? i : i - 1) +
                                tangent * (i == count ? 0. : outsideSetbacks[i]);
        result.outsideDimensions.push_back({startWitness, endWitness});
        right.push_back(line(from - offset, to - offset, i));
        left.push_back(line(from + offset, to + offset, i));
        if (i == count) {
            result.dimensionPoints.push_back(to);
            break;
        }

        const auto &bend = profile.bends[i];
        const double sign = bend.turnLeft ? 1. : -1.;
        const double sweep = (180. - bend.angleDeg) * radiansPerDegree;
        const double turn = sweep * sign;
        const double midRadius = bend.insideRadiusMm + halfThickness;
        result.areaMm2 += midRadius * sweep * profile.thicknessMm;
        const auto centre = to + normal(heading) * (sign * midRadius);
        result.bendCentres.push_back(centre);
        result.dimensionPoints.push_back(to + tangent * (midRadius * std::tan(sweep / 2.)));
        const auto arc = [&](double side) {
            const double radius = midRadius - sign * side;
            const auto point = [&](double angle) {
                return centre - normal(angle) * (sign * radius);
            };
            return BoundaryEdge{{point(heading), point(heading + turn), point(heading + turn / 2.)},
                                Arc{centre, radius, sign},
                                {SheetProfileElementKind::Bend, i}};
        };
        right.push_back(arc(-halfThickness));
        left.push_back(arc(halfThickness));
        heading += turn;
        from = centre - normal(heading) * (sign * midRadius);
    }

    right.reserve(right.size() + left.size() + 2);
    right.push_back(line(right.back().edge.end, left.back().edge.end, count));
    for (auto entry = left.rbegin(); entry != left.rend(); ++entry) {
        std::swap(entry->edge.start, entry->edge.end);
        if (entry->arc)
            entry->arc->sign = -entry->arc->sign;
        right.push_back(*entry);
    }
    right.push_back(line(right.back().edge.end, right.front().edge.start, 0));
    if (auto intersection = firstIntersection(right))
        return SheetProfileError{SheetProfileErrorCode::Intersection, 0, *intersection};
    result.boundary.reserve(right.size());
    for (const auto &edge : right)
        result.boundary.push_back(edge.edge);
    return result;
}

} // namespace bending::core
