#pragma once

#include "bending/core/SheetProfile.h"
#include <QPointF>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

namespace bending::ui::sheet_sketch {

enum class End { First, Last };

struct Extension {
    QPointF guideStart;
    QPointF guideEnd;
    double flangeMm; // New exterior dimension, or the amount added to a straight flange.
    std::optional<core::SheetProfileBend> bend;
    std::optional<QPointF> newAnchor;
    double orientation = 0.;
};

namespace detail {

constexpr double radiansPerDegree = std::numbers::pi / 180.;
constexpr double minSketchLength = .1;
constexpr double minDimension = .001;
constexpr double maxDimension = 100000.;
constexpr double angleTolerance = 1.e-9;

inline double magnitude(QPointF vector) {
    return std::hypot(vector.x(), vector.y());
}

inline double heading(QPointF vector) {
    return std::atan2(vector.y(), vector.x());
}

inline QPointF direction(double angle) {
    return {std::cos(angle), std::sin(angle)};
}

inline bool validDimension(double value) {
    return value >= minDimension && value <= maxDimension;
}

inline std::optional<QPointF> outwardDirection(QPointF start, QPointF inward) {
    const auto outward = start - inward;
    const double length = magnitude(outward);
    if (!std::isfinite(length) || length <= 0.)
        return {};
    return outward / length;
}

inline double cornerSetback(double internalAngle, double thicknessMm) {
    return thicknessMm * .5 * std::tan((180. - internalAngle) * radiansPerDegree * .5);
}

inline std::optional<Extension> makeExtension(QPointF start, std::optional<QPointF> outward,
                                              QPointF direction, End end, double flangeMm,
                                              double internalAngle, bool turnLeft,
                                              double thicknessMm, double radiusMm) {
    if (!validDimension(flangeMm) ||
        (outward && internalAngle != 180. && !(internalAngle >= 1. && internalAngle <= 179.)))
        return {};

    const bool bends = outward && internalAngle != 180.;
    const auto setback = bends ? cornerSetback(internalAngle, thicknessMm) : 0.;
    if (flangeMm <= setback)
        return {};

    // The existing endpoint becomes a virtual corner. Account for the shift from the outside
    // witness dimension to the mid-thickness guide without moving the old bend centres.
    const auto corner = bends ? start - setback * *outward : start;
    const auto tip = corner + (flangeMm - setback) * direction;
    Extension result{corner, tip, flangeMm, {}, {}, 0.};
    if (!outward) {
        result.newAnchor = start;
        result.orientation = heading(direction);
    } else {
        const bool atFirst = end == End::First;
        if (bends)
            result.bend =
                core::SheetProfileBend{internalAngle, atFirst ? !turnLeft : turnLeft, radiusMm};
        if (atFirst) {
            result.newAnchor = tip;
            result.orientation = heading(-direction);
        }
    }
    return result;
}

} // namespace detail

[[nodiscard]] inline QPointF snapDirection(QPointF delta) {
    constexpr double increment = std::numbers::pi / 4.;
    return detail::direction(std::round(detail::heading(delta) / increment) * increment) *
           detail::magnitude(delta);
}

[[nodiscard]] inline bool nearSnapDirection(QPointF viewportDelta) {
    const double length = detail::magnitude(viewportDelta);
    if (length < 16.)
        return false;
    const auto along = snapDirection(viewportDelta) / length;
    const double offset = std::abs(viewportDelta.x() * along.y() - viewportDelta.y() * along.x());
    return offset <= 5. && offset <= length * std::sin(4. * detail::radiansPerDegree);
}

[[nodiscard]] inline std::optional<Extension> fromPointer(QPointF start,
                                                          std::optional<QPointF> inward,
                                                          QPointF cursor, End end, bool snap,
                                                          double thicknessMm, double radiusMm) {
    using namespace detail;
    const auto step = cursor - start;
    const double distance = magnitude(step);
    if (!(distance >= minSketchLength && distance <= maxDimension) ||
        !validDimension(thicknessMm) || !validDimension(radiusMm))
        return {};
    auto direction = (snap ? snapDirection(step) : step) / distance;
    double internalAngle = 180.;
    bool turnLeft = true;
    std::optional<QPointF> outward;
    if (inward) {
        outward = outwardDirection(start, *inward);
        if (!outward)
            return {};
        const auto turn =
            std::remainder(heading(direction) - heading(*outward), 2. * std::numbers::pi) /
            radiansPerDegree;
        const double change = std::abs(turn);
        if (change <= angleTolerance || (!snap && change < 1. - angleTolerance)) {
            direction = *outward;
        } else {
            if (change < 1. - angleTolerance || change > 179. + angleTolerance)
                return {};
            internalAngle = std::clamp(180. - change, 1., 179.);
            turnLeft = turn > 0.;
        }
    }
    const auto flange =
        std::round((distance + cornerSetback(internalAngle, thicknessMm)) * 10.) / 10.;
    return makeExtension(start, outward, direction, end, flange, internalAngle, turnLeft,
                         thicknessMm, radiusMm);
}

[[nodiscard]] inline std::optional<Extension>
fromNumbers(QPointF start, std::optional<QPointF> inward, End end, double flangeMm,
            double internalAngleDeg, bool turnLeft, double thicknessMm, double radiusMm) {
    using namespace detail;
    if (!validDimension(thicknessMm) || !validDimension(radiusMm))
        return {};
    if (!inward)
        return makeExtension(start, {}, {1., 0.}, end, flangeMm, 180., turnLeft, thicknessMm,
                             radiusMm);
    const auto outward = outwardDirection(start, *inward);
    if (!outward)
        return {};
    const auto directionFromTerminal =
        internalAngleDeg == 180.
            ? *outward
            : direction(heading(*outward) +
                        (turnLeft ? 1. : -1.) * (180. - internalAngleDeg) * radiansPerDegree);
    return makeExtension(start, outward, directionFromTerminal, end, flangeMm, internalAngleDeg,
                         turnLeft, thicknessMm, radiusMm);
}

[[nodiscard]] inline std::optional<Extension> fromAlignedTip(QPointF start, QPointF inward,
                                                             QPointF tip, End end,
                                                             double thicknessMm, double radiusMm) {
    using namespace detail;
    const auto offset = tip - start;
    const auto distance = magnitude(offset);
    const auto outward = outwardDirection(start, inward);
    if (!outward || !(distance >= minSketchLength && distance <= maxDimension) ||
        !validDimension(thicknessMm))
        return {};
    const double forward = QPointF::dotProduct(offset, *outward);
    const double lateral = outward->x() * offset.y() - outward->y() * offset.x();
    const double across = std::abs(lateral);
    if (across == 0. && forward <= 0.)
        return {};

    // Account for the active end moving back by (t / 2) * tan(turn / 2).
    // For z = tan(turn / 2), the target yields (across + t) * z² + 2 * forward * z - across = 0.
    const double discriminant = std::hypot(forward, std::sqrt((across + thicknessMm) * across));
    const double halfTurn = forward >= 0. ? across / (discriminant + forward)
                                          : (discriminant - forward) / (across + thicknessMm);
    const double setback = thicknessMm * .5 * halfTurn;
    const double flange = std::hypot(forward + setback, across) + setback;
    const double angle = 180. - 2. * std::atan(halfTurn) / radiansPerDegree;
    auto result =
        fromNumbers(start, inward, end, flange, angle, lateral > 0., thicknessMm, radiusMm);
    return result && magnitude(result->guideEnd - tip) <= 1.e-6 ? result : std::nullopt;
}

} // namespace bending::ui::sheet_sketch
