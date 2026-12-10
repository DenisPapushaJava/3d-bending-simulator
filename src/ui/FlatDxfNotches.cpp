#include "FlatDxfExport.h"
#include "FlatDxfGeometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>

namespace bending::ui {
namespace {
using application::FlatCutLoop;
using application::FlatCutVertex;
using application::PointMm;

constexpr double shoulderRadiusMm = .2;
constexpr double geometryTolerance = 1.e-7;
constexpr double turn = 2 * std::numbers::pi;

QPointF xy(const PointMm &p) {
    return {p.x, p.y};
}

bool finite(QPointF p) {
    return std::isfinite(p.x()) && std::isfinite(p.y());
}

double cross(QPointF a, QPointF b) {
    return a.x() * b.y() - a.y() * b.x();
}

double norm(QPointF p) {
    return std::hypot(p.x(), p.y());
}

struct CutEdge {
    QPointF a, b;
    QPointF centre{};
    double radius = 0;
    double sweep = 0;
    [[nodiscard]] bool onSweep(QPointF point) const {
        if (sweep == 0)
            return true;
        const auto start = a - centre, delta = point - centre;
        const auto angle = std::atan2(delta.y(), delta.x()) - std::atan2(start.y(), start.x());
        const auto progress = std::fmod(angle * std::copysign(1., sweep) + turn, turn);
        constexpr double angularTolerance = 1.e-12;
        return progress <= std::abs(sweep) + angularTolerance ||
               progress >= turn - angularTolerance;
    }
    [[nodiscard]] double distance(QPointF point) const {
        if (radius > 0) {
            if (onSweep(point))
                return std::abs(norm(point - centre) - radius);
            return std::min(norm(point - a), norm(point - b));
        }
        const auto delta = b - a;
        const auto length = norm(delta);
        const auto unit = delta / length;
        const auto along = std::clamp(QPointF::dotProduct(point - a, unit), 0., length);
        return norm(point - (a + unit * along));
    }
};

bool appendEdges(const FlatCutLoop &loop, std::vector<CutEdge> &edges) {
    if (loop.radiusMm > 0) {
        const auto centre = xy(loop.centre);
        if (!finite(centre) || !std::isfinite(loop.radiusMm))
            return false;
        edges.push_back({{}, {}, centre, loop.radiusMm});
        return true;
    }
    if (loop.radiusMm != 0 || loop.vertices.size() < 2)
        return false;
    for (std::size_t i = 0; i < loop.vertices.size(); ++i) {
        const auto &first = loop.vertices[i];
        const auto &next = loop.vertices[(i + 1) % loop.vertices.size()];
        CutEdge edge{xy(first.point), xy(next.point)};
        const auto length = norm(edge.b - edge.a);
        if (!finite(edge.a) || !finite(edge.b) || !std::isfinite(length) || length == 0 ||
            !std::isfinite(first.bulge))
            return false;
        if (first.bulge != 0) {
            const auto arc = cutArc(first.point, next.point, first.bulge);
            edge.centre = xy(arc.centre);
            edge.radius = arc.radius;
            edge.sweep = arc.sweep;
            if (!finite(edge.centre) || !std::isfinite(edge.radius) || edge.radius == 0 ||
                std::abs(edge.sweep) >= turn)
                return false;
        }
        edges.push_back(edge);
    }
    return true;
}

double winding(const std::vector<CutEdge> &edges) {
    const auto origin = edges.front().a;
    long double twiceArea = 0;
    for (const auto &edge : edges) {
        twiceArea += cross(edge.a - origin, edge.b - origin);
        if (edge.radius > 0) {
            const long double sweep = edge.sweep;
            const auto squared = sweep * sweep;
            // Avoid cancellation for small arc sweeps in the signed segment area.
            const auto segment = std::abs(sweep) < .01L
                                     ? sweep * squared * (1.L / 6 - squared / 120)
                                     : sweep - std::sin(sweep);
            twiceArea += static_cast<long double>(edge.radius) * edge.radius * segment;
        }
    }
    if (!std::isfinite(twiceArea) || std::abs(twiceArea) <= geometryTolerance * geometryTolerance)
        return 0;
    return twiceArea > 0 ? 1 : -1;
}

struct Crossing {
    std::size_t edge;
    double alongAxis;
    QPointF centre;
    bool entering;
};

std::optional<std::array<Crossing, 2>> crossings(const std::vector<CutEdge> &edges,
                                                 std::size_t exteriorEdges, QPointF start,
                                                 QPointF end, double orientation) {
    const auto axisLength = norm(end - start);
    if (!finite(start) || !finite(end) || !std::isfinite(axisLength) ||
        axisLength <= geometryTolerance)
        return {};
    const auto axis = (end - start) / axisLength;
    const auto along = [&](QPointF p) { return QPointF::dotProduct(p - start, axis); };
    const auto onAxis = [&](double x) {
        return x >= -geometryTolerance && x <= axisLength + geometryTolerance;
    };
    std::array<Crossing, 2> result{};
    std::size_t count = 0;
    for (std::size_t i = 0; i < exteriorEdges; ++i) {
        const auto &edge = edges[i];
        if (edge.radius > 0) {
            const auto height = std::abs(cross(axis, edge.centre - start));
            if (height > edge.radius + geometryTolerance)
                continue;
            const auto width =
                std::sqrt(std::max(0., edge.radius - height)) * std::sqrt(edge.radius + height);
            for (const auto x : {along(edge.centre) - width, along(edge.centre) + width})
                if (onAxis(x) && edge.onSweep(start + axis * x))
                    return {}; // No notch on an arc, including a tangency.
            continue;
        }
        const auto ha = cross(axis, edge.a - start), hb = cross(axis, edge.b - start);
        if (std::abs(ha) <= geometryTolerance && std::abs(hb) <= geometryTolerance) {
            const auto a = along(edge.a), b = along(edge.b);
            if (std::max(a, b) >= -geometryTolerance &&
                std::min(a, b) <= axisLength + geometryTolerance)
                return {};
            continue;
        }
        if ((std::abs(ha) <= geometryTolerance && onAxis(along(edge.a))) ||
            (std::abs(hb) <= geometryTolerance && onAxis(along(edge.b))))
            return {}; // A vertex has no unambiguous receiving edge.
        if ((ha < 0) == (hb < 0))
            continue;
        const auto centre = edge.a + (edge.b - edge.a) * (ha / (ha - hb));
        const auto x = along(centre);
        if (!onAxis(x))
            continue;
        const auto transverse =
            orientation * cross((edge.b - edge.a) / norm(edge.b - edge.a), axis);
        if (count == result.size() || std::abs(transverse) <= geometryTolerance)
            return {};
        result[count++] = {i, x, centre, transverse > 0};
    }
    if (count != result.size())
        return {};
    if (result[0].alongAxis > result[1].alongAxis)
        std::swap(result[0], result[1]);
    if (!result[0].entering || result[1].entering)
        return {}; // These two crossings bound an exterior gap rather than material.
    return result;
}

struct Notch {
    std::size_t edge;
    double position;
    QPointF centre;
    std::array<FlatCutVertex, 4> vertices;
};

Notch notchAt(const Crossing &crossing, const CutEdge &edge, double orientation, double radius,
              double halfMouth) {
    const auto along = (edge.b - edge.a) / norm(edge.b - edge.a);
    const QPointF inward(-orientation * along.y(), orientation * along.x());
    const auto vertex = [&](double x, double y, double bulge) {
        const auto p = crossing.centre + along * x + inward * y;
        return FlatCutVertex{{p.x(), p.y(), 0}, orientation * bulge};
    };
    // Two external circle tangencies connect the centred arc to the original edge.
    const auto ratio = radius / (radius + shoulderRadiusMm);
    const auto tangentX = halfMouth * ratio, tangentY = shoulderRadiusMm * ratio;
    const auto shoulderSweep = std::atan2(halfMouth, shoulderRadiusMm);
    const auto shoulderBulge = std::tan(shoulderSweep / 4);
    const auto centreBulge = -std::tan(shoulderSweep / 2);
    return {crossing.edge,
            QPointF::dotProduct(crossing.centre - edge.a, along),
            crossing.centre,
            {vertex(-halfMouth, 0, shoulderBulge), vertex(-tangentX, tangentY, centreBulge),
             vertex(tangentX, tangentY, shoulderBulge), vertex(halfMouth, 0, 0)}};
}
} // namespace

DxfBendNotchLayout prepareDxfBendNotches(const application::FlatPatternInfo &flat,
                                         double diameterMm) {
    DxfBendNotchLayout result;
    if (!std::isfinite(diameterMm) || diameterMm <= 0 || flat.bends.empty() ||
        flat.bends.size() > application::maximumFlatBendSegments || !flat.cutProfile ||
        flat.cutProfile->loops.empty())
        return result;
    const auto &loops = flat.cutProfile->loops;
    const auto &exterior = loops.front();
    if (exterior.radiusMm != 0 || exterior.vertices.size() < 2)
        return result;
    std::vector<CutEdge> edges;
    if (!appendEdges(exterior, edges))
        return result;
    const auto exteriorEdges = edges.size();
    const auto orientation = winding(edges);
    if (orientation == 0)
        return result;
    for (std::size_t i = 1; i < loops.size(); ++i)
        if (!appendEdges(loops[i], edges))
            return result;

    const auto radius = diameterMm / 2;
    const auto halfMouth = std::sqrt(radius) * std::sqrt(radius + 2 * shoulderRadiusMm);
    if (!std::isfinite(halfMouth) || radius <= geometryTolerance || halfMouth <= geometryTolerance)
        return result;
    const auto footprint = halfMouth + geometryTolerance;

    // A diameter change cannot fix an unsupported crossing on any bend.
    std::vector<std::array<Crossing, 2>> bendCrossings;
    bendCrossings.reserve(flat.bends.size());
    for (const auto &bend : flat.bends) {
        result.limitingBend = bend.bendIndex;
        const auto axis = bend.centreLine();
        const auto ends = crossings(edges, exteriorEdges, xy(axis[0]), xy(axis[1]), orientation);
        if (!ends) {
            result.failure = DxfBendNotchLayout::Failure::Crossing;
            return result;
        }
        bendCrossings.push_back(*ends);
    }

    std::vector<Notch> notches;
    notches.reserve(flat.bends.size() * 2);
    for (std::size_t bend = 0; bend < bendCrossings.size(); ++bend) {
        result.limitingBend = flat.bends[bend].bendIndex;
        for (const auto &hit : bendCrossings[bend]) {
            const auto &edge = edges[hit.edge];
            // The replacement is monotone along this edge and stays inside its local disk.
            // A disk meeting no other cut boundary or notch cannot change the loop topology.
            const auto endClearance =
                std::min(norm(hit.centre - edge.a), norm(hit.centre - edge.b));
            if (endClearance <= footprint) {
                if (endClearance > geometryTolerance)
                    result.failure = DxfBendNotchLayout::Failure::Clearance;
                return result;
            }
            for (const auto &other : notches) {
                const auto separation = norm(hit.centre - other.centre);
                if (separation <= 2 * footprint) {
                    if (separation > 2 * geometryTolerance)
                        result.failure = DxfBendNotchLayout::Failure::Clearance;
                    return result;
                }
            }
            for (std::size_t i = 0; i < edges.size(); ++i) {
                if (i == hit.edge)
                    continue;
                const auto clearance = edges[i].distance(hit.centre);
                if (!(clearance > footprint)) {
                    if (clearance > geometryTolerance)
                        result.failure = DxfBendNotchLayout::Failure::Clearance;
                    return result;
                }
            }
            notches.push_back(notchAt(hit, edge, orientation, radius, halfMouth));
        }
    }
    std::sort(notches.begin(), notches.end(), [](const auto &a, const auto &b) {
        return a.edge == b.edge ? a.position < b.position : a.edge < b.edge;
    });
    FlatCutLoop decorated;
    decorated.vertices.reserve(exterior.vertices.size() + notches.size() * 4);
    auto notch = notches.begin();
    for (std::size_t i = 0; i < exterior.vertices.size(); ++i) {
        decorated.vertices.push_back(exterior.vertices[i]);
        while (notch != notches.end() && notch->edge == i) {
            decorated.vertices.insert(decorated.vertices.end(), notch->vertices.begin(),
                                      notch->vertices.end());
            ++notch;
        }
    }
    result.exterior = std::move(decorated);
    result.limitingBend.reset();
    return result;
}
} // namespace bending::ui
