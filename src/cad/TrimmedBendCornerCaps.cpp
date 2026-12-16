#include "TrimmedBendCornerCaps.h"
#include "TrimmedBendSector.h"
#include "bending/application/DocumentImporter.h"
#include "bending/cad/occt/FlatPatternAccess.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepTools.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Line.hxx>
#include <Precision.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <array>
#include <cmath>
#include <gp_Lin.hxx>
#include <numbers>

namespace bending::cad {
namespace {
constexpr double quarterTurn = std::numbers::pi / 2.;
constexpr double angularTolerance = 1.e-7;
using application::ImportError;
using application::ImportErrorCode;

void checkStopped(std::stop_token stop) {
    if (stop.stop_requested())
        throw ImportError{ImportErrorCode::Cancelled, "Изменение радиуса отменено.", {}};
}
void require(bool valid) {
    if (!valid)
        throw ImportError{
            ImportErrorCode::InvalidGeometry, "Не удалось подтвердить геометрию нового сгиба.", {}};
}

struct CapLaw {
    double constant;
    double sine;
    double cosine;

    [[nodiscard]] double x(double angle) const {
        return constant + sine * std::sin(angle) + cosine * std::cos(angle);
    }
};
struct Band {
    double from;
    double to;
    CapLaw low;
    CapLaw high;
};
struct CapLaws {
    CapLaw full;
    CapLaw early;
    CapLaw late;
};

CapLaws capLaws(AxialRange parent, AxialRange flange, double angle, bool splitHighEnd) {
    const auto fullStart = splitHighEnd ? parent.first : parent.last;
    const auto fullEnd = splitHighEnd ? flange.first : flange.last;
    const auto splitStart = splitHighEnd ? parent.last : parent.first;
    const auto splitEnd = splitHighEnd ? flange.last : flange.first;
    const auto delta = splitEnd - splitStart;
    // At the original switch both branches have the same location and tangent.
    return {{fullStart, fullEnd - fullStart, 0.},
            {splitStart, delta * std::sin(angle), 0.},
            {splitEnd, 0., -delta * std::cos(angle)}};
}

struct PolarPoint {
    double angle;
    double x;
};
using RuledSpan = std::array<PolarPoint, 11>;

bool sameAngle(double a, double b) {
    return std::abs(a - b) <= angularTolerance;
}

std::optional<RuledSpan> sampleRuledSpan(const BRepAdaptor_Surface &surface,
                                         const std::array<double, 4> &bounds, bool swap,
                                         double radius, double thickness, double tolerance) {
    const auto point = [&](double along, double across) {
        const double u = bounds[0] + (bounds[1] - bounds[0]) * (swap ? across : along);
        const double v = bounds[2] + (bounds[3] - bounds[2]) * (swap ? along : across);
        return surface.Value(u, v);
    };
    const auto radial = [](const gp_Pnt &p) { return std::hypot(p.Y(), p.Z()); };
    const auto theta = [](const gp_Pnt &p) { return std::atan2(p.Y(), p.Z()); };
    RuledSpan span;
    for (std::size_t sample = 0; sample < span.size(); ++sample) {
        const auto along = static_cast<double>(sample) / (span.size() - 1);
        const auto first = point(along, 0.), last = point(along, 1.);
        const auto inner = std::min(radial(first), radial(last));
        const auto outer = std::max(radial(first), radial(last));
        const auto angle = theta(first);
        if (!std::isfinite(angle) || angle < -angularTolerance ||
            angle > quarterTurn + angularTolerance || std::abs(inner - radius) > tolerance ||
            std::abs(outer - radius - thickness) > tolerance)
            return std::nullopt;
        for (const auto across : {.25, .5, .75, 1.}) {
            const auto p = point(along, across);
            const auto depth = radial(p);
            if (!std::isfinite(p.X()) || !std::isfinite(depth) || !sameAngle(theta(p), angle) ||
                std::abs(p.X() - first.X()) > tolerance || depth < radius - tolerance ||
                depth > radius + thickness + tolerance)
                return std::nullopt;
        }
        span[sample] = {std::clamp(angle, 0., quarterTurn), first.X()};
    }
    if (span.back().angle < span.front().angle)
        std::ranges::reverse(span);
    if (!std::ranges::is_sorted(span, {}, &PolarPoint::angle) ||
        sameAngle(span.front().angle, span.back().angle))
        return std::nullopt;
    return span;
}

std::optional<RuledSpan> ruledSpan(const TopoDS_Face &face, const BRepAdaptor_Surface &surface,
                                   double radius, double thickness, double tolerance) {
    std::array<double, 4> bounds;
    BRepTools::UVBounds(face, bounds[0], bounds[1], bounds[2], bounds[3]);
    if (!std::ranges::all_of(bounds, [](double value) { return std::isfinite(value); }))
        return std::nullopt;
    if (const auto span = sampleRuledSpan(surface, bounds, false, radius, thickness, tolerance))
        return span;
    return sampleRuledSpan(surface, bounds, true, radius, thickness, tolerance);
}

bool matchesLaw(const RuledSpan &span, const CapLaw &law, double tolerance) {
    return std::ranges::all_of(
        span, [&](const PolarPoint &p) { return std::abs(p.x - law.x(p.angle)) <= tolerance; });
}

bool hasUniqueNeighbor(const SheetLayout &layout, const SheetBendRegion &region,
                       const gp_Trsf &toLocal,
                       std::span<const application::RecognizedBend> allBends, double angle) {
    const auto eligible = [&](const SheetBendRegion &other) {
        if (other.bendIndex == region.bendIndex || other.bendIndex >= allBends.size() ||
            (other.parent != region.parent && other.parent != region.child &&
             other.child != region.parent && other.child != region.child))
            return false;
        const auto &bend = allBends[other.bendIndex];
        if (!sameAngle(bend.angleRadians, angle) || !bend.trimmedEnds)
            return false;
        const auto &a = bend.axisStart, &b = bend.axisEnd;
        const gp_Vec axis = gp_Vec(b.x - a.x, b.y - a.y, b.z - a.z).Transformed(toLocal);
        return axis.Magnitude() > Precision::Confusion() &&
               std::abs(gp_Dir(axis).X()) <= angularTolerance;
    };
    return std::ranges::count_if(layout.bends, eligible) == 1;
}

gp_Pnt skinPoint(double x, double angle, double radius, double center) {
    return {x, center + radius * std::sin(angle), center + radius * std::cos(angle)};
}

BendSectorSkin bandSkin(double radius, double center, const Band &band, double tolerance,
                        std::stop_token stop) {
    const gp_Ax3 axes(gp_Pnt(0., center, center), gp_Dir(1., 0., 0.), gp_Dir(0., 1., 0.));
    const Handle(Geom_Surface) surface = new Geom_CylindricalSurface(axes, radius);
    const BendSectorProjection projection{
        quarterTurn, std::min(band.low.x(band.from), band.low.x(band.to)),
        std::max(band.high.x(band.from), band.high.x(band.to)), true};
    const auto onSkin = [&](const Handle(Geom_Curve) & curve, double lo, double hi) {
        return projectBendSectorEdge(surface, curve, lo, hi, projection, tolerance, stop);
    };
    const auto cap = [&](const CapLaw &law) {
        const double phase = std::atan2(law.sine, law.cosine);
        const gp_Vec cosine(law.cosine, 0., radius), sine(law.sine, radius, 0.);
        const auto major = cosine * std::cos(phase) + sine * std::sin(phase);
        const auto minor = sine * std::cos(phase) - cosine * std::sin(phase);
        const gp_Ax2 frame(gp_Pnt(law.constant, center, center), gp_Dir(major.Crossed(minor)),
                           gp_Dir(major));
        const Handle(Geom_Curve) curve = new Geom_Ellipse(frame, major.Magnitude(), radius);
        const double wrap = band.from < phase ? 2. * std::numbers::pi : 0.;
        return onSkin(curve, band.from - phase + wrap, band.to - phase + wrap);
    };
    const auto rail = [&](double angle) {
        const Handle(Geom_Curve) line =
            new Geom_Line(gp_Lin(skinPoint(0., angle, radius, center), gp_Dir(1., 0., 0.)));
        return onSkin(line, band.low.x(angle), band.high.x(angle));
    };
    const auto low = cap(band.low), high = cap(band.high);
    const auto to = rail(band.to);
    const auto from = rail(band.from);
    return makeBendSectorSkin(surface, low, high, from, to);
}

TopoDS_Shape buildBand(double radius, double center, const Band &band, double thickness,
                       double tolerance, std::stop_token stop) {
    const double outer = radius + thickness;
    const auto in = bandSkin(radius, center, band, tolerance, stop);
    const auto out = bandSkin(outer, center, band, tolerance, stop);
    const auto seam = [&](double angle) {
        const auto low = band.low.x(angle), high = band.high.x(angle);
        return BendSectorSeam{
            skinPoint(low, angle, radius, center), skinPoint(high, angle, radius, center),
            skinPoint(high, angle, outer, center), skinPoint(low, angle, outer, center)};
    };
    return sewBendSector(in, out, seam(band.from), seam(band.to), tolerance, stop);
}
} // namespace

std::optional<CompoundTrimmedBendEnd>
compoundTrimmedBendEnd(const SheetLayout &layout, const SheetBendRegion &region,
                       const gp_Trsf &toLocal, const TopoDS_Shape &sector,
                       std::span<const application::RecognizedBend> allBends, double radius,
                       double thickness, double tolerance, std::stop_token stop) {
    std::array<RuledSpan, 3> spans;
    std::size_t count = 0, parentSeams = 0, flangeSeams = 0, innerSkins = 0, outerSkins = 0;
    for (TopExp_Explorer e(sector, TopAbs_FACE); e.More(); e.Next()) {
        checkStopped(stop);
        const auto face = TopoDS::Face(e.Current());
        const BRepAdaptor_Surface surface(face);
        switch (surface.GetType()) {
        case GeomAbs_Plane: {
            const auto plane = surface.Plane();
            if (plane.Distance(gp_Pnt(0., 0., 0.)) > tolerance)
                return std::nullopt;
            if (plane.Axis().Direction().IsParallel(gp_Dir(0., 1., 0.), angularTolerance))
                ++parentSeams;
            else if (plane.Axis().Direction().IsParallel(gp_Dir(0., 0., 1.), angularTolerance))
                ++flangeSeams;
            else
                return std::nullopt;
            break;
        }
        case GeomAbs_Cylinder: {
            const auto cylinder = surface.Cylinder();
            if (!cylinder.Axis().Direction().IsParallel(gp_Dir(1., 0., 0.), angularTolerance) ||
                std::hypot(cylinder.Location().Y(), cylinder.Location().Z()) > tolerance)
                return std::nullopt;
            if (std::abs(cylinder.Radius() - radius) <= tolerance)
                ++innerSkins;
            else if (std::abs(cylinder.Radius() - radius - thickness) <= tolerance)
                ++outerSkins;
            else
                return std::nullopt;
            break;
        }
        case GeomAbs_BSplineSurface: {
            if (count == spans.size())
                return std::nullopt;
            const auto span = ruledSpan(face, surface, radius, thickness, tolerance);
            if (!span)
                return std::nullopt;
            spans[count++] = *span;
            break;
        }
        default:
            return std::nullopt;
        }
    }
    if (parentSeams != 1 || flangeSeams != 1 || innerSkins != 1 || outerSkins != 1 ||
        count != spans.size())
        return std::nullopt;
    const RuledSpan *full = nullptr, *early = nullptr, *late = nullptr;
    for (const auto &span : spans) {
        const bool atParent = sameAngle(span.front().angle, 0.);
        const bool atFlange = sameAngle(span.back().angle, quarterTurn);
        auto &slot = atParent && atFlange ? full : atParent ? early : late;
        if ((!atParent && !atFlange) || slot)
            return std::nullopt;
        slot = &span;
    }
    if (!full || !early || !late || !sameAngle(early->back().angle, late->front().angle))
        return std::nullopt;
    const double angle = (early->back().angle + late->front().angle) / 2.;
    if (angle <= angularTolerance || angle >= quarterTurn - angularTolerance ||
        !hasUniqueNeighbor(layout, region, toLocal, allBends, angle))
        return std::nullopt;
    const double fullStart = full->front().x, fullEnd = full->back().x;
    const double splitStart = early->front().x, splitEnd = late->back().x;
    const bool splitHighEnd = splitStart > fullStart;
    if (splitHighEnd != (splitEnd > fullEnd) || std::abs(splitStart - fullStart) <= tolerance ||
        std::abs(splitEnd - fullEnd) <= tolerance || std::abs(fullEnd - fullStart) <= tolerance ||
        std::abs(splitEnd - splitStart) <= tolerance)
        return std::nullopt;
    const AxialRange parent{std::min(fullStart, splitStart), std::max(fullStart, splitStart)};
    const AxialRange flange{std::min(fullEnd, splitEnd), std::max(fullEnd, splitEnd)};
    const auto laws = capLaws(parent, flange, angle, splitHighEnd);
    if (!matchesLaw(*full, laws.full, tolerance) || !matchesLaw(*early, laws.early, tolerance) ||
        !matchesLaw(*late, laws.late, tolerance))
        return std::nullopt;
    // The full sector is still reconstructed and compared in both directions before any edit.
    return CompoundTrimmedBendEnd{angle, parent, flange, splitHighEnd};
}

TopoDS_Shape buildCompoundTrimmedSector(double radius, double center, AxialRange parent,
                                        AxialRange flange, const CompoundTrimmedBendEnd &cap,
                                        double thickness, double tolerance, std::stop_token stop) {
    require(radius > tolerance && thickness > tolerance && parent.last - parent.first > tolerance &&
            flange.last - flange.first > tolerance);
    const auto laws = capLaws(parent, flange, cap.switchAngle, cap.splitHighEnd);
    const auto band = [&](double from, double to, const CapLaw &split) {
        const auto &low = cap.splitHighEnd ? laws.full : split;
        const auto &high = cap.splitHighEnd ? split : laws.full;
        require(high.x(from) - low.x(from) > tolerance && high.x(to) - low.x(to) > tolerance);
        return buildBand(radius, center, {from, to, low, high}, thickness, tolerance, stop);
    };
    const auto early = band(0., cap.switchAngle, laws.early);
    const auto late = band(cap.switchAngle, quarterTurn, laws.late);
    BRepAlgoAPI_Fuse fuse;
    TopTools_ListOfShape objects, tools;
    objects.Append(early);
    tools.Append(late);
    fuse.SetArguments(objects);
    fuse.SetTools(tools);
    fuse.SetNonDestructive(true);
    fuse.SetFuzzyValue(tolerance);
    checkStopped(stop);
    fuse.Build();
    require(fuse.IsDone() && !fuse.HasErrors() && !fuse.Shape().IsNull());
    ShapeUpgrade_UnifySameDomain unify(fuse.Shape(), true, true, false);
    unify.SetSafeInputMode(true);
    unify.SetLinearTolerance(tolerance);
    checkStopped(stop);
    unify.Build();
    TopTools_IndexedMapOfShape solids;
    TopExp::MapShapes(unify.Shape(), TopAbs_SOLID, solids);
    require(solids.Extent() == 1 && BRepCheck_Analyzer(solids(1)).IsValid());
    checkStopped(stop);
    return solids(1);
}
} // namespace bending::cad
