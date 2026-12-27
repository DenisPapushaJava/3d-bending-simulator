#include "TrimmedBendRadius.h"
#include "BendRadiusCornerRelief.h"
#include "ShapeVolumeDifference.h"
#include "TrimmedBendCornerCaps.h"
#include "TrimmedBendSector.h"
#include "bending/cad/occt/FlatPatternAccess.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Line.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>
#include <algorithm>
#include <array>
#include <cmath>
#include <gp_Circ.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
#include <limits>
#include <numbers>
#include <numeric>
#include <utility>

namespace bending::cad {
namespace {
using application::ImportError;
using application::ImportErrorCode;
using application::RecognizedBend;

constexpr double quarterTurn = std::numbers::pi / 2.;
constexpr double angularTolerance = 1.e-7;
constexpr const auto unsupported =
    "Для этого торца не удалось подтвердить форму выреза при смене радиуса.";
constexpr const auto invalidGeometry = "Не удалось подтвердить геометрию нового сгиба.";

void require(bool condition, const char *detail) {
    if (!condition)
        throw ImportError{ImportErrorCode::InvalidGeometry, detail, {}};
}

void checkStopped(std::stop_token stop) {
    if (stop.stop_requested())
        throw ImportError{ImportErrorCode::Cancelled, "Изменение радиуса отменено.", {}};
}

gp_Pnt point(application::PointMm p) {
    return {p.x, p.y, p.z};
}

TopoDS_Shape transform(const TopoDS_Shape &shape, const gp_Trsf &toFrame) {
    return BRepBuilderAPI_Transform(shape, toFrame, true).Shape();
}

double volume(const TopoDS_Shape &shape) {
    GProp_GProps properties;
    BRepGProp::VolumeProperties(shape, properties, true, true);
    const auto value = std::abs(properties.Mass());
    require(std::isfinite(value), invalidGeometry);
    return value;
}

template <class Operation>
TopoDS_Shape boolean(const TopoDS_Shape &a, const TopoDS_Shape &b, double tolerance,
                     std::stop_token stop) {
    checkStopped(stop);
    TopTools_ListOfShape objects, tools;
    objects.Append(a);
    tools.Append(b);
    Operation operation;
    operation.SetArguments(objects);
    operation.SetTools(tools);
    operation.SetNonDestructive(true);
    operation.SetFuzzyValue(tolerance);
    operation.Build();
    checkStopped(stop);
    require(operation.IsDone() && !operation.HasErrors() && !operation.Shape().IsNull(),
            invalidGeometry);
    return operation.Shape();
}

void compare(const TopoDS_Shape &a, const TopoDS_Shape &b, double tolerance, double budget,
             std::stop_token stop, const char *detail) {
    const bool match = sameVolumeWithin(a, b, tolerance, budget, stop);
    checkStopped(stop);
    require(match, detail);
}

enum class Wall { Parent, Flange };

struct Chart {
    const SheetBendRegion *region;
    gp_Trsf toLocal;
    AxialRange parent;
    AxialRange flange;
    double angle;
    std::optional<CompoundTrimmedBendEnd> compound;
};

gp_Vec radial(double angle) {
    return {0., std::cos(angle), std::sin(angle)};
}

gp_Pln tangency(Wall wall, const gp_Vec &shift, double angle) {
    const auto normal =
        wall == Wall::Parent ? gp_Dir(0., std::sin(angle), -std::cos(angle)) : gp_Dir(0., 0., 1.);
    return {gp_Pnt{}.Translated(shift), normal};
}

TopoDS_Face faceInPlane(const TopoDS_Shape &shape, const gp_Pln &expected, double tolerance) {
    TopoDS_Face match;
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
        const auto face = TopoDS::Face(ex.Current());
        const BRepAdaptor_Surface support(face);
        if (support.GetType() != GeomAbs_Plane)
            continue;
        const auto plane = support.Plane();
        if (!plane.Axis().Direction().IsParallel(expected.Axis().Direction(), angularTolerance) ||
            expected.Distance(plane.Location()) > tolerance)
            continue;
        require(match.IsNull(), unsupported);
        match = face;
    }
    require(!match.IsNull(), unsupported);
    return match;
}

AxialRange rectangularSeam(const TopoDS_Shape &shape, Wall wall, const gp_Vec &shift, double angle,
                           double thickness, double tolerance) {
    const auto face = faceInPlane(shape, tangency(wall, shift, angle), tolerance);
    TopoDS_Iterator wires(face);
    require(wires.More() && wires.Value().ShapeType() == TopAbs_WIRE, unsupported);
    wires.Next();
    require(!wires.More(), unsupported);

    const auto ray = radial(wall == Wall::Parent ? angle : 0.);
    const auto depth = [&](const gp_Pnt &p) { return (gp_Vec(p.XYZ()) - shift).Dot(ray); };
    const auto infinity = std::numeric_limits<double>::infinity();
    AxialRange axial{infinity, -infinity}, across{infinity, -infinity};
    double perimeter = 0.;
    std::array<std::pair<gp_Pnt, gp_Pnt>, 4> rails;
    std::size_t count = 0;
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
        require(count < rails.size(), unsupported);
        const BRepAdaptor_Curve edge(TopoDS::Edge(ex.Current()));
        const auto a = edge.Value(edge.FirstParameter()), b = edge.Value(edge.LastParameter());
        // Intersecting a ruled relief with a tangency plane may encode a straight seam
        // as a B-spline. Bound the entire curve by its positive-weight control hull.
        if (edge.GetType() != GeomAbs_Line) {
            require(edge.GetType() == GeomAbs_BSplineCurve && a.Distance(b) > tolerance,
                    unsupported);
            const auto curve = edge.BSpline();
            const auto direction = gp_Dir(gp_Vec(a, b));
            const gp_Lin chord(a, direction);
            double previous = -tolerance;
            require(curve->FirstParameter() <= edge.FirstParameter() &&
                        curve->LastParameter() >= edge.LastParameter(),
                    unsupported);
            curve->Segment(edge.FirstParameter(), edge.LastParameter());
            for (int i = 1; i <= curve->NbPoles(); ++i) {
                const auto pole = curve->Pole(i);
                const auto at = gp_Vec(a, pole).Dot(gp_Vec(direction));
                const auto distance = chord.Distance(pole);
                require(distance <= tolerance && at >= previous - tolerance &&
                            at <= a.Distance(b) + tolerance && curve->Weight(i) > 0.,
                        unsupported);
                previous = at;
            }
        }
        rails[count++] = {a, b};
        for (const auto &p : {a, b}) {
            axial.first = std::min(axial.first, p.X());
            axial.last = std::max(axial.last, p.X());
            across.first = std::min(across.first, depth(p));
            across.last = std::max(across.last, depth(p));
        }
        perimeter += a.Distance(b);
    }
    const auto length = axial.last - axial.first;
    require(count == rails.size() && length > tolerance &&
                std::abs(across.last - across.first - thickness) <= tolerance &&
                std::abs(perimeter - 2. * (length + thickness)) <= 8. * tolerance,
            unsupported);
    for (const auto &[a, b] : rails) {
        const auto sameLimit = [&](double u, double v, AxialRange bounds) {
            return (std::abs(u - bounds.first) <= tolerance &&
                    std::abs(v - bounds.first) <= tolerance) ||
                   (std::abs(u - bounds.last) <= tolerance &&
                    std::abs(v - bounds.last) <= tolerance);
        };
        require(sameLimit(a.X(), b.X(), axial) || sameLimit(depth(a), depth(b), across),
                unsupported);
    }
    return axial;
}

gp_Dir wallRay(const TopoDS_Shape &wall, const gp_Pnt &center, const gp_Dir &bendAxis,
               double outerRadius, double tolerance) {
    std::optional<gp_Dir> match;
    for (TopExp_Explorer ex(wall, TopAbs_FACE); ex.More(); ex.Next()) {
        const BRepAdaptor_Surface support(TopoDS::Face(ex.Current()), false);
        if (support.GetType() != GeomAbs_Plane)
            continue;
        const auto plane = support.Plane();
        auto normal = plane.Axis().Direction();
        if (std::abs(normal.Dot(bendAxis)) > angularTolerance)
            continue;
        const double signedDistance = gp_Vec(center, plane.Location()).Dot(gp_Vec(normal));
        if (std::abs(std::abs(signedDistance) - outerRadius) > tolerance)
            continue;
        if (signedDistance < 0.)
            normal.Reverse();
        require(!match || match->IsEqual(normal, angularTolerance), unsupported);
        match = normal;
    }
    require(match.has_value(), unsupported);
    return *match;
}

Chart chartFor(const SheetLayout &layout, std::span<const RecognizedBend> bends,
               std::size_t bendIndex, double tolerance, std::stop_token stop) {
    checkStopped(stop);
    require(bendIndex < bends.size(), unsupported);
    const auto &bend = bends[bendIndex];
    require(bend.trimmedEnds && !layout.hasPresentationOnlyBends && std::isfinite(tolerance) &&
                tolerance > 0. && std::isfinite(bend.angleRadians) &&
                bend.angleRadians > angularTolerance &&
                bend.angleRadians < 2. * quarterTurn - angularTolerance &&
                std::isfinite(bend.innerRadiusMm) && bend.innerRadiusMm > tolerance &&
                std::isfinite(bend.thicknessMm) && bend.thicknessMm > tolerance,
            unsupported);
    const auto match = std::ranges::find(layout.bends, bendIndex, &SheetBendRegion::bendIndex);
    require(match != layout.bends.end() && match->parent < layout.walls.size() &&
                match->child < layout.walls.size() && match->parent != match->child &&
                !match->solid.IsNull(),
            unsupported);
    const auto center = point(bend.axisStart);
    const gp_Vec line(center, point(bend.axisEnd));
    require(std::isfinite(line.SquareMagnitude()) && line.Magnitude() > tolerance, unsupported);
    const gp_Dir axis(line);
    const auto outer = bend.innerRadiusMm + bend.thicknessMm;
    const auto parentRay =
                   wallRay(layout.walls[match->parent].solid, center, axis, outer, tolerance),
               flangeRay =
                   wallRay(layout.walls[match->child].solid, center, axis, outer, tolerance);
    require(std::abs(parentRay.Angle(flangeRay) - bend.angleRadians) <= angularTolerance,
            unsupported);
    const auto x = flangeRay.Crossed(parentRay);
    gp_Trsf local;
    local.SetTransformation(gp_Ax3(center, x.Crossed(flangeRay), x));
    const auto sector = match->solid.Moved(TopLoc_Location(local));
    const auto parent = rectangularSeam(sector, Wall::Parent, {}, bend.angleRadians,
                                        bend.thicknessMm, tolerance),
               flange = rectangularSeam(sector, Wall::Flange, {}, bend.angleRadians,
                                        bend.thicknessMm, tolerance);
    if (std::abs(parent.last - flange.last) <= tolerance &&
        std::abs(parent.first - flange.first) > tolerance) {
        gp_Trsf reverseX;
        reverseX.SetMirror(gp_Ax2(gp_Pnt{}, gp_Dir(1., 0., 0.)));
        local.PreMultiply(reverseX);
        return {&*match,
                local,
                {-parent.last, -parent.first},
                {-flange.last, -flange.first},
                bend.angleRadians,
                std::nullopt};
    }
    if (std::abs(parent.first - flange.first) <= tolerance &&
        std::abs(parent.last - flange.last) > tolerance) {
        return {&*match, local, parent, flange, bend.angleRadians, std::nullopt};
    }
    require(std::abs(bend.angleRadians - quarterTurn) <= angularTolerance, unsupported);
    const auto compound =
        compoundTrimmedBendEnd(layout, *match, local, sector, bends, bend.innerRadiusMm,
                               bend.thicknessMm, tolerance, stop);
    require(compound.has_value(), unsupported);
    return {&*match, local, parent, flange, bend.angleRadians, compound};
}

// In the local cylindrical frame both skins use the same angular parameter.
// The relief varies with the parent-wall tangent projection across the angular span.
// Its two boundaries are exact ellipses, joined across thickness by a ruled cap.
BendSectorSkin makeSkin(double radius, const gp_Vec &shift, double angle, double first,
                        double parentEnd, double flangeEnd, double tolerance,
                        std::stop_token stop) {
    checkStopped(stop);
    const auto center = gp_Pnt{}.Translated(shift);
    const gp_Ax3 axes(center, gp_Dir(1., 0., 0.), gp_Dir(0., 1., 0.));
    const Handle(Geom_Surface) surface = new Geom_CylindricalSurface(axes, radius);
    const auto relief = [&]() -> std::pair<Handle(Geom_Curve), double> {
        const auto relative = flangeEnd - parentEnd;
        const gp_Vec cosine(relative, radius, 0.);
        const gp_Vec sine(-relative / std::tan(angle), 0., radius);
        const auto phase =
            std::atan2(2. * cosine.Dot(sine), cosine.SquareMagnitude() - sine.SquareMagnitude()) /
            2.;
        const auto a = cosine * std::cos(phase) + sine * std::sin(phase);
        const auto b = -cosine * std::sin(phase) + sine * std::cos(phase);
        const gp_Ax2 frame(center.Translated(gp_Vec(parentEnd, 0., 0.)), gp_Dir(a.Crossed(b)),
                           gp_Dir(a));
        return {new Geom_Ellipse(frame, a.Magnitude(), b.Magnitude()), phase};
    };
    const BendSectorProjection projection{angle, first, std::max(parentEnd, flangeEnd)};
    const auto edgeOnSkin = [&](const Handle(Geom_Curve) & curve, double lo, double hi) {
        return projectBendSectorEdge(surface, curve, lo, hi, projection, tolerance, stop);
    };
    const Handle(Geom_Curve) radialCurve = new Geom_Circle(
        gp_Ax2(center.Translated(gp_Vec(first, 0., 0.)), gp_Dir(1., 0., 0.), gp_Dir(0., 1., 0.)),
        radius);
    const auto square = edgeOnSkin(radialCurve, 0., angle);
    const auto [reliefCurve, phase] = relief();
    const auto trimmed = edgeOnSkin(reliefCurve, -phase, angle - phase);
    const auto rail = [&](double u, double end) {
        const Handle(Geom_Curve) line =
            new Geom_Line(gp_Lin(surface->Value(u, 0.), gp_Dir(1., 0., 0.)));
        return edgeOnSkin(line, first, end);
    };
    const auto to = rail(angle, parentEnd);
    const auto from = rail(0., flangeEnd);
    return makeBendSectorSkin(surface, square, trimmed, from, to);
}

TopoDS_Shape buildSector(double radius, const gp_Vec &shift, double angle, AxialRange parent,
                         AxialRange flange, double thickness, double tolerance,
                         std::stop_token stop) {
    const auto first = parent.first;
    require(parent.last - first > tolerance && flange.last - first > tolerance &&
                std::abs(flange.first - first) <= tolerance &&
                std::abs(parent.last - flange.last) > tolerance,
            unsupported);
    const auto outerRadius = radius + thickness;
    const auto inner =
                   makeSkin(radius, shift, angle, first, parent.last, flange.last, tolerance, stop),
               outer = makeSkin(outerRadius, shift, angle, first, parent.last, flange.last,
                                tolerance, stop);
    const auto rail = [&](Wall wall, double end) {
        const auto vertex = [&](double x, double r) {
            return gp_Pnt(x, 0., 0.).Translated(shift +
                                                radial(wall == Wall::Parent ? angle : 0.) * r);
        };
        return BendSectorSeam{vertex(first, radius), vertex(end, radius), vertex(end, outerRadius),
                              vertex(first, outerRadius)};
    };
    return sewBendSector(inner, outer, rail(Wall::Parent, parent.last),
                         rail(Wall::Flange, flange.last), tolerance, stop);
}

struct Strip {
    TopoDS_Shape material;
    AxialRange newSeam;
};

struct WallExtension {
    gp_Vec through, across;
    double thickness, width, innerRadius, tolerance;

    [[nodiscard]] gp_Pnt point(double x, double at) const {
        return gp_Pnt(x, 0., 0.).Translated(through * innerRadius + across * at);
    }

    [[nodiscard]] double position(const gp_Pnt &p) const {
        return gp_Vec(p.XYZ()).Dot(across);
    }
};

struct EndExtension {
    TopoDS_Edge edge;
    double last;
};

constexpr const auto unsupportedExtension =
    "Не удалось продолжить кромку полки при уменьшении радиуса.";

EndExtension extendSplineEnd(const BRepAdaptor_Surface &face, const WallExtension &strip,
                             double oldEnd, std::stop_token stop) {
    auto surface = face.BSpline();
    if (surface->UDegree() == 1 && surface->NbUPoles() == 2)
        surface->ExchangeUV();
    const auto count = surface->NbUPoles();
    require(surface->NbUKnots() == 2 && !surface->IsUPeriodic() && surface->UDegree() <= 3 &&
                count == surface->UDegree() + 1 && surface->UMultiplicity(1) == count &&
                surface->UMultiplicity(2) == count && surface->NbVKnots() == 2 &&
                surface->VDegree() == 1 && surface->NbVPoles() == 2 &&
                surface->VMultiplicity(1) == 2 && surface->VMultiplicity(2) == 2,
            unsupportedExtension);
    TColgp_Array1OfPnt poles(1, count);
    TColStd_Array1OfReal weights(1, count);
    const auto through = strip.through * strip.thickness;
    const double sign =
        gp_Vec(surface->Pole(1, 1), surface->Pole(1, 2)).Dot(through) > 0. ? 1. : -1.;
    for (int i = 1; i <= count; ++i) {
        const auto first = surface->Pole(i, 1), second = surface->Pole(i, 2);
        const double weight = surface->Weight(i, 1);
        require(std::isfinite(weight) && weight > 0. && surface->Weight(i, 2) == weight &&
                    (gp_Vec(first, second) - through * sign).Magnitude() <= strip.tolerance,
                unsupportedExtension);
        const auto bottom = sign > 0. ? first : second;
        const double thicknessAt = gp_Vec(bottom.XYZ()).Dot(strip.through);
        require(std::abs(thicknessAt - strip.innerRadius) <= strip.tolerance, unsupportedExtension);
        poles(i) = strip.point(bottom.X(), strip.position(bottom));
        weights(i) = weight;
    }
    Handle(Geom_BezierCurve) curve = new Geom_BezierCurve(poles, weights);
    const auto start = strip.point(oldEnd, 0.);
    const bool startOfCurve = curve->StartPoint().Distance(start) <= strip.tolerance;
    const bool endOfCurve = curve->EndPoint().Distance(start) <= strip.tolerance;
    require(startOfCurve != endOfCurve, unsupportedExtension);
    // Continue the single rational span of the source extrusion by at most
    // one parameter span, with a positive-weight monotone control hull.
    curve->Segment(startOfCurve ? 0. : 1., startOfCurve ? -1. : 2.);
    require(curve->StartPoint().Distance(start) <= strip.tolerance, unsupportedExtension);
    double previous = -strip.tolerance;
    for (int i = 1; i <= curve->NbPoles(); ++i) {
        const double at = strip.position(curve->Pole(i));
        const double weight = curve->Weight(i);
        require(std::isfinite(at) && std::isfinite(weight) && weight > 0. && at >= previous,
                unsupportedExtension);
        previous = at;
    }
    require(strip.position(curve->EndPoint()) >= strip.width, unsupportedExtension);
    double first = 0., last = 1.;
    for (int iteration = 0; iteration < 48; ++iteration) {
        checkStopped(stop);
        const auto trial = std::midpoint(first, last);
        if (strip.position(curve->Value(trial)) < strip.width)
            first = trial;
        else
            last = trial;
    }
    const auto end = curve->Value(last);
    require(std::abs(strip.position(end) - strip.width) <= strip.tolerance, unsupportedExtension);
    return {BRepBuilderAPI_MakeEdge(curve, 0., last).Edge(), end.X()};
}

EndExtension extendWallEnd(const BRepAdaptor_Surface &support, const WallExtension &strip,
                           double oldEnd, std::stop_token stop) {
    const auto start = strip.point(oldEnd, 0.);
    switch (support.GetType()) {
    case GeomAbs_Plane: {
        const auto plane = support.Plane();
        const auto normal = gp_Vec(plane.Axis().Direction());
        require(std::abs(normal.X()) > angularTolerance &&
                    std::abs(normal.Dot(strip.through)) <= angularTolerance &&
                    plane.Distance(start) <= strip.tolerance,
                unsupportedExtension);
        const auto last = oldEnd - strip.width * normal.Dot(strip.across) / normal.X();
        return {BRepBuilderAPI_MakeEdge(start, strip.point(last, strip.width)).Edge(), last};
    }
    case GeomAbs_Cylinder: {
        const auto cylinder = support.Cylinder();
        require(cylinder.Axis().Direction().IsParallel(gp_Dir(strip.through), angularTolerance),
                unsupportedExtension);
        const auto center = cylinder.Location();
        const auto c = strip.position(center), r = cylinder.Radius();
        const auto x0 = oldEnd - center.X(), v0 = -c, v1 = strip.width - c;
        require(std::abs(x0) > strip.tolerance &&
                    std::abs(std::hypot(x0, v0) - r) <= strip.tolerance &&
                    std::max(std::abs(v0), std::abs(v1)) < r - strip.tolerance,
                unsupportedExtension);
        const auto x1 = std::copysign(std::sqrt(r * r - v1 * v1), x0);
        const auto last = center.X() + x1;
        const auto lo = std::atan2(v0, x0);
        const auto hi = lo + std::remainder(std::atan2(v1, x1) - lo, 2. * std::numbers::pi);
        const gp_Dir axial(1., 0., 0.);
        const gp_Ax2 axes(strip.point(center.X(), c), gp_Dir(gp_Vec(axial).Crossed(strip.across)),
                          axial);
        auto edge =
            BRepBuilderAPI_MakeEdge(gp_Circ(axes, r), std::min(lo, hi), std::max(lo, hi)).Edge();
        if (hi < lo)
            edge.Reverse();
        return {edge, last};
    }
    case GeomAbs_BSplineSurface:
        return extendSplineEnd(support, strip, oldEnd, stop);
    default:
        throw ImportError{ImportErrorCode::InvalidGeometry, unsupportedExtension, {}};
    }
}

Strip extendWallStrip(const TopoDS_Shape &wall, Wall side, const gp_Vec &shift, double angle,
                      double radius, double thickness, double tolerance, std::stop_token stop) {
    checkStopped(stop);
    const auto plane = tangency(side, {}, angle);
    const auto seam = faceInPlane(wall, plane, tolerance);
    const auto range = rectangularSeam(wall, side, {}, angle, thickness, tolerance);
    const auto across = gp_Vec(plane.Axis().Direction());
    const WallExtension strip{radial(side == Wall::Parent ? angle : 0.),
                              across,
                              thickness,
                              shift.Dot(across),
                              radius,
                              tolerance};
    require(strip.width > tolerance, unsupportedExtension);
    TopTools_IndexedDataMapOfShapeListOfShape neighbors;
    TopExp::MapShapesAndAncestors(wall, TopAbs_EDGE, TopAbs_FACE, neighbors);
    const auto end = [&](double x) {
        TopoDS_Face match;
        for (TopExp_Explorer it(seam, TopAbs_EDGE); it.More(); it.Next()) {
            const auto edge = TopoDS::Edge(it.Current());
            BRepAdaptor_Curve curve(edge);
            if (std::abs(curve.Value(curve.FirstParameter()).X() - x) > tolerance ||
                std::abs(curve.Value(curve.LastParameter()).X() - x) > tolerance)
                continue;
            require(neighbors.Contains(edge), unsupportedExtension);
            for (const auto &candidate : neighbors.FindFromKey(edge)) {
                if (candidate.IsSame(seam))
                    continue;
                require(match.IsNull(), unsupportedExtension);
                match = TopoDS::Face(candidate);
            }
        }
        require(!match.IsNull(), unsupportedExtension);
        return extendWallEnd(BRepAdaptor_Surface(match), strip, x, stop);
    };
    const auto first = end(range.first), last = end(range.last);
    require(last.last - first.last > tolerance, unsupportedExtension);
    BRepBuilderAPI_MakeWire perimeter;
    perimeter.Add(first.edge);
    perimeter.Add(BRepBuilderAPI_MakeEdge(strip.point(first.last, strip.width),
                                          strip.point(last.last, strip.width))
                      .Edge());
    perimeter.Add(TopoDS::Edge(last.edge.Reversed()));
    perimeter.Add(
        BRepBuilderAPI_MakeEdge(strip.point(range.last, 0.), strip.point(range.first, 0.)).Edge());
    require(perimeter.IsDone(), unsupportedExtension);
    const BRepBuilderAPI_MakeFace face(perimeter.Wire(), true);
    require(face.IsDone() && BRepCheck_Analyzer(face.Face()).IsValid(), unsupportedExtension);
    auto solid = BRepPrimAPI_MakePrism(face.Face(), strip.through * thickness, true).Shape();
    require(BRepCheck_Analyzer(solid).IsValid(), unsupportedExtension);
    const auto confirmed = rectangularSeam(solid, side, shift, angle, thickness, tolerance);
    require(std::abs(first.last - confirmed.first) <= tolerance &&
                std::abs(last.last - confirmed.last) <= tolerance,
            unsupportedExtension);
    checkStopped(stop);
    return {solid, confirmed};
}

Strip wallStrip(const TopoDS_Shape &wall, Wall side, const gp_Vec &shift, double angle,
                double thickness, double tolerance, std::stop_token stop) {
    const auto plane = tangency(side, shift, angle);
    const auto face = BRepBuilderAPI_MakeFace(plane).Face();
    const auto offset = gp_Vec(plane.Axis().Direction());
    const auto stay = BRepPrimAPI_MakeHalfSpace(face, plane.Location().Translated(-offset)).Solid();
    const auto moved = BRepPrimAPI_MakeHalfSpace(face, plane.Location().Translated(offset)).Solid();
    const auto retained = boolean<BRepAlgoAPI_Common>(wall, stay, tolerance, stop);
    const auto removed = boolean<BRepAlgoAPI_Common>(wall, moved, tolerance, stop);
    const auto seam = rectangularSeam(retained, side, shift, angle, thickness, tolerance);
    require(TopExp_Explorer(removed, TopAbs_SOLID).More(), unsupported);
    // A cutout wholly within the material exchanged between the old and
    // new tangencies can leave both seams and the contour count unchanged.
    // In this supported family every strip face reaches a real tangent plane.
    const auto motion = shift.Dot(offset);
    const auto low = std::min(0., motion), high = std::max(0., motion);
    gp_Trsf tangentFrame;
    tangentFrame.SetTransformation(gp_Ax3(gp_Pnt{}, plane.Axis().Direction(), gp_Dir(1., 0., 0.)));
    const TopLoc_Location local(tangentFrame);
    for (TopExp_Explorer ex(removed, TopAbs_FACE); ex.More(); ex.Next()) {
        checkStopped(stop);
        Bnd_Box box;
        BRepBndLib::AddOptimal(ex.Current().Moved(local), box, false, false);
        require(!box.IsVoid() && !box.IsOpen(), unsupported);
        const auto min = box.CornerMin().Z(), max = box.CornerMax().Z();
        require(min >= low - tolerance && max <= high + tolerance, unsupported);
        require(min <= low + tolerance || max >= high - tolerance,
                "В зоне изменения радиуса есть вырез, который нельзя сохранить.");
    }
    checkStopped(stop);
    return {removed, seam};
}

TopoDS_Shape singleSolid(const TopoDS_Shape &shape) {
    TopTools_IndexedMapOfShape solids;
    TopExp::MapShapes(shape, TopAbs_SOLID, solids);
    require(solids.Extent() == 1 && BRepCheck_Analyzer(solids(1)).IsValid(), invalidGeometry);
    return solids(1);
}

bool sameBounds(const TopoDS_Shape &a, const TopoDS_Shape &b, double tolerance) {
    Bnd_Box before, after;
    BRepBndLib::AddOptimal(a, before, false, false);
    BRepBndLib::AddOptimal(b, after, false, false);
    return !before.IsVoid() && !after.IsVoid() &&
           before.CornerMin().Distance(after.CornerMin()) <= tolerance &&
           before.CornerMax().Distance(after.CornerMax()) <= tolerance;
}
} // namespace

bool trimmedRadiusCandidate(const SheetLayout &layout, std::span<const RecognizedBend> bends,
                            std::size_t bendIndex, double tolerance, std::stop_token stop) {
    try {
        (void)chartFor(layout, bends, bendIndex, tolerance, stop);
        return !stop.stop_requested();
    } catch (const ImportError &) {
        return false;
    } catch (const Standard_Failure &) {
        return false;
    }
}

std::variant<TrimmedRadiusResult, ImportError>
rebuildTrimmedRadius(const TopoDS_Shape &source, const SheetLayout &layout,
                     std::span<const RecognizedBend> bends, std::size_t bendIndex,
                     double newRadiusMm, double tolerance, std::stop_token stop,
                     bool allowCornerRelief, bool materialPlanOnly) {
    try {
        const auto chart = chartFor(layout, bends, bendIndex, tolerance, stop);
        const auto &bend = bends[bendIndex];
        const auto change = newRadiusMm - bend.innerRadiusMm;
        require(std::isfinite(newRadiusMm) && newRadiusMm > tolerance &&
                    std::abs(change) > tolerance,
                invalidGeometry);
        const bool increasing = change > 0.;
        const auto oldSector = transform(chart.region->solid, chart.toLocal);
        const auto original = transform(source, chart.toLocal);
        const auto buildBend = [&](double radius, const gp_Vec &shift, AxialRange parent,
                                   AxialRange flange) {
            if (chart.compound)
                return buildCompoundTrimmedSector(radius, shift.Y(), parent, flange,
                                                  *chart.compound, bend.thicknessMm, tolerance,
                                                  stop);
            return buildSector(radius, shift, chart.angle, parent, flange, bend.thicknessMm,
                               tolerance, stop);
        };
        const auto oldParent = chart.compound ? chart.compound->parent : chart.parent;
        const auto oldFlange = chart.compound ? chart.compound->flange : chart.flange;
        const auto originalProof = buildBend(bend.innerRadiusMm, {}, oldParent, oldFlange);
        const auto budget = std::max(1.e-5, volume(oldSector) * 1.e-8);
        compare(oldSector, originalProof, tolerance, budget, stop, unsupported);

        const auto shift =
            (radial(0.) + radial(chart.angle)) * (-change / (1. + std::cos(chart.angle)));
        const auto resizedWall = [&](std::size_t wallId, Wall side) {
            const auto body = transform(layout.walls[wallId].solid, chart.toLocal);
            return increasing ? wallStrip(body, side, shift, chart.angle, bend.thicknessMm,
                                          tolerance, stop)
                              : extendWallStrip(body, side, shift, chart.angle, bend.innerRadiusMm,
                                                bend.thicknessMm, tolerance, stop);
        };
        const auto main = resizedWall(chart.region->parent, Wall::Parent);
        const auto flange = resizedWall(chart.region->child, Wall::Flange);
        if (!chart.compound)
            require(std::abs(main.newSeam.first - chart.parent.first) <= tolerance &&
                        std::abs(flange.newSeam.first - chart.flange.first) <= tolerance,
                    unsupported);
        auto replacement = buildBend(newRadiusMm, shift, main.newSeam, flange.newSeam);
        if (!increasing) {
            replacement =
                singleSolid(boolean<BRepAlgoAPI_Fuse>(replacement, main.material, tolerance, stop));
            replacement = singleSolid(
                boolean<BRepAlgoAPI_Fuse>(replacement, flange.material, tolerance, stop));
        }
        TopoDS_Shape displacedStock;
        const auto retainOutside = [&](const TopoDS_Shape &parentRemoval) {
            TopoDS_Compound plannedRemoval;
            const BRep_Builder builder;
            builder.MakeCompound(plannedRemoval);
            auto retained = original;
            for (const auto &region :
                 {oldSector, parentRemoval, increasing ? flange.material : TopoDS_Shape{}}) {
                if (region.IsNull())
                    continue;
                const auto missing = boolean<BRepAlgoAPI_Cut>(region, original, tolerance, stop);
                require(BRepCheck_Analyzer(missing).IsValid() && volume(missing) <= budget,
                        "В зоне изменения радиуса есть вырез, который нельзя сохранить.");
                builder.Add(plannedRemoval, region);
                retained = boolean<BRepAlgoAPI_Cut>(retained, region, tolerance, stop);
            }
            const auto removedFromSource =
                boolean<BRepAlgoAPI_Cut>(original, retained, tolerance, stop);
            compare(removedFromSource, plannedRemoval, tolerance, budget, stop,
                    "Не удалось подтвердить границы зоны изменения радиуса.");
            displacedStock = removedFromSource;
            return retained;
        };
        auto retained = retainOutside(increasing ? main.material : TopoDS_Shape{});
        const auto world = chart.toLocal.Inverted();
        if (materialPlanOnly)
            return TrimmedRadiusResult{{},
                                       shift.Transformed(world),
                                       chart.toLocal,
                                       budget,
                                       {},
                                       transform(displacedStock, world),
                                       transform(replacement, world)};
        auto overlap = boolean<BRepAlgoAPI_Common>(replacement, retained, tolerance, stop);
        require(BRepCheck_Analyzer(overlap).IsValid(), invalidGeometry);
        std::optional<application::BendRadiusCornerChange> cornerChange;
        constexpr const char *interference =
            "Новый радиус пересекает соседнюю полку или участок детали.";
        if (volume(overlap) > budget) {
            require(increasing && allowCornerRelief && !chart.compound &&
                        std::abs(chart.angle - quarterTurn) <= angularTolerance &&
                        !chart.toLocal.IsNegative(),
                    interference);
            const auto trim = planBendRadiusCornerRelief(
                layout, *chart.region, chart.toLocal, main.material, replacement, overlap, retained,
                main.newSeam.last, shift.Y(), tolerance, budget,
                [&](double parentEnd) {
                    return buildBend(newRadiusMm, shift, {main.newSeam.first, parentEnd},
                                     flange.newSeam);
                },
                stop);
            checkStopped(stop);
            require(trim.has_value(), interference);
            retained = retainOutside(trim->parentStripToRemove);
            replacement = trim->replacement;
            overlap = boolean<BRepAlgoAPI_Common>(replacement, retained, tolerance, stop);
            require(BRepCheck_Analyzer(overlap).IsValid() && volume(overlap) <= budget,
                    interference);
            cornerChange = application::BendRadiusCornerChange{bendIndex, trim->adjacentBendIndex,
                                                               trim->clearanceMm};
        }
        auto joined = boolean<BRepAlgoAPI_Fuse>(retained, replacement, tolerance, stop);
        ShapeUpgrade_UnifySameDomain unify(joined, true, true, false);
        unify.SetSafeInputMode(true);
        unify.SetLinearTolerance(tolerance);
        checkStopped(stop);
        unify.Build();
        auto solid = singleSolid(unify.Shape());
        const auto preservesRetained = [&](const TopoDS_Shape &candidate) {
            const auto removed = boolean<BRepAlgoAPI_Cut>(retained, candidate, tolerance, stop);
            return BRepCheck_Analyzer(removed).IsValid() && volume(removed) <= budget;
        };
        bool preserved = preservesRetained(solid);
        if (!increasing && !preserved) {
            // Merging the wall extensions can lose the exact cut proof on
            // coincident faces. Keep the original union if it passes the
            // same directed comparison, including the promised additions below.
            solid = singleSolid(joined);
            preserved = preservesRetained(solid);
        }
        require(preserved, "Не удалось подтвердить сохранность материала вне зоны гиба.");
        const auto added = boolean<BRepAlgoAPI_Cut>(solid, retained, tolerance, stop);
        compare(added, replacement, tolerance, budget, stop, invalidGeometry);
        require(sameBounds(original, solid, tolerance),
                "Новый радиус изменяет наружные габариты детали.");
        checkStopped(stop);
        return TrimmedRadiusResult{transform(solid, world),
                                   shift.Transformed(world),
                                   chart.toLocal,
                                   budget,
                                   cornerChange,
                                   cornerChange ? transform(displacedStock, world) : TopoDS_Shape{},
                                   cornerChange ? transform(replacement, world) : TopoDS_Shape{}};
    } catch (ImportError &error) {
        error.sourceBendIndex = bendIndex;
        return std::move(error);
    } catch (const Standard_Failure &) {
        return ImportError{ImportErrorCode::KernelFailure, invalidGeometry, {}, bendIndex};
    }
}

bool verifyTrimmedRadius(const TrimmedRadiusResult &proof, const TopoDS_Shape &reimported,
                         double tolerance, std::stop_token stop) {
    try {
        checkStopped(stop);
        const auto expected = transform(proof.solid, proof.toBendFrame);
        const auto actual = transform(reimported, proof.toBendFrame);
        return sameBounds(expected, actual, tolerance) &&
               sameVolumeWithin(expected, actual, tolerance, proof.volumeBudgetMm3, stop) &&
               !stop.stop_requested();
    } catch (const Standard_Failure &) {
        return false;
    } catch (const ImportError &) {
        return false;
    }
}
} // namespace bending::cad
