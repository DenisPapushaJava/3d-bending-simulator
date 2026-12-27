#include "bending/cad/BendRadiusBuilder.h"

#include "BendRadiusBindings.h"
#include "BendRadiusCutouts.h"
#include "PlannedBendRelief.h"
#include "ShapeVolumeDifference.h"
#include "StepExchange.h"
#include "TrimmedBendRadius.h"
#include "bending/cad/FlatPatternBuilder.h"
#include "bending/cad/StepImporter.h"
#include "bending/cad/occt/DocumentAccess.h"
#include "bending/cad/occt/FlatPatternAccess.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFill.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <GCE2d_MakeSegment.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Wire.hxx>
#include <algorithm>
#include <array>
#include <cmath>
#include <gp_Ax22d.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
#include <gp_Vec2d.hxx>
#include <numbers>
#include <numeric>
#include <span>
#include <utility>

namespace bending::cad {
namespace {
using namespace application;

constexpr double angularTolerance = 1.e-7;
constexpr double minimumRadiusMm = .01;
constexpr double maximumRadiusMm = 100000.;
constexpr double fitToleranceMm = 1.e-6;
constexpr double maximumSourceToleranceMm = .01;

void require(bool condition, const char *detail) {
    if (!condition)
        throw ImportError{ImportErrorCode::InvalidGeometry, detail, {}};
}
void checkStopped(std::stop_token stop) {
    if (stop.stop_requested())
        throw ImportError{ImportErrorCode::Cancelled, "Изменение радиуса отменено.", {}};
}
gp_Pnt point(PointMm p) {
    return {p.x, p.y, p.z};
}

double measureVolume(const TopoDS_Shape &shape) {
    GProp_GProps props;
    BRepGProp::VolumeProperties(shape, props, true, true);
    return std::abs(props.Mass());
}
double measureArea(const TopoDS_Shape &shape) {
    GProp_GProps props;
    BRepGProp::SurfaceProperties(shape, props);
    return props.Mass();
}
Bnd_Box shapeBounds(const TopoDS_Shape &shape) {
    Bnd_Box bounds;
    BRepBndLib::AddOptimal(shape, bounds, false, false);
    return bounds;
}
TopoDS_Shape singleSolid(const TopoDS_Shape &shape) {
    TopTools_IndexedMapOfShape solids;
    TopExp::MapShapes(shape, TopAbs_SOLID, solids);
    require(solids.Extent() == 1, "После перестроения должно остаться одно листовое тело.");
    const auto solid = solids(1);
    require(BRepCheck_Analyzer(solid).IsValid(), "Перестроенное листовое тело некорректно.");
    return solid;
}

template <class Boolean>
TopoDS_Shape boolean(const TopoDS_Shape &first, const TopoDS_Shape &second, double tolerance,
                     std::stop_token stop) {
    checkStopped(stop);
    TopTools_ListOfShape arguments, tools;
    arguments.Append(first);
    tools.Append(second);
    Boolean operation;
    operation.SetArguments(arguments);
    operation.SetTools(tools);
    operation.SetNonDestructive(true);
    operation.SetFuzzyValue(tolerance);
    operation.Build();
    checkStopped(stop);
    require(operation.IsDone() && !operation.HasErrors() && !operation.Shape().IsNull(),
            "Не удалось согласовать границы полок и нового сгиба.");
    return operation.Shape();
}

using Transition = BendRadiusTransition;

TopoDS_Face sourceWall(const TopTools_IndexedMapOfShape &faces, const RecognizedBend &bend,
                       const gp_Pnt &tangent, const gp_Vec &radial, double tolerance) {
    TopoDS_Face wall;
    for (const auto id : bend.flangeFaces) {
        if (id == 0 || id > static_cast<std::size_t>(faces.Extent()))
            continue;
        const auto candidate = TopoDS::Face(faces(static_cast<int>(id)));
        const BRepAdaptor_Surface surface(candidate);
        if (surface.GetType() == GeomAbs_Plane &&
            surface.Plane().Axis().Direction().IsParallel(gp_Dir(radial), angularTolerance) &&
            surface.Plane().Distance(tangent) <= tolerance) {
            if (!wall.IsNull())
                return {};
            wall = candidate;
        }
    }
    return wall;
}

Transition describe(const RecognizedBend &bend, double radius,
                    const TopTools_IndexedMapOfShape &faces, double tolerance) {
    require(bend.innerFace > 0 && bend.innerFace <= static_cast<std::size_t>(faces.Extent()),
            "Не удалось подтвердить внутреннюю поверхность сгиба.");
    const auto face = TopoDS::Face(faces(static_cast<int>(bend.innerFace)));
    const BRepAdaptor_Surface surface(face);
    require(surface.GetType() == GeomAbs_Cylinder,
            "Внутренняя поверхность сгиба должна быть цилиндрической.");
    const auto cylinder = surface.Cylinder();
    double u0, u1, v0, v1;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    require(std::abs((u1 - u0) - bend.angleRadians) <= angularTolerance &&
                std::abs((v1 - v0) - bend.lengthMm) <= tolerance,
            "Границы сгиба не совпадают с измеренной цилиндрической поверхностью.");

    const gp_Pnt start = point(bend.axisStart);
    const gp_Vec length(start, point(bend.axisEnd));
    const gp_Vec axis(cylinder.Axis().Direction());
    require(std::abs(length.Magnitude() - bend.lengthMm) <= tolerance &&
                gp_Lin(cylinder.Axis()).Distance(start) <= tolerance &&
                gp_Lin(cylinder.Axis()).Distance(point(bend.axisEnd)) <= tolerance,
            "Не удалось подтвердить ось и длину сгиба.");
    const auto radialAt = [&](double u) {
        auto outward = gp_Vec(cylinder.Location(), surface.Value(u, 0.));
        outward -= axis * outward.Dot(axis);
        return outward.Normalized();
    };
    const std::array radial{radialAt(u0), radialAt((u0 + u1) / 2.), radialAt(u1)};
    const std::array wallAlong{(radial[0] * radial[1].Dot(radial[0]) - radial[1]).Normalized(),
                               (radial[2] * radial[1].Dot(radial[2]) - radial[1]).Normalized()};
    std::array<TopoDS_Face, 2> outsideWalls;
    for (std::size_t i = 0; i < wallAlong.size(); ++i) {
        const auto &n = radial[2 * i];
        const auto inner = start.Translated(n * bend.innerRadiusMm);
        outsideWalls[i] =
            sourceWall(faces, bend, inner.Translated(n * bend.thicknessMm), n, tolerance);
        require(!outsideWalls[i].IsNull() && !sourceWall(faces, bend, inner, n, tolerance).IsNull(),
                "Не удалось подтвердить обе касательные плоскости полок.");
    }
    const double change = radius - bend.innerRadiusMm;
    const auto shift = (radial[0] + radial[2]) * (-change / (1. + radial[0].Dot(radial[2])));
    // The templates share cross cuts in the planar walls and the original axial span.
    const auto pad = std::max(0., shift.Dot(wallAlong[0])) + std::max(.05, 32 * tolerance);
    return {start,  length,           radial, wallAlong, outsideWalls, shift, bend.innerRadiusMm,
            radius, bend.thicknessMm, pad};
}

TopoDS_Shape makeTemplate(const Transition &transition, bool changed) {
    const auto &radial = transition.radial;
    const double radius = changed ? transition.newRadius : transition.radius;
    const auto center = changed ? transition.start.Translated(transition.shift) : transition.start;
    const auto at = [&](std::size_t index, double offset) {
        return center.Translated(radial[index] * (radius + offset));
    };
    const auto cap = [&](std::size_t side, double offset) {
        return transition.start.Translated(radial[2 * side] * (transition.radius + offset) +
                                           transition.wallAlong[side] * transition.pad);
    };
    BRepBuilderAPI_MakeWire wire;
    const auto edge = [&](const gp_Pnt &from, const gp_Pnt &to) {
        wire.Add(BRepBuilderAPI_MakeEdge(from, to).Edge());
    };
    const auto arc = [&](std::size_t from, std::size_t to, double offset) {
        const GC_MakeArcOfCircle threePoints(at(from, offset), at(1, offset), at(to, offset));
        require(threePoints.IsDone(), "Не удалось построить дугу нового сгиба.");
        wire.Add(BRepBuilderAPI_MakeEdge(threePoints.Value()).Edge());
    };
    const double t = transition.thickness;
    edge(cap(0, 0.), cap(0, t));
    edge(cap(0, t), at(0, t));
    arc(0, 2, t);
    edge(at(2, t), cap(1, t));
    edge(cap(1, t), cap(1, 0.));
    edge(cap(1, 0.), at(2, 0.));
    arc(2, 0, 0.);
    edge(at(0, 0.), cap(0, 0.));
    require(wire.IsDone(), "Не удалось замкнуть сечение нового сгиба.");
    BRepBuilderAPI_MakeFace face(wire.Wire(), true);
    require(face.IsDone(), "Не удалось построить сечение нового сгиба.");
    BRepPrimAPI_MakePrism prism(face.Face(), transition.length, true);
    require(prism.IsDone(), "Не удалось построить переход между полками.");
    return singleSolid(prism.Shape());
}

struct RoundCut {
    gp_Cylinder cylinder;
    double first;
    double last;
    double area;
};

std::vector<RoundCut> findRoundCuts(const CadDocument &source,
                                    const TopTools_IndexedMapOfShape &faces, double thickness,
                                    double tolerance, std::stop_token stop) {
    std::vector<RoundCut> result;
    for (const auto id : source.metadata().closedCutouts.boundaryFaces) {
        checkStopped(stop);
        if (id == 0 || id > static_cast<std::size_t>(faces.Extent()))
            continue;
        const auto face = TopoDS::Face(faces(static_cast<int>(id)));
        const BRepAdaptor_Surface surface(face);
        if (surface.GetType() != GeomAbs_Cylinder)
            continue;
        const auto first = surface.FirstVParameter(), last = surface.LastVParameter();
        if (std::abs(last - first - thickness) > tolerance)
            continue;
        const auto cylinder = surface.Cylinder();
        const auto existing = std::find_if(result.begin(), result.end(), [&](const RoundCut &hole) {
            const auto &axis = hole.cylinder.Axis();
            if (std::abs(hole.cylinder.Radius() - cylinder.Radius()) > tolerance ||
                !axis.Direction().IsParallel(cylinder.Axis().Direction(), angularTolerance) ||
                gp_Lin(axis).Distance(cylinder.Location()) > tolerance)
                return false;
            const auto offset =
                gp_Vec(axis.Location(), cylinder.Location()).Dot(gp_Vec(axis.Direction()));
            const auto direction = axis.Direction().Dot(cylinder.Axis().Direction());
            const auto a = offset + first * direction, b = offset + last * direction;
            return std::abs(std::min(a, b) - hole.first) <= tolerance &&
                   std::abs(std::max(a, b) - hole.last) <= tolerance;
        });
        if (existing == result.end())
            result.push_back({cylinder, first, last, measureArea(face)});
        else
            existing->area += measureArea(face);
    }
    // A round slot end or a countersink is not evidence of a complete through hole.
    std::erase_if(result, [&](const RoundCut &cut) {
        const auto expected = 2 * std::numbers::pi * cut.cylinder.Radius() * thickness;
        return std::abs(cut.area - expected) > std::max(1.e-5, expected * 1.e-7);
    });
    return result;
}

std::optional<std::size_t> roundCutWall(const RoundCut &cut, const Transition &transition,
                                        double tolerance) {
    const auto &axis = cut.cylinder.Axis();
    const auto end = [&](double distance) {
        return gp_Vec(transition.start, axis.Location()) + gp_Vec(axis.Direction()) * distance;
    };
    for (std::size_t side = 0; side < transition.wallAlong.size(); ++side) {
        const auto &n = transition.radial[2 * side];
        if (!axis.Direction().IsParallel(gp_Dir(n), angularTolerance))
            continue;
        const double a = end(cut.first).Dot(n), b = end(cut.last).Dot(n);
        if (std::abs(std::min(a, b) - transition.radius) <= tolerance &&
            std::abs(std::max(a, b) - transition.radius - transition.thickness) <= tolerance)
            return side;
    }
    return {};
}

struct RadialWire {
    TopoDS_Edge arc;
    TopoDS_Edge chord;
    TopoDS_Face face;
};

RadialWire cutCap(const gp_Ax3 &frame, double radius, double centerU, double centerV,
                  double holeRadius, double developedRadius, double begin, double end,
                  double tolerance) {
    const Handle(Geom_Surface) surface = new Geom_CylindricalSurface(frame, radius);
    // Circle on the developed sheet -> ellipse in cylinder coordinates (radians, axial mm).
    const Handle(Geom2d_Ellipse) ellipse =
        new Geom2d_Ellipse(gp_Ax22d(gp_Pnt2d(centerU, centerV), gp_Dir2d(0., 1.), gp_Dir2d(1., 0.)),
                           holeRadius, holeRadius / developedRadius);
    auto arc = BRepBuilderAPI_MakeEdge(ellipse, surface, begin, end).Edge();
    const auto first = ellipse->Value(begin), last = ellipse->Value(end);
    const auto segment = GCE2d_MakeSegment(gp_Pnt2d(0., last.Y()), gp_Pnt2d(0., first.Y())).Value();
    auto chord = BRepBuilderAPI_MakeEdge(segment, surface).Edge();
    require(BRepLib::BuildCurve3d(arc, tolerance / 10) &&
                BRepLib::BuildCurve3d(chord, tolerance / 10),
            "Не удалось построить контур отверстия на новом радиусе.");
    BRepBuilderAPI_MakeWire wire(arc, chord);
    require(wire.IsDone(), "Контур отверстия не замкнулся на касательной сгиба.");
    BRepBuilderAPI_MakeFace face(surface, wire.Wire(), true);
    require(face.IsDone(), "Не удалось построить границу отверстия на гибе.");
    return {arc, chord, face.Face()};
}

TopoDS_Shape makeRadialCutter(const RoundCut &cut, const Transition &transition, std::size_t wall,
                              double lead, double developedRadius, double tolerance) {
    const auto center = transition.start.Translated(transition.shift);
    const auto &radial = transition.radial[2 * wall];
    auto alongAxis = transition.length.Normalized();
    if (radial.Crossed(transition.radial[1]).Dot(alongAxis) < 0.)
        alongAxis.Reverse();
    const gp_Ax3 frame(center, gp_Dir(alongAxis), gp_Dir(radial));
    const auto centerV = gp_Vec(center, cut.cylinder.Location()).Dot(alongAxis);
    const auto holeRadius = cut.cylinder.Radius();
    const double begin = std::asin(lead / holeRadius);
    const double end = std::numbers::pi - begin;
    const auto inset = std::min(.01, transition.newRadius / 4.);
    const auto inner = cutCap(frame, transition.newRadius - inset, -lead / developedRadius, centerV,
                              holeRadius, developedRadius, begin, end, tolerance);
    const auto outer =
        cutCap(frame, transition.newRadius + transition.thickness + inset, -lead / developedRadius,
               centerV, holeRadius, developedRadius, begin, end, tolerance);
    BRepBuilderAPI_Sewing sewing(tolerance);
    sewing.Add(inner.face);
    sewing.Add(outer.face);
    sewing.Add(BRepFill::Face(inner.arc, outer.arc));
    sewing.Add(BRepFill::Face(inner.chord, outer.chord));
    sewing.Perform();
    TopTools_IndexedMapOfShape shells;
    TopExp::MapShapes(sewing.SewedShape(), TopAbs_SHELL, shells);
    require(shells.Extent() == 1 && sewing.NbFreeEdges() == 0,
            "Не удалось замкнуть объём отверстия на гибе.");
    auto solid = BRepBuilderAPI_MakeSolid(TopoDS::Shell(shells(1))).Solid();
    require(BRepLib::OrientClosedSolid(solid) && BRepCheck_Analyzer(solid).IsValid(),
            "Не удалось подтвердить объём отверстия на гибе.");
    return solid;
}

std::pair<TopoDS_Shape, TopoDS_Shape>
cutOpenings(TopoDS_Shape oldPattern, TopoDS_Shape newPattern, const Transition &transition,
            const std::vector<RoundCut> &roundCuts, std::vector<double> &crossedRadii,
            const core::UnfoldSettings &settings, double tolerance, std::stop_token stop) {
    const auto bounds = shapeBounds(oldPattern);
    for (const auto &cut : roundCuts) {
        checkStopped(stop);
        const auto &axis = cut.cylinder.Axis();
        const auto extension = transition.shift.Magnitude() + transition.thickness;
        const auto first =
            axis.Location().Translated(gp_Vec(axis.Direction()) * (cut.first - extension));
        const auto cutter =
            BRepPrimAPI_MakeCylinder(gp_Ax2(first, axis.Direction()), cut.cylinder.Radius(),
                                     cut.last - cut.first + 2 * extension)
                .Shape();
        if (bounds.IsOut(shapeBounds(cutter)))
            continue;
        const auto overlap = boolean<BRepAlgoAPI_Common>(oldPattern, cutter, tolerance, stop);
        if (measureVolume(overlap) <= 1.e-5)
            continue;
        const auto wall = roundCutWall(cut, transition, tolerance);
        require(wall.has_value(), "Не удалось привязать затронутое отверстие к одной полке.");
        oldPattern = boolean<BRepAlgoAPI_Cut>(oldPattern, cutter, tolerance, stop);
        const auto center = transition.start.Translated(transition.shift);
        const auto &along = transition.wallAlong[*wall];
        const auto lead = gp_Vec(center, axis.Location()).Dot(along);
        const auto holeRadius = cut.cylinder.Radius();
        if (lead >= holeRadius - tolerance) {
            newPattern = boolean<BRepAlgoAPI_Cut>(newPattern, cutter, tolerance, stop);
            continue;
        }
        const auto factor = core::unfoldK(settings, transition.newRadius, transition.thickness);
        require(factor.has_value(), "Для переноса отверстия нужен подтверждённый припуск сгиба.");
        const double developedRadius = transition.newRadius + *factor * transition.thickness;
        const auto sweep = transition.radial.front().Angle(transition.radial.back());
        require(lead > tolerance && holeRadius - lead < sweep * developedRadius - tolerance,
                "Отверстие не помещается на одной полке и соседнем сгибе.");
        const auto plane = BRepBuilderAPI_MakeFace(gp_Pln(center, gp_Dir(along))).Face();
        const auto half = BRepPrimAPI_MakeHalfSpace(plane, center.Translated(along)).Solid();
        const auto planar = boolean<BRepAlgoAPI_Common>(cutter, half, tolerance, stop);
        newPattern = boolean<BRepAlgoAPI_Cut>(newPattern, planar, tolerance, stop);
        const auto radial =
            makeRadialCutter(cut, transition, *wall, lead, developedRadius, tolerance);
        newPattern = boolean<BRepAlgoAPI_Cut>(newPattern, radial, tolerance, stop);
        crossedRadii.push_back(holeRadius);
    }
    return {oldPattern, newPattern};
}

struct Replacement {
    TopoDS_Shape oldPattern;
    TopoDS_Shape newPattern;
    TopoDS_Shape originalHere;
    Bnd_Box bounds;
    struct MaterialVolume {
        TopoDS_Shape shape;
        Bnd_Box bounds;
    };
    struct MaterialChange {
        MaterialVolume removed;
        MaterialVolume added;
    };
    std::optional<MaterialChange> material;
    struct MaterialProof {
        gp_Trsf toBendFrame;
        double budget;
    };
    MaterialProof proof;
    bool usedLocalSource;
};

struct GroupEdit {
    std::size_t bendIndex;
    Replacement::MaterialVolume displaced;
    Replacement::MaterialVolume replacement;
    double volumeBudget;
};

struct GroupStockOverlap {
    std::size_t bendIndex;
};

Replacement::MaterialVolume verifiedMaterial(TopoDS_Shape shape) {
    if (shape.IsNull())
        return {};
    require(BRepCheck_Analyzer(shape).IsValid(),
            "Не удалось подтвердить геометрию в зоне изменения радиуса.");
    auto bounds = shapeBounds(shape);
    return {std::move(shape), std::move(bounds)};
}

TopoDS_Shape localSourceSection(const TopoDS_Shape &source, const TopoDS_Shape &oldPattern,
                                Bnd_Box bounds, double thickness, double tolerance,
                                std::stop_token stop) {
    // Clip the real source, including its openings. Intersect each separate solid
    // rather than repeating the failed intersection with the entire assembly.
    bounds.Enlarge(thickness / 2.);
    const auto window = BRepPrimAPI_MakeBox(bounds.CornerMin(), bounds.CornerMax()).Shape();
    const auto slice = boolean<BRepAlgoAPI_Common>(source, window, tolerance, stop);
    TopoDS_Shape section;
    for (TopExp_Explorer it(slice, TopAbs_SOLID); it.More(); it.Next()) {
        auto part = boolean<BRepAlgoAPI_Common>(it.Current(), oldPattern, tolerance, stop);
        if (TopExp_Explorer(part, TopAbs_SOLID).More())
            section = section.IsNull() ? std::move(part)
                                       : boolean<BRepAlgoAPI_Fuse>(section, part, tolerance, stop);
    }
    return section;
}

Replacement prepareReplacement(const TopoDS_Shape &source, const Transition &transition,
                               const std::vector<RoundCut> &roundCuts,
                               std::vector<double> &crossedRadii,
                               const core::UnfoldSettings &settings, double tolerance,
                               std::stop_token stop, bool allowLocalProof) {
    auto oldPattern = makeTemplate(transition, false);
    auto newPattern = makeTemplate(transition, true);
    Bnd_Box bounds = shapeBounds(oldPattern);
    bounds.Add(shapeBounds(newPattern));

    const auto &[oldInside, newInside] = cutOpenings(oldPattern, newPattern, transition, roundCuts,
                                                     crossedRadii, settings, tolerance, stop);
    const auto budget = std::max(1.e-5, measureVolume(oldInside) * 1.e-8);
    // Compare both directed differences; equal net volume could hide a shifted opening.
    auto originalHere = boolean<BRepAlgoAPI_Common>(source, oldPattern, tolerance, stop);
    const bool useLocalSource =
        allowLocalProof && !TopExp_Explorer(originalHere, TopAbs_SOLID).More();
    if (useLocalSource) {
        originalHere =
            localSourceSection(source, oldPattern, bounds, transition.thickness, tolerance, stop);
    }
    require(TopExp_Explorer(originalHere, TopAbs_SOLID).More(),
            "Не удалось выделить исходную зону гиба для проверки геометрии.");
    const bool matchesOriginal = sameVolumeWithin(oldInside, originalHere, tolerance, budget, stop);
    checkStopped(stop);
    require(matchesOriginal, "Не удалось подтвердить сохранность исходного контура в зоне гиба.");
    const auto newSpace = boolean<BRepAlgoAPI_Cut>(newPattern, oldPattern, tolerance, stop);
    const auto overlap = boolean<BRepAlgoAPI_Common>(newSpace, source, tolerance, stop);
    require(measureVolume(overlap) <= budget,
            "Новый радиус пересекает соседнюю полку или участок детали.");

    const auto center = transition.start.Translated(.5 * transition.length);
    gp_Trsf toBendFrame;
    toBendFrame.SetDisplacement(
        gp_Ax3(center, gp_Dir(transition.length), gp_Dir(transition.radial.front())), gp_Ax3{});
    return {std::move(oldPattern), newInside,     std::move(originalHere), std::move(bounds), {},
            {toBendFrame, budget}, useLocalSource};
}

TopoDS_Shape materialSolids(const TopoDS_Shape &shape) {
    TopTools_IndexedMapOfShape solids;
    TopExp::MapShapes(shape, TopAbs_SOLID, solids);
    if (solids.IsEmpty())
        return {};
    if (solids.Extent() == 1)
        return solids(1);
    TopoDS_Compound compound;
    const BRep_Builder builder;
    builder.MakeCompound(compound);
    for (int i = 1; i <= solids.Extent(); ++i)
        builder.Add(compound, solids(i));
    return compound;
}

Replacement::MaterialChange materialChange(const Replacement &replacement,
                                           const TopoDS_Shape &source, double tolerance,
                                           std::stop_token stop) {
    auto removed = materialSolids(boolean<BRepAlgoAPI_Cut>(
        replacement.originalHere, replacement.newPattern, tolerance, stop));
    const auto &additionBase = replacement.usedLocalSource ? replacement.originalHere : source;
    auto added = materialSolids(
        boolean<BRepAlgoAPI_Cut>(replacement.newPattern, additionBase, tolerance, stop));
    return {verifiedMaterial(std::move(removed)), verifiedMaterial(std::move(added))};
}

bool newTangentContact(const Transition &transition, const TopTools_IndexedMapOfShape &faces,
                       double tolerance, std::stop_token stop) try {
    const auto normal = [](const TopoDS_Face &face, const gp_Pln &plane) {
        const auto axis = plane.Axis().Direction();
        return face.Orientation() == TopAbs_REVERSED ? axis.Reversed() : axis;
    };
    for (std::size_t i = 0; i < transition.outsideWalls.size(); ++i) {
        const auto &support = transition.outsideWalls[i];
        const auto plane = BRepAdaptor_Surface(support).Plane();
        const auto outer = transition.start.Translated(transition.radial[2 * i] *
                                                       (transition.radius + transition.thickness));
        const auto moved = transition.start.Translated(
            transition.shift +
            transition.radial[2 * i] * (transition.newRadius + transition.thickness));
        const auto edge = [&](const gp_Pnt &start) {
            return BRepBuilderAPI_MakeEdge(start, start.Translated(transition.length)).Edge();
        };
        const auto next = edge(moved);
        auto nextBounds = shapeBounds(next);
        nextBounds.Enlarge(tolerance);
        for (int j = 1; j <= faces.Extent(); ++j) {
            checkStopped(stop);
            const auto face = TopoDS::Face(faces(j));
            const auto surface = BRepAdaptor_Surface(face);
            if (surface.GetType() != GeomAbs_Plane)
                continue;
            const auto other = surface.Plane();
            if (!normal(support, plane).IsOpposite(normal(face, other), angularTolerance) ||
                other.Distance(outer) > tolerance || nextBounds.IsOut(shapeBounds(face)))
                continue;
            const auto lengthOnFace = [&](const TopoDS_Edge &segment) -> std::optional<double> {
                const auto common = boolean<BRepAlgoAPI_Common>(segment, face, tolerance, stop);
                if (!BRepCheck_Analyzer(common).IsValid())
                    return {};
                GProp_GProps properties;
                BRepGProp::LinearProperties(common, properties, true);
                return std::abs(properties.Mass());
            };
            const auto length = lengthOnFace(next);
            if (length && *length > 20 * tolerance) {
                const auto former = lengthOnFace(edge(outer));
                if (former && *former <= tolerance)
                    return true;
            }
        }
    }
    return false;
} catch (const ImportError &error) {
    if (error.code == ImportErrorCode::Cancelled)
        throw;
    return false;
} catch (const Standard_Failure &) {
    return false;
}

void validateLocalMaterial(const Replacement &replacement, const TopoDS_Shape &source,
                           const Transition &transition, const TopTools_IndexedMapOfShape &faces,
                           double tolerance, std::stop_token stop) {
    const auto &[removed, added] = *replacement.material;
    if (!removed.shape.IsNull()) {
        const auto intersection =
            boolean<BRepAlgoAPI_Common>(source, removed.shape, tolerance, stop);
        const bool present = TopExp_Explorer(intersection, TopAbs_SOLID).More() &&
                             sameVolumeWithin(removed.shape, intersection, tolerance,
                                              replacement.proof.budget, stop);
        checkStopped(stop);
        if (!present) {
            // Diagnose a new contact on the original BRep after the strict stock check fails.
            const bool contact = newTangentContact(transition, faces, tolerance, stop);
            checkStopped(stop);
            throw ImportError{
                contact ? ImportErrorCode::BendRadiusAxialReliefAvailable
                        : ImportErrorCode::InvalidGeometry,
                contact ? "При новом радиусе гиб касается соседней полки у торца. Нужен зазор."
                        : "Не удалось подтвердить материал для удаления в зоне гиба.",
                {}};
        }
    }
    if (!added.shape.IsNull()) {
        const auto intersection = boolean<BRepAlgoAPI_Common>(source, added.shape, tolerance, stop);
        require(!TopExp_Explorer(intersection, TopAbs_SOLID).More(),
                "Новый радиус пересекает соседнюю полку или участок детали.");
    }
}

void validateMaterialResult(const Replacement &replacement, const TopoDS_Shape &source,
                            const TopoDS_Shape &result, double tolerance, std::stop_token stop) {
    const auto &local = replacement.proof;
    const auto &material = *replacement.material;
    // Work in the same rigid frame for the original, the result and both planned changes.
    // Recheck the whole body, including material beyond the local clipping window.
    const auto inFrame = [&](const TopoDS_Shape &shape) {
        return BRepBuilderAPI_Transform(shape, local.toBendFrame, true).Shape();
    };
    checkStopped(stop);
    const auto before = inFrame(source);
    const auto after = inFrame(result);
    const auto matches = [&](const TopoDS_Shape &a, const TopoDS_Shape &b,
                             const TopoDS_Shape &expected) {
        const auto actual = boolean<BRepAlgoAPI_Cut>(a, b, tolerance, stop);
        if (expected.IsNull())
            return !TopExp_Explorer(actual, TopAbs_SOLID).More() &&
                   BRepCheck_Analyzer(actual).IsValid();
        return TopExp_Explorer(actual, TopAbs_SOLID).More() &&
               sameVolumeWithin(actual, inFrame(expected), tolerance, local.budget, stop);
    };
    const bool confirmed = matches(before, after, material.removed.shape) &&
                           matches(after, before, material.added.shape);
    checkStopped(stop);
    require(confirmed, "Не удалось подтвердить сохранность материала вне зоны гиба.");
}

void checkReplacementPair(Replacement &next, Replacement &previous, const TopoDS_Shape &source,
                          double tolerance, std::stop_token stop) {
    if (next.bounds.IsOut(previous.bounds))
        return;
    require(!next.usedLocalSource && !previous.usedLocalSource,
            "Не удалось подтвердить локальную зону рядом с другим изменяемым гибом.");
    for (auto *replacement : {&next, &previous})
        if (!replacement->material)
            replacement->material = materialChange(*replacement, source, tolerance, stop);
    const auto &first = *next.material;
    const auto &second = *previous.material;
    const auto overlaps = [&](const Replacement::MaterialVolume &a,
                              const Replacement::MaterialVolume &b) {
        return !a.shape.IsNull() && !b.shape.IsNull() && !a.bounds.IsOut(b.bounds) &&
               TopExp_Explorer(boolean<BRepAlgoAPI_Common>(a.shape, b.shape, tolerance, stop),
                               TopAbs_SOLID)
                   .More();
    };
    // Both bends may remove the same stock. New material still needs unoccupied space.
    require(!overlaps(first.removed, second.added) && !overlaps(second.removed, first.added),
            "Новый радиус конфликтует с подрезкой соседнего гиба.");
    require(!overlaps(first.added, second.added),
            "Зоны новой геометрии соседних гибов пересекаются.");
}

GroupEdit materialPlan(std::size_t index, TrimmedRadiusResult &edit) {
    return {index, verifiedMaterial(std::move(edit.displacedStock)),
            verifiedMaterial(std::move(edit.replacement)), edit.volumeBudgetMm3};
}

std::variant<TopoDS_Shape, GroupStockOverlap> assembleGroup(const TopoDS_Shape &source,
                                                            std::span<const GroupEdit> edits,
                                                            double tolerance,
                                                            std::stop_token stop) {
    // Evaluate every insert against the same stock after all old sectors have been removed.
    // Cuts can share original material. Inserts may meet, but cannot occupy the same volume.
    auto retained = source;
    double budget = 0.;
    for (const auto &edit : edits) {
        checkStopped(stop);
        budget += edit.volumeBudget;
        if (!edit.displaced.shape.IsNull())
            retained = boolean<BRepAlgoAPI_Cut>(retained, edit.displaced.shape, tolerance, stop);
    }

    TopoDS_Compound expected;
    const BRep_Builder builder;
    builder.MakeCompound(expected);
    auto combined = retained;
    for (std::size_t i = 0; i < edits.size(); ++i) {
        checkStopped(stop);
        const auto &edit = edits[i];
        const auto &added = edit.replacement;
        if (added.shape.IsNull())
            continue;
        const auto overlap = boolean<BRepAlgoAPI_Common>(retained, added.shape, tolerance, stop);
        require(BRepCheck_Analyzer(overlap).IsValid(),
                "Не удалось проверить пересечение новой зоны с исходным материалом.");
        if (measureVolume(overlap) > edit.volumeBudget)
            return GroupStockOverlap{edit.bendIndex};
        for (const auto &other : edits.first(i)) {
            const auto &previous = other.replacement;
            if (previous.shape.IsNull() || added.bounds.IsOut(previous.bounds))
                continue;
            const auto common =
                boolean<BRepAlgoAPI_Common>(previous.shape, added.shape, tolerance, stop);
            if (!BRepCheck_Analyzer(common).IsValid() ||
                measureVolume(common) > std::min(edit.volumeBudget, other.volumeBudget)) {
                const auto bendNumber = std::to_string(other.bendIndex + 1);
                throw ImportError{ImportErrorCode::InvalidGeometry,
                                  "При выбранных радиусах новый сектор пересекает соседний гиб B" +
                                      std::string(other.bendIndex < 9 ? "0" : "") + bendNumber +
                                      ".",
                                  {},
                                  edit.bendIndex};
            }
        }
        builder.Add(expected, added.shape);
        combined = boolean<BRepAlgoAPI_Fuse>(combined, added.shape, tolerance, stop);
    }

    ShapeUpgrade_UnifySameDomain unify(combined, true, true, false);
    unify.SetSafeInputMode(true);
    unify.SetLinearTolerance(tolerance);
    checkStopped(stop);
    unify.Build();
    auto solid = singleSolid(unify.Shape());
    const auto lost = boolean<BRepAlgoAPI_Cut>(retained, solid, tolerance, stop);
    const auto added = boolean<BRepAlgoAPI_Cut>(solid, retained, tolerance, stop);
    const bool inserted = sameVolumeWithin(added, expected, tolerance, budget, stop);
    checkStopped(stop);
    require(BRepCheck_Analyzer(lost).IsValid() && measureVolume(lost) <= budget && inserted,
            "Не удалось подтвердить сохранность материала при общей правке радиусов.");

    // Individual cuts can share stock. Compare the removal with their actual union.
    TopoDS_Shape plannedRemoval;
    for (const auto &edit : edits) {
        checkStopped(stop);
        const auto &part = edit.displaced.shape;
        if (!part.IsNull())
            plannedRemoval = plannedRemoval.IsNull()
                                 ? part
                                 : boolean<BRepAlgoAPI_Fuse>(plannedRemoval, part, tolerance, stop);
    }
    const auto removed = boolean<BRepAlgoAPI_Cut>(source, retained, tolerance, stop);
    const auto outside = boolean<BRepAlgoAPI_Cut>(retained, source, tolerance, stop);
    const bool matchesRemoval =
        plannedRemoval.IsNull()
            ? !TopExp_Explorer(removed, TopAbs_SOLID).More()
            : sameVolumeWithin(removed, plannedRemoval, tolerance, budget, stop);
    checkStopped(stop);
    require(BRepCheck_Analyzer(removed).IsValid() && BRepCheck_Analyzer(outside).IsValid() &&
                measureVolume(outside) <= budget && matchesRemoval,
            "Не удалось подтвердить сохранность материала за пределами общей правки.");
    return solid;
}

bool sameSupportPlane(const TopoDS_Face &first, const TopoDS_Face &second, double tolerance) {
    const auto plane = BRepAdaptor_Surface(first).Plane();
    const auto other = BRepAdaptor_Surface(second).Plane();
    return plane.Axis().Direction().IsParallel(other.Axis().Direction(), angularTolerance) &&
           plane.Distance(other.Location()) <= tolerance;
}

bool matchesSupportPlanes(const RecognizedBend &actual, double radius, double tolerance,
                          const Transition &expected,
                          const TopTools_IndexedMapOfShape &variantFaces) {
    try {
        const auto candidate = describe(actual, radius, variantFaces, tolerance);
        const auto &oldWalls = expected.outsideWalls;
        const auto &newWalls = candidate.outsideWalls;
        return (sameSupportPlane(oldWalls[0], newWalls[0], tolerance) &&
                sameSupportPlane(oldWalls[1], newWalls[1], tolerance)) ||
               (sameSupportPlane(oldWalls[0], newWalls[1], tolerance) &&
                sameSupportPlane(oldWalls[1], newWalls[0], tolerance));
    } catch (const ImportError &) {
        return false;
    } catch (const Standard_Failure &) {
        return false;
    }
}

bool matchesRadiusBend(const RecognizedBend &actual, const RecognizedBend &original, double radius,
                       const gp_Vec &shift, double tolerance, const Transition *expected = nullptr,
                       const TopTools_IndexedMapOfShape *variantFaces = nullptr,
                       const std::array<double, 2> *insets = nullptr) {
    if (!(std::abs(actual.innerRadiusMm - radius) <= tolerance &&
          std::abs(actual.thicknessMm - original.thicknessMm) <= tolerance &&
          std::abs(actual.angleRadians - original.angleRadians) <= angularTolerance))
        return false;
    auto start = point(original.axisStart).Translated(shift);
    auto end = point(original.axisEnd).Translated(shift);
    if (insets) {
        const auto [first, last] = *insets;
        const gp_Vec direction(start, end);
        const auto length = direction.Magnitude();
        if (!std::isfinite(first) || !std::isfinite(last) || first < 0. || last < 0. ||
            length - first - last <= tolerance)
            return false;
        const auto unit = direction / length;
        start.Translate(unit * first);
        end.Translate(-unit * last);
    }
    const auto a = point(actual.axisStart), b = point(actual.axisEnd);
    if ((a.Distance(start) <= tolerance && b.Distance(end) <= tolerance) ||
        (a.Distance(end) <= tolerance && b.Distance(start) <= tolerance))
        return !insets ||
               (expected && variantFaces &&
                matchesSupportPlanes(actual, radius, tolerance, *expected, *variantFaces));
    if (insets)
        return false;
    if (!original.trimmedEnds || !actual.trimmedEnds ||
        std::abs(radius - original.innerRadiusMm) <= tolerance)
        return false;
    const auto direction = gp_Vec(start, end);
    const auto actualDirection = gp_Vec(a, b);
    if (direction.Magnitude() <= tolerance || actualDirection.Magnitude() <= tolerance)
        return false;
    const gp_Lin axis(start, gp_Dir(direction));
    if (axis.Distance(a) > tolerance || axis.Distance(b) > tolerance ||
        !axis.Direction().IsParallel(gp_Dir(actualDirection), angularTolerance))
        return false;
    // A cap can move with the radius, but a neighboring collinear zone sharing an
    // endpoint must never bind in its place. The overlapping spans contain both midpoints.
    const auto unit = gp_Vec(axis.Direction());
    const double length = direction.Magnitude();
    const auto first = gp_Vec(start, a).Dot(unit), last = gp_Vec(start, b).Dot(unit);
    const auto [low, high] = std::minmax(first, last);
    const auto midpoint = (low + high) / 2.;
    if (low >= length / 2. || high <= length / 2. || midpoint <= 0. || midpoint >= length)
        return false;
    if (!expected || !variantFaces) {
        const auto atFixedCap = [&](const gp_Pnt &endpoint) {
            return endpoint.Distance(start) <= tolerance || endpoint.Distance(end) <= tolerance;
        };
        return atFixedCap(a) || atFixedCap(b);
    }

    // Double reliefs can move both axial ends. Confirm the two real outer wall planes,
    // so collinear spans on different wall pairs cannot bind.
    return matchesSupportPlanes(actual, radius, tolerance, *expected, *variantFaces);
}

void validateBends(const Document &result, const FlatPattern &flat,
                   const std::vector<RecognizedBend> &original, const std::vector<gp_Vec> &shifts,
                   const std::vector<std::optional<double>> &radii, double tolerance) {
    const auto &metadata = result.metadata();
    const auto &bindings = metadata.radiusSourceBends;
    const auto *restored = OcctFlatPatternAccess::restoredDrawingBend(flat);
    require(bindings.size() == metadata.bendAnalysis.bends.size() &&
                bindings.size() + (restored != nullptr) == original.size() &&
                flat.info().bends.size() == original.size(),
            "После перестроения изменилось число подтверждённых сгибов.");
    std::vector<bool> matched(original.size());
    for (const auto index : bindings) {
        require(index && *index < matched.size() && !matched[*index],
                "Не удалось подтвердить новый радиус и прежнее положение полок.");
        matched[*index] = true;
    }
    if (restored) {
        const auto index =
            static_cast<std::size_t>(std::ranges::find(matched, false) - matched.begin());
        const auto &bend = original[index];
        require(matchesRadiusBend(*restored, bend, radii[index].value_or(bend.innerRadiusMm),
                                  shifts[index], tolerance),
                "Не удалось подтвердить радиус гиба, восстановленного на развёртке.");
    }
}

FlatPatternPtr checkedFlat(DocumentPtr document, FlatPatternRequest request, std::stop_token stop,
                           FlatPatternPtr flat = {}) {
    request.allowCrossBendCutouts = false;
    if (!flat || !OcctFlatPatternAccess::matchesRequest(*flat, *document, request)) {
        auto result = FlatPatternBuilder{}.build(std::move(document), request, stop);
        checkStopped(stop);
        if (const auto *error = std::get_if<FlatPatternError>(&result))
            throw ImportError{ImportErrorCode::InvalidGeometry, error->detail, {}};
        flat = std::get<FlatPatternPtr>(std::move(result));
    }
    checkStopped(stop);
    require(flat && flat->info().cutProfile && !flat->info().cutProfile->loops.empty(),
            "Не удалось подтвердить контур резки развёртки.");
    return flat;
}

void validateFlatContours(const FlatPattern &before, const FlatPattern &after, double tolerance) {
    require(std::abs(after.info().thicknessMm - before.info().thicknessMm) <= tolerance,
            "После перестроения не подтверждена прежняя толщина листа.");
    const auto &oldCuts = *before.info().cutProfile;
    const auto &newCuts = *after.info().cutProfile;
    require(newCuts.loops.size() == oldCuts.loops.size() &&
                newCuts.blindOpenings == oldCuts.blindOpenings,
            "После перестроения изменилось число подтверждённых вырезов.");
}

BendRadiusVariant buildRelievedVariant(const CadDocument &source, DocumentPtr document,
                                       const std::vector<std::optional<double>> &radii,
                                       FlatPatternRequest request, FlatPatternPtr former,
                                       const BendRadiusAxialRelief &relief, double tolerance,
                                       std::stop_token stop) {
    const auto &metadata = source.metadata();
    const auto &bends = metadata.bendAnalysis.bends;
    const auto &sourceShape = OcctDocumentAccess::shape(source);
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(sourceShape, TopAbs_FACE, faces);
    std::vector<Transition> transitions;
    transitions.reserve(bends.size());
    for (std::size_t i = 0; i < bends.size(); ++i) {
        checkStopped(stop);
        transitions.push_back(
            describe(bends[i], radii[i].value_or(bends[i].innerRadiusMm), faces, tolerance));
    }
    auto plan = planBendRelief(source, *former, transitions, relief.clearanceMm, relief.supportMm,
                               tolerance, stop);
    checkStopped(stop);
    if (auto *error = std::get_if<ImportError>(&plan))
        throw std::move(*error);
    auto &verified = std::get<PlannedBendRelief>(plan);
    if (!relief.axialInsetsMm.empty()) {
        const auto matchesInset = [tolerance](const auto &expected, const auto &actual) {
            for (std::size_t end = 0; end < expected.size(); ++end)
                if (!std::isfinite(expected[end]) || expected[end] < 0. ||
                    std::abs(expected[end] - actual[end]) > tolerance)
                    return false;
            return true;
        };
        require(std::ranges::equal(relief.axialInsetsMm, verified.axialTrimsMm, matchesInset),
                "Рассчитанные подрезки отличаются от сохранённого варианта.");
    }
    const auto &frame = OcctFlatPatternAccess::layout(*former).walls.front().toFlat;
    const auto partBounds = [&](const TopoDS_Shape &shape) {
        return shapeBounds(BRepBuilderAPI_Transform(shape, frame, false).Shape());
    };
    const auto sourceBounds = partBounds(sourceShape);
    const auto revisedBounds = partBounds(verified.solid);
    require(sourceBounds.CornerMin().Distance(revisedBounds.CornerMin()) <= tolerance &&
                sourceBounds.CornerMax().Distance(revisedBounds.CornerMax()) <= tolerance,
            "Подрезка меняет наружные габариты в плоскостях основания детали.");
    auto bytes = writeStepSolid(verified.solid, stop);
    checkStopped(stop);
    require(!bytes.empty(), "Не удалось собрать новый снимок модели STEP.");
    auto applied = relief;
    if (applied.axialInsetsMm.empty())
        applied.axialInsetsMm = std::move(verified.axialTrimsMm);
    auto recipe = std::make_shared<const AppliedBendRadius>(AppliedBendRadius{
        std::move(document), radii, BendRadiusCutoutMode::PreserveContour, std::move(applied)});
    auto imported = StepImporter{}.readBendRadiusVariant(std::move(bytes), metadata.sourcePath,
                                                         stop, {}, std::move(recipe));
    if (auto *error = std::get_if<ImportError>(&imported))
        throw std::move(*error);
    auto cad = std::move(std::get<std::unique_ptr<const CadDocument>>(imported));
    const bool preserved = sameVolumeWithin(verified.solid, OcctDocumentAccess::shape(*cad),
                                            tolerance, verified.volumeBudgetMm3, stop);
    checkStopped(stop);
    require(preserved, "Не удалось подтвердить геометрию подрезок после записи STEP.");
    const auto &bindings = cad->metadata().radiusSourceBends;
    require(bindings.size() == bends.size() &&
                std::ranges::all_of(bindings, [](auto index) { return index.has_value(); }),
            "Не удалось подтвердить радиусы и торцы всех сгибов после записи STEP.");
    DocumentPtr variant(std::move(cad));
    auto flat = checkedFlat(variant, request, stop);
    require(flat->info().bends.size() == bends.size(),
            "После перестроения изменилось число подтверждённых сгибов.");
    validateFlatContours(*former, *flat, tolerance);
    return {std::move(variant), std::move(flat), std::move(former)};
}

bool matchesCircle(const FlatCutLoop &loop, const NominalCutCircle &circle, double tolerance,
                   std::stop_token stop) {
    const gp_Pnt2d center(circle.centre.x, circle.centre.y);
    const auto nearRadius = [&](double distance) {
        return std::abs(distance - circle.radiusMm) <= tolerance;
    };
    if (loop.radiusMm > 0)
        return center.Distance(gp_Pnt2d(loop.centre.x, loop.centre.y)) +
                   std::abs(loop.radiusMm - circle.radiusMm) <=
               tolerance;
    if (loop.vertices.size() < 2)
        return false;
    for (std::size_t i = 0; i < loop.vertices.size(); ++i) {
        if (stop.stop_requested())
            return false;
        const auto &a = loop.vertices[i];
        const auto &b = loop.vertices[(i + 1) % loop.vertices.size()];
        const gp_Pnt2d first(a.point.x, a.point.y), last(b.point.x, b.point.y);
        const gp_Vec2d chord(first, last);
        if (!nearRadius(center.Distance(first)) || !(chord.SquareMagnitude() > 0))
            return false;
        if (a.bulge == 0) {
            // Endpoints bound the farthest distance. Also check the point nearest the centre.
            const auto fraction =
                std::clamp(gp_Vec2d(first, center).Dot(chord) / chord.SquareMagnitude(), 0., 1.);
            if (!nearRadius(center.Distance(first.Translated(chord * fraction))))
                return false;
        } else {
            const auto height = (1 - a.bulge * a.bulge) / (4 * a.bulge);
            const auto arcCenter =
                first.Translated(chord * .5 + gp_Vec2d(-chord.Y(), chord.X()) * height);
            const auto radius =
                chord.Magnitude() * (1 + a.bulge * a.bulge) / (4 * std::abs(a.bulge));
            if (!(center.Distance(arcCenter) + std::abs(radius - circle.radiusMm) <= tolerance))
                return false;
        }
    }
    return true;
}
} // namespace

std::vector<std::optional<std::size_t>>
bindRadiusVariantBends(const application::AppliedBendRadius &recipe,
                       const application::DocumentMetadata &variant,
                       const TopTools_IndexedMapOfShape &variantFaces, std::stop_token stop) {
    const auto &actual = variant.bendAnalysis.bends;
    std::vector<std::optional<std::size_t>> bindings(actual.size());
    const auto *source = dynamic_cast<const CadDocument *>(recipe.source.get());
    if (!source || stop.stop_requested())
        return bindings;
    const auto &original = source->metadata().bendAnalysis.bends;
    const auto *relief = recipe.axialRelief ? &*recipe.axialRelief : nullptr;
    if (recipe.radii.size() != original.size() ||
        (relief && relief->axialInsetsMm.size() != original.size()))
        return bindings;
    const auto sourceTolerance = std::max(fitToleranceMm, source->metadata().maximumToleranceMm);
    const auto tolerance = std::max(sourceTolerance, variant.maximumToleranceMm);
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(OcctDocumentAccess::shape(*source), TopAbs_FACE, faces);
    std::vector<std::optional<gp_Vec>> shifts(original.size());
    std::vector<std::optional<Transition>> reliefTransitions(relief ? original.size() : 0);
    std::optional<std::pair<std::size_t, Transition>> trimmed;
    for (std::size_t i = 0; i < original.size() && !stop.stop_requested(); ++i) {
        const auto &bend = original[i];
        const auto target = recipe.radii[i].value_or(bend.innerRadiusMm);
        if (!relief && std::abs(target - bend.innerRadiusMm) <= sourceTolerance) {
            shifts[i] = gp_Vec{};
        } else {
            try {
                auto transition = describe(bend, target, faces, sourceTolerance);
                shifts[i] = transition.shift;
                if (relief)
                    reliefTransitions[i] = std::move(transition);
                else if (bend.trimmedEnds)
                    trimmed.emplace(i, std::move(transition));
            } catch (const ImportError &) {
                // A saved STEP can still be viewed when its recipe cannot be bound.
            } catch (const Standard_Failure &) {
                // Leave this zone unavailable for individual editing.
            }
        }
    }
    std::vector<std::size_t> uses(original.size());
    for (std::size_t j = 0; j < actual.size() && !stop.stop_requested(); ++j) {
        std::size_t matches = 0;
        for (std::size_t i = 0; i < original.size(); ++i) {
            const auto &bend = original[i];
            const auto target = recipe.radii[i].value_or(bend.innerRadiusMm);
            const auto *transition =
                relief ? (reliefTransitions[i] ? &*reliefTransitions[i] : nullptr)
                       : (trimmed && trimmed->first == i ? &trimmed->second : nullptr);
            const auto *insets = relief ? &relief->axialInsetsMm[i] : nullptr;
            if (shifts[i] && matchesRadiusBend(actual[j], bend, target, *shifts[i], tolerance,
                                               transition, &variantFaces, insets)) {
                bindings[j] = i;
                ++matches;
                ++uses[i];
            }
        }
        if (matches != 1)
            bindings[j].reset();
    }
    for (auto &index : bindings)
        if (index && uses[*index] != 1)
            index.reset();
    return bindings;
}

bool verifiedBendRadiusCircles(const application::FlatCutProfile &profile, double tolerance,
                               std::stop_token stop) {
    if (profile.nominalCircles.empty() || !std::isfinite(tolerance) || tolerance <= 0)
        return false;
    std::vector<bool> visited(profile.loops.size());
    for (const auto &circle : profile.nominalCircles) {
        if (stop.stop_requested() || !(circle.radiusMm > 0) || circle.loopIndex == 0 ||
            circle.loopIndex >= profile.loops.size() || visited[circle.loopIndex] ||
            !matchesCircle(profile.loops[circle.loopIndex], circle, tolerance, stop))
            return false;
        visited[circle.loopIndex] = true;
    }
    return true;
}

application::BendRadiusResult
BendRadiusBuilder::build(DocumentPtr document, const std::vector<std::optional<double>> &radii,
                         FlatPatternRequest request, std::stop_token stop,
                         FlatPatternPtr preparedSource, bool allowCornerRelief) const {
    return buildVariant(std::move(document), radii, request, stop, std::move(preparedSource),
                        allowCornerRelief, nullptr);
}

application::BendRadiusResult BendRadiusBuilder::buildWithAxialRelief(
    DocumentPtr document, const std::vector<std::optional<double>> &radii,
    FlatPatternRequest request, const BendRadiusAxialRelief &relief, std::stop_token stop,
    FlatPatternPtr preparedSource) const {
    return buildVariant(std::move(document), radii, request, stop, std::move(preparedSource), false,
                        &relief);
}

application::BendRadiusResult BendRadiusBuilder::buildVariant(
    DocumentPtr document, const std::vector<std::optional<double>> &radii,
    FlatPatternRequest request, std::stop_token stop, FlatPatternPtr preparedSource,
    bool allowCornerRelief, const BendRadiusAxialRelief *relief) const {
    std::optional<std::size_t> diagnosticBend;
    bool canPlanRelief = false;
    try {
        checkStopped(stop);
        const auto *cad = dynamic_cast<const CadDocument *>(document.get());
        require(cad && !OcctDocumentAccess::isRouteState(*cad) && !cad->metadata().sheetProfile,
                "Для этой команды требуется импортированная листовая модель STEP.");
        const auto &metadata = cad->metadata();
        require(!metadata.appliedBendRadius,
                "Следующие радиусы рассчитываются от исходной модели STEP.");
        const auto &bends = metadata.bendAnalysis.bends;
        require(!bends.empty() && radii.size() == bends.size(),
                "Список радиусов не соответствует распознанным гибам детали.");
        require(metadata.maximumToleranceMm <= maximumSourceToleranceMm,
                "Точность исходной модели недостаточна для перестроения сгибов.");
        const double tolerance = std::max(fitToleranceMm, metadata.maximumToleranceMm);
        const bool restoreOriginal = std::ranges::none_of(radii, &std::optional<double>::has_value);
        std::vector<std::size_t> changedBends;
        bool hasTrimmedBend = false;
        for (std::size_t i = 0; i < bends.size(); ++i) {
            if (!radii[i])
                continue;
            diagnosticBend = i;
            const auto radius = *radii[i];
            require(std::isfinite(radius) && radius >= minimumRadiusMm && radius <= maximumRadiusMm,
                    "Задайте допустимый положительный внутренний радиус.");
            if (std::abs(radius - bends[i].innerRadiusMm) <= tolerance)
                continue;
            hasTrimmedBend |= bends[i].trimmedEnds;
            changedBends.push_back(i);
        }
        diagnosticBend.reset();
        require(restoreOriginal || !changedBends.empty(),
                "Радиусы исходной детали уже имеют заданные значения.");
        auto former = checkedFlat(document, request, stop, std::move(preparedSource));
        require(former->info().bends.size() == bends.size(),
                "Изменение радиуса доступно при полном распознавании исходных сгибов.");
        canPlanRelief =
            !changedBends.empty() && std::ranges::none_of(bends, &RecognizedBend::trimmedEnds) &&
            std::ranges::all_of(changedBends,
                                [&](auto i) { return *radii[i] > bends[i].innerRadiusMm; });
        if (relief) {
            require(canPlanRelief, "Эта подрезка доступна при увеличении радиуса прямых сгибов.");
            return buildRelievedVariant(*cad, document, radii, request, std::move(former), *relief,
                                        tolerance, stop);
        }
        if (restoreOriginal)
            return BendRadiusVariant{std::move(document), std::move(former)};

        const auto &source = OcctDocumentAccess::shape(*cad);

        const bool combine = hasTrimmedBend && changedBends.size() > 1;
        std::optional<TrimmedRadiusResult> trimmedResult;
        std::optional<BendRadiusCornerChange> groupCorner;
        std::optional<gp_Trsf> groupFrame;
        std::vector<Replacement> replacements;
        std::vector<GroupEdit> grouped;
        std::vector<double> crossedRadii;
        std::vector<gp_Vec> shifts(bends.size());
        TopTools_IndexedMapOfShape faces;
        std::vector<RoundCut> cuts;
        if (std::ranges::any_of(changedBends, [&](auto i) { return !bends[i].trimmedEnds; })) {
            TopExp::MapShapes(source, TopAbs_FACE, faces);
            cuts = findRoundCuts(*cad, faces, former->info().thicknessMm, tolerance, stop);
        }
        if (combine)
            grouped.reserve(changedBends.size());
        else
            replacements.reserve(changedBends.size());
        for (const auto i : changedBends) {
            diagnosticBend = i;
            if (bends[i].trimmedEnds) {
                const auto &candidates = former->info().trimmedRadiusBends;
                require(std::ranges::find(candidates, i) != candidates.end(),
                        "Не удалось подтвердить торцы подрезанного сгиба для правки.");
                const auto &layout = OcctFlatPatternAccess::layout(*former);
                auto result = rebuildTrimmedRadius(source, layout, bends, i, *radii[i], tolerance,
                                                   stop, allowCornerRelief, combine);
                if (auto *error = std::get_if<ImportError>(&result))
                    throw std::move(*error);
                auto &edit = std::get<TrimmedRadiusResult>(result);
                shifts[i] = edit.axisShift;
                if (combine) {
                    if (!groupFrame)
                        groupFrame = edit.toBendFrame;
                    grouped.push_back(materialPlan(i, edit));
                } else {
                    trimmedResult = std::move(edit);
                }
                continue;
            }
            const auto transition = describe(bends[i], *radii[i], faces, tolerance);
            shifts[i] = transition.shift;
            auto next = prepareReplacement(source, transition, cuts, crossedRadii, request.settings,
                                           tolerance, stop, !combine);
            if (combine) {
                auto material = materialChange(next, source, tolerance, stop);
                const auto budget = std::max(1.e-5, measureVolume(next.originalHere) * 1.e-8);
                grouped.push_back(
                    {i, std::move(material.removed), std::move(material.added), budget});
                continue;
            }
            if (next.usedLocalSource) {
                next.material = materialChange(next, source, tolerance, stop);
                validateLocalMaterial(next, source, transition, faces, tolerance, stop);
            }
            for (auto &previous : replacements)
                checkReplacementPair(next, previous, source, tolerance, stop);
            replacements.push_back(std::move(next));
        }
        const auto local = std::ranges::find(replacements, true, &Replacement::usedLocalSource);
        const bool proveEveryEdit = replacements.size() > 1 && local != replacements.end();
        if (proveEveryEdit) {
            // Validate every material change in a group that relied on a local source.
            // Keep each footprint separate so no later edit can undo a proved change.
            for (std::size_t i = 0; i < replacements.size(); ++i) {
                checkStopped(stop);
                diagnosticBend = changedBends[i];
                auto &edit = replacements[i];
                const auto previous = std::span(replacements).first(i);
                require(std::ranges::all_of(
                            previous,
                            [&](const auto &other) { return edit.bounds.IsOut(other.bounds); }),
                        "Не удалось отдельно подтвердить пересекающиеся зоны гибов.");
                if (!edit.material)
                    edit.material = materialChange(edit, source, tolerance, stop);
            }
        }
        auto changed = source;
        for (std::size_t i = 0; i < replacements.size(); ++i) {
            diagnosticBend = changedBends[i];
            const auto &replacement = replacements[i];
            if (replacement.material) {
                // Shared template material must not undo changes made to a nearby bend.
                const auto &[removed, added] = *replacement.material;
                const auto before = changed;
                if (!removed.shape.IsNull())
                    changed = boolean<BRepAlgoAPI_Cut>(changed, removed.shape, tolerance, stop);
                if (!added.shape.IsNull())
                    changed = boolean<BRepAlgoAPI_Fuse>(changed, added.shape, tolerance, stop);
                if (proveEveryEdit)
                    validateMaterialResult(replacement, before, changed, tolerance, stop);
                continue;
            }
            auto outside =
                boolean<BRepAlgoAPI_Cut>(changed, replacement.oldPattern, tolerance, stop);
            changed = boolean<BRepAlgoAPI_Fuse>(outside, replacement.newPattern, tolerance, stop);
        }
        if (changedBends.size() != 1)
            diagnosticBend.reset();
        const auto inGroupFrame = [&](const TopoDS_Shape &shape) {
            return groupFrame ? BRepBuilderAPI_Transform(shape, *groupFrame, true).Shape() : shape;
        };
        const auto makeGroupedSolid = [&] {
            constexpr auto interference =
                "Новый радиус пересекает соседнюю полку или участок детали.";
            auto assembled = assembleGroup(source, grouped, tolerance, stop);
            if (const auto *overlap = std::get_if<GroupStockOverlap>(&assembled);
                overlap && allowCornerRelief && bends[overlap->bendIndex].trimmedEnds) {
                const auto index = overlap->bendIndex;
                diagnosticBend = index;
                const auto &layout = OcctFlatPatternAccess::layout(*former);
                auto result = rebuildTrimmedRadius(source, layout, bends, index, *radii[index],
                                                   tolerance, stop, true);
                if (auto *error = std::get_if<ImportError>(&result))
                    throw std::move(*error);
                auto &revised = std::get<TrimmedRadiusResult>(result);
                const auto &corner = revised.cornerChange;
                // This verified corner treatment measures the gap to a fixed neighbour.
                require(corner && std::ranges::find(changedBends, corner->adjacentBendIndex) ==
                                      changedBends.end(),
                        interference);
                auto corrected = materialPlan(index, revised);
                const auto cornerBounds = [&](const TopoDS_Shape &shape) {
                    if (shape.IsNull())
                        return Bnd_Box{};
                    return shapeBounds(
                        BRepBuilderAPI_Transform(shape, revised.toBendFrame, true).Shape());
                };
                auto footprint = cornerBounds(corrected.displaced.shape);
                footprint.Add(cornerBounds(corrected.replacement.shape));
                footprint.Enlarge(corner->clearanceMm + tolerance);
                for (auto &edit : grouped) {
                    checkStopped(stop);
                    if (edit.bendIndex == index)
                        edit = std::move(corrected);
                    else
                        require(footprint.IsOut(cornerBounds(edit.displaced.shape)) &&
                                    footprint.IsOut(cornerBounds(edit.replacement.shape)),
                                interference);
                }
                assembled = assembleGroup(source, grouped, tolerance, stop);
                groupCorner = corner;
                diagnosticBend.reset();
            }
            if (const auto *overlap = std::get_if<GroupStockOverlap>(&assembled))
                throw ImportError{
                    ImportErrorCode::InvalidGeometry, interference, {}, overlap->bendIndex};
            return std::get<TopoDS_Shape>(std::move(assembled));
        };
        const auto solid = [&] {
            if (trimmedResult)
                return singleSolid(trimmedResult->solid);
            const auto unified = [&] {
                if (combine)
                    return makeGroupedSolid();
                ShapeUpgrade_UnifySameDomain unify(changed, true, true, false);
                unify.SetSafeInputMode(true);
                unify.SetLinearTolerance(tolerance);
                unify.Build();
                return singleSolid(unify.Shape());
            }();
            // Use the physical sheet axes. Rotating the input can move a world-box
            // extremum onto a bend without changing the model's exterior dimensions.
            const auto originalBounds = shapeBounds(inGroupFrame(source));
            const auto modifiedBounds = shapeBounds(inGroupFrame(unified));
            require(originalBounds.CornerMin().Distance(modifiedBounds.CornerMin()) <= tolerance &&
                        originalBounds.CornerMax().Distance(modifiedBounds.CornerMax()) <=
                            tolerance,
                    "Новый радиус изменяет наружные габариты детали.");
            if (replacements.size() == 1 && replacements.front().usedLocalSource)
                validateMaterialResult(replacements.front(), source, unified, tolerance, stop);
            return unified;
        }();

        auto bytes = writeStepSolid(solid, stop);
        checkStopped(stop);
        require(!bytes.empty(), "Не удалось собрать новый снимок модели STEP.");
        // Only original, complete round through-holes moved onto a bend by this edit
        // qualify for analytic circles. The re-import must still confirm their full contours.
        const auto mode = crossedRadii.empty() ? BendRadiusCutoutMode::PreserveContour
                                               : BendRadiusCutoutMode::NominalCircles;
        auto recipe =
            std::make_shared<const AppliedBendRadius>(AppliedBendRadius{document, radii, mode});
        auto imported = StepImporter{}.readBendRadiusVariant(std::move(bytes), metadata.sourcePath,
                                                             stop, {}, std::move(recipe));
        if (auto *error = std::get_if<ImportError>(&imported))
            throw std::move(*error);
        DocumentPtr variant(std::move(std::get<std::unique_ptr<const CadDocument>>(imported)));
        const auto &importedSolid =
            OcctDocumentAccess::shape(static_cast<const CadDocument &>(*variant));
        if (trimmedResult) {
            const bool preserved =
                verifyTrimmedRadius(*trimmedResult, importedSolid, tolerance, stop);
            checkStopped(stop);
            require(preserved, "Не удалось подтвердить геометрию подрезанного сгиба после STEP.");
        } else if (combine) {
            const auto budget = std::accumulate(
                grouped.begin(), grouped.end(), 0.,
                [](double sum, const auto &edit) { return sum + edit.volumeBudget; });
            const bool preserved = sameVolumeWithin(
                inGroupFrame(solid), inGroupFrame(importedSolid), tolerance, budget, stop);
            checkStopped(stop);
            require(preserved, "Не удалось подтвердить геометрию общей правки после STEP.");
        } else if (local != replacements.end()) {
            if (replacements.size() == 1) {
                validateMaterialResult(*local, source, importedSolid, tolerance, stop);
            } else {
                const auto &proof = local->proof;
                const auto preserved = sameVolumeWithin(
                    BRepBuilderAPI_Transform(changed, proof.toBendFrame, true).Shape(),
                    BRepBuilderAPI_Transform(importedSolid, proof.toBendFrame, true).Shape(),
                    tolerance, proof.budget, stop);
                checkStopped(stop);
                require(preserved, "Не удалось подтвердить геометрию общей правки после STEP.");
            }
        }
        auto flat = checkedFlat(variant, request, stop);
        validateFlatContours(*former, *flat, tolerance);
        validateBends(*variant, *flat, bends, shifts, radii,
                      std::max(tolerance, variant->metadata().maximumToleranceMm));
        const auto &newCuts = *flat->info().cutProfile;
        if (!crossedRadii.empty()) {
            const double transverseTolerance =
                std::max(tolerance, variant->metadata().bendAnalysis.lengthToleranceMm);
            std::vector<double> verifiedRadii;
            for (const auto &circle : newCuts.nominalCircles)
                verifiedRadii.push_back(circle.radiusMm);
            std::sort(crossedRadii.begin(), crossedRadii.end());
            std::sort(verifiedRadii.begin(), verifiedRadii.end());
            const bool sameRadii =
                std::equal(crossedRadii.begin(), crossedRadii.end(), verifiedRadii.begin(),
                           verifiedRadii.end(), [&](double previous, double actual) {
                               return std::abs(previous - actual) <= transverseTolerance;
                           });
            const bool verified =
                sameRadii && verifiedBendRadiusCircles(newCuts, transverseTolerance, stop);
            checkStopped(stop);
            require(verified, "Не удалось подтвердить исходные круглые контуры в новой развёртке.");
        }
        return BendRadiusVariant{std::move(variant), std::move(flat), std::move(former),
                                 trimmedResult ? trimmedResult->cornerChange : groupCorner};
    } catch (ImportError &error) {
        if (error.code == ImportErrorCode::BendRadiusAxialReliefAvailable &&
            (!canPlanRelief || relief))
            error.code = ImportErrorCode::InvalidGeometry;
        if (!error.sourceBendIndex && error.code != ImportErrorCode::Cancelled)
            error.sourceBendIndex = diagnosticBend;
        return std::move(error);
    } catch (const Standard_Failure &error) {
        return ImportError{ImportErrorCode::KernelFailure,
                           error.GetMessageString() ? error.GetMessageString()
                                                    : "Не удалось перестроить сгибы.",
                           {},
                           diagnosticBend};
    }
}
} // namespace bending::cad
