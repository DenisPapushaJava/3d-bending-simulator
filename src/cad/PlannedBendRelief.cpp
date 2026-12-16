#include "PlannedBendRelief.h"
#include "ShapeVolumeDifference.h"
#include "bending/application/FlatPattern.h"
#include "bending/cad/CadDocument.h"
#include "bending/cad/occt/DocumentAccess.h"
#include "bending/cad/occt/FlatPatternAccess.h"
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <Bnd_Box.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GProp_GProps.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <cmath>
#include <gp_Lin.hxx>
#include <optional>

namespace bending::cad {
namespace {
using namespace application;
using Ends = std::array<double, 2>;
constexpr double angularTolerance = 1.e-7;
constexpr double minimumVolumeBudget = 1.e-5;
constexpr double stepVolumeBudget = 1.e-4;

void cancelled(std::stop_token stop) {
    if (stop.stop_requested())
        throw ImportError{ImportErrorCode::Cancelled, "Изменение радиуса отменено.", {}};
}

void require(bool condition, const char *detail) {
    if (!condition)
        throw ImportError{ImportErrorCode::InvalidGeometry, detail, {}};
}

Bnd_Box bounds(const TopoDS_Shape &shape) {
    Bnd_Box box;
    BRepBndLib::AddOptimal(shape, box, false, false);
    return box;
}

double volume(const TopoDS_Shape &shape) {
    GProp_GProps properties;
    BRepGProp::VolumeProperties(shape, properties, true, true);
    return std::abs(properties.Mass());
}

double linearMeasure(const TopoDS_Shape &shape) {
    GProp_GProps properties;
    BRepGProp::LinearProperties(shape, properties, true);
    return std::abs(properties.Mass());
}

double area(const TopoDS_Shape &shape) {
    GProp_GProps properties;
    BRepGProp::SurfaceProperties(shape, properties);
    return std::abs(properties.Mass());
}

bool singleSolid(const TopoDS_Shape &shape) {
    TopTools_IndexedMapOfShape solids;
    TopExp::MapShapes(shape, TopAbs_SOLID, solids);
    return solids.Extent() == 1 && BRepCheck_Analyzer(shape).IsValid();
}

template <class Operation>
TopoDS_Shape boolean(const TopoDS_Shape &first, const TopoDS_Shape &second, double tolerance,
                     std::stop_token stop) {
    cancelled(stop);
    TopTools_ListOfShape objects, tools;
    objects.Append(first);
    tools.Append(second);
    Operation operation;
    operation.SetArguments(objects);
    operation.SetTools(tools);
    operation.SetNonDestructive(true);
    operation.SetFuzzyValue(tolerance);
    operation.Build();
    cancelled(stop);
    require(operation.IsDone() && !operation.HasErrors() && !operation.Shape().IsNull() &&
                BRepCheck_Analyzer(operation.Shape()).IsValid(),
            "Не удалось подтвердить геометрию торцевого выреза.");
    return operation.Shape();
}

double distance(const TopoDS_Shape &first, const TopoDS_Shape &second, double tolerance,
                std::stop_token stop) {
    cancelled(stop);
    BRepExtrema_DistShapeShape extrema(first, second, tolerance);
    cancelled(stop);
    require(extrema.IsDone() && std::isfinite(extrema.Value()),
            "Не удалось измерить фактический зазор у торца.");
    return extrema.InnerSolution() ? 0. : extrema.Value();
}

gp_Pnt point(PointMm value) {
    return {value.x, value.y, value.z};
}

TopoDS_Shape sector(const BendRadiusTransition &transition, double radius, const gp_Vec &shift,
                    const Ends &trims, double tolerance, std::stop_token stop) {
    cancelled(stop);
    const auto along = transition.length.Normalized();
    const auto length = transition.length.Magnitude() - trims[0] - trims[1];
    require(length > 20 * tolerance, "Для подрезки недостаточно длины гиба.");
    const auto center = transition.start.Translated(shift + along * trims[0]);
    const auto at = [&](std::size_t sample, double offset) {
        return center.Translated((radius + offset) * transition.radial[sample]);
    };
    BRepBuilderAPI_MakeWire wire;
    const auto arc = [&](std::size_t first, std::size_t last, double offset) {
        const GC_MakeArcOfCircle curve(at(first, offset), at(1, offset), at(last, offset));
        require(curve.IsDone(), "Не удалось построить дугу гиба для выреза.");
        wire.Add(BRepBuilderAPI_MakeEdge(curve.Value()).Edge());
    };
    const auto thickness = transition.thickness;
    wire.Add(BRepBuilderAPI_MakeEdge(at(0, 0.), at(0, thickness)).Edge());
    arc(0, 2, thickness);
    wire.Add(BRepBuilderAPI_MakeEdge(at(2, thickness), at(2, 0.)).Edge());
    arc(2, 0, 0.);
    require(wire.IsDone(), "Не удалось замкнуть сечение гиба для выреза.");
    const BRepBuilderAPI_MakeFace section(wire.Wire(), true);
    require(section.IsDone(), "Не удалось построить сечение гиба для выреза.");
    BRepPrimAPI_MakePrism prism(section.Face(), along * length, true);
    require(prism.IsDone() && singleSolid(prism.Shape()),
            "Не удалось подтвердить сектор гиба для выреза.");
    return prism.Shape();
}

TopoDS_Shape halfSpace(const gp_Pnt &origin, const gp_Dir &out) {
    const auto face = BRepBuilderAPI_MakeFace(gp_Pln(origin, out)).Face();
    return BRepPrimAPI_MakeHalfSpace(face, origin.Translated(gp_Vec(out))).Solid();
}

std::pair<double, double> axialBounds(const TopoDS_Shape &shape,
                                      const BendRadiusTransition &transition) {
    gp_Trsf toAxis;
    toAxis.SetDisplacement(
        gp_Ax3(transition.start, gp_Dir(transition.length), gp_Dir(transition.radial.front())),
        gp_Ax3{});
    const auto box = bounds(BRepBuilderAPI_Transform(shape, toAxis, true).Shape());
    require(!box.IsVoid() && !box.IsOpen(), "Не удалось подтвердить положение выреза на торце.");
    return {box.CornerMin().Z(), box.CornerMax().Z()};
}

struct EndContact {
    std::size_t end;
    double depth;
};

EndContact atEnd(const TopoDS_Shape &shape, const BendRadiusTransition &transition,
                 double tolerance) {
    const auto [low, high] = axialBounds(shape, transition);
    const auto length = transition.length.Magnitude();
    if (low >= -tolerance && low <= tolerance && high < length / 2.)
        return {0, high};
    if (high >= length - tolerance && high <= length + tolerance && low > length / 2.)
        return {1, length - low};
    throw ImportError{
        ImportErrorCode::InvalidGeometry, "Пересечение выходит за пределы одного торца гиба.", {}};
}

bool exteriorCap(const FlatPatternInfo &flat, std::size_t bend, std::size_t end, double tolerance,
                 std::stop_token stop) {
    const auto &line = flat.bends[bend];
    const auto start = point(end == 0 ? line.start : line.end);
    const gp_Vec offset(line.offset.x, line.offset.y, 0.);
    const auto along = offset.Normalized();
    const gp_Lin cap(start, gp_Dir(along));
    const auto &vertices = flat.cutProfile->loops.front().vertices;
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        cancelled(stop);
        if (vertices[i].bulge != 0.)
            continue;
        const auto first = point(vertices[i].point);
        const auto last = point(vertices[(i + 1) % vertices.size()].point);
        if (cap.Distance(first) > tolerance || cap.Distance(last) > tolerance)
            continue;
        const auto a = gp_Vec(start, first).Dot(along);
        const auto b = gp_Vec(start, last).Dot(along);
        if (std::min(a, b) <= tolerance && std::max(a, b) >= offset.Magnitude() - tolerance)
            return true;
    }
    return false;
}

bool hasSkin(const TopoDS_Shape &wall, const gp_Pln &expected, double tolerance,
             std::stop_token stop) {
    for (TopExp_Explorer it(wall, TopAbs_FACE); it.More(); it.Next()) {
        cancelled(stop);
        const BRepAdaptor_Surface surface(TopoDS::Face(it.Current()), false);
        if (surface.GetType() != GeomAbs_Plane)
            continue;
        const auto plane = surface.Plane();
        if (plane.Axis().Direction().IsParallel(expected.Axis().Direction(), angularTolerance) &&
            plane.Distance(expected.Location()) <= tolerance)
            return true;
    }
    return false;
}

struct Region {
    const SheetBendRegion *layout = nullptr;
    std::size_t parentSide = 0;
    TopoDS_Shape next;
    Bnd_Box box;
};

void proveFlatBinding(const SheetBendRegion &region, const BendRadiusTransition &transition,
                      std::size_t parent, const FlatBend &flat, std::optional<gp_Vec> &flatOrigin,
                      double tolerance) {
    const auto atTangent = [&](const gp_Pnt &center, std::size_t side) {
        const auto mapped =
            region.toFlat(center.Translated(transition.radial[2 * side] * transition.radius));
        return gp_Pnt(mapped.X(), mapped.Y(), 0.);
    };
    const auto start = atTangent(transition.start, parent);
    const auto last = atTangent(transition.start.Translated(transition.length), parent);
    const auto child = atTangent(transition.start, 1 - parent);
    if (!flatOrigin)
        flatOrigin = gp_Vec(start, point(flat.start));
    require(start.Translated(*flatOrigin).Distance(point(flat.start)) <= tolerance &&
                last.Translated(*flatOrigin).Distance(point(flat.end)) <= tolerance &&
                (gp_Vec(start, child) - gp_Vec(flat.offset.x, flat.offset.y, 0.)).Magnitude() <=
                    tolerance,
            "Не удалось однозначно связать оба торца с наружным контуром развёртки.");
}

struct SharedCorner {
    std::array<std::size_t, 2> bends;
    std::array<EndContact, 2> ends;
};

struct WallContact {
    std::size_t bend;
    std::size_t wall;
    EndContact cap;
};

std::vector<SharedCorner> sharedCorners(std::span<const Region> regions,
                                        std::span<const BendRadiusTransition> transitions,
                                        const FlatPatternInfo &flat, double tolerance,
                                        std::stop_token stop) {
    std::vector<SharedCorner> result;
    for (std::size_t i = 0; i < regions.size(); ++i) {
        cancelled(stop);
        for (std::size_t j = 0; j < i; ++j) {
            if (regions[i].layout->parent != regions[j].layout->parent ||
                regions[i].box.IsOut(regions[j].box) ||
                !gp_Dir(transitions[i].length)
                     .IsNormal(gp_Dir(transitions[j].length), angularTolerance))
                continue;
            const auto common =
                boolean<BRepAlgoAPI_Common>(regions[i].next, regions[j].next, tolerance, stop);
            if (volume(common) <= minimumVolumeBudget)
                continue;
            const auto original = boolean<BRepAlgoAPI_Common>(
                regions[i].layout->solid, regions[j].layout->solid, tolerance, stop);
            const auto a = atEnd(common, transitions[i], tolerance);
            const auto b = atEnd(common, transitions[j], tolerance);
            require(!TopExp_Explorer(original, TopAbs_SOLID).More() &&
                        exteriorCap(flat, i, a.end, tolerance, stop) &&
                        exteriorCap(flat, j, b.end, tolerance, stop),
                    "Пересечение не привязано к исходным наружным кромкам двух гибов.");
            result.push_back({{i, j}, {a, b}});
        }
    }
    return result;
}

gp_Dir outward(const TopoDS_Face &face, const gp_Pln &plane) {
    const auto direction = plane.Axis().Direction();
    return face.Orientation() == TopAbs_REVERSED ? direction.Reversed() : direction;
}

std::vector<WallContact> wallContacts(const SheetLayout &layout, std::span<const Region> regions,
                                      std::span<const BendRadiusTransition> transitions,
                                      const FlatPatternInfo &flat, double tolerance,
                                      std::stop_token stop) {
    std::vector<Bnd_Box> wallBoxes;
    for (const auto &wall : layout.walls) {
        cancelled(stop);
        wallBoxes.push_back(bounds(wall.solid));
    }
    std::vector<WallContact> result;
    for (std::size_t bend = 0; bend < transitions.size(); ++bend) {
        cancelled(stop);
        const auto &t = transitions[bend];
        const auto &region = *regions[bend].layout;
        for (std::size_t side = 0; side < t.outsideWalls.size(); ++side) {
            const auto &skin = t.outsideWalls[side];
            const auto support = BRepAdaptor_Surface(skin, false).Plane();
            const auto rail = [&](double radius, const gp_Vec &shift) {
                const auto p =
                    t.start.Translated(shift + t.radial[2 * side] * (radius + t.thickness));
                return BRepBuilderAPI_MakeEdge(p, p.Translated(t.length)).Edge();
            };
            const auto next = rail(t.newRadius, t.shift);
            auto railBox = bounds(next);
            railBox.Enlarge(tolerance);
            for (std::size_t wall = 0; wall < layout.walls.size(); ++wall) {
                cancelled(stop);
                if (wall == region.parent || wall == region.child || railBox.IsOut(wallBoxes[wall]))
                    continue;
                for (TopExp_Explorer it(layout.walls[wall].solid, TopAbs_FACE); it.More();
                     it.Next()) {
                    cancelled(stop);
                    const auto face = TopoDS::Face(it.Current());
                    const BRepAdaptor_Surface surface(face, false);
                    if (surface.GetType() != GeomAbs_Plane)
                        continue;
                    const auto plane = surface.Plane();
                    if (!outward(skin, support)
                             .IsOpposite(outward(face, plane), angularTolerance) ||
                        plane.Distance(support.Location()) > tolerance ||
                        railBox.IsOut(bounds(face)))
                        continue;
                    const auto common = boolean<BRepAlgoAPI_Common>(next, face, tolerance, stop);
                    if (linearMeasure(common) <= 20 * tolerance)
                        continue;
                    const auto earlier =
                        boolean<BRepAlgoAPI_Common>(rail(t.radius, {}), face, tolerance, stop);
                    if (linearMeasure(earlier) > tolerance)
                        continue;
                    require(distance(region.solid, layout.walls[wall].solid, tolerance, stop) >
                                tolerance,
                            "Не удалось отличить новое касание от контакта в исходной детали.");
                    const auto cap = atEnd(common, t, tolerance);
                    require(exteriorCap(flat, bend, cap.end, tolerance, stop),
                            "Касание не привязано к исходной наружной кромке гиба.");
                    require(std::ranges::none_of(result,
                                                 [&](const auto &previous) {
                                                     return previous.bend == bend &&
                                                            previous.cap.end == cap.end;
                                                 }),
                            "У торца гиба найдено несколько контактирующих поверхностей.");
                    result.push_back({bend, wall, cap});
                }
            }
        }
    }
    return result;
}

struct TrimPlan {
    std::vector<Ends> sectors;
    std::vector<Ends> parentClips;
};

TrimPlan chooseTrims(const SheetLayout &layout, std::span<const BendRadiusTransition> transitions,
                     std::span<const SharedCorner> corners, std::span<const WallContact> walls,
                     double clearance, double support, double tolerance, std::stop_token stop) {
    const auto count = transitions.size();
    TrimPlan plan{std::vector<Ends>(count), std::vector<Ends>(count)};
    std::vector<std::array<unsigned, 2>> conflicts(count);
    for (const auto &corner : corners)
        for (std::size_t side = 0; side < corner.bends.size(); ++side)
            require(++conflicts[corner.bends[side]][corner.ends[side].end] == 1,
                    "К одному торцу примыкают несколько изменяемых гибов.");
    for (const auto &corner : corners) {
        cancelled(stop);
        const auto spansBothEnds = [&](std::size_t side) {
            const auto &ends = conflicts[corner.bends[side]];
            return ends[0] && ends[1];
        };
        // Only a unique shared strip can be shortened while retaining both adjoining
        // bend ends. A single corner by itself does not determine the cut owner.
        const bool first = spansBothEnds(0), second = spansBothEnds(1);
        require(first != second, "Не удалось однозначно определить, какой торец подрезать.");
        const std::size_t side = first ? 0 : 1;
        const auto bend = corner.bends[side];
        const auto cap = corner.ends[side];
        plan.parentClips[bend][cap.end] = cap.depth + support;
        plan.sectors[bend][cap.end] = cap.depth + support + clearance;
        require(plan.sectors[bend][cap.end] <= transitions[bend].thickness,
                "Зазор и ширина полосы не помещаются у этого торца.");
    }
    for (const auto &contact : walls) {
        cancelled(stop);
        const auto &t = transitions[contact.bend];
        auto &ends = plan.sectors[contact.bend];
        require(conflicts[contact.bend][contact.cap.end] == 0,
                "Один торец одновременно ограничен полкой и другим гибом.");
        const auto clears = [&](double setback) {
            auto probe = ends;
            probe[contact.cap.end] = setback;
            const auto body = sector(t, t.newRadius, t.shift, probe, tolerance, stop);
            return distance(body, layout.walls[contact.wall].solid, tolerance, stop) >= clearance;
        };
        // Axial shortening produces nested sectors. A bounded binary search can
        // find the first setback that gives the requested Euclidean clearance.
        double low = contact.cap.depth, high = t.thickness - tolerance;
        require(low < high && clears(high), "В пределах торца не помещается заданный зазор.");
        while (high - low > tolerance) {
            const auto middle = (low + high) / 2.;
            if (clears(middle))
                high = middle;
            else
                low = middle;
        }
        ends[contact.cap.end] = high + tolerance;
    }
    return plan;
}

gp_Pnt tangent(const BendRadiusTransition &transition, std::size_t side) {
    return transition.start.Translated(transition.shift +
                                       transition.radial[2 * side] * transition.newRadius);
}

TopoDS_Face wallStripSection(const BendRadiusTransition &t, std::size_t side,
                             const gp_Pnt &axisPoint) {
    const auto &radial = t.radial[2 * side];
    const auto inner = axisPoint.Translated(radial * t.radius);
    const auto next = axisPoint.Translated(t.shift + radial * t.newRadius);
    const auto thickness = radial * t.thickness;
    BRepBuilderAPI_MakePolygon boundary(inner, next, next.Translated(thickness),
                                        inner.Translated(thickness), true);
    require(boundary.IsDone(), "Не удалось построить полосу материала на касательной.");
    const BRepBuilderAPI_MakeFace face(boundary.Wire(), true);
    require(face.IsDone(), "Не удалось замкнуть сечение полосы на касательной.");
    return face.Face();
}

TopoDS_Shape between(const TopoDS_Shape &stock, const gp_Pnt &first, const gp_Pnt &last,
                     const gp_Vec &along, double tolerance, std::stop_token stop) {
    const auto head =
        boolean<BRepAlgoAPI_Common>(stock, halfSpace(first, gp_Dir(along)), tolerance, stop);
    return boolean<BRepAlgoAPI_Common>(head, halfSpace(last, gp_Dir(-along)), tolerance, stop);
}

TopoDS_Shape clipWall(const TopoDS_Shape &wall, const BendRadiusTransition &t, std::size_t side,
                      const Ends &limits, double tolerance, std::stop_token stop) {
    if (t.newRadius - t.radius <= tolerance)
        return wall;
    const auto along = t.length.Normalized();
    const auto first = t.start.Translated(along * limits[0]);
    const auto last = t.start.Translated(t.length - along * limits[1]);
    const auto expected =
        BRepPrimAPI_MakePrism(wallStripSection(t, side, first), gp_Vec(first, last), true).Shape();
    const auto beyond = halfSpace(tangent(t, side), gp_Dir(-t.wallAlong[side]));
    const auto strip = boolean<BRepAlgoAPI_Common>(wall, beyond, tolerance, stop);
    const auto removed = between(strip, first, last, along, tolerance, stop);
    const auto retained = boolean<BRepAlgoAPI_Cut>(wall, removed, tolerance, stop);
    const auto actual = boolean<BRepAlgoAPI_Cut>(wall, retained, tolerance, stop);
    const auto excess = boolean<BRepAlgoAPI_Cut>(retained, wall, tolerance, stop);
    const auto budget = std::max(minimumVolumeBudget, volume(expected) * 1.e-8);
    const bool exact =
        volume(excess) <= budget && sameVolumeWithin(expected, actual, tolerance, budget, stop);
    cancelled(stop);
    require(exact && singleSolid(retained),
            "Не удалось подтвердить, что снят только материал внутри границы торца.");
    return retained;
}

void proveCorner(const SharedCorner &corner, const TrimPlan &plan, std::span<const Region> regions,
                 std::span<const BendRadiusTransition> transitions,
                 std::span<const TopoDS_Shape> walls, std::span<const TopoDS_Shape> sectors,
                 double clearance, double supportWidth, double tolerance, std::stop_token stop) {
    const std::size_t side = plan.parentClips[corner.bends[0]][corner.ends[0].end] > 0. ? 0 : 1;
    const auto bend = corner.bends[side], neighbour = corner.bends[1 - side];
    const auto end = corner.ends[side].end;
    const auto &region = regions[bend];
    const auto &t = transitions[bend];
    const auto along = t.length.Normalized();
    const auto limit = along * plan.parentClips[bend][end];
    const auto axisEnd = t.start.Translated(t.length);
    const auto first = end == 0 ? t.start : axisEnd.Translated(-limit);
    const auto last = end == 0 ? t.start.Translated(limit) : axisEnd;
    const auto depth = along * corner.ends[side].depth;
    const auto seam = end == 0 ? t.start.Translated(depth) : axisEnd.Translated(-depth);
    const auto interface = wallStripSection(t, region.parentSide, seam);
    const auto retainedWidth = along * (end == 0 ? supportWidth : -supportWidth);
    const auto expected = BRepPrimAPI_MakePrism(interface, retainedWidth, true).Shape();
    const auto beyond =
        halfSpace(tangent(t, region.parentSide), gp_Dir(-t.wallAlong[region.parentSide]));
    const auto stock =
        boolean<BRepAlgoAPI_Common>(walls[region.layout->parent], beyond, tolerance, stop);
    const auto support = between(stock, first, last, along, tolerance, stop);
    const auto witness = boolean<BRepAlgoAPI_Common>(support, expected, tolerance, stop);
    const auto matingFace =
        boolean<BRepAlgoAPI_Common>(interface, sectors[neighbour], tolerance, stop);
    const auto expectedArea = area(interface);
    const auto budget = std::max(minimumVolumeBudget, volume(expected) * 1.e-8);
    const bool complete = sameVolumeWithin(expected, witness, tolerance, budget, stop);
    cancelled(stop);
    require(
        singleSolid(support) && volume(support) > minimumVolumeBudget && singleSolid(witness) &&
            complete && expectedArea > 0. &&
            std::abs(area(matingFace) - expectedArea) <= std::max(1.e-7, expectedArea * 1.e-8) &&
            distance(sectors[bend], support, tolerance, stop) >= clearance - tolerance &&
            distance(sectors[bend], sectors[neighbour], tolerance, stop) >= clearance - tolerance,
        "Не удалось подтвердить опору и заданный зазор между торцами гибов.");
}

TopoDS_Shape assemble(const SheetLayout &layout, std::span<const TopoDS_Shape> walls,
                      std::span<const TopoDS_Shape> sectors, double tolerance,
                      std::stop_token stop) {
    std::vector<TopoDS_Shape> parts(walls.begin(), walls.end());
    parts.insert(parts.end(), sectors.begin(), sectors.end());
    std::vector<Bnd_Box> boxes;
    double expectedVolume = 0.;
    for (const auto &part : parts) {
        cancelled(stop);
        boxes.push_back(bounds(part));
        expectedVolume += volume(part);
    }
    for (std::size_t i = 0; i < parts.size(); ++i)
        for (std::size_t j = 0; j < i; ++j) {
            cancelled(stop);
            if (boxes[i].IsOut(boxes[j]))
                continue;
            const auto common = boolean<BRepAlgoAPI_Common>(parts[i], parts[j], tolerance, stop);
            require(!TopExp_Explorer(common, TopAbs_SOLID).More(),
                    "После подрезки пересекаются участки листа.");
        }
    auto fused = walls.front();
    for (const auto &region : layout.bends) {
        fused = boolean<BRepAlgoAPI_Fuse>(fused, sectors[region.bendIndex], tolerance, stop);
        fused = boolean<BRepAlgoAPI_Fuse>(fused, walls[region.child], tolerance, stop);
    }
    ShapeUpgrade_UnifySameDomain unify(fused, true, true, false);
    unify.SetSafeInputMode(true);
    unify.SetLinearTolerance(tolerance);
    cancelled(stop);
    unify.Build();
    cancelled(stop);
    const auto solid = unify.Shape();
    require(singleSolid(solid) && std::abs(volume(solid) - expectedVolume) <= stepVolumeBudget,
            "При объединении полок и гибов изменился объём материала.");
    for (const auto &part : parts) {
        const auto missing = boolean<BRepAlgoAPI_Cut>(part, solid, tolerance, stop);
        require(volume(missing) <= minimumVolumeBudget,
                "Не удалось подтвердить сохранность участков после объединения.");
    }
    return solid;
}

TopoDS_Shape restoreOpenings(const CadDocument &document, const TopoDS_Shape &assembled,
                             std::span<const Region> regions, std::span<const TopoDS_Shape> sectors,
                             double tolerance, std::stop_token stop) {
    const auto &source = OcctDocumentAccess::shape(document);
    const auto &stock = OcctDocumentAccess::simulationShape(document);
    if (stock.IsSame(source))
        return assembled;
    const auto fill = boolean<BRepAlgoAPI_Cut>(stock, source, tolerance, stop);
    const auto lost = boolean<BRepAlgoAPI_Cut>(source, stock, tolerance, stop);
    require(volume(lost) <= minimumVolumeBudget, "Расчётное тело отличается от исходной детали.");
    if (!TopExp_Explorer(fill, TopAbs_SOLID).More())
        return assembled;
    const auto &cutouts = document.metadata().closedCutouts;
    require(cutouts.status == ClosedCutoutStatus::Filled &&
                std::abs(volume(fill) - cutouts.addedVolumeMm3) <= stepVolumeBudget,
            "Не удалось подтвердить объёмы исходных отверстий.");
    std::vector<std::array<Bnd_Box, 2>> sectorBoxes;
    for (std::size_t i = 0; i < sectors.size(); ++i) {
        cancelled(stop);
        sectorBoxes.push_back({bounds(regions[i].layout->solid), bounds(sectors[i])});
    }
    for (TopExp_Explorer hole(fill, TopAbs_SOLID); hole.More(); hole.Next()) {
        cancelled(stop);
        auto box = bounds(hole.Current());
        box.Enlarge(tolerance);
        for (std::size_t i = 0; i < sectors.size(); ++i) {
            const auto clear = [&](const TopoDS_Shape &sector, const Bnd_Box &sectorBox) {
                return box.IsOut(sectorBox) ||
                       distance(hole.Current(), sector, tolerance, stop) > tolerance;
            };
            require(clear(regions[i].layout->solid, sectorBoxes[i][0]) &&
                        clear(sectors[i], sectorBoxes[i][1]),
                    "Исходное отверстие попадает в изменяемую зону гиба.");
        }
    }
    const auto absent = boolean<BRepAlgoAPI_Cut>(fill, assembled, tolerance, stop);
    require(volume(absent) <= minimumVolumeBudget,
            "Не удалось подтвердить полную сохранность исходных отверстий.");
    const auto solid = boolean<BRepAlgoAPI_Cut>(assembled, fill, tolerance, stop);
    const auto removed = boolean<BRepAlgoAPI_Cut>(assembled, solid, tolerance, stop);
    const auto excess = boolean<BRepAlgoAPI_Cut>(solid, assembled, tolerance, stop);
    const bool exact = volume(excess) <= minimumVolumeBudget &&
                       sameVolumeWithin(fill, removed, tolerance, stepVolumeBudget, stop);
    cancelled(stop);
    require(exact && singleSolid(solid), "После переноса не подтверждены исходные отверстия.");
    return solid;
}
} // namespace

std::variant<PlannedBendRelief, ImportError>
planBendRelief(const CadDocument &document, const FlatPattern &flat,
               std::span<const BendRadiusTransition> transitions, double clearanceMm,
               double supportWidthMm, double tolerance, std::stop_token stop) {
    try {
        cancelled(stop);
        require(std::isfinite(tolerance) && tolerance > 0. && std::isfinite(clearanceMm) &&
                    clearanceMm > 20 * tolerance && std::isfinite(supportWidthMm) &&
                    supportWidthMm > 20 * tolerance,
                "Зазор и ширина полосы должны быть больше допуска расчёта.");
        const auto &layout = OcctFlatPatternAccess::layout(flat);
        const auto &info = flat.info();
        const auto &originalBends = document.metadata().bendAnalysis.bends;
        const auto count = transitions.size();
        require(count != 0 && count == originalBends.size() && count == layout.bends.size() &&
                    count == info.bends.size() && layout.walls.size() == count + 1 &&
                    !layout.usesJoinedWallFaces && !layout.hasPresentationOnlyBends &&
                    info.ignoredCrossBendCutouts == 0 && info.cutProfile &&
                    !info.cutProfile->loops.empty() && info.cutProfile->blindOpenings == 0,
                "Для выреза нужна развёртка с подтверждёнными полками и исходным контуром.");
        std::vector<Region> regions(count);
        std::vector<bool> visited(layout.walls.size());
        std::optional<gp_Vec> flatOrigin;
        visited.front() = true;
        for (const auto &region : layout.bends) {
            cancelled(stop);
            const auto i = region.bendIndex;
            require(i < count && !regions[i].layout && info.bends[i].bendIndex == i &&
                        region.parent < visited.size() && visited[region.parent] &&
                        region.child < visited.size() && !visited[region.child],
                    "Не удалось однозначно связать полки и гибы с исходной деталью.");
            visited[region.child] = true;
            const auto &t = transitions[i];
            require(!originalBends[i].trimmedEnds && t.newRadius + tolerance >= t.radius,
                    "Торцевые вырезы поддерживаются при увеличении радиуса прямых гибов.");
            const auto &parent = layout.walls[region.parent].solid;
            const auto &child = layout.walls[region.child].solid;
            const auto a = BRepAdaptor_Surface(t.outsideWalls[0], false).Plane();
            const auto b = BRepAdaptor_Surface(t.outsideWalls[1], false).Plane();
            const bool first = hasSkin(parent, a, tolerance, stop);
            const bool second = hasSkin(parent, b, tolerance, stop);
            require(first != second && hasSkin(child, first ? b : a, tolerance, stop) &&
                        !hasSkin(child, first ? a : b, tolerance, stop),
                    "Не удалось подтвердить касательные полки для выреза.");
            require(static_cast<bool>(region.toFlat), "Не удалось проверить положение торцов.");
            const std::size_t parentSide = first ? 0 : 1;
            proveFlatBinding(region, t, parentSide, info.bends[i], flatOrigin, tolerance);
            const auto oldSector = sector(t, t.radius, {}, {}, tolerance, stop);
            const auto budget = std::max(minimumVolumeBudget, volume(oldSector) * 1.e-8);
            const bool exact = sameVolumeWithin(oldSector, region.solid, tolerance, budget, stop);
            cancelled(stop);
            require(exact, "Не удалось подтвердить полный исходный сектор гиба.");
            const auto next = sector(t, t.newRadius, t.shift, {}, tolerance, stop);
            regions[i] = {&region, parentSide, next, bounds(next)};
        }
        const auto corners = sharedCorners(regions, transitions, info, tolerance, stop);
        const auto contacts = wallContacts(layout, regions, transitions, info, tolerance, stop);
        require(!corners.empty() || !contacts.empty(),
                "Не найдено подтверждённых торцов для выреза.");
        auto plan = chooseTrims(layout, transitions, corners, contacts, clearanceMm, supportWidthMm,
                                tolerance, stop);
        std::vector<TopoDS_Shape> walls;
        for (const auto &wall : layout.walls)
            walls.push_back(wall.solid);
        std::vector<TopoDS_Shape> sectors(count);
        for (const auto &region : layout.bends) {
            const auto i = region.bendIndex;
            const auto &t = transitions[i];
            const auto side = regions[i].parentSide;
            walls[region.parent] =
                clipWall(walls[region.parent], t, side, plan.parentClips[i], tolerance, stop);
            walls[region.child] = clipWall(walls[region.child], t, 1 - side, {}, tolerance, stop);
            sectors[i] = plan.sectors[i] == Ends{}
                             ? regions[i].next
                             : sector(t, t.newRadius, t.shift, plan.sectors[i], tolerance, stop);
        }
        for (const auto &corner : corners)
            proveCorner(corner, plan, regions, transitions, walls, sectors, clearanceMm,
                        supportWidthMm, tolerance, stop);
        for (const auto &contact : contacts)
            require(distance(sectors[contact.bend], walls[contact.wall], tolerance, stop) >=
                        clearanceMm - tolerance,
                    "После выреза не подтверждён заданный зазор до соседней полки.");
        const auto assembled = assemble(layout, walls, sectors, tolerance, stop);
        auto solid = restoreOpenings(document, assembled, regions, sectors, tolerance, stop);
        cancelled(stop);
        return PlannedBendRelief{std::move(solid), std::move(plan.sectors), stepVolumeBudget};
    } catch (const ImportError &error) {
        return error;
    } catch (const Standard_Failure &) {
        if (stop.stop_requested())
            return ImportError{ImportErrorCode::Cancelled, "Изменение радиуса отменено.", {}};
        return ImportError{ImportErrorCode::InvalidGeometry,
                           "Не удалось подтвердить геометрию торцевого выреза.",
                           {}};
    }
}
} // namespace bending::cad
