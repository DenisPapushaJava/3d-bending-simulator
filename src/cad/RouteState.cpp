#include "RouteState.h"
#include "FlatPatternDisplay.h"
#include "RouteGeometry.h"
#include "SheetOrientation.h"
#include "bending/application/BendRoute.h"
#include "bending/cad/occt/DocumentAccess.h"
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <algorithm>
#include <bit>
#include <cmath>
#include <optional>
#include <set>
#include <utility>

namespace bending::cad {
namespace {
using namespace application;
gp_Pnt point(PointMm p) {
    return {p.x, p.y, p.z};
}
double volume(const TopoDS_Shape &s) {
    GProp_GProps p;
    BRepGProp::VolumeProperties(s, p);
    return std::abs(p.Mass());
}
void check(bool ok, const char *detail) {
    if (!ok)
        throw BendRouteError{BendRouteErrorCode::Unsupported, detail};
}
void cancelled(std::stop_token stop) {
    if (stop.stop_requested())
        throw BendRouteError{BendRouteErrorCode::Cancelled, "Cancelled"};
}
std::optional<double> adaptiveVolume(const TopoDS_Shape &shape) {
    constexpr double relativeTolerance = 1.e-8;
    GProp_GProps properties;
    const auto error = BRepGProp::VolumeProperties(shape, properties, relativeTolerance);
    const auto measured = std::abs(properties.Mass());
    if (!std::isfinite(measured) || measured <= 0. || !std::isfinite(error) || error < 0. ||
        error > relativeTolerance)
        return {};
    return measured;
}

bool matchesRouteVolume(const TopoDS_Shape &source, const TopoDS_Shape &state, double expected,
                        double budget, std::stop_token stop) {
    const auto difference = std::abs(volume(state) - expected);
    if (difference <= budget)
        return true;
    if (!std::isfinite(difference))
        return false;

    // Trimmed faces can make the non-adaptive integral miss the volume budget.
    cancelled(stop);
    const auto accurateSource = adaptiveVolume(source);
    if (!accurateSource)
        return false;
    cancelled(stop);
    const auto accurateState = adaptiveVolume(state);
    cancelled(stop);
    return accurateState && std::abs(*accurateState - *accurateSource) <= budget;
}

TopoDS_Shape moved(const TopoDS_Shape &s, const gp_Trsf &map) {
    return BRepBuilderAPI_Transform(s, map, true).Shape();
}
TopoDS_Shape fused(const std::vector<TopoDS_Shape> &solids, double tolerance,
                   std::stop_token stop) {
    cancelled(stop);
    check(!solids.empty(), "No material regions");
    if (solids.size() == 1)
        return solids.front();
    TopTools_ListOfShape arguments, tools;
    arguments.Append(solids.front());
    for (std::size_t i = 1; i < solids.size(); ++i)
        tools.Append(solids[i]);
    BRepAlgoAPI_Fuse op;
    op.SetArguments(arguments);
    op.SetTools(tools);
    op.SetNonDestructive(true);
    op.SetRunParallel(false);
    op.SetFuzzyValue(tolerance);
    op.Build();
    cancelled(stop);
    if (!op.IsDone() || op.HasErrors() || !BRepCheck_Analyzer(op.Shape()).IsValid())
        throw BendRouteError{BendRouteErrorCode::Failed, "Route material union failed"};
    return op.Shape();
}
} // namespace

RouteState buildRouteState(const CadDocument &native, const SheetLayout &layout, std::uint64_t mask,
                           double tolerance, double expectedVolume, double budget,
                           std::stop_token stop) {
    const auto &original = OcctDocumentAccess::simulationBends(native).bends;
    std::vector<double> progress(original.size());
    for (std::size_t i = 0; i < progress.size(); ++i)
        progress[i] = (mask & (std::uint64_t{1} << i)) ? 1. : 0.;
    const auto placements = routePlacement(layout, progress);
    const auto &maps = placements.walls;
    std::vector<TopoDS_Shape> solids;
    std::vector<FlatDisplayRegion> display;
    std::vector<gp_Trsf> bendMaps(original.size());
    for (const auto &b : layout.bends) {
        const auto parentInverse = layout.walls[b.parent].toFlat.Inverted();
        const auto flatMap = maps[b.parent] * parentInverse;
        bendMaps[b.bendIndex] = maps[b.parent];
        const bool formed = (mask & (std::uint64_t{1} << b.bendIndex)) != 0;
        solids.push_back(moved(formed ? b.solid : b.flatSolid, formed ? maps[b.parent] : flatMap));
        display.push_back({b.solid, placements.bends[b.bendIndex]});
    }
    for (std::size_t i = 0; i < layout.walls.size(); ++i) {
        solids.push_back(moved(layout.walls[i].solid, maps[i]));
        display.push_back(
            {layout.walls[i].solid, [map = maps[i]](gp_Pnt p) { return p.Transformed(map); }});
    }
    auto geometry = fused(solids, tolerance, stop);
    TopTools_IndexedMapOfShape components;
    TopExp::MapShapes(geometry, TopAbs_SOLID, components);
    check(components.Extent() == 1 &&
              matchesRouteVolume(OcctDocumentAccess::simulationShape(native), geometry,
                                 expectedVolume, budget, stop),
          "Intermediate walls overlap or disconnect");
    TopoDS_Shape skin;
    std::vector<SheetSide> skinSides;
    const auto &orientation = OcctDocumentAccess::sheetOrientation(native);
    if (native.metadata().closedCutouts.status == ClosedCutoutStatus::Filled) {
        auto visible = flatCutoutDisplay(OcctDocumentAccess::shape(native), display, {}, tolerance,
                                         stop, &orientation, FlatDisplayUse::RouteSkin);
        skin = std::move(visible.surface);
        skinSides = std::move(visible.faceSides);
    }
    std::optional<SheetReference> reference;
    if (orientation.available) {
        std::vector<TopoDS_Shape> walls;
        for (const auto &w : layout.walls)
            walls.push_back(w.solid);
        if (const auto at = sheetReferenceRegion(orientation.reference, walls, tolerance))
            reference = movedSheetReference(orientation.reference, maps[*at]);
    }
    auto doc = OcctDocumentAccess::routeState(native, geometry, skin, stop, reference,
                                              std::move(skinSides));
    const auto &recognized = OcctDocumentAccess::simulationBends(*doc);
    check(recognized.bends.size() == static_cast<std::size_t>(std::popcount(mask)) &&
              recognized.interiorContourDiagnostics.empty(),
          "Cannot recover all remaining bend zones in the intermediate shape");
    RouteState result{doc, std::vector<std::optional<std::size_t>>(original.size())};
    std::set<std::size_t> assigned;
    for (std::size_t i = 0; i < original.size(); ++i) {
        if (!(mask & (std::uint64_t{1} << i)))
            continue;
        const auto a = point(original[i].axisStart).Transformed(bendMaps[i]);
        const auto b = point(original[i].axisEnd).Transformed(bendMaps[i]);
        for (std::size_t j = 0; j < recognized.bends.size(); ++j) {
            const auto &next = recognized.bends[j];
            const auto c = point(next.axisStart), d = point(next.axisEnd);
            if (std::min(std::max(a.Distance(c), b.Distance(d)),
                         std::max(a.Distance(d), b.Distance(c))) > tolerance * 30 ||
                std::abs(next.innerRadiusMm - original[i].innerRadiusMm) > tolerance * 10 ||
                std::abs(next.angleRadians - original[i].angleRadians) > 1.e-6)
                continue;
            check(!result.indices[i] && !assigned.contains(j),
                  "Ambiguous intermediate bend binding");
            result.indices[i] = j;
            assigned.insert(j);
        }
        check(result.indices[i].has_value(), "An intermediate bend lost its stable binding");
    }
    return result;
}
} // namespace bending::cad
