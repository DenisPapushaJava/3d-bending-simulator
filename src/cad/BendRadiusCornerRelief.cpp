#include "BendRadiusCornerRelief.h"
#include "ShapeVolumeDifference.h"
#include "bending/cad/occt/FlatPatternAccess.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepBndLib.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <Bnd_Box.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <numeric>

namespace bending::cad {
namespace {
constexpr double angularTolerance = 1.e-7;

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

template <class Operation>
TopoDS_Shape boolean(const TopoDS_Shape &a, const TopoDS_Shape &b, double tolerance,
                     std::stop_token stop) {
    if (stop.stop_requested())
        return {};
    TopTools_ListOfShape objects, tools;
    objects.Append(a);
    tools.Append(b);
    Operation operation;
    operation.SetArguments(objects);
    operation.SetTools(tools);
    operation.SetNonDestructive(true);
    operation.SetFuzzyValue(tolerance);
    operation.Build();
    if (stop.stop_requested() || !operation.IsDone() || operation.HasErrors() ||
        operation.Shape().IsNull() || !BRepCheck_Analyzer(operation.Shape()).IsValid())
        return {};
    return operation.Shape();
}

double distance(const TopoDS_Shape &a, const TopoDS_Shape &b, double tolerance,
                std::stop_token stop) {
    if (stop.stop_requested())
        return 0.;
    BRepExtrema_DistShapeShape extrema(a, b, tolerance);
    return extrema.IsDone() && !extrema.InnerSolution() && std::isfinite(extrema.Value()) &&
                   !stop.stop_requested()
               ? extrema.Value()
               : 0.;
}

struct Tangency {
    TopoDS_Face face;
    gp_Pnt min, max;
};

// Match a rectangular parent seam in the real neighbouring sector. Checking
// directions and the whole face prevents using a projected box as a seam.
std::optional<Tangency> parentTangency(const TopoDS_Shape &sector, double axialEnd,
                                       double tolerance) {
    std::optional<Tangency> result;
    for (TopExp_Explorer ex(sector, TopAbs_FACE); ex.More(); ex.Next()) {
        const auto face = TopoDS::Face(ex.Current());
        const BRepAdaptor_Surface support(face, false);
        if (support.GetType() != GeomAbs_Plane)
            continue;
        const auto plane = support.Plane();
        if (!plane.Axis().Direction().IsParallel(gp_Dir(1., 0., 0.), angularTolerance) ||
            std::abs(plane.Location().X() - axialEnd) > tolerance)
            continue;
        const auto box = bounds(face);
        if (result || box.IsVoid() || box.IsOpen())
            return {};
        const auto min = box.CornerMin(), max = box.CornerMax();
        unsigned count = 0;
        double perimeter = 0.;
        for (TopExp_Explorer edges(face, TopAbs_EDGE); edges.More(); edges.Next()) {
            const BRepAdaptor_Curve edge(TopoDS::Edge(edges.Current()));
            if (edge.GetType() != GeomAbs_Line)
                return {};
            const auto first = edge.Value(edge.FirstParameter());
            const auto last = edge.Value(edge.LastParameter());
            const auto onEnd = [tolerance](double first, double last, double min, double max) {
                return (std::abs(first - min) <= tolerance && std::abs(last - min) <= tolerance) ||
                       (std::abs(first - max) <= tolerance && std::abs(last - max) <= tolerance);
            };
            if (!onEnd(first.Y(), last.Y(), min.Y(), max.Y()) &&
                !onEnd(first.Z(), last.Z(), min.Z(), max.Z()))
                return {};
            ++count;
            perimeter += first.Distance(last);
        }
        const auto dy = max.Y() - min.Y(), dz = max.Z() - min.Z();
        if (count != 4 || dy <= tolerance || dz <= tolerance ||
            std::abs(perimeter - 2. * (dy + dz)) > 8. * tolerance)
            return {};
        result = Tangency{face, min, max};
    }
    return result;
}
} // namespace

std::optional<CornerReliefPlan> planBendRadiusCornerRelief(
    const SheetLayout &layout, const SheetBendRegion &edited, const gp_Trsf &toBendFrame,
    const TopoDS_Shape &parentStrip, const TopoDS_Shape &untrimmedReplacement,
    const TopoDS_Shape &overlap, const TopoDS_Shape &retained, double parentNewSeamEndAxial,
    double parentSeamAt, double tolerance, double volumeBudget,
    const std::function<TopoDS_Shape(double)> &rebuildReplacementWithParentEnd,
    std::stop_token stop) {
    if (stop.stop_requested() || layout.usesJoinedWallFaces || layout.hasPresentationOnlyBends ||
        edited.child >= layout.walls.size() || parentSeamAt >= -tolerance)
        return {};

    const TopLoc_Location local(toBendFrame);
    const auto overlapBounds = bounds(overlap);
    if (overlapBounds.IsVoid() || overlapBounds.IsOpen())
        return {};
    const SheetBendRegion *adjacent = nullptr;
    for (const auto &candidate : layout.bends) {
        if (stop.stop_requested())
            return {};
        if (candidate.bendIndex == edited.bendIndex || candidate.parent != edited.parent ||
            candidate.child >= layout.walls.size() || candidate.child == edited.child ||
            !candidate.sectionAxes.Direction()
                 .Transformed(toBendFrame)
                 .IsParallel(gp_Dir(0., 1., 0.), angularTolerance))
            continue;
        auto boxed = bounds(candidate.solid.Moved(local));
        if (boxed.IsVoid() || boxed.IsOpen())
            continue;
        boxed.Enlarge(tolerance);
        if (overlapBounds.IsOut(boxed))
            continue;
        const auto shared =
            boolean<BRepAlgoAPI_Common>(overlap, candidate.solid.Moved(local), tolerance, stop);
        if (shared.IsNull())
            return {};
        const auto sharedVolume = volume(shared);
        if (!std::isfinite(sharedVolume))
            return {};
        if (sharedVolume <= volumeBudget)
            continue;
        if (adjacent || !sameVolumeWithin(shared, overlap, tolerance, volumeBudget, stop))
            return {};
        adjacent = &candidate;
    }
    if (!adjacent)
        return {};
    const auto otherSector = adjacent->solid.Moved(local);
    const auto otherBounds = bounds(otherSector);
    const auto seam = parentTangency(otherSector, parentNewSeamEndAxial, tolerance);
    if (!seam || otherBounds.CornerMin().X() < parentNewSeamEndAxial - tolerance ||
        seam->min.Y() >= parentSeamAt - tolerance || seam->max.Y() <= parentSeamAt + tolerance ||
        seam->max.Y() > tolerance)
        return {};

    const auto sourceSector = edited.solid.Moved(local);
    const auto sourceFlange = layout.walls[edited.child].solid.Moved(local);
    const auto otherFlange = layout.walls[adjacent->child].solid.Moved(local);
    const auto originalsInRetained =
        boolean<BRepAlgoAPI_Common>(otherSector, retained, tolerance, stop);
    if (originalsInRetained.IsNull() ||
        !sameVolumeWithin(originalsInRetained, otherSector, tolerance, volumeBudget, stop))
        return {};
    const auto fixedGap = std::min(distance(sourceFlange, otherSector, tolerance, stop),
                                   distance(sourceFlange, otherFlange, tolerance, stop));
    const auto originalGap =
        std::min({fixedGap, distance(sourceSector, otherSector, tolerance, stop),
                  distance(sourceSector, otherFlange, tolerance, stop)});
    const auto thickness = seam->max.Z() - seam->min.Z();
    if (originalGap <= 20. * tolerance || originalGap > thickness || -parentSeamAt > thickness ||
        thickness <= 20. * tolerance)
        return {};

    // Leave the entire newly exposed portion of the neighbouring tangent in
    // the original flat wall. Its support is cut from source material.
    const auto stripWidth = originalGap / 2.;
    const auto window =
        BRepPrimAPI_MakeBox(
            gp_Pnt(parentNewSeamEndAxial - stripWidth, parentSeamAt - tolerance,
                   seam->min.Z() - tolerance),
            gp_Pnt(parentNewSeamEndAxial + tolerance, seam->max.Y(), seam->max.Z() + tolerance))
            .Shape();
    const auto support = boolean<BRepAlgoAPI_Common>(parentStrip, window, tolerance, stop);
    if (support.IsNull() || !(volume(support) > volumeBudget))
        return {};
    const auto contact = boolean<BRepAlgoAPI_Common>(support, seam->face, tolerance, stop);
    if (contact.IsNull())
        return {};
    GProp_GProps contactProperties;
    BRepGProp::SurfaceProperties(contact, contactProperties);
    const auto exposedLength = seam->max.Y() - parentSeamAt;
    const auto expectedArea = exposedLength * thickness;
    if (!(std::abs(contactProperties.Mass() - expectedArea) <=
          8. * tolerance * (thickness + exposedLength)))
        return {};

    // The local family removes monotonically more of the axial cap as its
    // parent end retreats. Use a fixed number of exact clearance probes.
    const auto requiredGap = originalGap - tolerance;
    const auto makeTrial = [&](double setback) -> std::optional<CornerReliefPlan> {
        if (stop.stop_requested())
            return {};
        auto trial = rebuildReplacementWithParentEnd(parentNewSeamEndAxial - setback);
        const auto gap = std::min({distance(trial, support, tolerance, stop),
                                   distance(trial, otherSector, tolerance, stop),
                                   distance(trial, otherFlange, tolerance, stop), fixedGap});
        if (gap < requiredGap)
            return {};
        return CornerReliefPlan{{}, std::move(trial), adjacent->bendIndex, gap};
    };
    double low = 0., high = 2. * thickness;
    auto best = makeTrial(high);
    if (!best)
        return {};
    constexpr int refinementSteps = 4;
    for (int step = 0; step < refinementSteps && !stop.stop_requested(); ++step) {
        const auto test = std::midpoint(low, high);
        if (auto trial = makeTrial(test)) {
            best = std::move(trial);
            high = test;
        } else {
            low = test;
        }
    }

    best->parentStripToRemove = boolean<BRepAlgoAPI_Cut>(parentStrip, window, tolerance, stop);
    if (best->parentStripToRemove.IsNull())
        return {};
    const bool contained = checkDirectedVolumeDifferences(
        best->replacement, untrimmedReplacement, tolerance, stop,
        [volumeBudget](bool reverse, double loss) {
            return reverse ? (loss > volumeBudget) : (loss <= volumeBudget);
        });
    if (!contained || stop.stop_requested())
        return {};
    return best;
}
} // namespace bending::cad
