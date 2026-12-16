#include "bending/cad/BendingDrawingBuilder.h"
#include "BendRecognizer.h"
#include "CrossBendCutouts.h"
#include "DrawingIsometricFill.h"
#include "DrawingOpenings.h"
#include "DrawingProfiles.h"
#include "DrawingRepeats.h"
#include "DrawingSections.h"
#include "DrawingTubeProfile.h"
#include "bending/cad/CadDocument.h"
#include "bending/cad/FlatPatternBuilder.h"
#include "bending/cad/occt/DocumentAccess.h"
#include "bending/cad/occt/FlatPatternAccess.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <HLRAlgo_EdgeIterator.hxx>
#include <HLRAlgo_Projector.hxx>
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_Data.hxx>
#include <HLRBRep_EdgeData.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <IntAna_QuadQuadGeo.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_HSequenceOfShape.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Pln.hxx>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <numbers>
#include <span>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace bending::cad {
namespace {
using namespace application;
struct Frame {
    gp_Dir u;
    gp_Dir v;
    gp_Dir normal;
};
std::size_t automaticBaseFace(const TopTools_IndexedMapOfShape &faces, std::stop_token stop) {
    struct Family {
        gp_Dir normal;
        double area;
        double largestArea;
        std::size_t face;
    };
    std::vector<Family> families;
    const auto greater = [](double a, double b) {
        return a > b + std::max(1e-8, std::max(a, b) * 1e-9);
    };
    for (int i = 1; i <= faces.Extent(); ++i) {
        if (stop.stop_requested())
            throw DrawingError{"Cancelled", true};
        const auto face = TopoDS::Face(faces(i));
        BRepAdaptor_Surface surface(face);
        if (surface.GetType() != GeomAbs_Plane)
            continue;
        GProp_GProps properties;
        BRepGProp::SurfaceProperties(face, properties);
        const double area = properties.Mass();
        if (!std::isfinite(area) || area <= 0)
            continue;
        const auto normal = surface.Plane().Axis().Direction();
        auto family = std::find_if(families.begin(), families.end(), [&](const auto &f) {
            return normal.IsParallel(f.normal, 1e-7);
        });
        if (family == families.end()) {
            families.push_back({normal, area, area, static_cast<std::size_t>(i)});
        } else {
            family->area += area;
            if (greater(area, family->largestArea)) {
                family->largestArea = area;
                family->face = static_cast<std::size_t>(i);
            }
        }
    }
    // A corrugated sheet can have a sloping facet larger than any single flat.
    // Prefer its predominant real plane family; never invent a bounding-box plane.
    const Family *best = nullptr;
    for (const auto &family : families)
        if (!best || greater(family.area, best->area) ||
            (!greater(best->area, family.area) && greater(family.largestArea, best->largestArea)))
            best = &family;
    return best ? best->face : 0;
}
DrawingPoint project(gp_Pnt p, const Frame &f) {
    const gp_Vec v(gp_Pnt(0, 0, 0), p);
    return {v.Dot(gp_Vec(f.u)), v.Dot(gp_Vec(f.v))};
}
std::array<double, 4> bounds(const TopoDS_Shape &shape, const Frame &frame,
                             gp_Pnt origin = gp_Pnt(0, 0, 0)) {
    gp_Trsf placement;
    placement.SetTransformation(gp_Ax3(origin, frame.normal, frame.u));
    const auto moved = BRepBuilderAPI_Transform(shape, placement, true).Shape();
    Bnd_Box box;
    BRepBndLib::AddOptimal(moved, box, false, false);
    if (box.IsVoid() || box.IsOpen())
        throw std::runtime_error("Cannot measure finite drawing bounds");
    const auto low = box.CornerMin(), high = box.CornerMax();
    return {low.X(), low.Y(), high.X(), high.Y()};
}
void overallWitnesses(const TopoDS_Shape &shape, const Frame &frame, DrawingDimension &dimension,
                      bool horizontal, std::stop_token stop) {
    std::array<DrawingPoint, 2> points;
    const std::array targets{dimension.start, dimension.end};
    const auto axis = horizontal ? frame.u : frame.v;
    try {
        Bnd_Box box;
        BRepBndLib::AddOptimal(shape, box, false, false);
        if (box.IsVoid() || box.IsOpen())
            return;
        const auto center = gp_Pnt((box.CornerMin().XYZ() + box.CornerMax().XYZ()) / 2);
        const double reach = box.CornerMin().Distance(box.CornerMax()) + 1;
        for (std::size_t i = 0; i < 2; ++i) {
            if (stop.stop_requested())
                throw DrawingError{"Cancelled", true};
            const double coordinate = horizontal ? targets[i].x : targets[i].y;
            // Keep the support plane outside the solid. A touching/intersecting plane
            // can produce an arbitrary zero-distance inner solution in OCCT.
            const double offset = std::max(1., dimension.valueMm * .01);
            const auto origin = center.Translated(
                gp_Vec(axis) * (coordinate + (i == 0 ? -offset : offset) -
                                gp_Vec(gp_Pnt(0, 0, 0), center).Dot(gp_Vec(axis))));
            const auto plane =
                BRepBuilderAPI_MakeFace(gp_Pln(origin, axis), -reach, reach, -reach, reach).Face();
            BRepExtrema_DistShapeShape distance(shape, plane);
            if (stop.stop_requested())
                throw DrawingError{"Cancelled", true};
            if (!distance.IsDone() || std::abs(distance.Value() - offset) > 1e-5 ||
                !distance.NbSolution())
                return;
            double closest = 1e100;
            for (int j = 1; j <= distance.NbSolution(); ++j) {
                const auto point = project(distance.PointOnShape1(j), frame);
                if (std::abs((horizontal ? point.x : point.y) - coordinate) > 1e-5)
                    continue;
                const double delta = std::hypot(point.x - targets[i].x, point.y - targets[i].y);
                if (delta < closest) {
                    closest = delta;
                    points[i] = point;
                }
            }
            if (closest == 1e100)
                return;
        }
        dimension.witnesses = points;
    } catch (const Standard_Failure &) {
        // Keep the measured projection if this optional contour attachment is unavailable.
    }
}
void overallDimensions(const TopoDS_Shape &shape, const Frame &frame, DrawingView &view,
                       std::stop_token stop, const DrawingView *prepared = nullptr) {
    for (bool horizontal : {true, false}) {
        const double span =
            horizontal ? view.maximum.x - view.minimum.x : view.maximum.y - view.minimum.y;
        if (!std::isfinite(span) || span <= 1e-7)
            continue;
        const auto equivalent = [&](const DrawingDimension &d) {
            if (std::abs(d.valueMm - span) > 1e-5)
                return false;
            const double first = horizontal ? d.start.x : d.start.y;
            const double last = horizontal ? d.end.x : d.end.y;
            const double low = horizontal ? view.minimum.x : view.minimum.y;
            const double high = horizontal ? view.maximum.x : view.maximum.y;
            return std::abs(horizontal ? d.start.y - d.end.y : d.start.x - d.end.x) < 1e-5 &&
                   std::abs(std::min(first, last) - low) < 1e-5 &&
                   std::abs(std::max(first, last) - high) < 1e-5;
        };
        if (std::any_of(view.dimensions.begin(), view.dimensions.end(), equivalent))
            continue;
        DrawingDimension dimension{view.minimum,
                                   horizontal ? DrawingPoint{view.maximum.x, view.minimum.y}
                                              : DrawingPoint{view.minimum.x, view.maximum.y},
                                   span,
                                   {}};
        if (prepared) {
            const auto found =
                std::find_if(prepared->dimensions.begin(), prepared->dimensions.end(),
                             [&](const auto &d) { return d.witnesses && equivalent(d); });
            if (found != prepared->dimensions.end()) {
                dimension.witnesses = found->witnesses;
                if ((horizontal ? found->start.x > found->end.x : found->start.y > found->end.y))
                    std::swap((*dimension.witnesses)[0], (*dimension.witnesses)[1]);
            }
        }
        if (!dimension.witnesses)
            overallWitnesses(shape, frame, dimension, horizontal, stop);
        view.dimensions.push_back(std::move(dimension));
    }
}
struct PlateCorner {
    TopoDS_Edge edge;
    gp_Pnt first, last, anchor, corner;
    DrawingContourCorners::Kind kind;
    double size;
};

std::vector<PlateCorner> plateCorners(const TopoDS_Face &face, const gp_Dir &normal,
                                      std::stop_token stop) {
    constexpr double tolerance = 1e-5;
    const auto wire = BRepTools::OuterWire(face);
    if (wire.IsNull() || !BRep_Tool::IsClosed(wire))
        return {};
    struct Segment {
        TopoDS_Edge edge;
        gp_Pnt first, last;
        bool line;
    };
    std::vector<Segment> segments;
    for (BRepTools_WireExplorer it(wire, face); it.More(); it.Next()) {
        if (stop.stop_requested())
            throw DrawingError{"Cancelled", true};
        if (segments.size() == 128)
            return {};
        const BRepAdaptor_Curve curve(it.Current());
        auto first = curve.Value(curve.FirstParameter()), last = curve.Value(curve.LastParameter());
        if (it.Current().Orientation() == TopAbs_REVERSED)
            std::swap(first, last);
        segments.push_back({it.Current(), first, last, curve.GetType() == GeomAbs_Line});
    }
    if (segments.size() < 4)
        return {};
    std::vector<PlateCorner> result;
    for (std::size_t i = 0; i < segments.size(); ++i) {
        const auto &before = segments[(i + segments.size() - 1) % segments.size()];
        const auto &at = segments[i];
        const auto &after = segments[(i + 1) % segments.size()];
        if (!before.line || !after.line || before.last.Distance(at.first) > tolerance ||
            after.first.Distance(at.last) > tolerance)
            continue;
        const gp_Vec incoming(before.first, before.last), outgoing(after.first, after.last);
        if (incoming.Magnitude() <= tolerance || outgoing.Magnitude() <= tolerance ||
            !gp_Dir(incoming).IsNormal(gp_Dir(outgoing), 1e-7))
            continue;
        const auto along = incoming.Normalized(), across = outgoing.Normalized();
        const gp_Vec diagonal(at.first, at.last);
        const double a = diagonal.Dot(along), b = diagonal.Dot(across);
        if (a <= tolerance || b <= tolerance || std::abs(a - b) > tolerance)
            continue;
        const auto corner = at.first.Translated(a * along);
        if (corner.Distance(at.last.Translated(-b * across)) > tolerance)
            continue;
        const BRepAdaptor_Curve curve(at.edge);
        auto kind = DrawingContourCorners::Kind::Chamfer45;
        double size = a;
        if (at.line) {
            // A long side between two short diagonal cuts is not a chamfer.
            if (!gp_Dir(diagonal).IsParallel(gp_Dir(along + across), 1e-6) ||
                a >= std::min(incoming.Magnitude(), outgoing.Magnitude()) - tolerance)
                continue;
        } else {
            if (curve.GetType() != GeomAbs_Circle ||
                std::abs(curve.LastParameter() - curve.FirstParameter() - std::numbers::pi / 2) >
                    1e-7)
                continue;
            const auto circle = curve.Circle();
            if (!circle.Axis().Direction().IsParallel(normal, 1e-7) ||
                std::abs(gp_Vec(circle.Location(), at.first).Dot(along)) > tolerance ||
                std::abs(gp_Vec(circle.Location(), at.last).Dot(across)) > tolerance ||
                std::abs(circle.Radius() - a) > tolerance)
                continue;
            kind = DrawingContourCorners::Kind::Round;
            size = circle.Radius();
        }
        const auto anchor = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
        const gp_Vec inward(corner, anchor);
        if (inward.Magnitude() <= tolerance ||
            BRepClass_FaceClassifier(face, corner, tolerance).State() != TopAbs_OUT ||
            BRepClass_FaceClassifier(face, anchor.Translated(.1 * inward), tolerance).State() !=
                TopAbs_IN)
            continue;
        result.push_back({at.edge, at.first, at.last, anchor, corner, kind, size});
    }
    return result;
}

std::vector<DrawingContourCorners> confirmedPlateCorners(const TopoDS_Shape &shape,
                                                         const TopoDS_Face &front,
                                                         const TopoDS_Face &back,
                                                         const Frame &frame, std::stop_token stop) {
    constexpr double tolerance = 1e-5;
    const BRepAdaptor_Surface frontSurface(front), backSurface(back);
    if (frontSurface.GetType() != GeomAbs_Plane || backSurface.GetType() != GeomAbs_Plane ||
        !frontSurface.Plane().Axis().Direction().IsParallel(frame.normal, 1e-7) ||
        !backSurface.Plane().Axis().Direction().IsParallel(frame.normal, 1e-7))
        return {};
    const auto first = plateCorners(front, frame.normal, stop);
    if (first.empty())
        return {};
    const auto second = plateCorners(back, frame.normal, stop);
    if (second.empty())
        return {};
    const auto frontPlane = frontSurface.Plane(), backPlane = backSurface.Plane();
    const gp_Vec normal(frame.normal);
    const auto offset = gp_Vec(frontPlane.Location(), backPlane.Location()).Dot(normal) * normal;
    TopTools_IndexedDataMapOfShapeListOfShape neighbors;
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, neighbors);
    std::vector<DrawingContourCorners> result;
    for (const auto &a : first) {
        if (stop.stop_requested())
            throw DrawingError{"Cancelled", true};
        const auto start = a.first.Translated(offset), end = a.last.Translated(offset);
        const PlateCorner *match = nullptr;
        for (const auto &b : second) {
            if (a.kind != b.kind || std::abs(a.size - b.size) > tolerance ||
                a.anchor.Translated(offset).Distance(b.anchor) > tolerance ||
                !((start.Distance(b.first) <= tolerance && end.Distance(b.last) <= tolerance) ||
                  (start.Distance(b.last) <= tolerance && end.Distance(b.first) <= tolerance)))
                continue;
            if (match) {
                match = nullptr;
                break;
            }
            match = &b;
        }
        if (!match)
            continue;
        int sharedWalls = 0;
        for (const auto &neighbor : neighbors.FindFromKey(a.edge))
            for (const auto &opposite : neighbors.FindFromKey(match->edge)) {
                if (!neighbor.IsSame(opposite))
                    continue;
                const BRepAdaptor_Surface wall(TopoDS::Face(neighbor));
                if (a.kind == DrawingContourCorners::Kind::Round)
                    sharedWalls +=
                        wall.GetType() == GeomAbs_Cylinder &&
                        wall.Cylinder().Axis().Direction().IsParallel(frame.normal, 1e-7) &&
                        std::abs(wall.Cylinder().Radius() - a.size) <= tolerance;
                else
                    sharedWalls += wall.GetType() == GeomAbs_Plane &&
                                   wall.Plane().Axis().Direction().IsNormal(frame.normal, 1e-7);
            }
        if (sharedWalls != 1)
            continue;
        auto group = std::find_if(result.begin(), result.end(), [&](const auto &g) {
            return g.kind == a.kind && std::abs(g.sizeMm - a.size) <= tolerance;
        });
        if (group == result.end())
            group = result.insert(result.end(), {a.kind, a.size, {}});
        const BRepAdaptor_Curve curve(a.edge);
        std::vector<std::pair<DrawingPoint, DrawingPoint>> rays;
        const gp_Vec chamferOutward(a.anchor, a.corner);
        for (double fraction : {.5, .3, .7, .15, .85}) {
            const auto point =
                curve.Value(curve.FirstParameter() +
                            fraction * (curve.LastParameter() - curve.FirstParameter()));
            const auto outward = a.kind == DrawingContourCorners::Kind::Round
                                     ? gp_Vec(curve.Circle().Location(), point)
                                     : chamferOutward;
            rays.emplace_back(project(point, frame), project(point.Translated(outward), frame));
        }
        group->corners.push_back(std::move(rays));
    }
    return result;
}

std::vector<DrawingDimension> contourStepDimensions(const TopoDS_Face &face, const Frame &frame,
                                                    const DrawingView &view, std::stop_token stop) {
    struct Run {
        DrawingPoint first, last;
        bool horizontal;
        std::optional<DrawingPoint> roundingBefore;
    };
    constexpr double tolerance = 1e-5;
    const auto withinTolerance = [](double a, double b) { return std::abs(a - b) <= tolerance; };
    const auto wire = BRepTools::OuterWire(face);
    if (wire.IsNull() || !BRep_Tool::IsClosed(wire))
        return {};
    std::vector<Run> runs;
    std::optional<DrawingPoint> rounding;
    const auto direction = [](const Run &run) {
        return run.horizontal ? run.last.x - run.first.x : run.last.y - run.first.y;
    };
    const auto continuous = [&](const Run &a, const Run &b) {
        return !b.roundingBefore && a.horizontal == b.horizontal &&
               direction(a) * direction(b) > 0 && withinTolerance(a.last.x, b.first.x) &&
               withinTolerance(a.last.y, b.first.y);
    };
    std::size_t edgeCount = 0;
    for (BRepTools_WireExplorer e(wire, face); e.More(); e.Next()) {
        if (stop.stop_requested())
            throw DrawingError{"Cancelled", true};
        if (++edgeCount > 128)
            return {};
        const BRepAdaptor_Curve curve(e.Current());
        if (curve.GetType() == GeomAbs_Circle && !rounding &&
            withinTolerance(curve.LastParameter() - curve.FirstParameter(), std::numbers::pi / 2)) {
            rounding = project(curve.Circle().Location(), frame);
            continue;
        }
        if (curve.GetType() != GeomAbs_Line)
            return {};
        auto a = project(curve.Value(curve.FirstParameter()), frame);
        auto b = project(curve.Value(curve.LastParameter()), frame);
        if (e.Current().Orientation() == TopAbs_REVERSED)
            std::swap(a, b);
        const bool horizontal = withinTolerance(a.y, b.y), vertical = withinTolerance(a.x, b.x);
        if (horizontal == vertical)
            return {};
        const Run run{a, b, horizontal, std::exchange(rounding, std::nullopt)};
        if (!runs.empty() && continuous(runs.back(), run))
            runs.back().last = b;
        else
            runs.push_back(run);
    }
    if (runs.size() < 4 || (rounding && runs.front().roundingBefore))
        return {};
    if (rounding)
        runs.front().roundingBefore = rounding;
    if (continuous(runs.back(), runs.front())) {
        runs.front().first = runs.back().first;
        runs.front().roundingBefore = runs.back().roundingBefore;
        runs.pop_back();
    }
    // Intersect the straight supports at each corner. At a fillet the
    // intersection defines the nominal step, while witnesses stay on real edges.
    const auto tangent = [&](const Run &r, DrawingPoint end, DrawingPoint center) {
        return r.horizontal ? withinTolerance(end.x, center.x) : withinTolerance(end.y, center.y);
    };
    std::vector<DrawingPoint> corners;
    const auto count = runs.size();
    for (std::size_t i = 0; i < count; ++i) {
        const auto &before = runs[(i + count - 1) % count], &after = runs[i];
        if (before.horizontal == after.horizontal)
            return {};
        if (const auto c = after.roundingBefore) {
            if (!tangent(before, before.last, *c) || !tangent(after, after.first, *c))
                return {};
        } else if (!withinTolerance(before.last.x, after.first.x) ||
                   !withinTolerance(before.last.y, after.first.y))
            return {};
        corners.push_back(before.horizontal ? DrawingPoint{after.first.x, before.last.y}
                                            : DrawingPoint{before.last.x, after.first.y});
    }
    double area = 0;
    for (std::size_t i = 0; i < count; ++i) {
        const auto a = corners[i], b = corners[(i + 1) % count];
        area += (a.x - view.minimum.x) * (b.y - view.minimum.y) -
                (b.x - view.minimum.x) * (a.y - view.minimum.y);
    }
    if (!std::isfinite(area) || std::abs(area) <= tolerance)
        return {};
    const auto reentrant = [&](std::size_t i) {
        const auto &a = runs[(i + count - 1) % count], &b = runs[i];
        const double cross = direction(a) * direction(b) * (a.horizontal ? 1 : -1);
        return (cross < 0) != (area < 0);
    };
    std::vector<DrawingDimension> dimensions;
    for (std::size_t i = 0; i < count; ++i) {
        const auto next = (i + 1) % count;
        if (!reentrant(i) && !reentrant(next))
            continue;
        const bool horizontal = runs[i].horizontal;
        const auto coordinate = [horizontal](DrawingPoint p) { return horizontal ? p.x : p.y; };
        auto a = corners[i], b = corners[next];
        auto first = runs[(i + count - 1) % count].last, last = runs[next].first;
        if (coordinate(a) > coordinate(b)) {
            std::swap(a, b);
            std::swap(first, last);
        }
        const auto value = coordinate(b) - coordinate(a);
        const auto fullSpan = coordinate(view.maximum) - coordinate(view.minimum);
        if (value <= tolerance || withinTolerance(value, fullSpan) ||
            std::any_of(dimensions.begin(), dimensions.end(), [&](const auto &d) {
                const bool sameAxis = withinTolerance(d.start.y, d.end.y) == horizontal;
                return sameAxis && withinTolerance(coordinate(d.start), coordinate(a)) &&
                       withinTolerance(coordinate(d.end), coordinate(b));
            }))
            continue;
        dimensions.push_back({a, b, value, {}, std::array{first, last}});
    }
    return dimensions;
}
struct CircleArcs {
    DrawingPoint center;
    double radius;
    std::vector<std::array<double, 2>> intervals;
};
void circleArc(const BRepAdaptor_Curve &curve, std::vector<CircleArcs> &circles) {
    const auto circle = curve.Circle();
    const auto c = circle.Location();
    auto found = std::find_if(circles.begin(), circles.end(), [&](const auto &old) {
        return std::hypot(old.center.x - c.X(), old.center.y - c.Y()) < 1e-5 &&
               std::abs(old.radius - circle.Radius()) < 1e-5;
    });
    if (found == circles.end()) {
        circles.push_back({{c.X(), c.Y()}, circle.Radius(), {}});
        found = std::prev(circles.end());
    }
    constexpr double full = 2 * std::numbers::pi;
    const auto point = curve.Value(curve.FirstParameter());
    double start = std::atan2(point.Y() - c.Y(), point.X() - c.X());
    const double span = curve.LastParameter() - curve.FirstParameter();
    if (circle.Axis().Direction().Z() < 0)
        start -= span;
    start = std::fmod(start, full);
    if (start < 0)
        start += full;
    if (span >= full - 1e-7)
        found->intervals.push_back({0, full});
    else {
        found->intervals.push_back({start, std::min(full, start + span)});
        if (start + span > full)
            found->intervals.push_back({0, start + span - full});
    }
}
void contours(const TopoDS_Shape &shape, bool hidden, DrawingView &view, std::size_t &budget,
              std::stop_token stop, std::vector<CircleArcs> *circles = nullptr) {
    for (TopExp_Explorer e(shape, TopAbs_EDGE); e.More(); e.Next()) {
        if (stop.stop_requested())
            throw DrawingError{"Cancelled", true};
        BRepAdaptor_Curve curve(TopoDS::Edge(e.Current()));
        DrawingPath path;
        path.hidden = hidden;
        if (curve.GetType() == GeomAbs_Line) {
            const auto a = curve.Value(curve.FirstParameter()),
                       b = curve.Value(curve.LastParameter());
            path.points = {{a.X(), a.Y()}, {b.X(), b.Y()}};
        } else {
            GCPnts_QuasiUniformDeflection sample(curve, .02, GeomAbs_C0);
            if (!sample.IsDone() || sample.NbPoints() < 2 || sample.NbPoints() > 4096)
                throw std::runtime_error(
                    "Cannot approximate a projected curve within drawing budget");
            for (int i = 1; i <= sample.NbPoints(); ++i) {
                const auto p = sample.Value(i);
                path.points.push_back({p.X(), p.Y()});
            }
            if (!hidden && circles && curve.GetType() == GeomAbs_Circle)
                circleArc(curve, *circles);
        }
        budget += path.points.size();
        if (budget > 200000)
            throw std::runtime_error("Drawing projection exceeds 200000 points");
        for (auto p : path.points)
            if (!std::isfinite(p.x) || !std::isfinite(p.y))
                throw std::runtime_error("Non-finite projected geometry");
        view.paths.push_back(std::move(path));
    }
}
TopTools_IndexedMapOfShape bendBoundaryEdges(const TopoDS_Shape &shape,
                                             const TopTools_IndexedMapOfShape &faces,
                                             const BendAnalysis &analysis, std::stop_token stop) {
    TopTools_IndexedMapOfShape result;
    if (analysis.bends.empty() && analysis.interiorContourDiagnostics.empty())
        return result;
    TopTools_IndexedDataMapOfShapeListOfShape parents;
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, parents);
    const auto collect = [&](const RecognizedBend &bend) {
        for (const auto faceId : {bend.innerFace, bend.outerFace}) {
            if (!faceId || faceId > static_cast<std::size_t>(faces.Extent()))
                continue;
            const auto surface = BRepAdaptor_Surface(TopoDS::Face(faces(static_cast<int>(faceId))));
            if (surface.GetType() != GeomAbs_Cylinder)
                continue;
            const auto axis = surface.Cylinder().Axis().Direction();
            for (TopExp_Explorer edges(faces(static_cast<int>(faceId)), TopAbs_EDGE); edges.More();
                 edges.Next()) {
                const auto &edge = edges.Current();
                const BRepAdaptor_Curve curve(TopoDS::Edge(edge));
                if (curve.GetType() != GeomAbs_Line ||
                    !curve.Line().Direction().IsParallel(axis, 1.e-6))
                    continue;
                for (const auto &wall : parents.FindFromKey(edge)) {
                    const auto id = static_cast<std::size_t>(faces.FindIndex(wall));
                    if (id && std::find(bend.flangeFaces.begin(), bend.flangeFaces.end(), id) !=
                                  bend.flangeFaces.end())
                        result.Add(edge);
                }
            }
        }
    };
    for (const auto &bend : analysis.bends) {
        if (stop.stop_requested())
            throw DrawingError{"Cancelled", true};
        collect(bend);
    }
    for (const auto &opening : analysis.interiorContourDiagnostics) {
        if (stop.stop_requested())
            throw DrawingError{"Cancelled", true};
        collect(opening.candidate);
    }
    return result;
}

std::vector<std::array<DrawingPoint, 2>>
visibleBendBoundaries(const TopTools_IndexedMapOfShape &edges, const Handle(HLRBRep_Data) & data,
                      const Frame &frame, std::stop_token stop) {
    constexpr std::size_t maximumFragments = 2048;
    std::vector<std::array<DrawingPoint, 2>> paths;
    if (data.IsNull())
        return paths;
    for (int edgeId = 1; edgeId <= edges.Extent(); ++edgeId) {
        if (stop.stop_requested())
            throw DrawingError{"Cancelled", true};
        const int index = data->EdgeMap().FindIndex(edges(edgeId));
        if (index == 0)
            continue;
        auto &edge = data->EDataArray().ChangeValue(index);
        // A sharp boundary already appears in the regular contour set.
        if (!edge.Selected() || edge.Vertical() || !edge.Rg1Line() || edge.RgNLine())
            continue;
        HLRAlgo_EdgeIterator visibility;
        for (visibility.InitVisible(edge.Status()); visibility.MoreVisible();
             visibility.NextVisible()) {
            double first, last;
            float firstTolerance, lastTolerance;
            visibility.Visible(first, firstTolerance, last, lastTolerance);
            const auto &curve = edge.Geometry();
            const auto a = project(curve.Value3D(first), frame);
            const auto b = project(curve.Value3D(last), frame);
            const double length = std::hypot(a.x - b.x, a.y - b.y);
            if (!std::isfinite(length) || length <= 1.e-7)
                continue;
            if (paths.size() == maximumFragments)
                return {};
            paths.push_back({a, b});
        }
    }
    return paths;
}

DrawingView viewOf(const TopoDS_Shape &shape, const Frame &f, std::size_t &budget,
                   std::stop_token stop, const std::vector<DrawingOpening> *openings = nullptr,
                   const TopTools_IndexedMapOfShape *bendEdges = nullptr) {
    if (stop.stop_requested())
        throw DrawingError{"Cancelled", true};
    Handle(HLRBRep_Algo) algo = new HLRBRep_Algo;
    algo->Add(shape);
    algo->Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), f.normal, f.u)));
    algo->Update();
    if (stop.stop_requested())
        throw DrawingError{"Cancelled", true};
    algo->Hide();
    if (stop.stop_requested())
        throw DrawingError{"Cancelled", true};
    HLRBRep_HLRToShape result(algo);
    DrawingView view;
    std::vector<CircleArcs> circles;
    const std::array visibleEdges{result.VCompound(), result.OutLineVCompound()};
    for (const auto &edges : visibleEdges)
        contours(edges, false, view, budget, stop, &circles);
    contours(result.HCompound(), true, view, budget, stop);
    contours(result.OutLineHCompound(), true, view, budget, stop);
    for (auto &circle : circles) {
        std::sort(circle.intervals.begin(), circle.intervals.end());
        double covered = 0;
        for (const auto interval : circle.intervals) {
            if (interval[0] > covered + 1e-6)
                break;
            covered = std::max(covered, interval[1]);
        }
        if (covered >= 2 * std::numbers::pi - 1e-6)
            view.circleCenters.push_back({circle.center, circle.radius});
    }
    if (view.paths.empty())
        throw std::runtime_error("HLR produced no drawing contours");
    if (bendEdges && !bendEdges->IsEmpty()) {
        try {
            view.bendBoundaries = visibleBendBoundaries(*bendEdges, algo->DataStructure(), f, stop);
        } catch (const Standard_Failure &) {
            // The regular vector view remains usable if optional detail is unavailable.
        }
    }
    const auto b = bounds(shape, f);
    view.minimum = {b[0], b[1]};
    view.maximum = {b[2], b[3]};
    if (openings) {
        BRep_Builder builder;
        TopoDS_Compound visible;
        builder.MakeCompound(visible);
        for (const auto &edges : visibleEdges)
            if (!edges.IsNull())
                builder.Add(visible, edges);
        addDrawingOpenings(*openings, gp_Ax2(gp_Pnt(0, 0, 0), f.normal, f.u), visible, view, stop);
    }
    return view;
}
Frame projectionFrame(const gp_Ax2 &basis, bool reverse = false) {
    return {basis.XDirection(), reverse ? basis.YDirection().Reversed() : basis.YDirection(),
            reverse ? basis.Direction().Reversed() : basis.Direction()};
}

bool containsOpposedBore(const DrawingView &view, std::size_t pair) {
    return std::any_of(view.opposedTubeBores.begin(), view.opposedTubeBores.end(),
                       [pair](const auto &bore) { return bore.pair == pair; });
}

bool hasAdditionalTubeOpenings(const DrawingView &front, const DrawingView &back,
                               std::stop_token stop) {
    const auto samePoint = [](DrawingPoint a, DrawingPoint b) {
        return std::hypot(a.x - b.x, a.y + b.y) < 1e-5;
    };
    const auto checkpoint = [&] {
        if (stop.stop_requested())
            throw DrawingError{"Cancelled", true};
    };
    if (back.hasIndependentTubeWallOpenings ||
        std::any_of(back.opposedTubeBores.begin(), back.opposedTubeBores.end(),
                    [&](const auto &bore) { return !containsOpposedBore(front, bore.pair); }))
        return true;
    if (std::any_of(back.holeDiameters.begin(), back.holeDiameters.end(), [&](const auto &hole) {
            checkpoint();
            return std::none_of(front.holeDiameters.begin(), front.holeDiameters.end(),
                                [&](const auto &known) {
                                    return samePoint(known.first, hole.first) &&
                                           std::abs(known.second - hole.second) < 1e-5;
                                });
        }))
        return true;
    const auto sameAxis = [&](DrawingPoint a, DrawingPoint ac, DrawingPoint b, DrawingPoint bc) {
        const DrawingPoint av{a.x - ac.x, a.y - ac.y}, bv{b.x - bc.x, b.y - bc.y};
        return samePoint(av, bv) || samePoint(av, {-bv.x, -bv.y});
    };
    return std::any_of(back.openingAxes.begin(), back.openingAxes.end(), [&](const auto &axes) {
        checkpoint();
        return std::none_of(
            front.openingAxes.begin(), front.openingAxes.end(), [&](const auto &known) {
                return samePoint(known.center, axes.center) && known.obround == axes.obround &&
                       sameAxis(known.first, known.center, axes.first, axes.center) &&
                       sameAxis(known.second, known.center, axes.second, axes.center);
            });
    });
}

void tubeViewArrow(DrawingView &reference, const gp_Ax2 &frame, const gp_Dir &direction,
                   const char *name) {
    const double dx = direction.Dot(frame.XDirection()), dy = direction.Dot(frame.YDirection());
    reference.viewArrows.push_back({{(reference.minimum.x + reference.maximum.x) / 2 +
                                         dx * (reference.maximum.x - reference.minimum.x) / 2,
                                     (reference.minimum.y + reference.maximum.y) / 2 +
                                         dy * (reference.maximum.y - reference.minimum.y) / 2},
                                    {-dx, -dy},
                                    name});
}

void addTubeReverseViews(BendingDrawing &drawing, const TopoDS_Shape &shape,
                         const DrawingTubeGeometry &tube, const std::array<gp_Ax2, 3> &frames,
                         const std::vector<DrawingOpening> &openings, std::size_t &budget,
                         std::stop_token stop) {
    auto &views = *drawing.classicalViews;
    constexpr std::array names{"Г", "Ц", "Ч"};
    const auto *notch =
        tube.compoundEnd && tube.compoundEnd->notch ? &*tube.compoundEnd->notch : nullptr;
    for (std::size_t i = 0; i < frames.size(); ++i) {
        const auto backFrame = projectionFrame(frames[i], true);
        const bool notchFacesBack = notch && notch->outward.IsEqual(backFrame.normal, 1e-7);
        const bool mayMeasureOpenings =
            std::any_of(openings.begin(), openings.end(), [&](const auto &opening) {
                if (!opening.tubeOutward)
                    return opening.normal.IsParallel(backFrame.normal, 1e-7);
                return opening.tubeOutward->IsEqual(backFrame.normal, 1e-7) &&
                       (!opening.opposedBorePair ||
                        !containsOpposedBore(views[i], *opening.opposedBorePair));
            });
        if (!notchFacesBack && !mayMeasureOpenings)
            continue;
        auto localBudget = budget;
        DrawingView back;
        try {
            back = viewOf(shape, backFrame, localBudget, stop, &openings);
        } catch (const Standard_Failure &) {
            continue;
        } catch (const std::runtime_error &) {
            // An optional projection may exceed the remaining point budget.
            continue;
        }
        const bool showNotch =
            notchFacesBack &&
            drawingTubeVisibleEdge(
                project(gp_Pnt((notch->rearEdge[0].XYZ() + notch->rearEdge[1].XYZ()) / 2),
                        backFrame),
                back, stop);
        if (!showNotch && !hasAdditionalTubeOpenings(views[i], back, stop))
            continue;
        back.reverseProjection = true;
        drawing.auxiliaryViews.push_back({std::move(back), names[i], i});
        budget = localBudget;

        const std::size_t reference = i == 0 ? 1 : 0;
        tubeViewArrow(views[reference], frames[reference], backFrame.normal, names[i]);
    }
}

void addMissingTubeWallViews(BendingDrawing &drawing, const TopoDS_Shape &shape,
                             const DrawingTubeGeometry &tube, const std::array<gp_Ax2, 3> &frames,
                             const std::vector<DrawingOpening> &openings, std::size_t &budget,
                             std::stop_token stop) {
    if (!tube.planarWalls)
        return;
    auto &views = *drawing.classicalViews;
    constexpr std::array names{"Д", "Е", "Ж", "И"};
    for (std::size_t i = 0; i < tube.planarWalls->size(); ++i) {
        const auto &wall = (*tube.planarWalls)[i];
        if (std::any_of(frames.begin(), frames.end(), [&](const auto &basis) {
                return wall.outward.IsParallel(basis.Direction(), 1e-7);
            }))
            continue;
        const auto hasNewOpening =
            std::any_of(openings.begin(), openings.end(), [&](const auto &o) {
                if (o.supportFace != wall.outerFace)
                    return false;
                return !o.opposedBorePair ||
                       std::none_of(drawing.auxiliaryViews.begin(), drawing.auxiliaryViews.end(),
                                    [&](const auto &view) {
                                        return containsOpposedBore(view.view, *o.opposedBorePair);
                                    });
            });
        if (!hasNewOpening)
            continue;
        const Frame frame{tube.axis, wall.outward.Crossed(tube.axis), wall.outward};
        auto localBudget = budget;
        try {
            auto view = viewOf(shape, frame, localBudget, stop, &openings);
            if (!view.visibleOpeningCount)
                continue;
            overallDimensions(shape, frame, view, stop);
            const auto reference =
                std::min_element(frames.begin(), frames.end(), [&](const auto &a, const auto &b) {
                    return std::abs(a.Direction().Dot(wall.outward)) <
                           std::abs(b.Direction().Dot(wall.outward));
                });
            const auto index = static_cast<std::size_t>(reference - frames.begin());
            tubeViewArrow(views[index], *reference, wall.outward, names[i]);
            drawing.auxiliaryViews.push_back({std::move(view), names[i], index, {}, false, i});
            budget = localBudget;
        } catch (const Standard_Failure &) {
            // The general projections stay usable if this optional projection fails.
        } catch (const std::runtime_error &) {
            // Respect the shared projection point budget.
        }
    }
}

struct TubeDetailProjection {
    Frame frame;
    DrawingView view;
    std::size_t points;
};

std::optional<DrawingView>
tubeLocalDetail(const TopoDS_Shape &shape, const Frame &frame, std::span<const DrawingPoint> points,
                double wall, const std::array<gp_Ax2, 3> &frames,
                const std::array<DrawingView, 3> &views, std::size_t &budget, std::stop_token stop,
                const DrawingView *reverse = nullptr, bool strip = false,
                std::vector<TubeDetailProjection> *projections = nullptr) {
    const auto aligned = std::find_if(frames.begin(), frames.end(), [&](const auto &source) {
        return source.Direction().IsEqual(frame.normal, 1e-7);
    });
    const auto xs =
        std::minmax_element(points.begin(), points.end(), [](auto a, auto b) { return a.x < b.x; });
    const auto ys =
        std::minmax_element(points.begin(), points.end(), [](auto a, auto b) { return a.y < b.y; });
    const DrawingPoint middle{(xs.first->x + xs.second->x) / 2, (ys.first->y + ys.second->y) / 2};
    const double width = (xs.second->x - xs.first->x) / 2;
    const double height = (ys.second->y - ys.first->y) / 2;
    const double margin = std::max(6., 3 * wall);
    const double radius = std::hypot(width, height);
    const double halfWidth = (strip ? width : radius) + margin;
    const double halfHeight = strip ? height : radius + margin;
    DrawingView detail;
    detail.tubeEndStrip = strip;
    detail.minimum = {middle.x - halfWidth, middle.y - halfHeight};
    detail.maximum = {middle.x + halfWidth, middle.y + halfHeight};

    const auto collect = [&](const DrawingView &source, auto map) {
        for (const auto &path : source.paths) {
            DrawingPath run;
            run.hidden = path.hidden;
            const auto flush = [&] {
                if (run.points.empty())
                    return;
                budget += run.points.size();
                if (budget > 200000)
                    throw std::runtime_error("Drawing projection exceeds 200000 points");
                detail.paths.push_back({std::move(run.points), run.hidden});
                run.points.clear();
            };
            for (std::size_t i = 1; i < path.points.size(); ++i) {
                if (stop.stop_requested())
                    throw DrawingError{"Cancelled", true};
                const auto a = map(path.points[i - 1]), b = map(path.points[i]);
                if (std::max(a.x, b.x) < detail.minimum.x ||
                    std::min(a.x, b.x) > detail.maximum.x ||
                    std::max(a.y, b.y) < detail.minimum.y ||
                    std::min(a.y, b.y) > detail.maximum.y) {
                    flush();
                    continue;
                }
                if (run.points.empty())
                    run.points.push_back(a);
                run.points.push_back(b);
            }
            flush();
        }
    };
    const auto collectAligned = [&](const DrawingView &source, const Frame &basis) {
        const double ux = basis.u.Dot(frame.u), uy = basis.v.Dot(frame.u),
                     vx = basis.u.Dot(frame.v), vy = basis.v.Dot(frame.v);
        collect(source, [&](DrawingPoint at) {
            return DrawingPoint{ux * at.x + uy * at.y, vx * at.x + vy * at.y};
        });
    };
    if (aligned != frames.end()) {
        collectAligned(views[static_cast<std::size_t>(aligned - frames.begin())],
                       projectionFrame(*aligned));
    } else if (reverse) {
        const auto opposite = std::find_if(frames.begin(), frames.end(), [&](const auto &source) {
            return source.Direction().IsOpposite(frame.normal, 1e-7);
        });
        collectAligned(*reverse, projectionFrame(*opposite, true));
    } else if (projections) {
        const auto available =
            std::find_if(projections->begin(), projections->end(), [&](const auto &entry) {
                return frame.u.IsEqual(entry.frame.u, 1e-12) &&
                       frame.v.IsEqual(entry.frame.v, 1e-12) &&
                       frame.normal.IsEqual(entry.frame.normal, 1e-12);
            });
        if (available == projections->end()) {
            const auto before = budget;
            auto source = viewOf(shape, frame, budget, stop);
            projections->push_back({frame, std::move(source), budget - before});
            collect(projections->back().view, [](DrawingPoint at) { return at; });
        } else {
            // Preserve the previous per-view projection budget even on reuse.
            budget += available->points;
            if (budget > 200000)
                throw std::runtime_error("Drawing projection exceeds 200000 points");
            collect(available->view, [](DrawingPoint at) { return at; });
        }
    } else {
        const auto source = viewOf(shape, frame, budget, stop);
        collect(source, [](DrawingPoint at) { return at; });
    }
    if (detail.paths.empty())
        return {};
    return detail;
}

void addTubeDimension(DrawingView &view, DrawingPoint first, DrawingPoint last, bool axial) {
    const double value = axial ? std::abs(last.x - first.x) : std::abs(last.y - first.y);
    const auto datum = axial ? DrawingPoint{first.x, std::min(first.y, last.y)}
                             : DrawingPoint{std::max(first.x, last.x), first.y};
    const auto limit = axial ? DrawingPoint{last.x, datum.y} : DrawingPoint{datum.x, last.y};
    view.dimensions.push_back({datum, limit, value, {}, std::array{first, last}});
}

// View the planar cut edge-on and dimension its actual axial span.
std::optional<DrawingView> tubeEndDetail(const TopoDS_Shape &shape, const TopoDS_Shape &end,
                                         const gp_Dir &normal, const gp_Dir &right, double degrees,
                                         double wall, const std::array<gp_Ax2, 3> &frames,
                                         const std::array<DrawingView, 3> &views,
                                         std::size_t &budget, std::stop_token stop,
                                         std::optional<bool> leftEnd = {}) {
    const gp_Dir slope(gp_Vec(normal) - gp_Vec(right) * normal.Dot(right));
    Frame frame{right, slope, right.Crossed(slope)};
    const auto opposite = std::find_if(frames.begin(), frames.end(), [&](const auto &source) {
        return source.Direction().IsOpposite(frame.normal, 1e-7);
    });
    if (opposite != frames.end()) {
        frame.normal.Reverse();
        frame.v.Reverse();
    }
    const auto cut = bounds(end, frame);
    const double span = cut[2] - cut[0], height = cut[3] - cut[1];
    if (span <= 1e-5 || height <= 1e-5 ||
        std::abs(span - height * std::tan(degrees * std::numbers::pi / 180)) > 1e-5)
        return {};
    const bool rises = normal.Dot(right) * normal.Dot(frame.v) < 0;
    const DrawingPoint first{cut[0], rises ? cut[1] : cut[3]};
    const DrawingPoint last{cut[2], rises ? cut[3] : cut[1]};
    auto detail =
        tubeLocalDetail(shape, frame, std::array{first, last}, wall, frames, views, budget, stop);
    if (!detail)
        return {};
    if (leftEnd) {
        // Keep the angular and axial annotations on opposite sides of the cut.
        const auto origin = *leftEnd ? first : last, otherPoint = *leftEnd ? last : first;
        const auto ray = DrawingPoint{2 * origin.x - otherPoint.x, 2 * origin.y - otherPoint.y};
        detail->angles.push_back(
            {origin, ray, {origin.x, ray.y}, degrees * std::numbers::pi / 180});
        detail->dimensions.push_back(
            {{first.x, otherPoint.y}, {last.x, otherPoint.y}, span, {}, std::array{first, last}});
    } else {
        addTubeDimension(*detail, first, last, true);
        detail->tubeCuts.push_back({{(first.x + last.x) / 2, (first.y + last.y) / 2}, degrees});
    }
    return detail;
}

DrawingTubeCutLocation tubeFeatureLocation(const std::array<gp_Ax2, 3> &frames,
                                           const gp_Dir &normal, const gp_Pnt &point) {
    const auto score = [&](const gp_Ax2 &frame) {
        const double d = normal.Dot(frame.Direction());
        return std::abs(d) + 1e-4 * d;
    };
    const auto at =
        std::max_element(frames.begin(), frames.end(),
                         [&](const auto &a, const auto &b) { return score(a) < score(b); });
    return {static_cast<std::size_t>(at - frames.begin()),
            project(point, {at->XDirection(), at->YDirection(), at->Direction()})};
}

void publishTubeDetail(BendingDrawing &drawing, DrawingView detail,
                       std::optional<DrawingTubeCutLocation> location, std::string name,
                       std::size_t end, DrawingView *reference = nullptr, bool notch = false) {
    if (location) {
        auto &view = reference ? *reference : (*drawing.classicalViews)[location->projection];
        view.detailLocators.push_back(
            {location->anchor, (detail.maximum.x - detail.minimum.x) / 2, name});
    }
    drawing.auxiliaryViews.push_back(
        {std::move(detail), std::move(name), location ? location->projection : 0, end, notch});
}

void addTubeCompoundDetails(BendingDrawing &drawing, const TopoDS_Shape &shape,
                            const TopTools_IndexedMapOfShape &faces,
                            const DrawingTubeGeometry &tube, const gp_Dir &right, bool reversed,
                            const std::array<gp_Ax2, 3> &frames, std::size_t &budget,
                            std::stop_token stop) {
    if (!tube.compoundEnd)
        return;
    const auto &end = *tube.compoundEnd;
    const auto &views = *drawing.classicalViews;
    if (!end.bevelFaces.empty()) {
        auto localBudget = budget;
        BRep_Builder builder;
        TopoDS_Compound cut;
        builder.MakeCompound(cut);
        for (int index : end.bevelFaces)
            builder.Add(cut, faces(index));
        const auto plane =
            BRepAdaptor_Surface(TopoDS::Face(faces(end.bevelFaces.front())), false).Plane();
        const auto normal = plane.Axis().Direction();
        const double degrees =
            std::atan2(gp_Vec(right).CrossMagnitude(gp_Vec(normal)), std::abs(right.Dot(normal))) *
            180 / std::numbers::pi;
        const auto shown = reversed ? 1 - end.axialSide : end.axialSide;
        if (auto detail = tubeEndDetail(shape, cut, normal, right, degrees, tube.profile.wallMm,
                                        frames, views, localBudget, stop, shown == 0)) {
            Bnd_Box box;
            BRepBndLib::AddOptimal(cut, box, false, false);
            const gp_Pnt extentCenter((box.CornerMin().XYZ() + box.CornerMax().XYZ()) / 2);
            const auto center = extentCenter.Translated(
                gp_Vec(normal) * gp_Vec(extentCenter, plane.Location()).Dot(gp_Vec(normal)));
            const auto location = tubeFeatureLocation(frames, right.Crossed(normal), center);
            publishTubeDetail(drawing, std::move(*detail), location, shown == 0 ? "А" : "Б",
                              end.axialSide);
            budget = localBudget;
        }
    }
    if (end.notch) {
        auto localBudget = budget;
        const auto &slot = *end.notch;
        const Frame frame{right, slot.outward.Crossed(right), slot.outward};
        const auto first = project(slot.rearEdge[0], frame),
                   last = project(slot.rearEdge[1], frame);
        const auto datum = project(slot.endDatum, frame), side = project(slot.sideDatum, frame);
        const auto aligned = std::find_if(frames.begin(), frames.end(), [&](const auto &source) {
            return source.Direction().IsParallel(frame.normal, 1e-7);
        });
        const auto projection = static_cast<std::size_t>(aligned - frames.begin());
        auto *reference =
            projection < frames.size() ? &(*drawing.classicalViews)[projection] : nullptr;
        DrawingView *reverse = nullptr;
        if (reference && aligned->Direction().IsOpposite(frame.normal, 1e-7)) {
            const auto opposite = std::find_if(
                drawing.auxiliaryViews.begin(), drawing.auxiliaryViews.end(), [&](const auto &aux) {
                    return aux.projection == projection && aux.view.reverseProjection;
                });
            reverse = opposite == drawing.auxiliaryViews.end() ? nullptr : &opposite->view;
            reference = reverse;
        }
        if (auto detail =
                tubeLocalDetail(shape, frame, std::array{first, last, datum, side},
                                tube.profile.wallMm, frames, views, localBudget, stop, reverse)) {
            const auto closest =
                std::abs(first.y - side.y) < std::abs(last.y - side.y) ? first : last;
            addTubeDimension(*detail, first, last, false);
            addTubeDimension(*detail, side, closest, false);
            addTubeDimension(*detail, datum, closest, true);
            const gp_Pnt center((slot.rearEdge[0].XYZ() + slot.rearEdge[1].XYZ()) / 2);
            std::optional<DrawingTubeCutLocation> location;
            if (reference) {
                const auto at = project(center, projectionFrame(*aligned, reverse != nullptr));
                if (drawingTubeVisibleEdge(at, *reference, stop))
                    location = DrawingTubeCutLocation{projection, at};
            }
            publishTubeDetail(drawing, std::move(*detail), location, "В", end.axialSide, reference,
                              true);
            budget = localBudget;
        }
    }
}

void addTubeReliefDetails(BendingDrawing &drawing, const TopoDS_Shape &shape,
                          const TopTools_IndexedMapOfShape &faces, const DrawingTubeGeometry &tube,
                          DrawingTubeBreaks *breaks, const gp_Dir &right, bool reversed,
                          const std::array<gp_Ax2, 3> &frames, std::size_t &budget,
                          std::stop_token stop) {
    const auto &reliefs = *tube.endReliefs;
    auto &views = *drawing.classicalViews;
    std::vector<TubeDetailProjection> projections;
    const auto plane = [&](int index) {
        return BRepAdaptor_Surface(TopoDS::Face(faces(index)), false).Plane();
    };
    constexpr double tolerance = 1e-5;
    for (std::size_t end = 0; end < reliefs.rimFaces.size(); ++end) {
        if (reliefs.mirrorStation && end == 1)
            break;
        const auto &rim = reliefs.rimFaces[end];
        BRep_Builder builder;
        TopoDS_Compound outline;
        builder.MakeCompound(outline);
        std::vector<std::pair<int, gp_Dir>> supports;
        bool hasCurvedCut = false;
        for (int index : rim) {
            const auto face = TopoDS::Face(faces(index));
            builder.Add(outline, face);
            const BRepAdaptor_Surface surface(face, false);
            if (surface.GetType() != GeomAbs_Plane) {
                hasCurvedCut = true;
                continue;
            }
            const auto cutPlane = surface.Plane();
            auto outward = cutPlane.XAxis().Direction().Crossed(cutPlane.YAxis().Direction());
            if (face.Orientation() == TopAbs_REVERSED)
                outward.Reverse();
            supports.emplace_back(index, outward);
        }
        const auto score = [&](const DrawingTubeWall &wall) {
            const auto count = std::count_if(supports.begin(), supports.end(), [&](const auto &s) {
                return !s.second.IsParallel(right, tolerance) &&
                       s.second.IsNormal(wall.outward, tolerance);
            });
            return std::tuple{count, frames[0].Direction().Dot(wall.outward),
                              frames[1].Direction().Dot(wall.outward)};
        };
        const auto wall =
            std::max_element(tube.planarWalls->begin(), tube.planarWalls->end(),
                             [&](const auto &a, const auto &b) { return score(a) < score(b); });
        const auto edgeOn = [&](const gp_Dir &normal) {
            const gp_Dir transverse(gp_Vec(normal) - gp_Vec(right) * normal.Dot(right));
            const auto candidate = right.Crossed(transverse);
            return std::tuple{frames[0].Direction().Dot(candidate),
                              frames[1].Direction().Dot(candidate)} <
                           std::tuple{frames[0].Direction().Dot(candidate.Reversed()),
                                      frames[1].Direction().Dot(candidate.Reversed())}
                       ? candidate.Reversed()
                       : candidate;
        };
        std::vector<gp_Dir> directions{wall->outward};
        if (std::get<0>(score(*wall)) == 0) {
            const auto slope = std::find_if(supports.begin(), supports.end(), [&](const auto &s) {
                return !s.second.IsParallel(right, tolerance);
            });
            if (slope != supports.end())
                directions[0] = edgeOn(slope->second);
        }
        std::vector<gp_Pln> uncovered;
        for (const auto &[index, normal] : supports) {
            if (normal.IsParallel(right, tolerance) ||
                std::any_of(directions.begin(), directions.end(), [&](const auto &direction) {
                    return normal.IsNormal(direction, tolerance);
                }))
                continue;
            if (directions.size() == 1) {
                directions.push_back(edgeOn(normal));
                continue;
            }
            const auto facePlane = plane(index);
            if (std::none_of(uncovered.begin(), uncovered.end(), [&](const auto &previous) {
                    return previous.Axis().Direction().IsParallel(normal, tolerance) &&
                           previous.Distance(facePlane.Location()) <= tolerance;
                }))
                uncovered.push_back(facePlane);
        }

        const double inward = (reversed ? end == 1 : end == 0) ? 1 : -1;
        std::optional<std::size_t> mainDetail;
        std::optional<DrawingTubeCutLocation> mainShoulder;
        std::optional<DrawingPoint> mirroredMainShoulder;
        std::optional<std::array<double, 2>> endBreak;
        for (std::size_t direction = 0; direction < directions.size(); ++direction) {
            const bool primary = direction == 0;
            const Frame frame{right, directions[direction].Crossed(right), directions[direction]};
            const auto envelope = bounds(outline, frame);
            const double depth = envelope[2] - envelope[0];
            const bool strip = depth > 3 * tube.profile.sizeMm;
            if (primary && strip && breaks) {
                std::vector<int> straightCuts;
                for (const auto &[index, normal] : supports)
                    if (normal.IsNormal(right, tolerance))
                        straightCuts.push_back(index);
                endBreak = breaks->find(right, envelope[0], envelope[2], straightCuts);
            }
            const std::array extentPoints{DrawingPoint{envelope[0], envelope[1]},
                                          DrawingPoint{envelope[2], envelope[3]}};
            auto localBudget = budget;
            auto detail = tubeLocalDetail(shape, frame, extentPoints, tube.profile.wallMm, frames,
                                          views, localBudget, stop, nullptr, strip, &projections);
            if (!detail) {
                ++views[0].omittedTubeDimensions;
                continue;
            }
            const auto visible = [&](DrawingPoint point) {
                return drawingTubeVisibleEdge(point, *detail, stop);
            };
            const auto projectedVertices = [&](const TopoDS_Shape &source) {
                TopTools_IndexedMapOfShape vertices;
                TopExp::MapShapes(source, TopAbs_VERTEX, vertices);
                std::vector<DrawingPoint> points;
                for (int i = 1; i <= vertices.Extent(); ++i)
                    points.push_back(project(BRep_Tool::Pnt(TopoDS::Vertex(vertices(i))), frame));
                return points;
            };
            const auto points = projectedVertices(outline);
            const auto axialWitnesses = [&](const TopoDS_Shape &source,
                                            const std::array<double, 4> &limits,
                                            const std::vector<DrawingPoint> &vertices) {
                std::array<std::optional<DrawingPoint>, 2> result;
                for (std::size_t i = 0; i < result.size(); ++i) {
                    const auto match = std::find_if(vertices.begin(), vertices.end(), [&](auto at) {
                        return std::abs(at.x - limits[2 * i]) <= tolerance && visible(at);
                    });
                    if (match != vertices.end())
                        result[i] = *match;
                }
                if (!result[0] || !result[1]) {
                    DrawingDimension measured{
                        {limits[0], limits[1]}, {limits[2], limits[1]}, limits[2] - limits[0], {}};
                    overallWitnesses(source, frame, measured, true, stop);
                    if (measured.witnesses)
                        for (std::size_t i = 0; i < result.size(); ++i)
                            if (!result[i] && visible((*measured.witnesses)[i]))
                                result[i] = (*measured.witnesses)[i];
                }
                return result;
            };
            struct Candidate {
                DrawingPoint first, last;
                bool axial;
                int priority;
            };
            std::vector<Candidate> measured;
            const auto append = [&](DrawingPoint a, DrawingPoint b, bool axial, int priority) {
                const auto coord = [axial](DrawingPoint p) { return axial ? p.x : p.y; };
                const double low = std::min(coord(a), coord(b)),
                             high = std::max(coord(a), coord(b));
                if (high - low <= tolerance ||
                    std::any_of(measured.begin(), measured.end(), [&](const auto &d) {
                        return d.axial == axial &&
                               std::abs(std::min(coord(d.first), coord(d.last)) - low) <=
                                   tolerance &&
                               std::abs(std::max(coord(d.first), coord(d.last)) - high) <=
                                   tolerance;
                    }))
                    return;
                measured.push_back({a, b, axial, priority});
            };
            std::optional<DrawingPoint> datum;
            if (primary) {
                const auto ends = axialWitnesses(outline, envelope, points);
                datum = ends[inward > 0 ? 0 : 1];
                if (ends[0] && ends[1])
                    append(*ends[0], *ends[1], true, 0);
                else
                    ++detail->omittedTubeDimensions;
                detail->omittedTubeDimensions += uncovered.size() + hasCurvedCut;
            }
            for (const auto &[index, normal] : supports) {
                if (!normal.IsNormal(frame.normal, tolerance) ||
                    (!primary && normal.IsNormal(directions.front(), tolerance)))
                    continue;
                const auto feature = projectedVertices(faces(index));
                const auto at = std::find_if(feature.begin(), feature.end(), visible);
                if (normal.IsParallel(right, tolerance)) {
                    if (datum && at != feature.end())
                        append(*datum, *at, true, 2);
                } else if (normal.IsParallel(frame.v, tolerance)) {
                    if (at == feature.end())
                        continue;
                    // The oriented cut face points into the removed material.
                    const auto stockWall =
                        std::find_if(tube.planarWalls->begin(), tube.planarWalls->end(),
                                     [&](const auto &candidate) {
                                         return candidate.outward.IsEqual(normal, tolerance);
                                     });
                    if (stockWall == tube.planarWalls->end())
                        continue;
                    const double y =
                        plane(stockWall->outerFace).Location().XYZ().Dot(frame.v.XYZ());
                    if ((y - at->y) * normal.Dot(frame.v) <= tolerance)
                        continue;
                    const auto witness =
                        std::find_if(points.begin(), points.end(), [&](auto point) {
                            return std::abs(point.y - y) <= tolerance && visible(point);
                        });
                    if (witness != points.end())
                        append(*witness, *at, false, 1);
                    else
                        ++detail->omittedTubeDimensions;
                } else {
                    const auto limits = bounds(faces(index), frame);
                    const auto witnesses = axialWitnesses(faces(index), limits, feature);
                    if (!witnesses[0] || !witnesses[1] || limits[2] - limits[0] <= tolerance)
                        continue;
                    const auto start = *witnesses[0], finish = *witnesses[1];
                    const DrawingPoint center{(start.x + finish.x) / 2, (start.y + finish.y) / 2};
                    if (!visible(center))
                        continue;
                    const double angle = std::atan2(gp_Vec(right).CrossMagnitude(gp_Vec(normal)),
                                                    std::abs(right.Dot(normal))) *
                                         180 / std::numbers::pi;
                    if (std::none_of(detail->tubeCuts.begin(), detail->tubeCuts.end(),
                                     [&](const auto &cut) {
                                         return std::hypot(cut.anchor.x - center.x,
                                                           cut.anchor.y - center.y) <= tolerance;
                                     }))
                        detail->tubeCuts.push_back({center, angle});
                    append(start, finish, true, 3);
                }
            }
            if (!primary && measured.empty() && detail->tubeCuts.empty()) {
                if (mainDetail)
                    ++drawing.auxiliaryViews[*mainDetail].view.omittedTubeDimensions;
                continue;
            }
            std::stable_sort(measured.begin(), measured.end(), [](const auto &a, const auto &b) {
                const auto span = [](const auto &d) {
                    return std::abs(d.axial ? d.last.x - d.first.x : d.last.y - d.first.y);
                };
                return std::tuple{a.priority, -span(a)} < std::tuple{b.priority, -span(b)};
            });
            constexpr std::size_t maximumDimensions = 8;
            if (measured.size() > maximumDimensions) {
                detail->omittedTubeDimensions += measured.size() - maximumDimensions;
                measured.resize(maximumDimensions);
            }
            for (const auto &dimension : measured)
                addTubeDimension(*detail, dimension.first, dimension.last, dimension.axial);

            detail->omittedX = endBreak;
            const double shoulderX = envelope[inward > 0 ? 2 : 0];
            const double x = strip ? shoulderX : (envelope[0] + envelope[2]) / 2;
            const double y = (envelope[1] + envelope[3]) / 2;
            const gp_Pnt center(frame.u.XYZ() * x + frame.v.XYZ() * y);
            const auto location = tubeFeatureLocation(frames, frame.normal, center);
            const auto shoulder = center.Translated(gp_Vec(right) * (shoulderX - x));
            const auto referenceFrame = projectionFrame(frames[location.projection]);
            const bool first = reliefs.mirrorStation || inward > 0;
            const std::string name = primary ? (first ? "А" : "Б") : (first ? "К" : "Л");
            publishTubeDetail(drawing, std::move(*detail), location, name, end);
            auto &auxiliary = drawing.auxiliaryViews.back();
            auxiliary.supplementalTubeEnd = !primary;
            if (primary)
                mainDetail = drawing.auxiliaryViews.size() - 1;
            auto &locators = views[location.projection].detailLocators;
            // On a long end locate the shoulder, where the cut meets full stock.
            const double radius = strip ? (envelope[3] - envelope[1]) / 2
                                        : std::hypot(envelope[2] - x, envelope[3] - y);
            locators.back().radius = radius;
            auto shoulderAt = project(shoulder, referenceFrame);
            const bool sharedSource =
                mainShoulder && mainShoulder->projection == location.projection;
            if (primary)
                mainShoulder = {location.projection, shoulderAt};
            else if (sharedSource)
                shoulderAt = mainShoulder->anchor;
            locators.back().shoulder = shoulderAt;
            if (reliefs.mirrorStation) {
                auxiliary.mirroredTubeEnd = true;
                const auto mirroredPoint = [&](const gp_Pnt &point) {
                    const double offset =
                        2 * (*reliefs.mirrorStation - point.XYZ().Dot(tube.axis.XYZ()));
                    return project(point.Translated(gp_Vec(tube.axis) * offset), referenceFrame);
                };
                auto otherShoulder = mirroredPoint(shoulder);
                if (primary)
                    mirroredMainShoulder = otherShoulder;
                else if (sharedSource && mirroredMainShoulder)
                    otherShoulder = *mirroredMainShoulder;
                locators.push_back({mirroredPoint(center), radius, name, otherShoulder});
            }
            budget = localBudget;
        }
    }
}

void addTubeEndDetails(BendingDrawing &drawing, const TopoDS_Shape &shape,
                       const TopTools_IndexedMapOfShape &faces, const DrawingTubeGeometry &tube,
                       DrawingTubeBreaks *breaks, const std::array<gp_Ax2, 3> &frames,
                       const DrawingTubeCutLocations &locations, std::size_t &budget,
                       std::stop_token stop) {
    const auto &front = frames[0];
    const bool horizontal =
        std::abs(tube.axis.Dot(front.XDirection())) >= std::abs(tube.axis.Dot(front.YDirection()));
    const auto &along = horizontal ? front.XDirection() : front.YDirection();
    const bool reversed = tube.axis.Dot(along) < 0;
    auto &views = *drawing.classicalViews;
    for (std::size_t shown = 0; shown < tube.endFaces.size(); ++shown) {
        const std::size_t end = reversed ? 1 - shown : shown;
        if (!tube.cutsDegrees[end] || *tube.cutsDegrees[end] <= 1e-4)
            continue;
        try {
            auto localBudget = budget;
            const auto face = TopoDS::Face(faces(tube.endFaces[end]));
            const auto normal = BRepAdaptor_Surface(face, false).Plane().Axis().Direction();
            auto detail = tubeEndDetail(
                shape, face, normal, reversed ? tube.axis.Reversed() : tube.axis,
                *tube.cutsDegrees[end], tube.profile.wallMm, frames, views, localBudget, stop);
            if (!detail)
                continue;
            publishTubeDetail(drawing, std::move(*detail), locations[end], shown == 0 ? "А" : "Б",
                              end);
            budget = localBudget;
        } catch (const Standard_Failure &) {
            // A failed optional enlargement leaves the general view and end annotation intact.
        } catch (const std::runtime_error &) {
            // Respect the existing point budget even if the optional enlargement cannot fit.
        }
    }
    try {
        if (tube.endReliefs)
            addTubeReliefDetails(drawing, shape, faces, tube, breaks,
                                 reversed ? tube.axis.Reversed() : tube.axis, reversed, frames,
                                 budget, stop);
        addTubeCompoundDetails(drawing, shape, faces, tube,
                               reversed ? tube.axis.Reversed() : tube.axis, reversed, frames,
                               budget, stop);
    } catch (const Standard_Failure &) {
        // Optional end details never block the general views.
    } catch (const std::runtime_error &) {
        // An optional local view may exceed the available projection budget.
    }
}

struct FlangeSize {
    gp_Pnt corner;
    gp_Pnt end;
    double value;
    std::optional<std::size_t> virtualEnd;
};
std::optional<FlangeSize> flangeSize(const TopoDS_Face &face, const gp_Pln &other, gp_Dir axis) {
    BRepAdaptor_Surface surface(face);
    if (surface.GetType() != GeomAbs_Plane)
        return {};
    const auto plane = surface.Plane();
    IntAna_QuadQuadGeo intersection(plane, other, 1e-8, 1e-6);
    if (!intersection.IsDone() || intersection.TypeInter() != IntAna_Line ||
        intersection.NbSolutions() != 1)
        return {};
    const auto rail = intersection.Line(1);
    if (std::abs(rail.Direction().Dot(axis)) < 1 - 1e-7)
        return {};
    const gp_Dir direction(gp_Vec(plane.Axis().Direction()).Crossed(gp_Vec(axis)));
    const Frame frame{direction, axis, gp_Dir(gp_Vec(direction).Crossed(gp_Vec(axis)))};
    const auto b = bounds(face, frame, rail.Location());
    // The complete face must stay on one side of the virtual sharp corner.
    if (b[0] < -1e-5 && b[2] > 1e-5)
        return {};
    const double extent = std::max(std::abs(b[0]), std::abs(b[2]));
    for (TopExp_Explorer v(face, TopAbs_VERTEX); v.More(); v.Next()) {
        const auto p = BRep_Tool::Pnt(TopoDS::Vertex(v.Current()));
        const double length = gp_Vec(rail.Location(), p).Dot(gp_Vec(direction));
        if (std::abs(std::abs(length) - extent) <= 1e-5) {
            const auto corner = p.Translated(-gp_Vec(direction) * length);
            return FlangeSize{corner, p, extent, {}};
        }
    }
    return {}; // A curved extremum is not guessed from sampled vertices.
}
bool homogeneous(const TopoDS_Shape &shape, const Frame &f, double low, double high) {
    const double tolerance = 1e-5;
    const double angular = std::min(1e-9, tolerance / (high - low));
    for (TopExp_Explorer e(shape, TopAbs_VERTEX); e.More(); e.Next()) {
        const double x = project(BRep_Tool::Pnt(TopoDS::Vertex(e.Current())), f).x;
        if (std::min(std::abs(x - low), std::abs(x - high)) > tolerance)
            return false;
    }
    for (TopExp_Explorer e(shape, TopAbs_FACE); e.More(); e.Next()) {
        const auto face = TopoDS::Face(e.Current());
        int wires = 0;
        for (TopExp_Explorer w(face, TopAbs_WIRE); w.More(); w.Next())
            ++wires;
        if (wires != 1)
            return false;
        BRepAdaptor_Surface s(face);
        if (s.GetType() == GeomAbs_Plane) {
            const double dot = std::abs(s.Plane().Axis().Direction().Dot(f.u));
            if (dot > angular && dot < 1 - angular)
                return false;
            if (dot >= 1 - angular) {
                const double x = project(s.Plane().Location(), f).x;
                if (std::min(std::abs(x - low), std::abs(x - high)) > tolerance)
                    return false;
            }
        } else if (s.GetType() == GeomAbs_Cylinder) {
            if (std::abs(s.Cylinder().Axis().Direction().Dot(f.u)) < 1 - angular)
                return false;
        } else
            return false;
    }
    return true;
}
DrawingView sectionView(const TopoDS_Shape &shape, const Frame &frame, gp_Pnt station,
                        gp_Pnt corner, double radius, std::size_t &budget, std::stop_token stop,
                        bool full = false) {
    if (stop.stop_requested())
        throw DrawingError{"Cancelled", true};
    BRepAlgoAPI_Section section(shape, gp_Pln(station, frame.normal), false);
    section.Build();
    if (!section.IsDone())
        throw std::runtime_error("Cannot build an enlarged bend section");
    gp_Trsf placement;
    placement.SetTransformation(gp_Ax3(gp_Pnt(0, 0, 0), frame.normal, frame.u));
    const auto moved = BRepBuilderAPI_Transform(section.Shape(), placement, true).Shape();
    Handle(TopTools_HSequenceOfShape) edges = new TopTools_HSequenceOfShape;
    for (TopExp_Explorer e(moved, TopAbs_EDGE); e.More(); e.Next())
        edges->Append(e.Current());
    Handle(TopTools_HSequenceOfShape) wires = new TopTools_HSequenceOfShape;
    ShapeAnalysis_FreeBounds::ConnectEdgesToWires(edges, 1e-5, false, wires);
    DrawingView result;
    const auto center = project(corner, frame);
    result.minimum = {center.x - radius, center.y - radius};
    result.maximum = {center.x + radius, center.y + radius};
    if (full) {
        const auto b = bounds(section.Shape(), frame);
        result.minimum = {b[0], b[1]};
        result.maximum = {b[2], b[3]};
    }
    for (int i = 1; i <= wires->Length(); ++i) {
        const auto wire = TopoDS::Wire(wires->Value(i));
        if (!BRep_Tool::IsClosed(wire))
            throw std::runtime_error("An enlarged bend section has an open contour");
        std::vector<DrawingPoint> loop;
        for (BRepTools_WireExplorer e(wire); e.More(); e.Next()) {
            DrawingView edge;
            contours(e.Current(), false, edge, budget, stop);
            for (auto &path : edge.paths) {
                if (e.Current().Orientation() == TopAbs_REVERSED)
                    std::reverse(path.points.begin(), path.points.end());
                if (!loop.empty() && std::hypot(loop.back().x - path.points.front().x,
                                                loop.back().y - path.points.front().y) > 1e-5)
                    throw std::runtime_error("An enlarged section has disconnected edges");
                loop.insert(loop.end(), path.points.begin(), path.points.end());
                result.paths.push_back(std::move(path));
            }
        }
        if (!loop.empty()) {
            if (std::hypot(loop.front().x - loop.back().x, loop.front().y - loop.back().y) > 1e-5)
                throw std::runtime_error("An enlarged section contour is not closed");
            result.sectionLoops.push_back(std::move(loop));
        }
    }
    if (result.sectionLoops.empty())
        throw std::runtime_error("An enlarged bend section is empty");
    return result;
}
struct ProfileGroup {
    std::vector<std::size_t> members;
    Frame frame;
    gp_Pnt station;
    DrawingView view;
    DrawingSectionMarker marker;
};
gp_Pnt bendSurfacePoint(const RecognizedBend &bend, const TopTools_IndexedMapOfShape &faces,
                        gp_Pnt station) {
    const auto face = TopoDS::Face(faces(static_cast<int>(bend.innerFace)));
    double u0, u1, v0, v1;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    auto point = BRepAdaptor_Surface(face).Value((u0 + u1) / 2, (v0 + v1) / 2);
    const gp_Dir axis(gp_Vec(gp_Pnt(bend.axisStart.x, bend.axisStart.y, bend.axisStart.z),
                             gp_Pnt(bend.axisEnd.x, bend.axisEnd.y, bend.axisEnd.z)));
    point.Translate(gp_Vec(axis) * gp_Vec(point, station).Dot(gp_Vec(axis)));
    return point;
}
bool sharedOuterFace(const RecognizedBend &a, const RecognizedBend &b) {
    for (std::size_t i : {1u, 3u})
        for (std::size_t j : {1u, 3u})
            if (a.flangeFaces[i] == b.flangeFaces[j])
                return true;
    return false;
}
gp_Dir preferredAxis(const std::vector<RecognizedBend> &bends, std::size_t base, gp_Dir normal,
                     gp_Dir fallback) {
    const auto axisOf = [](const RecognizedBend &b) {
        return gp_Dir(gp_Vec(gp_Pnt(b.axisStart.x, b.axisStart.y, b.axisStart.z),
                             gp_Pnt(b.axisEnd.x, b.axisEnd.y, b.axisEnd.z)));
    };
    std::size_t bestCount = 0;
    double bestLength = 0;
    for (std::size_t i = 0; i < bends.size(); ++i) {
        const auto &bend = bends[i];
        const auto axis = axisOf(bend);
        if (std::find(bend.flangeFaces.begin(), bend.flangeFaces.end(), base) ==
                bend.flangeFaces.end() ||
            std::abs(axis.Dot(normal)) > 1e-7)
            continue;
        std::vector<std::size_t> members{i};
        for (std::size_t k = 0; k < members.size(); ++k)
            for (std::size_t j = 0; j < bends.size(); ++j)
                if (std::find(members.begin(), members.end(), j) == members.end() &&
                    axis.IsParallel(axisOf(bends[j]), 1e-7) &&
                    sharedOuterFace(bends[members[k]], bends[j]))
                    members.push_back(j);
        double length = 0;
        for (auto index : members)
            length += bends[index].lengthMm;
        if (members.size() > bestCount ||
            (members.size() == bestCount &&
             length > bestLength + std::max(1e-6, bestLength * 1e-9))) {
            bestCount = members.size();
            bestLength = length;
            fallback = axis;
        }
    }
    return fallback;
}
void extendToAdjacentBend(FlangeSize &measured, std::size_t faceIndex, std::size_t current,
                          const std::vector<RecognizedBend> &bends,
                          const TopTools_IndexedMapOfShape &faces, gp_Dir axis, gp_Pnt station,
                          double tolerance) {
    const gp_Dir direction(gp_Vec(measured.corner, measured.end));
    const auto plane =
        BRepAdaptor_Surface(TopoDS::Face(faces(static_cast<int>(faceIndex)))).Plane();
    const gp_Vec normal(plane.Axis().Direction());
    std::optional<FlangeSize> extended;
    for (std::size_t j = 0; j < bends.size(); ++j) {
        if (j == current)
            continue;
        const auto &bend = bends[j];
        const gp_Dir otherAxis(gp_Vec(gp_Pnt(bend.axisStart.x, bend.axisStart.y, bend.axisStart.z),
                                      gp_Pnt(bend.axisEnd.x, bend.axisEnd.y, bend.axisEnd.z)));
        if (!axis.IsParallel(otherAxis, 1e-7))
            continue;
        for (std::size_t k = 0; k < 2; ++k) {
            if (bend.flangeFaces[k * 2] != faceIndex && bend.flangeFaces[k * 2 + 1] != faceIndex)
                continue;
            const auto otherFace =
                TopoDS::Face(faces(static_cast<int>(bend.flangeFaces[(1 - k) * 2 + 1])));
            BRepAdaptor_Surface surface(otherFace);
            if (surface.GetType() != GeomAbs_Plane)
                continue;
            // A reverse bend uses the other skin of this wall as its outside.
            // Locate that bend's own outside virtual corner, then project it onto
            // the measured wall. Intersecting the current skin with the other
            // outer plane would shift an oblique dimension by thickness*cot(angle).
            const auto opposite =
                flangeSize(TopoDS::Face(faces(static_cast<int>(bend.flangeFaces[k * 2 + 1]))),
                           surface.Plane(), axis);
            if (!opposite)
                continue;
            const auto end = opposite->corner.Translated(
                -normal * gp_Vec(plane.Location(), opposite->corner).Dot(normal));
            const double length = gp_Vec(measured.corner, end).Dot(gp_Vec(direction));
            const double setback =
                (bend.innerRadiusMm + bend.thicknessMm) * std::tan(bend.angleRadians / 2);
            if (length <= measured.value || std::abs(length - measured.value - setback) > tolerance)
                continue;
            const auto innerFace = TopoDS::Face(faces(static_cast<int>(bend.innerFace)));
            BRepClass_FaceClassifier onSection(innerFace, bendSurfacePoint(bend, faces, station),
                                               1e-5);
            if (onSection.State() != TopAbs_IN && onSection.State() != TopAbs_ON)
                continue; // A shorter adjacent bend may not reach this local section.
            if (extended)
                return; // An ambiguous shared face is not extended.
            extended = FlangeSize{
                measured.corner, measured.corner.Translated(gp_Vec(direction) * length), length, j};
        }
    }
    if (extended)
        measured = *extended;
}
std::optional<ProfileGroup> planProfileGroup(const TopoDS_Shape &shape,
                                             const std::vector<RecognizedBend> &bends,
                                             const std::array<Frame, 4> &frames, double tolerance,
                                             std::size_t &budget, std::stop_token stop) {
    if (bends.size() < 2 || bends.size() > 24)
        return {};
    std::optional<ProfileGroup> best;
    std::optional<std::array<double, 4>> frontBounds;
    for (std::size_t i = 0; i < bends.size(); ++i) {
        const auto axisOf = [](const RecognizedBend &b) {
            return gp_Dir(gp_Vec(gp_Pnt(b.axisStart.x, b.axisStart.y, b.axisStart.z),
                                 gp_Pnt(b.axisEnd.x, b.axisEnd.y, b.axisEnd.z)));
        };
        const auto axis = axisOf(bends[i]);
        std::size_t view = 0;
        for (std::size_t k = 1; k < 3; ++k)
            if (std::abs(axis.Dot(frames[k].normal)) > std::abs(axis.Dot(frames[view].normal)))
                view = k;
        const auto &frame = frames[view];
        if (std::abs(axis.Dot(frame.normal)) < 1 - 1e-10)
            continue;
        const auto interval = [&](const RecognizedBend &b) {
            const auto a =
                gp_Vec(gp_Pnt(0, 0, 0), gp_Pnt(b.axisStart.x, b.axisStart.y, b.axisStart.z))
                    .Dot(gp_Vec(frame.normal));
            const auto z = gp_Vec(gp_Pnt(0, 0, 0), gp_Pnt(b.axisEnd.x, b.axisEnd.y, b.axisEnd.z))
                               .Dot(gp_Vec(frame.normal));
            return std::array<double, 2>{std::min(a, z), std::max(a, z)};
        };
        auto span = interval(bends[i]);
        std::vector<std::size_t> members{i};
        bool changed = true;
        while (changed) {
            changed = false;
            for (std::size_t j = 0; j < bends.size(); ++j) {
                if (std::find(members.begin(), members.end(), j) != members.end() ||
                    !axis.IsParallel(axisOf(bends[j]), 1e-7) ||
                    std::none_of(members.begin(), members.end(),
                                 [&](auto k) { return sharedOuterFace(bends[k], bends[j]); }))
                    continue;
                const auto next = interval(bends[j]);
                if (std::min(span[1], next[1]) - std::max(span[0], next[0]) <= tolerance * 20)
                    continue;
                span = {std::max(span[0], next[0]), std::min(span[1], next[1])};
                members.push_back(j);
                changed = true;
            }
        }
        if (members.size() < 2 || (best && members.size() <= best->members.size()))
            continue;
        const DrawingPoint looking{-frame.normal.Dot(frames[0].u), -frame.normal.Dot(frames[0].v)};
        if (std::hypot(looking.x, looking.y) < 1e-7)
            continue;
        const auto station = gp_Pnt(gp_XYZ(frame.normal.X(), frame.normal.Y(), frame.normal.Z()) *
                                    ((span[0] + span[1]) / 2));
        DrawingView section;
        try {
            section = sectionView(shape, frame, station, gp_Pnt(0, 0, 0), 1, budget, stop, true);
        } catch (const DrawingError &) {
            throw;
        } catch (const Standard_Failure &) {
            continue;
        } catch (const std::exception &) {
            continue;
        }
        const double w = section.maximum.x - section.minimum.x;
        const double h = section.maximum.y - section.minimum.y;
        const auto scale = standardDrawingScale(std::min(70. / w, 115. / h));
        double thickness = bends[i].thicknessMm;
        for (auto j : members)
            thickness = std::min(thickness, bends[j].thicknessMm);
        if (std::min(w, h) <= 0 || std::max(w, h) > 8 * std::min(w, h) || !scale ||
            thickness * *scale < .75)
            continue;
        if (!frontBounds)
            frontBounds = bounds(shape, frames[0]);
        const auto &front = *frontBounds;
        const auto p = project(station, frames[0]);
        const DrawingPoint line{-looking.y, looking.x};
        double low = -1e100, high = 1e100;
        bool intersects = true;
        for (int k = 0; k < 2; ++k) {
            const double origin = k == 0 ? p.x : p.y, direction = k == 0 ? line.x : line.y;
            if (std::abs(direction) < 1e-12) {
                intersects = intersects && origin >= front[k] - tolerance &&
                             origin <= front[k + 2] + tolerance;
                continue;
            }
            const double a = (front[k] - origin) / direction,
                         b = (front[k + 2] - origin) / direction;
            low = std::max(low, std::min(a, b));
            high = std::min(high, std::max(a, b));
        }
        if (!intersects || high <= low)
            continue;
        best = ProfileGroup{std::move(members),
                            frame,
                            station,
                            std::move(section),
                            {{p.x + line.x * low, p.y + line.y * low},
                             {p.x + line.x * high, p.y + line.y * high},
                             looking,
                             ""}};
    }
    return best;
}

struct VariableSections {
    std::vector<DrawingDetail> details;
    std::vector<DrawingSectionMarker> markers;
    std::vector<DrawingDimension> positions;
    DrawingDirectionNote direction;
};
std::optional<VariableSections> variableSections(const TopoDS_Shape &shape,
                                                 const TopTools_IndexedMapOfShape &faces,
                                                 const std::vector<RecognizedBend> &bends,
                                                 const ProfileGroup &group, const Frame &front,
                                                 std::size_t &budget, std::stop_token stop) {
    if (bends.size() < 3 || bends.size() > 8)
        return {};
    const auto axisOf = [](const RecognizedBend &b) {
        return gp_Dir(gp_Vec(gp_Pnt(b.axisStart.x, b.axisStart.y, b.axisStart.z),
                             gp_Pnt(b.axisEnd.x, b.axisEnd.y, b.axisEnd.z)));
    };
    std::vector<std::size_t> members = group.members;
    for (std::size_t k = 0; k < members.size(); ++k)
        for (std::size_t j = 0; j < bends.size(); ++j)
            if (std::find(members.begin(), members.end(), j) == members.end() &&
                sharedOuterFace(bends[members[k]], bends[j]) &&
                std::abs(axisOf(bends[j]).Dot(group.frame.normal)) >
                    std::cos(std::numbers::pi / 12))
                members.push_back(j);
    if (members.size() != bends.size() || members.size() == group.members.size())
        return {}; // Do not replace profiles for an unmeasured disconnected group.
    double low = -1e100, high = 1e100;
    for (const auto &bend : bends) {
        const auto at = [&](auto p) {
            return gp_Vec(gp_Pnt(0, 0, 0), gp_Pnt(p.x, p.y, p.z)).Dot(gp_Vec(group.frame.normal));
        };
        const double a = at(bend.axisStart), b = at(bend.axisEnd);
        low = std::max(low, std::min(a, b));
        high = std::min(high, std::max(a, b));
    }
    const double thickness = bends.front().thicknessMm;
    if (high - low < 10 * thickness)
        return {};
    const double margin = std::min((high - low) / 4, std::max(2 * thickness, (high - low) * .1));
    VariableSections result;
    std::size_t tilted = members.front();
    for (auto index : members)
        if (!axisOf(bends[index]).IsParallel(group.frame.normal, 1e-7)) {
            tilted = index;
            break;
        }
    const auto &oblique = bends[tilted];
    for (const auto &bend : bends)
        if (!axisOf(bend).IsParallel(group.frame.normal, 1e-7) &&
            !axisOf(bend).IsParallel(axisOf(oblique), 1e-7))
            return {}; // Two measured stations do not describe several unrelated axis directions.
    const gp_Pnt middle((oblique.axisStart.x + oblique.axisEnd.x) / 2,
                        (oblique.axisStart.y + oblique.axisEnd.y) / 2,
                        (oblique.axisStart.z + oblique.axisEnd.z) / 2);
    result.direction = {
        project(middle, front), tilted, group.members.front(),
        std::acos(std::clamp(std::abs(axisOf(oblique).Dot(group.frame.normal)), 0., 1.))};
    const auto frontBounds = bounds(shape, front);
    const bool horizontal =
        std::abs(group.frame.normal.Dot(front.u)) >= std::abs(group.frame.normal.Dot(front.v));
    std::array<double, 2> coordinates{low + margin, high - margin};
    if (group.frame.normal.Dot(horizontal ? front.u : front.v) < 0)
        std::reverse(coordinates.begin(), coordinates.end());
    for (const double coordinate : coordinates) {
        if (stop.stop_requested())
            throw DrawingError{"Cancelled", true};
        const auto station = gp_Pnt(0, 0, 0).Translated(gp_Vec(group.frame.normal) * coordinate);
        auto profile = sectionView(shape, group.frame, station, station, 1, budget, stop, true);
        const double w = profile.maximum.x - profile.minimum.x;
        const double h = profile.maximum.y - profile.minimum.y;
        const auto scale = standardDrawingScale(std::min(70. / w, 115. / h));
        if (!scale || thickness * *scale < .75)
            return {};
        std::vector<gp_Pnt> corners;
        for (const auto &bend : bends) {
            const auto first =
                BRepAdaptor_Surface(TopoDS::Face(faces(static_cast<int>(bend.flangeFaces[1]))))
                    .Plane();
            const auto second =
                BRepAdaptor_Surface(TopoDS::Face(faces(static_cast<int>(bend.flangeFaces[3]))))
                    .Plane();
            IntAna_QuadQuadGeo intersect(first, second, 1e-8, 1e-6);
            if (!intersect.IsDone() || intersect.TypeInter() != IntAna_Line ||
                intersect.NbSolutions() != 1)
                return {};
            const auto rail = intersect.Line(1);
            const double denominator = rail.Direction().Dot(group.frame.normal);
            if (std::abs(denominator) < .9)
                return {};
            corners.push_back(rail.Location().Translated(
                gp_Vec(rail.Direction()) *
                (gp_Vec(rail.Location(), station).Dot(gp_Vec(group.frame.normal)) / denominator)));
        }
        bool thicknessAdded = false;
        for (std::size_t index = 0; index < bends.size(); ++index) {
            const auto &bend = bends[index];
            std::array<gp_Vec, 2> directions;
            for (std::size_t side = 0; side < 2; ++side) {
                const auto faceId = bend.flangeFaces[side * 2 + 1];
                const auto face = TopoDS::Face(faces(static_cast<int>(faceId)));
                const auto plane = BRepAdaptor_Surface(face).Plane();
                gp_Vec direction = gp_Vec(plane.Axis().Direction())
                                       .Crossed(gp_Vec(group.frame.normal))
                                       .Normalized();
                BRepAlgoAPI_Section section(face, gp_Pln(station, group.frame.normal), false);
                section.Build();
                if (!section.IsDone())
                    return {};
                double minimum = 1e100, maximum = -1e100;
                for (TopExp_Explorer vi(section.Shape(), TopAbs_VERTEX); vi.More(); vi.Next()) {
                    const double value =
                        gp_Vec(corners[index], BRep_Tool::Pnt(TopoDS::Vertex(vi.Current())))
                            .Dot(direction);
                    minimum = std::min(minimum, value);
                    maximum = std::max(maximum, value);
                }
                if (minimum == 1e100 || (minimum < -1e-5 && maximum > 1e-5))
                    return {};
                if (std::abs(minimum) > std::abs(maximum)) {
                    direction.Reverse();
                    maximum = -minimum;
                }
                directions[side] = direction;
                const auto realEnd = corners[index].Translated(direction * maximum);
                auto end = realEnd;
                for (std::size_t other = 0; other < bends.size(); ++other) {
                    if (other == index)
                        continue;
                    for (std::size_t os = 0; os < 2; ++os) {
                        if (bends[other].flangeFaces[os * 2 + 1] != faceId)
                            continue;
                        const gp_Vec distance(corners[index], corners[other]);
                        const double extent = distance.Dot(direction);
                        const gp_Vec across = gp_Vec(plane.Axis().Direction())
                                                  .Crossed(gp_Vec(axisOf(bends[other])))
                                                  .Normalized();
                        const double factor = std::abs(direction.Dot(across));
                        if (factor < .9 || distance.Crossed(direction).Magnitude() > 1e-5)
                            continue;
                        const double setback =
                            (bends[other].innerRadiusMm + bends[other].thicknessMm) *
                            std::tan(bends[other].angleRadians / 2) / factor;
                        if (std::abs(extent - maximum - setback) < 1e-4)
                            end = corners[other];
                    }
                }
                const DrawingDimension dimension{
                    project(corners[index], group.frame), project(end, group.frame),
                    corners[index].Distance(end), "H" + std::to_string(faceId)};
                const auto equal = [](DrawingPoint a, DrawingPoint b) {
                    return std::hypot(a.x - b.x, a.y - b.y) < 1e-5;
                };
                if (std::none_of(profile.dimensions.begin(), profile.dimensions.end(),
                                 [&](const auto &old) {
                                     return (equal(old.start, dimension.start) &&
                                             equal(old.end, dimension.end)) ||
                                            (equal(old.start, dimension.end) &&
                                             equal(old.end, dimension.start));
                                 }))
                    profile.dimensions.push_back(dimension);
                if (!thicknessAdded) {
                    const auto inner =
                        TopoDS::Face(faces(static_cast<int>(bend.flangeFaces[side * 2])));
                    const auto innerPlane = BRepAdaptor_Surface(inner).Plane();
                    const double distance = gp_Vec(innerPlane.Location(), realEnd)
                                                .Dot(gp_Vec(innerPlane.Axis().Direction()));
                    const auto inside =
                        realEnd.Translated(-gp_Vec(innerPlane.Axis().Direction()) * distance);
                    BRepClass_FaceClassifier classifier(inner, inside, 1e-5);
                    if (std::abs(std::abs(distance) - thickness) < 1e-5 &&
                        (classifier.State() == TopAbs_IN || classifier.State() == TopAbs_ON)) {
                        profile.dimensions.push_back({project(inside, group.frame),
                                                      project(realEnd, group.frame), thickness,
                                                      "t"});
                        thicknessAdded = true;
                    }
                }
            }
            const double interior = std::numbers::pi - bend.angleRadians;
            if (std::abs(std::acos(std::clamp(directions[0].Dot(directions[1]), -1., 1.)) -
                         interior) > 1e-5)
                return {}; // An oblique section angle must not masquerade as the true bend angle.
            profile.angles.push_back(
                {project(corners[index], group.frame),
                 project(corners[index].Translated(directions[0]), group.frame),
                 project(corners[index].Translated(directions[1]), group.frame), interior,
                 (bend.innerRadiusMm + bend.thicknessMm) / std::sin(interior / 2) -
                     bend.innerRadiusMm});
            auto anchor = bendSurfacePoint(bend, faces, station);
            const auto axis = axisOf(bend);
            anchor.Translate(gp_Vec(axis) *
                             gp_Vec(anchor, station).Dot(gp_Vec(group.frame.normal)) /
                             axis.Dot(group.frame.normal));
            BRepClass_FaceClassifier classifier(
                TopoDS::Face(faces(static_cast<int>(bend.innerFace))), anchor, 1e-5);
            if (classifier.State() != TopAbs_IN && classifier.State() != TopAbs_ON)
                return {};
            profile.bendNotes.push_back({project(anchor, group.frame), index});
            profile.dimensionedBends.push_back(index);
        }
        if (!result.details.empty()) {
            const auto &first = result.details.front().view;
            std::erase_if(profile.dimensions, [&](const auto &dimension) {
                return std::any_of(first.dimensions.begin(), first.dimensions.end(),
                                   [&](const auto &old) {
                                       return old.label == dimension.label &&
                                              std::abs(old.valueMm - dimension.valueMm) < 1e-5;
                                   });
            });
            if (profile.dimensions.empty())
                return {};             // This is not a variable profile.
            profile.bendNotes.clear(); // R/L and unchanged dimensions appear on the first section.
        }
        const auto designation = "А" + std::to_string(result.details.size() + 1);
        result.details.push_back({std::move(profile), group.members.front(), designation, true});
        auto marker = group.marker;
        const auto shift = project(station, front);
        const auto previous = project(group.station, front);
        marker.first.x += shift.x - previous.x;
        marker.first.y += shift.y - previous.y;
        marker.second.x += shift.x - previous.x;
        marker.second.y += shift.y - previous.y;
        marker.designation = designation;
        result.markers.push_back(marker);
        result.positions.push_back(
            {{frontBounds[0], frontBounds[1]},
             horizontal ? DrawingPoint{shift.x, frontBounds[1]}
                        : DrawingPoint{frontBounds[0], shift.y},
             horizontal ? std::abs(shift.x - frontBounds[0]) : std::abs(shift.y - frontBounds[1]),
             ""});
    }
    return result;
}
std::optional<FlatPatternResult> readyFlatDrawingSource(const DocumentPtr &document,
                                                        const DrawingRequest &request) {
    if (!request.unfoldSettings || isPlanarCutCandidate(document->metadata().bendAnalysis))
        return FlatPatternResult{FlatPatternPtr{}};
    if (request.preparedFlatError)
        return FlatPatternResult{*request.preparedFlatError};
    const auto &metadata = document->metadata();
    const auto &settings = *request.unfoldSettings;
    const auto &prepared = request.preparedFlatPattern;
    if (prepared && OcctFlatPatternAccess::belongsTo(*prepared, *document) &&
        canUseFlatPatternOnDrawing(prepared->info()) && prepared->info().settings == settings &&
        (!request.manualThicknessMm ||
         std::abs(prepared->info().thicknessMm - *request.manualThicknessMm) <=
             std::max(1e-6, metadata.bendAnalysis.lengthToleranceMm)))
        return FlatPatternResult{prepared};
    return {};
}
bool canRecoverDrawingBend(const CadDocument &source, std::stop_token stop) {
    const auto &analysis = OcctDocumentAccess::simulationBends(source);
    if (analysis.status != BendRecognitionStatus::Completed || analysis.bends.empty() ||
        !analysis.interiorContourDiagnostics.empty() ||
        analysis.bends.size() >= maximumFlatBendSegments)
        return false;
    return prepareCrossBendCutouts(OcctDocumentAccess::simulationShape(source),
                                   std::max(1e-6, analysis.lengthToleranceMm), stop, false)
               .count != 0;
}
FlatPatternResult buildFlatDrawingSource(const DocumentPtr &document, const DrawingRequest &request,
                                         std::stop_token stop) {
    try {
        return FlatPatternBuilder{}.build(
            document, {*request.unfoldSettings, request.manualThicknessMm}, stop);
    } catch (const Standard_Failure &error) {
        return FlatPatternError{FlatPatternErrorCode::Failed,
                                error.GetMessageString() ? error.GetMessageString()
                                                         : "Flat pattern preparation failed"};
    } catch (const std::runtime_error &error) {
        return FlatPatternError{FlatPatternErrorCode::Failed, error.what()};
    }
}
void prepareFlatDrawing(BendingDrawing &drawing, const FlatPatternResult &source, gp_Dir frontUp,
                        std::size_t &budget, std::stop_token stop) {
    if (const auto *error = std::get_if<FlatPatternError>(&source)) {
        if (error->code == FlatPatternErrorCode::Cancelled)
            throw DrawingError{"Cancelled", true};
        drawing.flatPatternError = *error;
        return;
    }
    const auto &flat = std::get<FlatPatternPtr>(source);
    if (flat && !canUseFlatPatternOnDrawing(flat->info())) {
        drawing.flatPatternError =
            FlatPatternError{FlatPatternErrorCode::UnsupportedGeometry,
                             "The restored blank has openings without a verified drawing contour"};
        return;
    }
    if (flat) {
        drawing.preparedFlatPattern = flat;
        DrawingFlatPattern unfolded;
        unfolded.info = flat->info();
        auto &info = unfolded.info;
        const bool restored = info.ignoredCrossBendCutouts != 0;
        bool topFound = false;
        if (restored) {
            const auto &cutFace = OcctFlatPatternAccess::drawingCutFace(*flat);
            if (cutFace.IsNull())
                throw DrawingError{"Missing verified face of the restored blank"};
            contours(cutFace, false, unfolded.view, budget, stop);
            topFound = true;
        } else {
            for (TopExp_Explorer e(OcctFlatPatternAccess::geometry(*flat), TopAbs_FACE); e.More();
                 e.Next()) {
                const auto face = TopoDS::Face(e.Current());
                BRepAdaptor_Surface surface(face);
                if (surface.GetType() != GeomAbs_Plane ||
                    std::abs(std::abs(surface.Plane().Axis().Direction().Z()) - 1) > 1e-7 ||
                    std::abs(surface.Plane().Location().Z() - info.thicknessMm) > 1e-5)
                    continue;
                if (topFound)
                    throw DrawingError{"Multiple top contours in the flat pattern"};
                contours(face, false, unfolded.view, budget, stop);
                topFound = true;
            }
        }
        if (!topFound || unfolded.view.paths.empty())
            throw DrawingError{"Missing verified flat contour"};
        auto &v = unfolded.view;
        const auto &hi = info.bounds.maximum;
        const auto *wall = OcctFlatPatternAccess::sourceWallToFlat(*flat, drawing.baseFace);
        // A half-turn aligns the physical up direction without changing the shown material side.
        const bool halfTurn = wall && gp_Vec(frontUp).Transformed(*wall).Y() < -1 + 1e-7;
        const auto orient = [&](DrawingPoint p) {
            return halfTurn ? DrawingPoint{hi.x - p.x, hi.y - p.y} : p;
        };
        if (halfTurn) {
            info.measurements.reset(); // The 3D viewer's measurement snapshot uses the stock frame.
            for (auto &path : v.paths)
                for (auto &point : path.points)
                    point = orient(point);
            for (auto &bend : info.bends) {
                const auto start = orient({bend.start.x, bend.start.y});
                const auto end = orient({bend.end.x, bend.end.y});
                bend.start.x = start.x;
                bend.start.y = start.y;
                bend.end.x = end.x;
                bend.end.y = end.y;
                bend.offset.x = -bend.offset.x;
                bend.offset.y = -bend.offset.y;
            }
        }
        v.minimum = {0, 0};
        v.maximum = {hi.x, hi.y};
        v.dimensions.push_back({{0, 0}, {hi.x, 0}, hi.x, ""});
        v.dimensions.push_back({{0, 0}, {0, hi.y}, hi.y, ""});
        std::vector<double> ys, xs{0, hi.x};
        const auto dimensionLines = flatDimensionLines(unfolded, 1e-5);
        // On a dense interrupted profile, axial spacing is already
        // dimensioned on the folded projection. Keep actual flat bend
        // offsets and the callouts, rather than projecting every diagonal
        // endpoint onto both stock axes.
        const bool compactSegmented =
            !unfolded.repeatedBendGroups.empty() && dimensionLines.size() >= 7 &&
            drawing.classicalViews &&
            std::any_of(drawing.classicalViews->front().axialDimensions.begin(),
                        drawing.classicalViews->front().axialDimensions.end(),
                        [](const auto &d) { return d.pitchIntervals >= 3; });
        for (const auto &line : dimensionLines) {
            if (std::abs(line[0].y - line[1].y) < 1.e-5) {
                ys.push_back(line[0].y);
                if (!compactSegmented) {
                    xs.push_back(line[0].x);
                    xs.push_back(line[1].x);
                }
            } else if (std::abs(line[0].x - line[1].x) < 1.e-5) {
                xs.push_back(line[0].x);
                if (!compactSegmented) {
                    ys.push_back(line[0].y);
                    ys.push_back(line[1].y);
                }
            } else if (!compactSegmented) {
                xs.push_back(line[0].x);
                xs.push_back(line[1].x);
                ys.push_back(line[0].y);
                ys.push_back(line[1].y);
            }
        }
        const auto unique = [](auto &values) {
            std::sort(values.begin(), values.end());
            values.erase(std::unique(values.begin(), values.end(),
                                     [](double a, double b) { return std::abs(a - b) < 1e-5; }),
                         values.end());
        };
        unique(ys);
        unique(xs);
        for (auto y : ys)
            if (y > 1.e-5 && y < hi.y - 1.e-5)
                v.sectionDimensions.push_back({{hi.x, 0}, {hi.x, y}, y, ""});
        if (xs.size() > 2)
            for (std::size_t i = 1; i < xs.size(); ++i)
                v.axialDimensions.push_back(
                    {{xs[i - 1], hi.y}, {xs[i], hi.y}, xs[i] - xs[i - 1], ""});
        compactRepeatedFlat(unfolded, 1e-5);
        // Witnesses attach to the actual flat contour at the measured coordinate.
        // This changes presentation anchors only, never the measured value.
        const auto witness = [&](DrawingPoint target, bool horizontal) {
            std::optional<DrawingPoint> best;
            for (const auto &path : v.paths)
                for (std::size_t i = 1; i < path.points.size(); ++i) {
                    const auto a = path.points[i - 1], b = path.points[i];
                    const double from = horizontal ? a.x : a.y, to = horizontal ? b.x : b.y;
                    const double coordinate = horizontal ? target.x : target.y;
                    if (coordinate < std::min(from, to) - 1e-5 ||
                        coordinate > std::max(from, to) + 1e-5)
                        continue;
                    const auto consider = [&](DrawingPoint point) {
                        if (!best || std::hypot(point.x - target.x, point.y - target.y) <
                                         std::hypot(best->x - target.x, best->y - target.y))
                            best = point;
                    };
                    if (std::abs(to - from) < 1e-10) {
                        consider(a);
                        consider(b);
                    } else {
                        const double f = std::clamp((coordinate - from) / (to - from), 0., 1.);
                        consider({a.x + f * (b.x - a.x), a.y + f * (b.y - a.y)});
                    }
                }
            return best;
        };
        for (auto *dimensions : {&v.dimensions, &v.sectionDimensions, &v.axialDimensions}) {
            auto kept = dimensions->begin();
            for (auto it = dimensions->begin(); it != dimensions->end(); ++it) {
                if (stop.stop_requested())
                    throw DrawingError{"Cancelled", true};
                auto &dimension = *it;
                const bool horizontal = std::abs(dimension.end.x - dimension.start.x) >
                                        std::abs(dimension.end.y - dimension.start.y);
                const auto first = witness(dimension.start, horizontal),
                           second = witness(dimension.end, horizontal);
                if (!first || !second)
                    continue;
                dimension.witnesses = std::array{*first, *second};
                if (kept != it)
                    *kept = std::move(dimension);
                ++kept;
            }
            unfolded.dimensionsWithoutWitnesses += dimensions->end() - kept;
            dimensions->erase(kept, dimensions->end());
        }
        if (!restored)
            for (const auto &contour : OcctFlatPatternAccess::openingContours(*flat)) {
                budget += contour.size();
                if (budget > 200000)
                    throw DrawingError{"Drawing projection exceeds 200000 points"};
                DrawingPath path;
                for (const auto &p : contour)
                    path.points.push_back(orient({p.x, p.y}));
                v.paths.push_back(std::move(path));
            }
        drawing.flatPattern = std::move(unfolded);
    }
}
std::optional<DrawingTubeGeometry> copiedTubeProfile(const CadDocument &source,
                                                     BRepBuilderAPI_Copy &copy,
                                                     const TopTools_IndexedMapOfShape &faces,
                                                     std::stop_token stop) {
    const auto *prepared = OcctDocumentAccess::tubeProfile(source);
    if (!prepared && !OcctDocumentAccess::isRouteState(source))
        return {};
    if (prepared) {
        try {
            TopTools_IndexedMapOfShape originals;
            TopExp::MapShapes(OcctDocumentAccess::shape(source), TopAbs_FACE, originals);
            bool matches = originals.Extent() == faces.Extent();
            for (int i = 1; matches && i <= originals.Extent(); ++i) {
                if (stop.stop_requested())
                    throw DrawingError{"Cancelled", true};
                matches = copy.ModifiedShape(originals(i)).IsSame(faces(i));
            }
            if (matches) {
                auto result = *prepared;
                for (auto &bore : result.bores) {
                    if (bore.IsNull())
                        continue;
                    const auto mapped = copy.ModifiedShape(bore);
                    if (mapped.IsNull() || mapped.ShapeType() != TopAbs_WIRE) {
                        matches = false;
                        break;
                    }
                    bore = TopoDS::Wire(mapped);
                }
                if (matches)
                    return result;
            }
        } catch (const Standard_Failure &) {
            // Recognize again if OCCT cannot provide complete copy history.
        }
    }
    return drawingTubeProfile(copy.Shape(), faces, source.metadata().maximumToleranceMm, stop);
}
} // namespace
DrawingResult BendingDrawingBuilder::build(DocumentPtr document, DrawingRequest request,
                                           std::stop_token stop) const {
    try {
        const auto source = std::dynamic_pointer_cast<const CadDocument>(document);
        if (!source)
            return DrawingError{"Drawing requires a loaded STEP solid"};
        if (stop.stop_requested())
            return DrawingError{"Cancelled", true};
        const auto &original = OcctDocumentAccess::shape(*source);
        BRepBuilderAPI_Copy copy(original, true, false);
        const auto &shape = copy.Shape();
        TopTools_IndexedMapOfShape faces, edges;
        TopExp::MapShapes(shape, TopAbs_FACE, faces);
        TopExp::MapShapes(shape, TopAbs_EDGE, edges);
        constexpr DrawingComplexityLimits limits{4096, 16384};
        if (faces.Extent() > limits.faces || edges.Extent() > limits.edges)
            return DrawingError{"Drawing topology exceeds the supported complexity", false, limits};
        if (request.quarterTurns < -1 || request.quarterTurns > 3 ||
            (request.manualThicknessMm &&
             (!std::isfinite(*request.manualThicknessMm) || *request.manualThicknessMm <= 0)))
            return DrawingError{"Invalid drawing settings"};
        const auto &metadata = document->metadata();
        std::optional<DrawingTubeGeometry> tube;
        try {
            tube = copiedTubeProfile(*source, copy, faces, stop);
            if (!tube && !request.preparedFlatPattern && !OcctDocumentAccess::isRouteState(*source))
                tube = drawingTubeProfileWithEndReliefs(shape, faces, edges,
                                                        metadata.maximumToleranceMm, stop);
        } catch (const Standard_Failure &) {
            // Use the ordinary drawing path when the optional profile cannot be confirmed.
        }
        if (stop.stop_requested())
            return DrawingError{"Cancelled", true};
        std::size_t base = request.baseFace.value_or(0);
        if (base > static_cast<std::size_t>(faces.Extent()))
            return DrawingError{"Selected face belongs to another document",
                                false,
                                {},
                                DrawingBaseError::InvalidFaceIndex};
        if (!base)
            base = tube && tube->sideFace ? tube->sideFace : automaticBaseFace(faces, stop);
        if (!base)
            return DrawingError{"Choose a planar base face for the drawing",
                                false,
                                {},
                                DrawingBaseError::RequiresPlanarFace};
        const auto face = TopoDS::Face(faces(static_cast<int>(base)));
        BRepAdaptor_Surface surface(face);
        if (surface.GetType() != GeomAbs_Plane)
            return DrawingError{
                "The drawing base must be planar", false, {}, DrawingBaseError::RequiresPlanarFace};
        gp_Dir side = surface.Plane().Axis().Direction();
        if (face.Orientation() == TopAbs_REVERSED)
            side.Reverse();
        gp_Dir u = surface.Plane().XAxis().Direction();
        gp_Pnt anchor = surface.Plane().Location();
        double longest = 0;
        bool anchored = false;
        for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
            BRepAdaptor_Curve curve(TopoDS::Edge(e.Current()));
            if (!anchored) {
                anchor = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
                anchored = true;
            }
            if (curve.GetType() != GeomAbs_Line)
                continue;
            const auto a = curve.Value(curve.FirstParameter()),
                       b = curve.Value(curve.LastParameter());
            if (a.Distance(b) > longest) {
                longest = a.Distance(b);
                u = gp_Dir(gp_Vec(a, b));
                anchor = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
            }
        }
        auto bendAnalysis = tube ? BendAnalysis{} : metadata.bendAnalysis;
        bool drawingOnlyRecognition = false;
        bool retryMeasurements = bendAnalysis.status == BendRecognitionStatus::Unsupported &&
                                 metadata.maximumToleranceMm > .001 &&
                                 metadata.maximumToleranceMm <= .01;
        if (bendAnalysis.status == BendRecognitionStatus::Completed) {
            std::vector<bool> used(static_cast<std::size_t>(faces.Extent()) + 1);
            for (const auto &bend : bendAnalysis.bends) {
                used[bend.innerFace] = true;
                used[bend.outerFace] = true;
            }
            for (const auto &d : bendAnalysis.interiorContourDiagnostics) {
                used[d.candidate.innerFace] = true;
                used[d.candidate.outerFace] = true;
            }
            for (int i = 1; i <= faces.Extent(); ++i) {
                BRepAdaptor_Surface s(TopoDS::Face(faces(i)));
                if (used[static_cast<std::size_t>(i)] || s.GetType() != GeomAbs_Cylinder)
                    continue;
                double u0, u1, v0, v1;
                BRepTools::UVBounds(TopoDS::Face(faces(i)), u0, u1, v0, v1);
                if (u1 - u0 > std::numbers::pi / 180 &&
                    u1 - u0 < std::numbers::pi - std::numbers::pi / 180)
                    retryMeasurements = true;
            }
        }
        if (retryMeasurements) {
            auto measurements = recognizeBends(shape, metadata.maximumToleranceMm, stop,
                                               BendRecognitionPurpose::DrawingMeasurements);
            if (bendAnalysis.status != BendRecognitionStatus::Completed) {
                drawingOnlyRecognition = true;
                bendAnalysis = std::move(measurements);
            } else if (measurements.status == BendRecognitionStatus::Completed) {
                // Keep every strict result. A drawing-only candidate may only add
                // a pair whose walls are not already used by another strict zone.
                const auto occupied = [&](const RecognizedBend &b) {
                    const auto sharesWall = [&](const RecognizedBend &old) {
                        return old.innerFace == b.innerFace || old.outerFace == b.outerFace ||
                               old.innerFace == b.outerFace || old.outerFace == b.innerFace;
                    };
                    return std::any_of(bendAnalysis.bends.begin(), bendAnalysis.bends.end(),
                                       sharesWall) ||
                           std::any_of(bendAnalysis.interiorContourDiagnostics.begin(),
                                       bendAnalysis.interiorContourDiagnostics.end(),
                                       [&](const auto &old) { return sharesWall(old.candidate); });
                };
                for (const auto &b : measurements.bends)
                    if (!occupied(b)) {
                        bendAnalysis.bends.push_back(b);
                        drawingOnlyRecognition = true;
                    }
                for (const auto &d : measurements.interiorContourDiagnostics)
                    if (!occupied(d.candidate)) {
                        bendAnalysis.interiorContourDiagnostics.push_back(d);
                        drawingOnlyRecognition = true;
                    }
                if (drawingOnlyRecognition)
                    bendAnalysis.lengthToleranceMm =
                        std::max(bendAnalysis.lengthToleranceMm, measurements.lengthToleranceMm);
            }
        }
        auto flatSource = tube ? std::nullopt : readyFlatDrawingSource(document, request);
        std::optional<std::size_t> recoveredBend;
        if (!tube && bendAnalysis.bends.size() == metadata.bendAnalysis.bends.size()) {
            const auto nextBend = bendAnalysis.bends.size();
            const bool mayHaveSavedEdit = std::any_of(
                request.sectionEdits.begin(), request.sectionEdits.end(), [&](const auto &edit) {
                    return !edit.bends.empty() && edit.bends.back() == nextBend;
                });
            const bool canBuildEarly =
                !flatSource && request.unfoldSettings &&
                core::validUnfoldSettings(*request.unfoldSettings) &&
                (request.unfoldSettings->manualK ||
                 request.unfoldSettings->material != core::SheetMaterial::Unknown);
            // Only a section that can recover an additional bend needs the blank first.
            const bool buildEarly = canBuildEarly && canRecoverDrawingBend(*source, stop);
            if (buildEarly)
                flatSource = buildFlatDrawingSource(document, request, stop);
            const auto *flat = flatSource ? std::get_if<FlatPatternPtr>(&*flatSource) : nullptr;
            const auto *restored = flat && *flat && canUseFlatPatternOnDrawing((*flat)->info())
                                       ? OcctFlatPatternAccess::restoredDrawingBend(**flat)
                                       : nullptr;
            if (restored) {
                recoveredBend = nextBend;
                bendAnalysis.bends.push_back(*restored);
                drawingOnlyRecognition = true;
            } else if (mayHaveSavedEdit &&
                       (buildEarly || (!canBuildEarly && canRecoverDrawingBend(*source, stop)))) {
                discardUnavailableRecoveredSectionEdits(request.sectionEdits, nextBend);
            }
        }
        if (stop.stop_requested())
            throw DrawingError{"Cancelled", true};

        // A parallel bend axis makes the left view a useful true profile of the bend.
        if (tube && !request.baseFace && !tube->sideFace) {
            // Round stock has no planar wall. Look perpendicular to its axis, in the plane
            // of the slope of the chosen end where possible.
            const gp_Vec slope = gp_Vec(side) - gp_Vec(tube->axis) * side.Dot(tube->axis);
            side = slope.Magnitude() > 1e-6 ? gp_Dir(slope.Crossed(gp_Vec(tube->axis)))
                                            : gp_Ax2(gp_Pnt{}, tube->axis).XDirection();
        }
        const bool axialView = tube && side.IsNormal(tube->axis, 1e-6);
        u = axialView ? tube->axis : preferredAxis(bendAnalysis.bends, base, side, u);
        u = gp_Dir(gp_Vec(u) - gp_Vec(side) * gp_Vec(u).Dot(gp_Vec(side)));
        gp_Dir n = request.reverseView ? side.Reversed() : side;
        gp_Dir v = gp_Dir(gp_Vec(n).Crossed(gp_Vec(u)));
        int turns = request.quarterTurns;
        if (turns < 0) {
            turns = 0;
            if (!axialView) {
                const auto b = bounds(shape, {u, v, n});
                if ((b[3] - b[1]) > (b[2] - b[0]) * 1.2)
                    turns = 1;
            }
        }
        for (int i = 0; i < turns; ++i) {
            const auto previous = u;
            u = v;
            v = previous.Reversed();
        }
        const gp_Dir isoN(gp_Vec(u) * 1.0 + gp_Vec(v) * 1.0 + gp_Vec(n) * 1.0);
        const gp_Dir isoU(gp_Vec(u) - gp_Vec(n));
        std::array<Frame, 4> frames{{{u, v, n},
                                     {u, n.Reversed(), v},
                                     {n, v, u.Reversed()},
                                     {isoU, gp_Dir(gp_Vec(isoN).Crossed(gp_Vec(isoU))), isoN}}};
        auto drawing = std::make_shared<BendingDrawing>();
        drawing->baseFace = base;
        drawing->drawingOnlyRecognition = drawingOnlyRecognition;
        drawing->bendRecognitionStatus = bendAnalysis.status;
        drawing->automaticBase = !request.baseFace;
        drawing->reverseView = request.reverseView;
        drawing->unrecognizedCylindricalFaces = bendAnalysis.unrecognizedCylindricalFaces;
        const auto utf8 = metadata.sourcePath.filename().u8string();
        drawing->sourceName.assign(utf8.begin(), utf8.end());
        std::size_t budget = 0;
        auto openings = drawingOpenings(shape, faces, stop, 0, tube ? &*tube : nullptr);
        if (tube) {
            if (axialView) {
                tube->profile.vertical = std::abs(v.Dot(tube->axis)) > .5;
                tube->profile.cutsDegrees = tube->cutsDegrees;
                if ((tube->profile.vertical ? v : u).Dot(tube->axis) < 0)
                    std::swap(tube->profile.cutsDegrees[0], tube->profile.cutsDegrees[1]);
            }
            drawing->tubeProfile = tube->profile;
            std::erase_if(openings, [&](const auto &opening) {
                return std::any_of(tube->bores.begin(), tube->bores.end(),
                                   [&](const auto &bore) { return opening.wire.IsSame(bore); });
            });
        }
        const std::array<gp_Ax2, 3> classicalFrames{
            gp_Ax2(gp_Pnt(0, 0, 0), frames[0].normal, frames[0].u),
            gp_Ax2(gp_Pnt(0, 0, 0), frames[1].normal, frames[1].u),
            gp_Ax2(gp_Pnt(0, 0, 0), frames[2].normal, frames[2].u)};
        drawing->classicalViews.emplace();
        auto profileGroup = planProfileGroup(shape, bendAnalysis.bends, frames,
                                             bendAnalysis.lengthToleranceMm, budget, stop);
        for (std::size_t i = 0; i < frames.size(); ++i) {
            if (i == 3) {
                TopTools_IndexedMapOfShape bendEdges;
                try {
                    bendEdges = bendBoundaryEdges(shape, faces, bendAnalysis, stop);
                } catch (const Standard_Failure &) {
                    // Optional boundaries must not prevent creating the drawing.
                }
                drawing->views[i] = viewOf(shape, frames[i], budget, stop, nullptr, &bendEdges);
                try {
                    drawing->isometricFill = makeDrawingIsometricFill(
                        OcctDocumentAccess::shape(*source),
                        gp_Ax2(gp_Pnt(0, 0, 0), frames[i].normal, frames[i].u), drawing->views[i],
                        stop);
                } catch (const Standard_Failure &) {
                    // Fall back to vector contours if the import mesh cannot be used.
                }
                if (stop.stop_requested())
                    return DrawingError{"Cancelled", true};
                continue;
            }
            drawing->views[i] = viewOf(shape, frames[i], budget, stop, &openings);
            if (i < 3)
                (*drawing->classicalViews)[i] = drawing->views[i];
            if (!tube && i > 0 && i < 3 &&
                std::any_of(openings.begin(), openings.end(), [&](const auto &o) {
                    return o.normal.IsParallel(frames[i].normal, 1e-7);
                })) {
                const Frame oppositeFrame{frames[i].u, frames[i].v.Reversed(),
                                          frames[i].normal.Reversed()};
                auto opposite = viewOf(shape, oppositeFrame, budget, stop, &openings);
                if (opposite.visibleOpeningCount > drawing->views[i].visibleOpeningCount) {
                    frames[i].v.Reverse();
                    frames[i].normal.Reverse();
                    opposite.reverseProjection = true;
                    drawing->views[i] = std::move(opposite);
                    drawing->auxiliaryViews.push_back({drawing->views[i], i == 1 ? "Ц" : "Ч", i});
                    const auto &main = (*drawing->classicalViews)[0];
                    const auto direction = classicalFrames[i].Direction();
                    const double dx = direction.Dot(classicalFrames[0].XDirection());
                    const double dy = direction.Dot(classicalFrames[0].YDirection());
                    const DrawingPoint viewAnchor{(main.minimum.x + main.maximum.x) / 2 -
                                                      dx * (main.maximum.x - main.minimum.x) / 2,
                                                  (main.minimum.y + main.maximum.y) / 2 -
                                                      dy * (main.maximum.y - main.minimum.y) / 2};
                    (*drawing->classicalViews)[0].viewArrows.push_back(
                        {viewAnchor, {dx, dy}, drawing->auxiliaryViews.back().designation});
                }
            }
        }
        std::optional<DrawingTubeBreaks> tubeBreaks;
        if (tube && request.allowBreaks)
            tubeBreaks.emplace(faces, edges, *tube, stop);
        if (tube) {
            try {
                auto &views = *drawing->classicalViews;
                const auto locations = addDrawingTubeCuts(*tube, faces, classicalFrames,
                                                          {&views[0], &views[1], &views[2]}, stop);
                addTubeReverseViews(*drawing, shape, *tube, classicalFrames, openings, budget,
                                    stop);
                addMissingTubeWallViews(*drawing, shape, *tube, classicalFrames, openings, budget,
                                        stop);
                addTubeEndDetails(*drawing, shape, faces, *tube,
                                  tubeBreaks ? &*tubeBreaks : nullptr, classicalFrames, locations,
                                  budget, stop);
                for (std::size_t i = 0; i < views.size(); ++i)
                    drawing->views[i].tubeCuts = views[i].tubeCuts;
            } catch (const Standard_Failure &) {
                // A local anchor is optional. The projected geometry and header remain readable.
            }
        }
        const auto &fv = drawing->views[0];
        const double width = fv.maximum.x - fv.minimum.x;
        const double section = std::max(fv.maximum.y - fv.minimum.y,
                                        drawing->views[1].maximum.y - drawing->views[1].minimum.y);
        if (request.allowBreaks && !profileGroup && drawingScale(*drawing).value_or(0) < .5 &&
            width > 300 && width > 5 * section) {
            std::optional<std::array<double, 2>> gap;
            if (tubeBreaks) {
                gap = tubeBreaks->find(frames[0].u, fv.minimum.x, fv.maximum.x);
            } else if (homogeneous(shape, frames[0], fv.minimum.x, fv.maximum.x)) {
                const double keep = std::max(80., 2.5 * section);
                gap = {{fv.minimum.x + keep / 2, fv.maximum.x - keep / 2}};
            }
            if (gap) {
                for (std::size_t i : {0, 1}) {
                    drawing->views[i].omittedX = gap;
                    (*drawing->classicalViews)[i].omittedX = gap;
                }
                if (tube) {
                    for (auto &auxiliary : drawing->auxiliaryViews)
                        if (auxiliary.projection < 2 && !auxiliary.tubeEnd && !auxiliary.tubeWall)
                            auxiliary.view.omittedX = gap;
                    for (auto &view : *drawing->classicalViews)
                        for (auto &arrow : view.viewArrows)
                            if (view.omittedX && arrow.anchor.x > (*gap)[0] &&
                                arrow.anchor.x < (*gap)[1])
                                arrow.anchor.x = (view.minimum.x + (*gap)[0]) / 2;
                }
            }
        }
        if (stop.stop_requested())
            return DrawingError{"Cancelled", true};
        const double baseScale = drawingScale(*drawing).value_or(1);
        const auto addBend = [&](const RecognizedBend &bend, bool diagnostic) {
            const gp_Vec axisVector(gp_Pnt(bend.axisStart.x, bend.axisStart.y, bend.axisStart.z),
                                    gp_Pnt(bend.axisEnd.x, bend.axisEnd.y, bend.axisEnd.z));
            std::size_t best = 0;
            for (std::size_t i = 1; i < 3; ++i)
                if (std::abs(axisVector.Dot(gp_Vec(frames[i].normal))) >
                    std::abs(axisVector.Dot(gp_Vec(frames[best].normal))))
                    best = i;
            const auto inner = TopoDS::Face(faces(static_cast<int>(bend.innerFace)));
            double u0, u1, v0, v1;
            BRepTools::UVBounds(inner, u0, u1, v0, v1);
            const auto at = BRepAdaptor_Surface(inner).Value((u0 + u1) / 2, (v0 + v1) / 2);
            bool noted = false;
            DrawingBend row{bend.angleRadians,
                            bend.innerRadiusMm,
                            bend.thicknessMm,
                            bend.lengthMm,
                            {},
                            diagnostic,
                            bend.trimmedEnds,
                            {}};
            if (!diagnostic) {
                const gp_Dir axis(axisVector);
                const auto angular = drawingBendCorner(bend, faces, at);
                if (angular)
                    row.interiorAngleRadians = angular->interior;
                const bool grouped =
                    profileGroup &&
                    std::find(profileGroup->members.begin(), profileGroup->members.end(),
                              drawing->bends.size()) != profileGroup->members.end();
                const gp_Pnt station =
                    grouped ? profileGroup->station
                            : gp_Pnt(bend.axisStart.x, bend.axisStart.y, bend.axisStart.z)
                                  .Translated(axisVector * .5);
                std::array<std::optional<FlangeSize>, 2> measured;
                for (std::size_t i = 0; i < 2; ++i) {
                    const auto other =
                        TopoDS::Face(faces(static_cast<int>(bend.flangeFaces[(1 - i) * 2 + 1])));
                    BRepAdaptor_Surface os(other);
                    if (os.GetType() == GeomAbs_Plane)
                        measured[i] = flangeSize(
                            TopoDS::Face(faces(static_cast<int>(bend.flangeFaces[i * 2 + 1]))),
                            os.Plane(), axis);
                    if (measured[i]) {
                        extendToAdjacentBend(*measured[i], bend.flangeFaces[i * 2 + 1],
                                             drawing->bends.size(), bendAnalysis.bends, faces, axis,
                                             station, bendAnalysis.lengthToleranceMm);
                        row.outerFlangeMm[i] = measured[i]->value;
                    }
                }
                const bool trueProfile = std::abs(axis.Dot(frames[best].normal)) > 1 - 1e-7;
                const bool enlarged = row.interiorAngleRadians &&
                                      ((bend.innerRadiusMm + bend.thicknessMm) * baseScale < 1.5 ||
                                       !trueProfile || bendAnalysis.bends.size() > 1);
                auto profileFrame = grouped ? profileGroup->frame : frames[best];
                std::optional<DrawingView> detail;
                if (enlarged && measured[0] && measured[1]) {
                    if (drawing->details.size() >= 24)
                        throw std::runtime_error("At most 24 enlarged bend profiles are supported");
                    if (!trueProfile) {
                        const gp_Vec horizontal =
                            gp_Vec(profileFrame.u) -
                            gp_Vec(axis) * gp_Vec(profileFrame.u).Dot(gp_Vec(axis));
                        profileFrame = {gp_Dir(horizontal),
                                        gp_Dir(gp_Vec(axis).Crossed(horizontal)), axis};
                    }
                    const double radius =
                        std::max(12., std::min(measured[0]->value, measured[1]->value) +
                                          (bend.innerRadiusMm + bend.thicknessMm));
                    detail = sectionView(shape, profileFrame, station, measured[0]->corner, radius,
                                         budget, stop);
                }
                auto &profile = detail ? *detail : drawing->views[best];
                const bool angleShown = angular && (detail || trueProfile);
                if (angleShown)
                    profile.angles.push_back(
                        {project(angular->point, profileFrame),
                         project(angular->point.Translated(gp_Vec(angular->directions[0])),
                                 profileFrame),
                         project(angular->point.Translated(gp_Vec(angular->directions[1])),
                                 profileFrame),
                         *row.interiorAngleRadians,
                         (bend.innerRadiusMm + bend.thicknessMm) /
                                 std::sin(*row.interiorAngleRadians / 2) -
                             bend.innerRadiusMm});
                bool thicknessAdded = false;
                std::array<bool, 2> dimensionShown{};
                for (std::size_t i = 0; i < 2; ++i) {
                    if (!measured[i])
                        continue;
                    const auto &m = *measured[i];
                    auto endPoint = m.end;
                    if (detail) {
                        endPoint.Translate(gp_Vec(axis) * gp_Vec(m.end, station).Dot(gp_Vec(axis)));
                        const bool virtualEnd = m.virtualEnd.has_value();
                        const auto checkedFace =
                            virtualEnd ? TopoDS::Face(faces(static_cast<int>(
                                             bendAnalysis.bends[*m.virtualEnd].innerFace)))
                                       : TopoDS::Face(
                                             faces(static_cast<int>(bend.flangeFaces[i * 2 + 1])));
                        const auto checkedPoint =
                            virtualEnd ? bendSurfacePoint(bendAnalysis.bends[*m.virtualEnd], faces,
                                                          station)
                                       : endPoint;
                        BRepClass_FaceClassifier onSection(checkedFace, checkedPoint, 1e-5);
                        if (onSection.State() != TopAbs_IN && onSection.State() != TopAbs_ON)
                            continue;
                    }
                    const auto end = project(m.end, profileFrame);
                    const bool insideDetail =
                        grouped || !detail ||
                        std::hypot(end.x - (profile.minimum.x + profile.maximum.x) / 2,
                                   end.y - (profile.minimum.y + profile.maximum.y) / 2) <
                            (profile.maximum.x - profile.minimum.x) * .49;
                    if (!insideDetail)
                        continue;
                    if (detail || drawing->bends.empty()) {
                        const auto direction = gp_Vec(m.corner, m.end).Normalized();
                        if (std::abs(direction.Dot(gp_Vec(profileFrame.normal))) < 1e-7) {
                            profile.dimensions.push_back({project(m.corner, profileFrame), end,
                                                          m.value, "H" + std::to_string(i + 1)});
                            dimensionShown[i] = true;
                        }
                    }
                    if (m.virtualEnd || thicknessAdded || (!detail && !drawing->bends.empty()))
                        continue;
                    const auto innerFace =
                        TopoDS::Face(faces(static_cast<int>(bend.flangeFaces[i * 2])));
                    BRepAdaptor_Surface innerSurface(innerFace);
                    if (innerSurface.GetType() != GeomAbs_Plane)
                        continue;
                    const auto pln = innerSurface.Plane();
                    const double distance =
                        gp_Vec(pln.Location(), endPoint).Dot(gp_Vec(pln.Axis().Direction()));
                    const auto innerEnd =
                        endPoint.Translated(-gp_Vec(pln.Axis().Direction()) * distance);
                    BRepClass_FaceClassifier inside(innerFace, innerEnd, 1e-5);
                    if (std::abs(gp_Vec(pln.Axis().Direction()).Dot(gp_Vec(profileFrame.normal))) <
                            1e-7 &&
                        std::abs(std::abs(distance) - bend.thicknessMm) < 1e-5 &&
                        (inside.State() == TopAbs_ON || inside.State() == TopAbs_IN)) {
                        profile.dimensions.push_back(
                            {project(innerEnd, profileFrame), end, std::abs(distance), "t"});
                        thicknessAdded = true;
                    }
                }
                auto noteAnchor = at;
                if (detail) {
                    noteAnchor.Translate(gp_Vec(axis) * gp_Vec(at, station).Dot(gp_Vec(axis)));
                    BRepClass_FaceClassifier inSection(inner, noteAnchor, 1e-5);
                    if (inSection.State() != TopAbs_IN && inSection.State() != TopAbs_ON)
                        throw std::runtime_error(
                            "The bend midpoint section misses the measured radius");
                }
                profile.bendNotes.push_back(
                    {project(noteAnchor, profileFrame), drawing->bends.size()});
                if (angleShown && dimensionShown[0] && dimensionShown[1])
                    profile.dimensionedBends.push_back(drawing->bends.size());
                noted = true;
                if (detail) {
                    const std::string designation =
                        "А" + std::to_string(drawing->details.size() + 1);
                    const double radius = (detail->maximum.x - detail->minimum.x) / 2;
                    drawing->views[best].detailLocators.push_back(
                        {project(at, frames[best]), radius, designation});
                    if (best != 0)
                        drawing->views[0].detailLocators.push_back(
                            {project(at, frames[0]), radius, designation});
                    drawing->details.push_back(
                        {std::move(*detail), drawing->bends.size(), designation});
                }
            }
            if (!noted)
                drawing->views[best].bendNotes.push_back(
                    {project(at, frames[best]), drawing->bends.size()});
            drawing->bends.push_back(row);
        };
        for (const auto &bend : bendAnalysis.bends)
            addBend(bend, false);
        for (const auto &d : bendAnalysis.interiorContourDiagnostics)
            addBend(d.candidate, true);
        if (profileGroup &&
            std::all_of(
                profileGroup->members.begin(), profileGroup->members.end(), [&](auto index) {
                    return std::any_of(drawing->details.begin(), drawing->details.end(),
                                       [index](const auto &d) { return d.bendIndex == index; });
                })) {
            auto combined = std::move(profileGroup->view);
            for (auto index : profileGroup->members) {
                const auto detail =
                    std::find_if(drawing->details.begin(), drawing->details.end(),
                                 [index](const auto &d) { return d.bendIndex == index; });
                const auto &detailView = detail->view;
                combined.angles.insert(combined.angles.end(), detailView.angles.begin(),
                                       detailView.angles.end());
                combined.bendNotes.insert(combined.bendNotes.end(), detailView.bendNotes.begin(),
                                          detailView.bendNotes.end());
                combined.dimensionedBends.insert(combined.dimensionedBends.end(),
                                                 detailView.dimensionedBends.begin(),
                                                 detailView.dimensionedBends.end());
                for (const auto &dimension : detailView.dimensions) {
                    const auto equalPoint = [](DrawingPoint a, DrawingPoint b) {
                        return std::hypot(a.x - b.x, a.y - b.y) < 1e-5;
                    };
                    const bool duplicate =
                        std::any_of(combined.dimensions.begin(), combined.dimensions.end(),
                                    [&](const auto &old) {
                                        return std::abs(old.valueMm - dimension.valueMm) < 1e-5 &&
                                               ((old.label == "t" && dimension.label == "t") ||
                                                (equalPoint(old.start, dimension.start) &&
                                                 equalPoint(old.end, dimension.end)) ||
                                                (equalPoint(old.start, dimension.end) &&
                                                 equalPoint(old.end, dimension.start)));
                                    });
                    if (!duplicate)
                        combined.dimensions.push_back(dimension);
                }
            }
            std::vector<DrawingDetail> details;
            details.push_back({std::move(combined), profileGroup->members.front(), "А1", true});
            for (auto &detail : drawing->details)
                if (std::find(profileGroup->members.begin(), profileGroup->members.end(),
                              detail.bendIndex) == profileGroup->members.end())
                    details.push_back(std::move(detail));
            drawing->details = std::move(details);
            for (auto &projection : drawing->views) {
                projection.labels.clear();
                projection.detailLocators.clear();
            }
            profileGroup->marker.designation = "А1";
            drawing->views[0].sectionMarkers.push_back(profileGroup->marker);
            for (std::size_t i = 1; i < drawing->details.size(); ++i) {
                auto &detail = drawing->details[i];
                detail.designation = "А" + std::to_string(i + 1);
                const auto &bend = bendAnalysis.bends[detail.bendIndex];
                const gp_Pnt station =
                    gp_Pnt(bend.axisStart.x, bend.axisStart.y, bend.axisStart.z)
                        .Translated(
                            gp_Vec(gp_Pnt(bend.axisStart.x, bend.axisStart.y, bend.axisStart.z),
                                   gp_Pnt(bend.axisEnd.x, bend.axisEnd.y, bend.axisEnd.z)) *
                            .5);
                const auto at = bendSurfacePoint(bend, faces, station);
                drawing->views[0].detailLocators.push_back(
                    {project(at, frames[0]), (detail.view.maximum.x - detail.view.minimum.x) / 2,
                     detail.designation});
            }
        }
        for (std::size_t i = 0; i < bendAnalysis.bends.size(); ++i)
            for (std::size_t j = i + 1; j < bendAnalysis.bends.size(); ++j) {
                const auto &a = bendAnalysis.bends[i], &b = bendAnalysis.bends[j];
                const gp_Dir first(gp_Vec(gp_Pnt(a.axisStart.x, a.axisStart.y, a.axisStart.z),
                                          gp_Pnt(a.axisEnd.x, a.axisEnd.y, a.axisEnd.z)));
                const gp_Dir second(gp_Vec(gp_Pnt(b.axisStart.x, b.axisStart.y, b.axisStart.z),
                                           gp_Pnt(b.axisEnd.x, b.axisEnd.y, b.axisEnd.z)));
                if (sharedOuterFace(a, b) && !first.IsParallel(second, 1e-7) &&
                    std::abs(first.Dot(second)) > std::cos(std::numbers::pi / 12))
                    drawing->variableProfile = DrawingVariableProfile::NotMeasured;
            }
        if (profileGroup && drawing->bends.size() == bendAnalysis.bends.size()) {
            try {
                if (auto variable = variableSections(shape, faces, bendAnalysis.bends,
                                                     *profileGroup, frames[0], budget, stop)) {
                    drawing->variableProfile = DrawingVariableProfile::Measured;
                    drawing->details = std::move(variable->details);
                    for (auto &projection : drawing->views) {
                        projection.labels.clear();
                        projection.detailLocators.clear();
                        projection.sectionMarkers.clear();
                    }
                    drawing->views[0].sectionMarkers = std::move(variable->markers);
                    drawing->views[0].sectionDimensions = std::move(variable->positions);
                    drawing->views[0].directionNotes.push_back(variable->direction);
                }
            } catch (const Standard_Failure &) {
                // Optional measurements must not hide the ordinary projections.
            } catch (const std::runtime_error &) {
                // NotMeasured remains visible on the sheet; cancellation is not caught here.
            }
        }
        if (!tube) {
            // Full circular surfaces (for example, bores) are not press-bend candidates.
            std::vector<bool> used(static_cast<std::size_t>(faces.Extent()) + 1);
            for (const auto &bend : bendAnalysis.bends) {
                used[bend.innerFace] = true;
                used[bend.outerFace] = true;
            }
            for (const auto &d : bendAnalysis.interiorContourDiagnostics) {
                used[d.candidate.innerFace] = true;
                used[d.candidate.outerFace] = true;
            }
            for (const auto &opening : openings)
                for (auto faceIndex : opening.wallFaces)
                    used[faceIndex] = true;
            drawing->unrecognizedCylindricalFaces = 0;
            for (auto index : drawingContourRoundings(shape, faces, bendAnalysis.bends,
                                                      bendAnalysis.lengthToleranceMm, stop))
                used[index] = true;
            for (int i = 1; i <= faces.Extent(); ++i) {
                BRepAdaptor_Surface cylinderSurface(TopoDS::Face(faces(i)));
                if (cylinderSurface.GetType() != GeomAbs_Cylinder ||
                    used[static_cast<std::size_t>(i)])
                    continue;
                double u0, u1, v0, v1;
                BRepTools::UVBounds(TopoDS::Face(faces(i)), u0, u1, v0, v1);
                if (u1 - u0 < 2 * std::numbers::pi - 1e-5)
                    ++drawing->unrecognizedCylindricalFaces;
            }
        }
        if (drawing->variableProfile != DrawingVariableProfile::Measured) {
            drawing->profiles = drawingProfiles(
                bendAnalysis.bends, faces, gp_Ax2(gp_Pnt(0, 0, 0), frames[0].normal, frames[0].u),
                bendAnalysis.lengthToleranceMm, stop);
            for (auto &profile : drawing->profiles) {
                const auto &first = bendAnalysis.bends[profile.bends.front()];
                const gp_Pnt axisPoint(first.axisStart.x, first.axisStart.y, first.axisStart.z);
                const gp_Vec axis(profile.normal.x, profile.normal.y, profile.normal.z);
                const gp_Pnt station(profile.station.x, profile.station.y, profile.station.z);
                profile.locator = project(
                    axisPoint.Translated(axis * gp_Vec(axisPoint, station).Dot(axis)), frames[3]);
                for (std::size_t k = 0; k < profile.bends.size(); ++k)
                    drawing->bends[profile.bends[k]].interiorAngleRadians =
                        profile.view.angles[k].radians;
                for (const auto &segment : profile.segments)
                    for (auto adjacent : {segment.previousBend, segment.nextBend}) {
                        if (!adjacent)
                            continue;
                        const auto &adjacentBend = bendAnalysis.bends[*adjacent];
                        for (std::size_t sideIndex = 0; sideIndex < 2; ++sideIndex) {
                            std::array pair{adjacentBend.flangeFaces[sideIndex * 2],
                                            adjacentBend.flangeFaces[sideIndex * 2 + 1]};
                            std::sort(pair.begin(), pair.end());
                            if (pair == segment.wallFaces)
                                drawing->bends[*adjacent].outerFlangeMm[sideIndex] =
                                    segment.dimension.valueMm;
                        }
                    }
            }
        }
        drawing->declaredThicknessMm = request.manualThicknessMm;
        if (tube) {
            drawing->thicknessMm = tube->profile.wallMm;
        } else if (!drawing->bends.empty()) {
            const double t = drawing->bends.front().thicknessMm;
            if (std::all_of(drawing->bends.begin(), drawing->bends.end(),
                            [t](const auto &b) { return std::abs(b.thicknessMm - t) < 1e-5; })) {
                drawing->thicknessMm = t;
                drawing->localThickness = true;
            }
        } else if (metadata.thickness.status == ThicknessStatus::Detected) {
            drawing->thicknessMm = metadata.thickness.thicknessMm;
        }
        if (!drawing->thicknessMm && request.manualThicknessMm) {
            drawing->thicknessMm = request.manualThicknessMm;
            drawing->manualThickness = true;
        }
        const double arrow = std::max(5.0, std::min(30.0, longest * .2));
        drawing->views[3].sideAnchor = project(anchor, frames[3]);
        drawing->views[3].sideTip = project(anchor.Translated(gp_Vec(side) * arrow), frames[3]);
        for (std::size_t i = 0; i < 3; ++i) {
            overallDimensions(shape, frames[i], drawing->views[i], stop);
            const Frame frame{classicalFrames[i].XDirection(), classicalFrames[i].YDirection(),
                              classicalFrames[i].Direction()};
            const auto &projection = drawing->views[i];
            overallDimensions(shape, frame, (*drawing->classicalViews)[i], stop,
                              projection.reverseProjection ==
                                      (*drawing->classicalViews)[i].reverseProjection
                                  ? &projection
                                  : nullptr);
        }
        if (bendAnalysis.status == BendRecognitionStatus::Completed && bendAnalysis.bends.empty() &&
            bendAnalysis.interiorContourDiagnostics.empty() &&
            metadata.thickness.status == ThicknessStatus::Detected) {
            std::size_t opposite = 0;
            bool ambiguous = false;
            for (const auto &e : metadata.thickness.evidence) {
                if (e.kind != ThicknessEvidenceKind::PlanarWalls ||
                    (e.firstFace != base && e.secondFace != base))
                    continue;
                const auto candidate = e.firstFace == base ? e.secondFace : e.firstFace;
                ambiguous |= opposite && opposite != candidate;
                opposite = candidate;
            }
            auto &main = (*drawing->classicalViews)[0];
            if (opposite) {
                try {
                    main.sectionDimensions = contourStepDimensions(face, frames[0], main, stop);
                    drawing->views[0].sectionDimensions = main.sectionDimensions;
                } catch (const Standard_Failure &) {
                    // A contour measurement is optional if OCCT cannot read the outer wire.
                }
            }
            if (!ambiguous && opposite && opposite <= static_cast<std::size_t>(faces.Extent())) {
                try {
                    main.contourCorners = confirmedPlateCorners(
                        shape, face, TopoDS::Face(faces(static_cast<int>(opposite))), frames[0],
                        stop);
                    drawing->views[0].contourCorners = main.contourCorners;
                } catch (const Standard_Failure &) {
                    // Optional corner sizes require usable analytic geometry on both faces.
                }
            }
        }
        for (auto &auxiliary : drawing->auxiliaryViews) {
            if (auxiliary.tubeEnd || auxiliary.tubeWall)
                continue;
            auto frame = frames.at(auxiliary.projection);
            if (auxiliary.view.reverseProjection !=
                drawing->views[auxiliary.projection].reverseProjection) {
                frame.v.Reverse();
                frame.normal.Reverse();
            }
            const auto &projection = drawing->views[auxiliary.projection];
            overallDimensions(shape, frame, auxiliary.view, stop,
                              projection.reverseProjection == auxiliary.view.reverseProjection
                                  ? &projection
                                  : nullptr);
        }
        if (drawing->variableProfile != DrawingVariableProfile::Measured)
            prepareClassicalDrawing(shape, faces, bendAnalysis.bends, classicalFrames, *drawing,
                                    bendAnalysis.lengthToleranceMm, budget, stop,
                                    request.sectionEdits, recoveredBend);
        else if (!request.sectionEdits.empty())
            throw DrawingError{"Для этого типа сечения ручная настройка пока недоступна"};
        if (!tube) {
            try {
                if (!flatSource)
                    flatSource = buildFlatDrawingSource(document, request, stop);
                prepareFlatDrawing(*drawing, *flatSource, frames[0].v, budget, stop);
            } catch (const DrawingError &error) {
                if (error.cancelled)
                    throw;
                drawing->flatPatternError =
                    FlatPatternError{FlatPatternErrorCode::Failed, error.detail};
            } catch (const Standard_Failure &error) {
                drawing->flatPatternError =
                    FlatPatternError{FlatPatternErrorCode::Failed,
                                     error.GetMessageString() ? error.GetMessageString()
                                                              : "Flat contour preparation failed"};
            } catch (const std::runtime_error &error) {
                drawing->flatPatternError =
                    FlatPatternError{FlatPatternErrorCode::Failed, error.what()};
            }
        }
        if (!drawingScale(*drawing))
            return DrawingError{"The part does not fit the supported A3 / standard scale range"};
        return BendingDrawingPtr(std::move(drawing));
    } catch (const DrawingError &error) {
        return error;
    } catch (const Standard_Failure &error) {
        return DrawingError{error.GetMessageString() ? error.GetMessageString()
                                                     : "OCCT HLR failed"};
    } catch (const std::exception &error) {
        return DrawingError{error.what()};
    }
}
} // namespace bending::cad
