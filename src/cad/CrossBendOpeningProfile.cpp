#include "CrossBendOpeningProfile.h"
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <ElCLib.hxx>
#include <GProp_GProps.hxx>
#include <Geom2dConvert.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <GeomAPI.hxx>
#include <GeomConvert_BSplineCurveToBezierCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <cmath>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
#include <numbers>
#include <ranges>

namespace bending::cad {
namespace {
constexpr double angularTolerance = 1.e-7;
constexpr double joinLimit = 1.e-4;
constexpr int maximumPoles = 4096;
// This polyline bounds the rim deviation. Export tessellation has a separate limit.
constexpr std::size_t maximumProofPoints = 8192;

bool sameSupport(const BRepAdaptor_Surface &a, const BRepAdaptor_Surface &b, double tolerance) {
    if (a.GetType() != b.GetType())
        return false;
    if (a.GetType() == GeomAbs_Plane) {
        const auto first = a.Plane(), second = b.Plane();
        return first.Axis().Direction().IsParallel(second.Axis().Direction(), angularTolerance) &&
               first.Distance(second.Location()) <= tolerance;
    }
    if (a.GetType() != GeomAbs_Cylinder)
        return false;
    const auto first = a.Cylinder(), second = b.Cylinder();
    return first.Axis().Direction().IsParallel(second.Axis().Direction(), angularTolerance) &&
           gp_Lin(first.Axis()).Distance(second.Location()) <= tolerance &&
           std::abs(first.Radius() - second.Radius()) <= tolerance;
}

bool nearBoundedSupport(const TopoDS_Shape &stock, const BRepAdaptor_Surface &skin,
                        const gp_Pnt &point, double tolerance) {
    const auto vertex = BRepBuilderAPI_MakeVertex(point).Vertex();
    for (TopExp_Explorer it(stock, TopAbs_FACE); it.More(); it.Next()) {
        const auto face = TopoDS::Face(it.Current());
        if (!sameSupport(skin, BRepAdaptor_Surface(face, false), tolerance))
            continue;
        const BRepExtrema_DistShapeShape distance(vertex, face);
        if (distance.IsDone() && distance.Value() <= tolerance)
            return true;
    }
    return false;
}

bool containsRim(const TopoDS_Shape &stock, const TopoDS_Face &face, const TopoDS_Edge &edge,
                 double tolerance) {
    const BRepAdaptor_Surface skin(face, false);
    bool supported = false;
    for (TopExp_Explorer it(stock, TopAbs_FACE); it.More() && !supported; it.Next())
        supported =
            sameSupport(skin, BRepAdaptor_Surface(TopoDS::Face(it.Current()), false), tolerance);
    if (!supported)
        return false;
    // Disambiguate segments on the same support at opposite ends of a sheet.
    // Coverage of the complete opening is verified against the localized plug separately.
    BRepClass3d_SolidClassifier classifier(stock);
    const BRepAdaptor_Curve curve(edge);
    Handle(Geom2d_Curve) pcurve;
    double first = 0, last = 0;
    for (const double f : {.125, .5, .875}) {
        const auto u = std::lerp(curve.FirstParameter(), curve.LastParameter(), f);
        const auto point = curve.Value(u);
        classifier.Perform(point, tolerance);
        if (classifier.State() == TopAbs_ON)
            continue;
        if (classifier.State() == TopAbs_UNKNOWN)
            return false;
        // A STEP 3D approximation can sit just off its analytic skin. Keep
        // the original parameter and spend one tolerance budget between the
        // two representations and the actual trimmed face of the stock.
        if (pcurve.IsNull()) {
            if (!BRep_Tool::SameParameter(edge) || !BRep_Tool::SameRange(edge))
                return false;
            pcurve = BRep_Tool::CurveOnSurface(edge, face, first, last);
            if (pcurve.IsNull() || !std::isfinite(first) || !std::isfinite(last) || first >= last)
                return false;
        }
        if (!(u >= first && u <= last))
            return false;
        const auto uv = pcurve->Value(u);
        if (!std::isfinite(uv.X()) || !std::isfinite(uv.Y()))
            return false;
        const auto onSkin = skin.Value(uv.X(), uv.Y());
        const double remaining = tolerance - point.Distance(onSkin);
        if (!std::isfinite(remaining) || remaining <= 0 ||
            !nearBoundedSupport(stock, skin, onSkin, remaining))
            return false;
        classifier.Perform(onSkin, remaining);
        if (classifier.State() != TopAbs_ON)
            return false;
    }
    return true;
}

struct Owners {
    const SheetBendRegion *bend;
    const SheetWallRegion *wall;
};

std::optional<Owners> findOwners(const CrossBendOpening &opening, const SheetLayout &layout,
                                 double tolerance) {
    std::optional<Owners> result;
    for (const auto &bend : layout.bends) {
        if (!containsRim(bend.solid, opening.bendSkins[0], opening.bendRims[0], tolerance) ||
            !containsRim(bend.solid, opening.bendSkins[1], opening.bendRims[1], tolerance))
            continue;
        for (const auto index : {bend.parent, bend.child}) {
            const auto &wall = layout.walls.at(index);
            bool matching = true;
            for (std::size_t side = 0; matching && side < opening.flangeRims.size(); ++side) {
                if (opening.flangeRims[side].empty())
                    matching = false;
                for (const auto &edge : opening.flangeRims[side])
                    matching &= containsRim(wall.solid, opening.flangeSkins[side], edge, tolerance);
            }
            if (!matching)
                continue;
            if (result)
                return {};
            result = Owners{&bend, &wall};
        }
    }
    return result;
}

struct Arc {
    TopoDS_Edge edge;
    gp_Circ circle;
    double first, last;

    gp_Pnt point(bool end) const {
        return ElCLib::Value(end ? last : first, circle);
    }
};

std::vector<Arc> flangeArcs(const CrossBendOpening &opening, const SheetWallRegion &wall,
                            const gp_Trsf &origin, std::size_t side, double tolerance) {
    const auto plane = BRepAdaptor_Surface(opening.flangeSkins[side], false).Plane();
    const auto mapped = plane.Location().Transformed(origin * wall.toFlat);
    gp_Trsf toPlane;
    toPlane.SetTranslation(gp_Vec(0, 0, -mapped.Z()));
    const auto placement = toPlane * origin * wall.toFlat;
    std::vector<Arc> arcs;
    for (const auto &rim : opening.flangeRims[side]) {
        const auto edge = TopoDS::Edge(BRepBuilderAPI_Transform(rim, placement, true).Shape());
        const BRepAdaptor_Curve curve(edge);
        if (curve.GetType() != GeomAbs_Circle ||
            std::abs(curve.Circle().Location().Z()) > tolerance ||
            std::abs(curve.Circle().Axis().Direction().Z()) < 1 - angularTolerance)
            return {};
        arcs.push_back({edge, curve.Circle(), curve.FirstParameter(), curve.LastParameter()});
    }
    return arcs;
}

// Bound the whole paired arcs by centre, radius, starting angle and sweep.
double arcDeviation(const Arc &a, const Arc &b, bool reverse) {
    const auto x = gp_Vec(a.circle.Location(), a.point(false));
    const auto y = gp_Vec(b.circle.Location(), b.point(reverse));
    const auto aSweep = (a.last - a.first) * std::copysign(1., a.circle.Axis().Direction().Z());
    const auto bSweep = (b.last - b.first) * std::copysign(1., b.circle.Axis().Direction().Z()) *
                        (reverse ? -1 : 1);
    return a.circle.Location().Distance(b.circle.Location()) +
           std::abs(a.circle.Radius() - b.circle.Radius()) +
           std::max(a.circle.Radius(), b.circle.Radius()) *
               (x.Angle(y) + std::abs(aSweep - bSweep));
}

bool matchingArcs(const std::vector<Arc> &first, const std::vector<Arc> &second, double tolerance) {
    if (first.empty() || first.size() != second.size())
        return false;
    std::vector<bool> used(second.size());
    for (const auto &arc : first) {
        std::optional<std::size_t> match;
        for (std::size_t i = 0; i < second.size(); ++i) {
            const auto &other = second[i];
            const auto budget =
                tolerance - BRep_Tool::Tolerance(arc.edge) - BRep_Tool::Tolerance(other.edge);
            if (std::min(arcDeviation(arc, other, false), arcDeviation(arc, other, true)) > budget)
                continue;
            if (match || used[i])
                return false;
            match = i;
        }
        if (!match)
            return false;
        used[*match] = true;
    }
    return true;
}

std::optional<gp_Circ> commonFlangeCircle(const std::vector<Arc> &inner,
                                          const std::vector<Arc> &outer, double tolerance) {
    const auto &reference = inner.front().circle;
    const auto &centre = reference.Location();
    const double radius = reference.Radius();
    const double agreement = std::min(tolerance, 1.e-6);
    if (!std::isfinite(radius) || radius <= agreement)
        return {};
    for (const auto *arcs : {&inner, &outer})
        for (const auto &arc : *arcs)
            if (arc.circle.Location().Distance(centre) > agreement ||
                std::abs(arc.circle.Radius() - radius) > agreement)
                return {};
    return gp_Circ(gp_Ax2(gp_Pnt(centre.X(), centre.Y(), 0), gp_Dir(0, 0, 1)), radius);
}

bool coversOpening(const TopoDS_Solid &opening, const Owners &owners, std::stop_token stop) {
    TopTools_ListOfShape originals, regions;
    originals.Append(opening);
    regions.Append(owners.wall->solid);
    regions.Append(owners.bend->solid);
    BRepAlgoAPI_Cut difference;
    difference.SetArguments(originals);
    difference.SetTools(regions);
    difference.SetNonDestructive(true);
    difference.Build();
    if (stop.stop_requested() || !difference.IsDone() || difference.HasErrors() ||
        !BRepCheck_Analyzer(difference.Shape()).IsValid())
        return false;
    GProp_GProps volume;
    BRepGProp::VolumeProperties(difference.Shape(), volume, true);
    return std::abs(volume.Mass()) <= 1.e-5;
}

struct DevelopedRim {
    Handle(Geom_BSplineCurve) curve;
    gp_Vec axial;
    double scale = 0; // Millimetres on the flat blank per radian on the source cylinder.
};

DevelopedRim cylindricalRim(const TopoDS_Edge &edge, const TopoDS_Face &face,
                            const SheetBendRegion &bend, const gp_Trsf &origin, double tolerance) {
    double first, last;
    const auto pc = BRep_Tool::CurveOnSurface(edge, face, first, last);
    if (pc.IsNull() || !BRep_Tool::SameParameter(edge) || !std::isfinite(first) ||
        !std::isfinite(last) || last <= first)
        return {};
    const auto spline =
        Geom2dConvert::CurveToBSplineCurve(new Geom2d_TrimmedCurve(pc, first, last));
    if (spline.IsNull() || spline->IsPeriodic() || spline->NbPoles() > maximumPoles)
        return {};
    double uMin = spline->Pole(1).X(), uMax = uMin;
    for (int i = 1; i <= spline->NbPoles(); ++i) {
        if (!(spline->Weight(i) > 0) || !std::isfinite(spline->Weight(i)) ||
            !std::isfinite(spline->Pole(i).X()) || !std::isfinite(spline->Pole(i).Y()))
            return {};
        uMin = std::min(uMin, spline->Pole(i).X());
        uMax = std::max(uMax, spline->Pole(i).X());
    }
    if (uMax - uMin <= 1.e-6 || uMax - uMin >= std::numbers::pi)
        return {};
    const BRepAdaptor_Surface surface(face, false);
    const auto flat = [&](double u, double v) {
        auto p = bend.toFlat(surface.Value(u, v)).Transformed(origin);
        p.SetZ(0);
        return p;
    };
    const auto v = spline->Pole(1).Y();
    const auto a = flat(uMin, v);
    const auto along = gp_Vec(a, flat(uMin, v + 1));
    const auto angular = gp_Vec(a, flat(uMax, v)) / (uMax - uMin);
    const auto scale = angular.Magnitude();
    if (!(scale > 0) || !std::isfinite(scale) ||
        std::abs(along.Magnitude() - 1) > angularTolerance ||
        std::abs(along.Dot(angular)) > angularTolerance * scale)
        return {};
    const auto map = [&](const gp_Pnt2d &p) {
        return a.Translated(angular * (p.X() - uMin) + along * (p.Y() - v));
    };
    // The branch of atan2 used by the stock map must be affine on this interval.
    // Clamping at the tangent or wrapping at the cylinder seam cannot be interpolated.
    for (double fraction : {.25, .5, .75})
        if (const auto u = std::lerp(uMin, uMax, fraction);
            flat(u, v).Distance(map({u, v})) > std::min(tolerance / 32, 1.e-6))
            return {};
    auto planar = Handle(Geom_BSplineCurve)::DownCast(
        GeomAPI::To3d(spline, gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))));
    if (planar.IsNull())
        return {};
    for (int i = 1; i <= spline->NbPoles(); ++i)
        planar->SetPole(i, map(spline->Pole(i)));
    return {planar, along, scale};
}

// For each rational Bezier span, bound the whole curve's transverse deviation
// from its chord. The deviation is an affine function, so the control polygon
// bounds it. Ordered axial poles make the corresponding planar rim a graph.
bool appendChord(const Handle(Geom_BezierCurve) & arc, const gp_Vec &axial, double budget,
                 unsigned depth, std::vector<gp_Pnt2d> &points, std::stop_token stop) {
    if (stop.stop_requested() || points.size() >= maximumProofPoints)
        return false;
    const gp_Vec across(-axial.Y(), axial.X(), 0);
    const auto coordinates = [&](const gp_Pnt &p) {
        const gp_Vec v(p.XYZ());
        return gp_Pnt2d(v.Dot(axial), v.Dot(across));
    };
    const auto first = coordinates(arc->StartPoint()), last = coordinates(arc->EndPoint());
    const auto width = last.X() - first.X();
    if (width <= 1.e-9)
        return false;
    auto previous = first.X();
    bool fits = true;
    for (int i = 1; i <= arc->NbPoles(); ++i) {
        const auto p = coordinates(arc->Pole(i));
        if (!(arc->Weight(i) > 0) || !std::isfinite(arc->Weight(i)) || !std::isfinite(p.X()) ||
            !std::isfinite(p.Y()))
            return false;
        const auto y = std::lerp(first.Y(), last.Y(), (p.X() - first.X()) / width);
        fits &=
            p.X() >= previous - 1.e-9 && p.X() <= last.X() + 1.e-9 && std::abs(p.Y() - y) <= budget;
        previous = p.X();
    }
    if (fits) {
        if (points.empty())
            points.push_back(first);
        if (points.back().Distance(first) > 1.e-7 || last.X() <= points.back().X())
            return false;
        points.push_back(last);
        return true;
    }
    if (depth == 12)
        return false;
    const auto left = Handle(Geom_BezierCurve)::DownCast(arc->Copy());
    const auto right = Handle(Geom_BezierCurve)::DownCast(arc->Copy());
    left->Segment(0, .5);
    right->Segment(.5, 1);
    return appendChord(left, axial, budget, depth + 1, points, stop) &&
           appendChord(right, axial, budget, depth + 1, points, stop);
}

std::vector<gp_Pnt2d> checkedPolyline(const Handle(Geom_BSplineCurve) & curve, const gp_Vec &axial,
                                      double budget, std::stop_token stop) {
    const auto oriented = Handle(Geom_BSplineCurve)::DownCast(curve->Copy());
    if (gp_Vec(oriented->StartPoint(), oriented->EndPoint()).Dot(axial) < 0)
        oriented->Reverse();
    GeomConvert_BSplineCurveToBezierCurve spans(oriented);
    std::vector<gp_Pnt2d> points;
    for (int i = 1; i <= spans.NbArcs(); ++i)
        if (!appendChord(spans.Arc(i), axial, budget, 0, points, stop))
            return {};
    return points;
}

double polylineDeviation(const std::vector<gp_Pnt2d> &a, const std::vector<gp_Pnt2d> &b,
                         double chordError) {
    const auto at = [](const std::vector<gp_Pnt2d> &line, double fraction) {
        const double x = std::lerp(line.front().X(), line.back().X(), fraction);
        const auto it = std::ranges::lower_bound(line, x, {}, &gp_Pnt2d::X);
        if (it == line.begin() || it == line.end())
            return it == line.begin() ? line.front().Y() : line.back().Y();
        const auto &before = *std::prev(it);
        return std::lerp(before.Y(), it->Y(), (x - before.X()) / (it->X() - before.X()));
    };
    double normalDistance = 0;
    for (const auto *line : {&a, &b})
        for (const auto &p : *line) {
            const auto fraction =
                (p.X() - line->front().X()) / (line->back().X() - line->front().X());
            normalDistance = std::max(normalDistance, std::abs(at(a, fraction) - at(b, fraction)));
        }
    const auto axialDistance =
        std::max(std::abs(a.front().X() - b.front().X()), std::abs(a.back().X() - b.back().X()));
    return std::hypot(axialDistance, normalDistance + 2 * chordError);
}

struct SectionRim {
    TopoDS_Edge edge;
    TopoDS_Face cylinder;
};

std::optional<SectionRim> midThicknessRim(const CrossBendOpening &opening, double tolerance,
                                          std::stop_token stop) {
    TopoDS_Face cutWall;
    for (const auto &face : opening.cutWalls) {
        std::array<bool, 2> contains{};
        for (TopExp_Explorer it(face, TopAbs_EDGE); it.More(); it.Next())
            for (std::size_t i = 0; i < contains.size(); ++i)
                contains[i] |= it.Current().IsSame(opening.bendRims[i]);
        if (contains[0] && contains[1]) {
            if (!cutWall.IsNull())
                return {};
            cutWall = face;
        }
    }
    if (cutWall.IsNull())
        return {};
    const BRepAdaptor_Surface first(opening.bendSkins[0]), second(opening.bendSkins[1]);
    const auto inner = first.Cylinder(), outer = second.Cylinder();
    const auto radius = (inner.Radius() + outer.Radius()) / 2;
    if (!(outer.Radius() > inner.Radius()) || first.LastUParameter() <= first.FirstUParameter() ||
        first.LastUParameter() - first.FirstUParameter() > std::numbers::pi + angularTolerance)
        return {};
    Bnd_Box box;
    BRepBndLib::AddOptimal(cutWall, box, false, false);
    if (box.IsVoid() || box.IsOpen())
        return {};
    const auto low = box.CornerMin(), high = box.CornerMax();
    const auto normal = gp_Vec(inner.Axis().Direction());
    double vMin = gp_Vec(inner.Location(), low).Dot(normal), vMax = vMin;
    for (double x : {low.X(), high.X()})
        for (double y : {low.Y(), high.Y()})
            for (double z : {low.Z(), high.Z()}) {
                const double v = gp_Vec(inner.Location(), gp_Pnt(x, y, z)).Dot(normal);
                vMin = std::min(vMin, v);
                vMax = std::max(vMax, v);
            }
    // Keep the tool seam away from the useful trim, including its endpoint at the tangent.
    const Handle(Geom_CylindricalSurface) surface =
        new Geom_CylindricalSurface(inner.Position(), radius);
    const auto cutter = BRepBuilderAPI_MakeFace(surface, first.FirstUParameter() - .02,
                                                first.LastUParameter() + .02, vMin - 1, vMax + 1,
                                                std::min(tolerance, joinLimit));
    if (!cutter.IsDone() || stop.stop_requested())
        return {};
    BRepAlgoAPI_Section section(cutWall, cutter.Face(), false);
    section.ComputePCurveOn2(true);
    section.Approximation(true);
    section.SetNonDestructive(true);
    section.Build();
    if (stop.stop_requested() || !section.IsDone() || section.HasErrors())
        return {};
    TopExp_Explorer it(section.Shape(), TopAbs_EDGE);
    if (!it.More())
        return {};
    const auto edge = TopoDS::Edge(it.Current());
    it.Next();
    return !it.More() ? std::optional{SectionRim{edge, cutter.Face()}} : std::nullopt;
}

TopoDS_Wire joinedContour(const std::vector<Arc> &arcs, const Handle(Geom_BSplineCurve) & bend,
                          double tolerance) {
    auto endpoint = bend->EndPoint();
    const auto closing = bend->StartPoint();
    const auto budget = std::min(tolerance / 32, joinLimit);
    std::vector<bool> used(arcs.size());
    std::vector<TopoDS_Edge> ordered;
    gp_Pnt start;
    for (std::size_t n = 0; n < arcs.size(); ++n) {
        std::optional<std::pair<std::size_t, bool>> match;
        for (std::size_t i = 0; i < arcs.size(); ++i) {
            if (used[i])
                continue;
            for (bool reverse : {false, true}) {
                if (endpoint.Distance(arcs[i].point(reverse)) > budget)
                    continue;
                if (match)
                    return {};
                match = {i, reverse};
            }
        }
        if (!match)
            return {};
        const auto [i, reverse] = *match;
        if (ordered.empty())
            start = arcs[i].point(reverse);
        auto edge = arcs[i].edge;
        edge.Orientation(reverse ? TopAbs_REVERSED : TopAbs_FORWARD);
        ordered.push_back(edge);
        endpoint = arcs[i].point(!reverse);
        used[i] = true;
    }
    if (ordered.empty() || endpoint.Distance(closing) > budget)
        return {};
    // Match the endpoints of the spline to the actual analytic arcs. Subsequent
    // whole-curve verification includes this change and its allowed error.
    bend->SetPole(1, endpoint);
    bend->SetPole(bend->NbPoles(), start);
    BRepBuilderAPI_MakeWire wire;
    wire.Add(BRepBuilderAPI_MakeEdge(bend).Edge());
    if (!wire.IsDone())
        return {};
    for (const auto &edge : ordered) {
        wire.Add(edge);
        if (!wire.IsDone())
            return {};
    }
    if (!wire.Wire().Closed())
        return {};
    const BRepBuilderAPI_MakeFace face(gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), wire.Wire(), true);
    return face.IsDone() && BRepCheck_Analyzer(face.Face()).IsValid() ? wire.Wire() : TopoDS_Wire{};
}

std::optional<DevelopedCrossBendOpening> certifiedOpening(const CrossBendOpening &opening,
                                                          const SheetLayout &layout,
                                                          const gp_Trsf &origin, double tolerance,
                                                          std::stop_token stop) {
    const auto owners = findOwners(opening, layout, tolerance);
    if (!owners || !coversOpening(opening.plug, *owners, stop))
        return {};
    const auto innerFlange = flangeArcs(opening, *owners->wall, origin, 0, tolerance);
    const auto outerFlange = flangeArcs(opening, *owners->wall, origin, 1, tolerance);
    if (!matchingArcs(innerFlange, outerFlange, tolerance))
        return {};
    const auto section = midThicknessRim(opening, tolerance, stop);
    if (!section)
        return {};
    const auto mid =
        cylindricalRim(section->edge, section->cylinder, *owners->bend, origin, tolerance);
    if (mid.curve.IsNull())
        return {};
    const auto output = joinedContour(innerFlange, mid.curve, tolerance);
    if (output.IsNull())
        return {};
    std::array<DevelopedRim, 2> originalRims;
    for (std::size_t side = 0; side < opening.bendRims.size(); ++side) {
        const auto &rim = opening.bendRims[side];
        const auto &skin = opening.bendSkins[side];
        const auto check = cylindricalRim(rim, skin, *owners->bend, origin, tolerance);
        if (check.curve.IsNull() || std::abs(check.scale - mid.scale) > joinLimit)
            return {};
        originalRims[side] = check;
    }
    enum class Proof { Verified, Refine, Failed };
    const auto prove = [&](double chordError) {
        const auto reference = checkedPolyline(mid.curve, mid.axial, chordError, stop);
        if (reference.size() < 2)
            return Proof::Failed;
        auto result = Proof::Verified;
        for (std::size_t side = 0; side < originalRims.size(); ++side) {
            const auto original =
                checkedPolyline(originalRims[side].curve, mid.axial, chordError, stop);
            if (original.size() < 2)
                return Proof::Failed;
            const auto radius =
                BRepAdaptor_Surface(opening.bendSkins[side], false).Cylinder().Radius();
            // Reverse development preserves axial distance and may stretch circumferential
            // distance.
            const double stretch = std::max(1., radius / mid.scale);
            const double edgeError = stretch * BRep_Tool::Tolerance(section->edge) +
                                     BRep_Tool::Tolerance(opening.bendRims[side]);
            const double error =
                stretch * polylineDeviation(reference, original, chordError) + edgeError;
            if (!std::isfinite(error))
                return Proof::Failed;
            if (error <= tolerance)
                continue;
            // The two chords can overstate the actual deviation by 2h, and the bound
            // adds another 2h. A tighter subdivision can remove at most that margin.
            if (std::max(edgeError, error - 4 * chordError * stretch) > tolerance)
                return Proof::Failed;
            result = Proof::Refine;
        }
        return result;
    };
    const auto proof = prove(tolerance / 32);
    if (proof == Proof::Failed ||
        (proof == Proof::Refine && prove(tolerance / 48) != Proof::Verified))
        return {};
    return DevelopedCrossBendOpening{
        output, commonFlangeCircle(innerFlange, outerFlange, tolerance), owners->bend->bendIndex};
}
} // namespace

std::optional<std::vector<DevelopedCrossBendOpening>>
reconstructCrossBendOpeningWires(const std::vector<CrossBendOpening> &openings,
                                 const SheetLayout &layout, const gp_Trsf &origin, double tolerance,
                                 std::stop_token stop) {
    if (openings.empty() || !std::isfinite(tolerance) || tolerance <= 0 || tolerance > .01)
        return {};
    try {
        std::vector<DevelopedCrossBendOpening> result;
        result.reserve(openings.size());
        for (const auto &opening : openings) {
            if (stop.stop_requested())
                return {};
            auto developed = certifiedOpening(opening, layout, origin, tolerance, stop);
            if (!developed)
                return {};
            result.push_back(std::move(*developed));
        }
        return result;
    } catch (const Standard_Failure &) {
        return {};
    }
}
} // namespace bending::cad
