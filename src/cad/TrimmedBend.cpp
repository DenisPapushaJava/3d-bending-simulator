#include "TrimmedBend.h"
#include "ObliqueBendEnd.h"
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepCheck_ListIteratorOfListOfStatus.hxx>
#include <BRepCheck_Result.hxx>
#include <BRepCheck_Wire.hxx>
#include <BRepFill.hxx>
#include <BRepLib.hxx>
#include <BRepTools.hxx>
#include <BRepTools_ReShape.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GC_MakeCircle.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <Geom2dConvert.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <NCollection_DataMap.hxx>
#include <ShapeAnalysis_ShapeTolerance.hxx>
#include <ShapeFix_Shape.hxx>
#include <TColStd_HArray1OfReal.hxx>
#include <TColgp_HArray1OfPnt2d.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Wire.hxx>
#include <algorithm>
#include <array>
#include <cmath>
#include <gp_Vec2d.hxx>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

namespace bending::cad {
namespace {
class BendEndAngularFitError final : public TrimmedBendError {
  public:
    using TrimmedBendError::TrimmedBendError;
};

void require(bool ok, const char *message) {
    if (!ok)
        throw TrimmedBendError(message);
}
// Both radial boundaries must use the angular coordinate as their parameter.
// Keeping arbitrary STEP spline parameters would twist the ruled end between them.
Handle(Geom2d_BSplineCurve)
    angularCurve(const Handle(Geom2d_Curve) & curve, double first, double last, double tolerance,
                 bool &reversed, std::stop_token stop, bool allowEndRefinement) {
    const auto a = curve->Value(first), b = curve->Value(last);
    reversed = b.X() < a.X();
    const double lo = std::min(a.X(), b.X()), hi = std::max(a.X(), b.X());
    const auto value = [&](double u) {
        double left = first, right = last;
        for (int i = 0; i < 55; ++i) {
            const double mid = (left + right) / 2;
            if ((curve->Value(mid).X() < u) != reversed)
                left = mid;
            else
                right = mid;
        }
        return gp_Pnt2d(u, curve->Value((left + right) / 2).Y());
    };
    const auto fit = [&](bool refineEnds) -> Handle(Geom2d_BSplineCurve) {
        for (int count = refineEnds ? 65 : 17; count <= 513; count = count * 2 - 1) {
            require(!stop.stop_requested(), "Trimmed bend cancelled");
            Handle(TColgp_HArray1OfPnt2d) points = new TColgp_HArray1OfPnt2d(1, count);
            Handle(TColStd_HArray1OfReal) parameters = new TColStd_HArray1OfReal(1, count);
            for (int i = 1; i <= count; ++i) {
                double u = lo + (hi - lo) * (i - 1) / (count - 1);
                if (refineEnds) {
                    const double fraction = double(i - 1) / (count - 1);
                    u = lo + (hi - lo) * ((1. - std::cos(std::numbers::pi * fraction)) / 2.);
                }
                points->SetValue(i, value(u));
                parameters->SetValue(i, u);
            }
            Geom2dAPI_Interpolate interpolate(points, parameters, false, 1e-10);
            interpolate.Perform();
            if (!interpolate.IsDone())
                throw BendEndAngularFitError("Cannot parameterize a trimmed bend end");
            const auto result = interpolate.Curve();
            bool accurate = true;
            for (int i = 0; i + 1 < count && accurate; ++i)
                for (double fraction : {.25, .5, .75}) {
                    const double u = refineEnds ? std::lerp(parameters->Value(i + 1),
                                                            parameters->Value(i + 2), fraction)
                                                : lo + (hi - lo) * (i + fraction) / (count - 1);
                    accurate &= result->Value(u).Distance(value(u)) <= tolerance / 100;
                }
            if (accurate)
                return result;
        }
        throw BendEndAngularFitError("Trimmed end angular approximation did not converge");
    };
    try {
        return fit(false);
    } catch (const BendEndAngularFitError &) {
        if (!allowEndRefinement)
            throw;
        // A cap can meet the angular direction tangentially. Add resolution at
        // its ends and keep the same checks within every interpolation interval.
        return fit(true);
    }
}
std::array<TopoDS_Face, 2> cylinders(const TopoDS_Shape &solid) {
    std::vector<TopoDS_Face> faces;
    for (TopExp_Explorer e(solid, TopAbs_FACE); e.More(); e.Next()) {
        const auto face = TopoDS::Face(e.Current());
        if (BRepAdaptor_Surface(face).GetType() == GeomAbs_Cylinder)
            faces.push_back(face);
    }
    require(faces.size() == 2, "A trimmed bend must have exactly two cylindrical surfaces");
    std::sort(faces.begin(), faces.end(), [](const auto &a, const auto &b) {
        return BRepAdaptor_Surface(a).Cylinder().Radius() <
               BRepAdaptor_Surface(b).Cylinder().Radius();
    });
    return {faces[0], faces[1]};
}

enum class BoundaryFit { Standard, PresentationSkin, Motion };

struct SkinBoundary {
    TopoDS_Edge edge;
    Handle(Geom2d_BSplineCurve) curve;
    bool angular = false;
    bool reversed = false;
};

std::vector<SkinBoundary> skinBoundaries(const TopoDS_Face &face, double tolerance,
                                         std::stop_token stop, BoundaryFit fit) {
    std::vector<SkinBoundary> result;
    for (BRepTools_WireExplorer e(BRepTools::OuterWire(face), face); e.More(); e.Next()) {
        require(!stop.stop_requested(), "Trimmed bend cancelled");
        SkinBoundary boundary;
        boundary.edge = e.Current();
        double first, last;
        const auto curve = BRep_Tool::CurveOnSurface(boundary.edge, face, first, last);
        require(!curve.IsNull(), "Missing trimmed bend boundary parameters");
        boundary.angular = std::abs(curve->Value(last).X() - curve->Value(first).X()) > 1e-8;
        if (boundary.angular) {
            try {
                boundary.curve = angularCurve(curve, first, last, tolerance, boundary.reversed,
                                              stop, fit == BoundaryFit::Motion);
            } catch (const BendEndAngularFitError &) {
                if (fit != BoundaryFit::PresentationSkin)
                    throw;
                // One skin can keep the STEP parameters. Closing a radial cap
                // requires the common angular parameter on both skins.
                boundary.reversed = false;
            }
        }
        if (boundary.curve.IsNull())
            boundary.curve = Handle(Geom2d_BSplineCurve)::DownCast(
                Geom2dConvert::CurveToBSplineCurve(new Geom2d_TrimmedCurve(curve, first, last))
                    ->Copy());
        result.push_back(std::move(boundary));
    }
    return result;
}

struct PreparedBendCurves {
    PreparedBendCurves(const TopoDS_Shape &solid, double tolerance, std::stop_token stop)
        : skins(cylinders(solid)) {
        require(!stop.stop_requested(), "Trimmed bend cancelled");
        TopExp::MapShapes(solid, TopAbs_EDGE, edges);
        for (std::size_t owner = 0; owner < skins.size(); ++owner)
            boundaries[owner] = skinBoundaries(skins[owner], tolerance, stop, BoundaryFit::Motion);
    }

    std::array<TopoDS_Face, 2> skins;
    TopTools_IndexedMapOfShape edges;
    std::array<std::vector<SkinBoundary>, 2> boundaries;
};

TopoDS_Shape repairIdentitySolid(const TopoDS_Solid &solid, const BRepCheck_Analyzer &check,
                                 double tolerance, std::stop_token stop) {
    bool orientationError = false;
    for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next()) {
        for (BRepCheck_ListIteratorOfListOfStatus it(check.Result(ex.Current())->Status());
             it.More(); it.Next()) {
            if (it.Value() == BRepCheck_BadOrientationOfSubshape)
                orientationError = true;
            else if (it.Value() != BRepCheck_NoError)
                return {};
        }
    }
    if (!orientationError || stop.stop_requested())
        return {};
    constexpr std::array kinds{TopAbs_FACE, TopAbs_WIRE, TopAbs_EDGE, TopAbs_VERTEX};
    const auto count = [](const TopoDS_Shape &shape, TopAbs_ShapeEnum kind) {
        TopTools_IndexedMapOfShape items;
        TopExp::MapShapes(shape, kind, items);
        return items.Extent();
    };
    std::array<int, kinds.size()> before;
    std::transform(kinds.begin(), kinds.end(), before.begin(),
                   [&](auto kind) { return count(solid, kind); });
    ShapeAnalysis_ShapeTolerance tolerances;
    const double limit = std::max(tolerance, tolerances.Tolerance(solid, 1));
    ShapeFix_Shape repair(solid);
    repair.SetPrecision(tolerance);
    repair.SetMaxTolerance(tolerance);
    repair.Perform();
    const auto fixed = repair.Shape();
    if (stop.stop_requested() || fixed.IsNull() || fixed.ShapeType() != TopAbs_SOLID ||
        tolerances.Tolerance(fixed, 1) > limit || !BRepCheck_Analyzer(fixed).IsValid())
        return {};
    for (std::size_t i = 0; i < kinds.size(); ++i) {
        if (before[i] != count(fixed, kinds[i]))
            return {};
    }
    return fixed;
}

TopoDS_Shape repairFaceWireOrientation(const TopoDS_Solid &solid, const TopoDS_Shape &skin,
                                       const BRepCheck_Analyzer &check, std::stop_token stop) {
    for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next()) {
        const auto &face = ex.Current();
        if (!face.IsSame(skin))
            continue;
        const auto &status = check.Result(face)->Status();
        if (stop.stop_requested() || status.Extent() != 1 ||
            status.First() != BRepCheck_BadOrientationOfSubshape)
            return {};
        const auto forward = face.Oriented(TopAbs_FORWARD);
        TopoDS_Iterator bounds(forward);
        if (!bounds.More() || bounds.Value().ShapeType() != TopAbs_WIRE)
            return {};
        const auto wire = bounds.Value();
        bounds.Next();
        if (bounds.More())
            return {};

        // Keep the support, the wire and all its edges. Reversing the face use
        // together with its wire preserves the directed edges in the shell.
        auto repairedFace = forward.EmptyCopied();
        BRep_Builder{}.Add(repairedFace, wire.Reversed());
        repairedFace.Orientation(face.Orientation());
        repairedFace.Reverse();
        BRepTools_ReShape replace;
        replace.Replace(face, repairedFace);
        const auto replaced = replace.Apply(solid);
        if (replaced.IsNull() || replaced.ShapeType() != TopAbs_SOLID || stop.stop_requested())
            return {};
        auto repaired = TopoDS::Solid(replaced);
        if (BRepLib::OrientClosedSolid(repaired) && BRepCheck_Analyzer(repaired).IsValid() &&
            !stop.stop_requested())
            return repaired;
        return {};
    }
    return {};
}

TopoDS_Shape singleMisorientedFace(const TopoDS_Solid &solid, const BRepCheck_Analyzer &check) {
    TopoDS_Shape result;
    for (TopExp_Explorer explorer(solid, TopAbs_FACE); explorer.More(); explorer.Next()) {
        const auto &face = explorer.Current();
        const auto &status = check.Result(face)->Status();
        if (status.Extent() != 1)
            return {};
        if (status.First() == BRepCheck_NoError)
            continue;
        if (status.First() != BRepCheck_BadOrientationOfSubshape || !result.IsNull())
            return {};
        result = face;
    }
    return result;
}

struct MappedCylinder {
    Handle(Geom_Surface) surface;
    double startAngle = 0., scale = 0.;
};

std::vector<TopoDS_Face> splitRuledCap(const std::vector<int> &edges,
                                       const std::vector<Handle(Geom2d_BSplineCurve)> &angularEdges,
                                       const std::vector<std::size_t> &owners,
                                       const std::array<MappedCylinder, 2> &maps, double tolerance,
                                       std::stop_token stop) {
    constexpr std::size_t maximumCapEdges = 12;
    constexpr double angleTolerance = 1.e-8;
    if (edges.size() < 3 || edges.size() > maximumCapEdges)
        return {};
    std::array<std::vector<Handle(Geom2d_BSplineCurve)>, 2> chains;
    for (const int edge : edges) {
        const auto index = static_cast<std::size_t>(edge);
        const auto &curve = angularEdges[index];
        if (owners[index] >= chains.size() || curve.IsNull() ||
            !std::isfinite(curve->FirstParameter()) || !std::isfinite(curve->LastParameter()))
            return {};
        chains[owners[index]].push_back(curve);
    }

    // The two skin boundaries may have different STEP edge splits. Both
    // must describe the same continuous angular interval, without gaps.
    std::vector<double> cuts;
    for (auto &chain : chains) {
        if (chain.empty())
            return {};
        std::ranges::sort(chain, {}, [](const auto &curve) { return curve->FirstParameter(); });
        auto end = chain.front()->FirstParameter();
        cuts.push_back(end);
        for (const auto &curve : chain) {
            if (std::abs(curve->FirstParameter() - end) > angleTolerance ||
                curve->LastParameter() - curve->FirstParameter() <= angleTolerance)
                return {};
            end = curve->LastParameter();
            cuts.push_back(end);
        }
    }
    if (std::abs(chains[0].front()->FirstParameter() - chains[1].front()->FirstParameter()) >
            angleTolerance ||
        std::abs(chains[0].back()->LastParameter() - chains[1].back()->LastParameter()) >
            angleTolerance)
        return {};
    std::ranges::sort(cuts);
    std::vector<double> angles;
    for (const auto cut : cuts)
        if (angles.empty() || cut - angles.back() > angleTolerance)
            angles.push_back(cut);
    if (angles.size() < 2)
        return {};

    // Use the two original angular pcurves clipped to the same subinterval.
    // Sewing shares their edges with the skins; the caller checks both
    // directed differences on the reconstructed folded sector.
    std::vector<TopoDS_Face> parts;
    parts.reserve(angles.size() - 1);
    try {
        for (std::size_t i = 1; i < angles.size(); ++i) {
            require(!stop.stop_requested(), "Trimmed bend cancelled");
            const auto low = angles[i - 1], high = angles[i];
            std::array<TopoDS_Edge, 2> edgesAtAngle;
            for (std::size_t skin = 0; skin < chains.size(); ++skin) {
                const auto curve = std::ranges::find_if(chains[skin], [&](const auto &part) {
                    return part->FirstParameter() <= low + angleTolerance &&
                           part->LastParameter() >= high - angleTolerance;
                });
                if (curve == chains[skin].end())
                    return {};
                const auto pc = Handle(Geom2d_BSplineCurve)::DownCast((*curve)->Copy());
                pc->Segment(std::max(low, pc->FirstParameter()),
                            std::min(high, pc->LastParameter()));
                const auto &map = maps[skin];
                for (int j = 1; j <= pc->NbPoles(); ++j) {
                    auto pole = pc->Pole(j);
                    pole.SetX((pole.X() - map.startAngle) * map.scale);
                    pc->SetPole(j, pole);
                }
                BRepBuilderAPI_MakeEdge make(pc, map.surface);
                if (!make.IsDone())
                    return {};
                auto edge = make.Edge();
                if (!BRepLib::BuildCurves3d(edge, std::min(1.e-7, tolerance / 100)))
                    return {};
                edgesAtAngle[skin] = edge;
            }
            parts.push_back(BRepFill::Face(edgesAtAngle[0], edgesAtAngle[1]));
        }
    } catch (const Standard_Failure &) {
        return {};
    }
    return parts;
}

TopoDS_Shape mapBend(const TopoDS_Shape &solid, const std::function<gp_Pnt(gp_Pnt)> &map,
                     double scale, double tolerance, TopoDS_Face *inner, std::stop_token stop,
                     bool *nonRadialEnd, const TopoDS_Face *skinOnly, bool repairCheck = false,
                     const PreparedBendCurves *prepared = nullptr) {
    if (nonRadialEnd)
        *nonRadialEnd = false;
    const auto source = skinOnly   ? std::array{*skinOnly, TopoDS_Face{}}
                        : prepared ? prepared->skins
                                   : cylinders(solid);
    TopTools_IndexedMapOfShape localEdges;
    if (!prepared)
        TopExp::MapShapes(solid, TopAbs_EDGE, localEdges);
    const auto &edges = prepared ? prepared->edges : localEdges;
    std::vector<TopoDS_Edge> mapped(static_cast<std::size_t>(edges.Extent()) + 1);
    std::vector<Handle(Geom2d_BSplineCurve)> angularEdges(mapped.size());
    std::array<MappedCylinder, 2> maps;
    std::vector<std::size_t> owners(mapped.size(), maps.size());
    BRepBuilderAPI_Sewing sewing(tolerance, true, true, true, false);
    TopoDS_Face flatOuter;
    const bool planar = scale == 0;
    const bool canRepairCylinder = prepared && !repairCheck && !inner && scale > 0 && scale <= 1;
    std::array<TopoDS_Face, 2> mappedCylinderFaces;
    for (std::size_t owner = 0; owner < source.size(); ++owner) {
        const auto &face = source[owner];
        require(!stop.stop_requested(), "Trimmed bend cancelled");
        BRepAdaptor_Surface surface(face);
        double u0, u1, v0, v1;
        BRepTools::UVBounds(face, u0, u1, v0, v1);
        const auto first = map(surface.Value(u0, 0));
        const auto middle = map(surface.Value((u0 + u1) / 2, 0));
        const auto last = map(surface.Value(u1, 0));
        const gp_Dir axis(gp_Vec(first, map(surface.Value(u0, 1))));
        Handle(Geom_Surface) target;
        double uScale = scale;
        if (planar) {
            const gp_Dir across(gp_Vec(first, last));
            target =
                new Geom_Plane(gp_Ax3(first, gp_Dir(gp_Vec(across).Crossed(gp_Vec(axis))), across));
            uScale = first.Distance(last) / (u1 - u0);
        } else {
            const GC_MakeCircle circle(first, middle, last);
            require(circle.IsDone(), "Cannot map a trimmed cylindrical surface");
            const auto center = circle.Value()->Location();
            if (gp_Vec(center, first).Crossed(gp_Vec(center, middle)).Dot(gp_Vec(axis)) < 0)
                uScale = -scale;
            target = new Geom_CylindricalSurface(
                gp_Ax3(center, axis, gp_Dir(gp_Vec(center, first))), circle.Value()->Radius());
        }
        maps[owner] = {target, u0, uScale};
        BRepBuilderAPI_MakeWire wire;
        struct MappedBoundary {
            TopoDS_Edge original, derived;
            bool reversed;
        };
        std::vector<MappedBoundary> boundaryEdges;
        bool joined = true;
        const auto localBoundaries =
            prepared
                ? std::vector<SkinBoundary>{}
                : skinBoundaries(face, tolerance, stop,
                                 skinOnly ? BoundaryFit::PresentationSkin : BoundaryFit::Standard);
        const auto &boundaries = prepared ? prepared->boundaries[owner] : localBoundaries;
        for (const auto &sourceBoundary : boundaries) {
            require(!stop.stop_requested(), "Trimmed bend cancelled");
            const auto &edge = sourceBoundary.edge;
            const auto index = static_cast<std::size_t>(edges.FindIndex(edge));
            auto pc = sourceBoundary.curve;
            if (sourceBoundary.angular && !skinOnly)
                angularEdges[index] =
                    prepared ? pc : Handle(Geom2d_BSplineCurve)::DownCast(pc->Copy());
            if (prepared)
                pc = Handle(Geom2d_BSplineCurve)::DownCast(pc->Copy());
            for (int i = 1; i <= pc->NbPoles(); ++i) {
                auto pole = pc->Pole(i);
                pole.SetX((pole.X() - u0) * uScale);
                pc->SetPole(i, pole);
            }
            // Preserve analytic rails/circular end arcs. Turning these into 3D splines
            // needlessly makes every subsequent occupied-volume intersection harder.
            const auto start = pc->Value(pc->FirstParameter());
            const auto end = pc->Value(pc->LastParameter());
            const gp_Vec2d chord(start, end);
            bool linear = chord.Magnitude() > 1e-10;
            for (int i = 1; i <= pc->NbPoles() && linear; ++i)
                linear =
                    std::abs(chord.Crossed(gp_Vec2d(start, pc->Pole(i)))) / chord.Magnitude() <=
                    std::min(1e-8, tolerance / 100);
            Handle(Geom2d_Curve) boundary(pc.get());
            if (linear)
                boundary = new Geom2d_TrimmedCurve(new Geom2d_Line(start, gp_Dir2d(chord)), 0,
                                                   chord.Magnitude());
            auto result = BRepBuilderAPI_MakeEdge(boundary, target).Edge();
            require(BRepLib::BuildCurves3d(result, std::min(1e-7, tolerance / 100)),
                    "Cannot build a mapped trimmed bend edge");
            if (sourceBoundary.reversed)
                result.Reverse();
            mapped[index] = result;
            owners[index] = owner;
            if (edge.Orientation() == TopAbs_REVERSED)
                result.Reverse();
            boundaryEdges.push_back({edge, result, sourceBoundary.reversed});
            wire.Add(result);
            joined &= wire.IsDone();
        }
        if (!joined) {
            // Preserve the old successful wire. Independent pcurves of a
            // tolerance-bearing BRep need not meet at 1e-7 mm; only retry a
            // failed wire with the source uncertainty on NEW vertices.
            const auto endpoint = [&](const TopoDS_Vertex &original, const TopoDS_Vertex &derived) {
                const double uncertainty =
                    std::max(BRep_Tool::Tolerance(original), BRep_Tool::Tolerance(derived));
                require(std::isfinite(uncertainty) && uncertainty <= tolerance,
                        "Mapped bend vertex uncertainty exceeds the comparison tolerance");
                if (uncertainty > BRep_Tool::Tolerance(derived))
                    BRep_Builder{}.UpdateVertex(derived, uncertainty);
            };
            wire = BRepBuilderAPI_MakeWire{};
            joined = true;
            for (const auto &boundary : boundaryEdges) {
                const auto &original = boundary.original;
                const auto &derived = boundary.derived;
                endpoint(TopExp::FirstVertex(original, true), TopExp::FirstVertex(derived, true));
                endpoint(TopExp::LastVertex(original, true), TopExp::LastVertex(derived, true));
                wire.Add(derived);
                joined &= wire.IsDone();
            }
        }
        const bool wireComplete = joined && wire.IsDone();
        const bool recover =
            planar && (!wireComplete || BRepCheck_Wire(wire.Wire()).Closed() != BRepCheck_NoError);
        TopoDS_Wire contour;
        if (recover) {
            struct FlatVertex {
                TopoDS_Vertex vertex;
                gp_Pnt firstCurveEnd;
                double limit;
            };
            NCollection_DataMap<TopoDS_Shape, FlatVertex, TopTools_ShapeMapHasher> flatVertices;
            const BRep_Builder topology;
            topology.MakeWire(contour);
            const auto mappedVertex = [&](const TopoDS_Vertex &original, const gp_Pnt2d &uv) {
                require(!original.IsNull(), "Missing source vertex in a trimmed bend boundary");
                const auto curveEnd = target->Value(uv.X(), uv.Y());
                const auto *entry = flatVertices.Seek(original);
                if (!entry) {
                    const double native = BRep_Tool::Tolerance(original);
                    require(std::isfinite(native), "Invalid source vertex tolerance");
                    const double limit = std::min(native, tolerance);
                    const auto vertex =
                        BRepBuilderAPI_MakeVertex(map(BRep_Tool::Pnt(original))).Vertex();
                    entry = flatVertices.Bound(original, FlatVertex{vertex, curveEnd, limit});
                }
                const auto &vertex = entry->vertex;
                const double displacement = curveEnd.Distance(BRep_Tool::Pnt(vertex));
                const double vertexTolerance = BRep_Tool::Tolerance(vertex);
                require(displacement <= entry->limit &&
                            curveEnd.Distance(entry->firstCurveEnd) <= entry->limit &&
                            vertexTolerance <= entry->limit,
                        "Flattened bend boundary exceeds the source vertex tolerance");
                if (displacement > vertexTolerance)
                    topology.UpdateVertex(vertex, displacement);
                return vertex;
            };

            // Reuse the mapped curves and reconnect only shared source vertices.
            for (const auto &[original, derived, reversed] : boundaryEdges) {
                require(!stop.stop_requested(), "Trimmed bend cancelled");
                double start, end;
                const auto curve =
                    BRep_Tool::CurveOnSurface(derived, target, TopLoc_Location{}, start, end);
                require(!curve.IsNull(), "Missing mapped bend boundary parameters");
                auto firstVertex = TopExp::FirstVertex(original);
                auto lastVertex = TopExp::LastVertex(original);
                if (reversed)
                    std::swap(firstVertex, lastVertex);
                const auto mappedFirst = mappedVertex(firstVertex, curve->Value(start));
                const auto mappedLast = mappedVertex(lastVertex, curve->Value(end));
                BRepBuilderAPI_MakeEdge make(curve, target, mappedFirst, mappedLast, start, end);
                require(make.IsDone(), "Cannot connect mapped bend edge at source vertices");
                auto edge = make.Edge();
                require(BRepLib::BuildCurves3d(edge, std::min(1e-7, tolerance / 100)),
                        "Cannot build a mapped trimmed bend edge");
                if (reversed)
                    edge.Reverse();
                mapped[static_cast<std::size_t>(edges.FindIndex(original))] = edge;
                if (original.Orientation() == TopAbs_REVERSED)
                    edge.Reverse();
                topology.Add(contour, edge);
            }
            require(BRepCheck_Wire(contour).Closed() == BRepCheck_NoError,
                    "Cannot close a flattened trimmed bend boundary");
            contour.Closed(true);
        } else {
            require(wireComplete, "Cannot close a mapped trimmed bend boundary");
            contour = wire.Wire();
        }
        auto result = BRepBuilderAPI_MakeFace(target, contour, true).Face();
        result.Orientation(face.Orientation());
        if (skinOnly || (recover && inner && owner == 0))
            require(BRepCheck_Analyzer(result).IsValid(), "Invalid flattened bend skin");
        if (skinOnly)
            return result;
        if (inner && face.IsSame(source[0]))
            *inner = result;
        else if (planar && inner)
            flatOuter = result;
        if (canRepairCylinder)
            mappedCylinderFaces[owner] = result;
        sewing.Add(result);
    }
    // The spline support outside the trimmed face needs a smooth continuation of the bend.
    std::optional<std::array<gp_Cylinder, 2>> splineCylinders;
    const std::function<gp_Pnt(gp_Pnt)> smoothMap = [&](gp_Pnt p) {
        if (!splineCylinders)
            splineCylinders.emplace(std::array{BRepAdaptor_Surface(source[0]).Cylinder(),
                                               BRepAdaptor_Surface(source[1]).Cylinder()});
        const auto &cylinders = *splineCylinders;
        std::array<gp_Pnt, 2> targets;
        double thicknessFraction = 0;
        for (std::size_t skin = 0; skin < source.size(); ++skin) {
            const auto &cyl = cylinders[skin];
            const gp_Vec v(cyl.Location(), p);
            const auto x = v.Dot(gp_Vec(cyl.XAxis().Direction()));
            const auto y = v.Dot(gp_Vec(cyl.YAxis().Direction()));
            const auto uAngle =
                maps[skin].startAngle +
                std::remainder(std::atan2(y, x) - maps[skin].startAngle, 2 * std::numbers::pi);
            targets[skin] =
                maps[skin].surface->Value((uAngle - maps[skin].startAngle) * maps[skin].scale,
                                          v.Dot(gp_Vec(cyl.Axis().Direction())));
            if (skin == 0)
                thicknessFraction =
                    (std::hypot(x, y) - cyl.Radius()) / (cylinders[1].Radius() - cyl.Radius());
        }
        return targets[0].Translated(gp_Vec(targets[0], targets[1]) * thicknessFraction);
    };
    for (TopExp_Explorer f(solid, TopAbs_FACE); f.More(); f.Next()) {
        require(!stop.stop_requested(), "Trimmed bend cancelled");
        if (f.Current().IsSame(source[0]) || f.Current().IsSame(source[1]))
            continue;
        std::vector<int> boundary;
        for (TopExp_Explorer e(f.Current(), TopAbs_EDGE); e.More(); e.Next()) {
            const int i = edges.FindIndex(e.Current());
            if (!mapped[static_cast<std::size_t>(i)].IsNull())
                boundary.push_back(i);
        }
        if (boundary.size() != 2) {
            if (nonRadialEnd)
                *nonRadialEnd = true;
            const auto cap = TopoDS::Face(f.Current());
            if (BRepAdaptor_Surface(cap).GetType() == GeomAbs_BSplineSurface) {
                const auto parts =
                    splitRuledCap(boundary, angularEdges, owners, maps, tolerance, stop);
                if (!parts.empty()) {
                    for (const auto &part : parts)
                        sewing.Add(part);
                    continue;
                }
            }
            sewing.Add(mapObliqueBendEnd(TopoDS::Face(f.Current()), edges, mapped, source, map,
                                         tolerance, stop, prepared ? &smoothMap : nullptr,
                                         repairCheck));
            continue;
        }
        const auto &firstCurve = angularEdges[static_cast<std::size_t>(boundary[0])];
        const auto &secondCurve = angularEdges[static_cast<std::size_t>(boundary[1])];
        if (!firstCurve.IsNull() && !secondCurve.IsNull()) {
            if (std::abs(firstCurve->FirstParameter() - secondCurve->FirstParameter()) >= 1e-5 ||
                std::abs(firstCurve->LastParameter() - secondCurve->LastParameter()) >= 1e-5) {
                if (nonRadialEnd)
                    *nonRadialEnd = true;
                sewing.Add(mapObliqueBendEnd(TopoDS::Face(f.Current()), edges, mapped, source, map,
                                             tolerance, stop, prepared ? &smoothMap : nullptr,
                                             repairCheck));
                continue;
            }
            for (int sample = 0; nonRadialEnd && !*nonRadialEnd && sample <= 32; ++sample) {
                const double u =
                    firstCurve->FirstParameter() +
                    (firstCurve->LastParameter() - firstCurve->FirstParameter()) * sample / 32;
                if (std::abs(firstCurve->Value(u).Y() - secondCurve->Value(u).Y()) > tolerance / 10)
                    *nonRadialEnd = true;
            }
        }
        auto a = mapped[static_cast<std::size_t>(boundary[0])];
        auto b = mapped[static_cast<std::size_t>(boundary[1])];
        const auto start = [](const TopoDS_Edge &e) {
            return BRep_Tool::Pnt(TopExp::FirstVertex(e, true));
        };
        const auto end = [](const TopoDS_Edge &e) {
            return BRep_Tool::Pnt(TopExp::LastVertex(e, true));
        };
        if (start(a).Distance(start(b)) + end(a).Distance(end(b)) >
            start(a).Distance(end(b)) + end(a).Distance(start(b)))
            b.Reverse();
        sewing.Add(BRepFill::Face(a, b));
    }
    sewing.Perform();
    const auto shell = sewing.SewedShape();
    require(shell.ShapeType() == TopAbs_SHELL && shell.Closed(),
            "Mapped trimmed bend is not one closed shell");
    auto result = BRepBuilderAPI_MakeSolid(TopoDS::Shell(shell)).Solid();
    require(BRepLib::OrientClosedSolid(result), "Invalid mapped trimmed bend solid");
    const BRepCheck_Analyzer check(result);
    if (check.IsValid())
        return result;
    if (!flatOuter.IsNull()) {
        const auto &sewnOuter =
            sewing.IsModified(flatOuter) ? sewing.Modified(flatOuter) : flatOuter;
        const auto fixed = repairFaceWireOrientation(result, sewnOuter, check, stop);
        if (!fixed.IsNull())
            return fixed;
    } else if (repairCheck) {
        const auto fixed = repairIdentitySolid(result, check, tolerance, stop);
        if (!fixed.IsNull())
            return fixed;
    } else if (canRepairCylinder && !stop.stop_requested()) {
        const auto face = singleMisorientedFace(result, check);
        if (!face.IsNull()) {
            // Confirm ownership after sewing. A cap or a merged skin cannot use this repair.
            const auto skinOwners =
                std::count_if(mappedCylinderFaces.begin(), mappedCylinderFaces.end(),
                              [&](const auto &mappedFace) {
                                  const auto &sewn = sewing.IsModified(mappedFace)
                                                         ? sewing.Modified(mappedFace)
                                                         : mappedFace;
                                  return sewn.IsSame(face);
                              });
            if (skinOwners == 1) {
                const auto fixed = repairFaceWireOrientation(result, face, check, stop);
                if (!fixed.IsNull())
                    return fixed;
            }
        }
    }
    throw TrimmedBendError("Invalid mapped trimmed bend solid");
}
} // namespace

struct TrimmedBendMotion::Data {
    Data(const TopoDS_Shape &source, double comparisonTolerance, std::stop_token stop)
        : solid(source), tolerance(comparisonTolerance), curves(solid, tolerance, stop) {}

    TopoDS_Shape solid;
    double tolerance;
    PreparedBendCurves curves;
};

TrimmedBendMotion::TrimmedBendMotion(const TopoDS_Shape &solid, double tolerance,
                                     std::stop_token stop)
    : data_(std::make_shared<const Data>(solid, tolerance, stop)) {}

TopoDS_Shape TrimmedBendMotion::map(const std::function<gp_Pnt(gp_Pnt)> &transform, double scale,
                                    TopoDS_Face *inner, std::stop_token stop,
                                    bool *nonRadialEnd) const {
    return mapBend(data_->solid, transform, scale, data_->tolerance, inner, stop, nonRadialEnd,
                   nullptr, false, &data_->curves);
}

TopoDS_Shape TrimmedBendMotion::rebuildForUnfoldCheck(std::stop_token stop,
                                                      bool &nonRadialEnd) const {
    return mapBend(
        data_->solid, [](gp_Pnt p) { return p; }, 1, data_->tolerance, nullptr, stop, &nonRadialEnd,
        nullptr, true, &data_->curves);
}

TopoDS_Shape mapTrimmedBend(const TopoDS_Shape &solid, const std::function<gp_Pnt(gp_Pnt)> &map,
                            double scale, double tolerance, TopoDS_Face *inner,
                            std::stop_token stop, bool *nonRadialEnd) {
    return mapBend(solid, map, scale, tolerance, inner, stop, nonRadialEnd, nullptr);
}
TopoDS_Shape rebuildTrimmedBendForUnfoldCheck(const TopoDS_Shape &solid, double tolerance,
                                              std::stop_token stop, bool &nonRadialEnd) {
    return mapBend(
        solid, [](gp_Pnt p) { return p; }, 1, tolerance, nullptr, stop, &nonRadialEnd, nullptr,
        true);
}
TopoDS_Face flattenTrimmedBendSkin(const TopoDS_Shape &solid,
                                   const std::function<gp_Pnt(gp_Pnt)> &map, double tolerance,
                                   std::stop_token stop) {
    return flattenBendCylinderFace(cylinders(solid).front(), map, tolerance, stop);
}
TopoDS_Face flattenBendCylinderFace(const TopoDS_Face &face,
                                    const std::function<gp_Pnt(gp_Pnt)> &map, double tolerance,
                                    std::stop_token stop) {
    require(BRepAdaptor_Surface(face).GetType() == GeomAbs_Cylinder,
            "Expected a cylindrical bend section");
    return TopoDS::Face(mapBend(face, map, 0, tolerance, nullptr, stop, nullptr, &face));
}
} // namespace bending::cad
