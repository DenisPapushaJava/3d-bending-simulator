#include "ObliqueBendEnd.h"
#include "TrimmedBend.h"
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepCheck_Wire.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomConvert_CompCurveToBSplineCurve.hxx>
#include <GeomProjLib.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColStd_HArray1OfReal.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <cmath>

namespace bending::cad {
namespace {
void require(bool ok, const char *message) {
    if (!ok)
        throw TrimmedBendError(message);
}
using PointFunction = std::function<gp_Pnt(double)>;
Handle(Geom_BSplineCurve)
    interpolate(const PointFunction &value, double first, double last, int count) {
    Handle(TColgp_HArray1OfPnt) points = new TColgp_HArray1OfPnt(1, count);
    Handle(TColStd_HArray1OfReal) parameters = new TColStd_HArray1OfReal(1, count);
    for (int i = 1; i <= count; ++i) {
        const double at = first + (last - first) * (i - 1) / (count - 1);
        const auto point = value(at);
        require(std::isfinite(point.X()) && std::isfinite(point.Y()) && std::isfinite(point.Z()),
                "Non-finite mapped bend end");
        points->SetValue(i, point);
        parameters->SetValue(i, at);
    }
    GeomAPI_Interpolate fit(points, parameters, false, 1e-10);
    fit.Perform();
    require(fit.IsDone(), "Cannot interpolate a mapped bend end");
    return fit.Curve();
}
bool accurate(const Handle(Geom_BSplineCurve) & curve, const PointFunction &value, double first,
              double last, int count, double tolerance) {
    for (int i = 0; i + 1 < count; ++i)
        for (double fraction : {.25, .5, .75}) {
            const double at = first + (last - first) * (i + fraction) / (count - 1);
            if (!(curve->Value(at).Distance(value(at)) <= tolerance))
                return false;
        }
    return true;
}
Handle(Geom_BSplineCurve)
    interpolateBrokenEdge(const BRepAdaptor_Curve &source, const PointFunction &value,
                          double precision, std::stop_token stop) {
    if (source.GetType() != GeomAbs_BSplineCurve)
        return {};
    const int intervals = source.NbIntervals(GeomAbs_C2);
    if (intervals <= 1 || intervals > 64)
        return {};
    TColStd_Array1OfReal parameters(1, intervals + 1);
    source.Intervals(parameters, GeomAbs_C2);
    std::vector<int> counts;
    counts.reserve(static_cast<std::size_t>(intervals));
    int subdivisions = 512;
    GeomConvert_CompCurveToBSplineCurve chain;
    // Retain original parameter intervals and continuity breaks, even near a trim end.
    for (int i = 1; i <= intervals; ++i) {
        const double first = parameters(i), last = parameters(i + 1);
        if (!(last > first))
            return {};
        Handle(Geom_BSplineCurve) accepted;
        for (int count = 5; count <= subdivisions + 1; count = count * 2 - 1) {
            require(!stop.stop_requested(), "Oblique bend end cancelled");
            const auto part = interpolate(value, first, last, count);
            if (accurate(part, value, first, last, count, precision)) {
                accepted = part;
                subdivisions -= count - 1;
                counts.push_back(count);
                break;
            }
        }
        if (accepted.IsNull())
            return {};
        accepted->IncreaseDegree(3);
        if (!chain.Add(accepted, 1.e-10, true, false, 3))
            return {};
    }
    const auto joined = chain.BSplineCurve();
    if (joined.IsNull() || !(std::abs(joined->FirstParameter() - parameters(1)) <= 1e-12) ||
        !(std::abs(joined->LastParameter() - parameters(intervals + 1)) <= 1e-12))
        return {};
    for (int i = 1; i <= intervals; ++i)
        if (!accurate(joined, value, parameters(i), parameters(i + 1), counts[i - 1], precision))
            return {};
    return joined;
}
std::vector<TopoDS_Edge> capBoundary(const TopoDS_Face &face, std::stop_token stop) {
    int wires = 0;
    for (TopExp_Explorer ex(face, TopAbs_WIRE); ex.More(); ex.Next())
        require(++wires <= 1, "Interior contours in an oblique cap are unsupported");
    require(wires == 1, "Interior contours in an oblique cap are unsupported");
    std::vector<TopoDS_Edge> boundary;
    for (BRepTools_WireExplorer ex(BRepTools::OuterWire(face), face); ex.More(); ex.Next()) {
        require(!stop.stop_requested(), "Oblique bend end cancelled");
        require(boundary.size() < 64, "Oblique bend end boundary limit reached");
        boundary.push_back(ex.Current());
    }
    require(!boundary.empty(), "Cannot close a mapped oblique end");
    return boundary;
}
TopoDS_Wire mappedWire(const TopoDS_Face &face, const std::vector<TopoDS_Edge> &boundary,
                       const TopTools_IndexedMapOfShape &edges, std::vector<TopoDS_Edge> &mapped,
                       const std::function<gp_Pnt(gp_Pnt)> &map, double precision,
                       std::stop_token stop, double sourceVertexLimit = 0., bool identity = false) {
    BRepBuilderAPI_MakeWire wire;
    bool joined = true;
    for (const auto &edge : boundary) {
        require(!stop.stop_requested(), "Oblique bend end cancelled");
        const auto index = static_cast<std::size_t>(edges.FindIndex(edge));
        require(index != 0, "Missing oblique bend edge");
        if (mapped[index].IsNull()) {
            if (identity) {
                double first, last;
                const auto curve = BRep_Tool::Curve(edge, first, last);
                require(!curve.IsNull(), "Missing source curve on an oblique bend end");
                mapped[index] = BRepBuilderAPI_MakeEdge(Handle(Geom_Curve)::DownCast(curve->Copy()),
                                                        first, last)
                                    .Edge();
            } else {
                BRepAdaptor_Curve source;
                if (sourceVertexLimit > 0.)
                    source.Initialize(edge);
                else
                    source.Initialize(edge, face);
                const double first = source.FirstParameter(), last = source.LastParameter();
                const PointFunction value = [&](double at) { return map(source.Value(at)); };
                Handle(Geom_BSplineCurve) curve;
                bool complete = false;
                for (int count = 17; count <= 513; count = count * 2 - 1) {
                    require(!stop.stop_requested(), "Oblique bend edge cancelled");
                    curve = interpolate(value, first, last, count);
                    if (accurate(curve, value, first, last, count, precision)) {
                        complete = true;
                        break;
                    }
                }
                if (!complete) {
                    curve = interpolateBrokenEdge(source, value, precision, stop);
                    complete = !curve.IsNull();
                }
                require(complete, "Oblique bend edge approximation did not converge");
                mapped[index] = BRepBuilderAPI_MakeEdge(curve).Edge();
            }
        }
        auto transformed = mapped[index];
        if (edge.Orientation() == TopAbs_REVERSED)
            transformed.Reverse();
        if (sourceVertexLimit > 0) {
            const auto update = [&](const TopoDS_Vertex &original, const TopoDS_Vertex &derived) {
                const auto maxTol = std::min(sourceVertexLimit, BRep_Tool::Tolerance(original));
                require(std::isfinite(maxTol) &&
                            BRep_Tool::Pnt(derived).Distance(map(BRep_Tool::Pnt(original))) <=
                                maxTol + Precision::Confusion(),
                        "Spline bend end vertex exceeds source tolerance");
                if (maxTol > BRep_Tool::Tolerance(derived))
                    BRep_Builder{}.UpdateVertex(derived, maxTol);
            };
            update(TopExp::FirstVertex(edge, true), TopExp::FirstVertex(transformed, true));
            update(TopExp::LastVertex(edge, true), TopExp::LastVertex(transformed, true));
        }
        wire.Add(transformed);
        joined &= wire.IsDone();
    }
    if (!joined || !wire.IsDone() || BRepCheck_Wire(wire.Wire()).Closed() != BRepCheck_NoError)
        return {};
    return wire.Wire();
}
Handle(Geom_BSplineCurve)
    interpolateAxis(const Handle(TColgp_HArray1OfPnt) & points,
                    const Handle(TColStd_HArray1OfReal) & parameters,
                    const std::vector<std::size_t> &seams, int pieces, std::stop_token stop) {
    if (seams.empty()) {
        GeomAPI_Interpolate fit(points, parameters, false, 1.e-12);
        fit.Perform();
        require(fit.IsDone(), "Cannot interpolate spline end parameters");
        return fit.Curve();
    }
    GeomConvert_CompCurveToBSplineCurve joined;
    int first = 1;
    for (std::size_t part = 0; part <= seams.size(); ++part) {
        require(!stop.stop_requested(), "Spline bend end cancelled");
        const int last =
            part < seams.size() ? static_cast<int>(seams[part]) * pieces + 1 : parameters->Length();
        const int count = last - first + 1;
        Handle(TColgp_HArray1OfPnt) samples = new TColgp_HArray1OfPnt(1, count);
        Handle(TColStd_HArray1OfReal) knots = new TColStd_HArray1OfReal(1, count);
        for (int i = 1; i <= count; ++i) {
            samples->SetValue(i, points->Value(first + i - 1));
            knots->SetValue(i, parameters->Value(first + i - 1));
        }
        GeomAPI_Interpolate fit(samples, knots, false, 1.e-12);
        fit.Perform();
        require(fit.IsDone() && joined.Add(fit.Curve(), 1.e-10, true, false, 3),
                "Cannot interpolate a spline end across source seams");
        first = last;
    }
    const auto curve = joined.BSplineCurve();
    require(!curve.IsNull() && std::abs(curve->FirstParameter() - parameters->First()) <= 1.e-12 &&
                std::abs(curve->LastParameter() - parameters->Last()) <= 1.e-12,
            "Joined spline end intervals changed source parameter range");
    return curve;
}
Handle(Geom_BSplineSurface)
    splineSurface(const BRepAdaptor_Surface &source, const std::function<gp_Pnt(gp_Pnt)> &map,
                  double precision, std::stop_token stop, const TopoDS_Face &face,
                  const std::function<gp_Pnt(gp_Pnt)> &physicalMap, double materialTolerance) {
    const auto spline = source.BSpline();
    require(spline->NbUKnots() <= 129 && spline->NbVKnots() <= 129,
            "Spline bend end knot limit reached");
    require(!spline->IsUPeriodic() && !spline->IsVPeriodic(),
            "Periodic spline bend ends are unsupported");
    const auto u0 = source.FirstUParameter(), u1 = source.LastUParameter();
    const auto v0 = source.FirstVParameter(), v1 = source.LastVParameter();
    require(std::isfinite(u0) && std::isfinite(u1) && u1 > u0 && std::isfinite(v0) &&
                std::isfinite(v1) && v1 > v0,
            "Invalid source spline end parameters");
    std::vector<double> uBreaks{u0}, vBreaks{v0};
    const double epsU = std::max(1e-12, (u1 - u0) * 1e-12);
    const double epsV = std::max(1e-12, (v1 - v0) * 1e-12);
    std::vector<std::size_t> uSeams, vSeams;
    // A single smooth spline would round a jump in curvature across a source knot.
    for (int i = 1; i <= spline->NbUKnots(); ++i)
        if (const auto u = spline->UKnot(i); u - uBreaks.back() > epsU && u1 - u > epsU) {
            if (spline->UDegree() - spline->UMultiplicity(i) < 2)
                uSeams.push_back(uBreaks.size());
            uBreaks.push_back(u);
        }
    for (int i = 1; i <= spline->NbVKnots(); ++i)
        if (const auto v = spline->VKnot(i); v - vBreaks.back() > epsV && v1 - v > epsV) {
            if (spline->VDegree() - spline->VMultiplicity(i) < 2)
                vSeams.push_back(vBreaks.size());
            vBreaks.push_back(v);
        }
    uBreaks.push_back(u1);
    vBreaks.push_back(v1);
    // Extending the untrimmed support through the tangent is useful to fit the spline.
    // Every retained patch must still follow the ordinary motion of the real material.
    for (std::size_t i = 1; i < uBreaks.size(); ++i) {
        require(!stop.stop_requested(), "Spline bend end cancelled");
        for (std::size_t j = 1; j < vBreaks.size(); ++j) {
            for (double su : {.25, .5, .75}) {
                const auto u = std::lerp(uBreaks[i - 1], uBreaks[i], su);
                for (double sv : {.25, .5, .75}) {
                    const auto v = std::lerp(vBreaks[j - 1], vBreaks[j], sv);
                    BRepClass_FaceClassifier classify(face, gp_Pnt2d(u, v), 1.e-9);
                    if (classify.State() == TopAbs_IN) {
                        const auto point = source.Value(u, v);
                        require(map(point).Distance(physicalMap(point)) <= materialTolerance,
                                "Spline end support does not follow the bend motion");
                    }
                }
            }
        }
    }
    const auto fill = [](const std::vector<double> &breaks, int pieces) {
        Handle(TColStd_HArray1OfReal) parameters =
            new TColStd_HArray1OfReal(1, (static_cast<int>(breaks.size()) - 1) * pieces + 1);
        int index = 1;
        for (std::size_t i = 1; i < breaks.size(); ++i)
            for (int j = 0; j < pieces; ++j)
                parameters->SetValue(index++,
                                     std::lerp(breaks[i - 1], breaks[i], double(j) / pieces));
        parameters->SetValue(index, breaks.back());
        return parameters;
    };
    const auto sampleAt = [&](double u, double v) {
        const auto p = map(source.Value(u, v));
        require(std::isfinite(p.X()) && std::isfinite(p.Y()) && std::isfinite(p.Z()),
                "Non-finite mapped spline end");
        return p;
    };
    const auto hasSameBasis = [](const Handle(Geom_BSplineCurve) & a,
                                 const Handle(Geom_BSplineCurve) & b) {
        if (a->Degree() != b->Degree() || a->NbPoles() != b->NbPoles() ||
            a->NbKnots() != b->NbKnots())
            return false;
        for (int i = 1; i <= a->NbKnots(); ++i)
            if (a->Knot(i) != b->Knot(i) || a->Multiplicity(i) != b->Multiplicity(i))
                return false;
        return true;
    };
    int piecesU = 2, piecesV = 2;
    for (int attempt = 0; attempt < 7; ++attempt) {
        const auto nuBound = (uBreaks.size() - 1) * piecesU + 1;
        const auto nvBound = (vBreaks.size() - 1) * piecesV + 1;
        if (nuBound > 513 || nvBound > 513 || nuBound * nvBound > 40000)
            break;
        const auto us = fill(uBreaks, piecesU), vs = fill(vBreaks, piecesV);
        const int nu = us->Length(), nv = vs->Length();
        std::vector<Handle(Geom_BSplineCurve)> rows;
        rows.reserve(nv);
        Handle(TColgp_HArray1OfPnt) points = new TColgp_HArray1OfPnt(1, nu);
        for (int j = 1; j <= nv; ++j) {
            require(!stop.stop_requested(), "Spline bend end cancelled");
            for (int i = 1; i <= nu; ++i)
                points->SetValue(i, sampleAt(us->Value(i), vs->Value(j)));
            const auto row = interpolateAxis(points, us, uSeams, piecesU, stop);
            require(rows.empty() || hasSameBasis(rows.front(), row),
                    "Incompatible spline end U parameters");
            rows.push_back(row);
        }
        std::vector<Handle(Geom_BSplineCurve)> columns;
        const auto &uCurve = rows.front();
        columns.reserve(uCurve->NbPoles());
        points = new TColgp_HArray1OfPnt(1, nv);
        for (int i = 1; i <= uCurve->NbPoles(); ++i) {
            require(!stop.stop_requested(), "Spline bend end cancelled");
            for (int j = 1; j <= nv; ++j)
                points->SetValue(j, rows[j - 1]->Pole(i));
            const auto column = interpolateAxis(points, vs, vSeams, piecesV, stop);
            require(columns.empty() || hasSameBasis(columns.front(), column),
                    "Incompatible spline end V parameters");
            columns.push_back(column);
        }
        const auto &vCurve = columns.front();
        TColgp_Array2OfPnt poles(1, uCurve->NbPoles(), 1, vCurve->NbPoles());
        for (int i = 1; i <= uCurve->NbPoles(); ++i)
            for (int j = 1; j <= vCurve->NbPoles(); ++j)
                poles.SetValue(i, j, columns[i - 1]->Pole(j));
        Handle(Geom_BSplineSurface) target = new Geom_BSplineSurface(
            poles, uCurve->Knots(), vCurve->Knots(), uCurve->Multiplicities(),
            vCurve->Multiplicities(), uCurve->Degree(), vCurve->Degree());
        const auto errorAt = [&](double u, double v) {
            const double error = target->Value(u, v).Distance(sampleAt(u, v));
            require(std::isfinite(error), "Non-finite deviation of the mapped spline end");
            return error;
        };
        double deltaU = 0., deltaV = 0.;
        for (int i = 1; i <= nu; ++i) {
            require(!stop.stop_requested(), "Spline bend end cancelled");
            for (int j = 1; j <= nv; ++j)
                for (double fraction : {.25, .5, .75}) {
                    if (i < nu)
                        deltaU = std::max(
                            deltaU, errorAt(std::lerp(us->Value(i), us->Value(i + 1), fraction),
                                            vs->Value(j)));
                    if (j < nv)
                        deltaV = std::max(
                            deltaV, errorAt(us->Value(i),
                                            std::lerp(vs->Value(j), vs->Value(j + 1), fraction)));
                }
        }
        double delta = std::max(deltaU, deltaV);
        if (delta <= precision)
            for (int i = 1; i < nu; ++i) {
                require(!stop.stop_requested(), "Spline bend end cancelled");
                for (int j = 1; j < nv; ++j)
                    for (double uf : {.25, .5, .75})
                        for (double vf : {.25, .5, .75}) {
                            const auto u = std::lerp(us->Value(i), us->Value(i + 1), uf);
                            const auto v = std::lerp(vs->Value(j), vs->Value(j + 1), vf);
                            delta = std::max(delta, errorAt(u, v));
                        }
            }
        if (delta <= precision)
            return target;
        if (deltaU > precision || deltaV <= precision)
            piecesU *= 2;
        if (deltaV > precision || deltaU <= precision)
            piecesV *= 2;
    }
    throw TrimmedBendError("Spline bend end approximation did not converge");
}
TopoDS_Face projectedEnd(const TopoDS_Wire &boundary, const Handle(Geom_Surface) & target,
                         double precision, double projectionTolerance, double tolerance,
                         std::stop_token stop) {
    BRep_Builder builder;
    TopoDS_Face result;
    builder.MakeFace(result, target, TopLoc_Location(), precision);
    for (BRepTools_WireExplorer ex(boundary); ex.More(); ex.Next()) {
        require(!stop.stop_requested(), "Oblique bend end cancelled");
        auto transformed = ex.Current();
        double first, last;
        const auto curve = BRep_Tool::Curve(transformed, first, last);
        require(!curve.IsNull(), "Missing mapped oblique bend curve");
        double reached = projectionTolerance;
        const auto pc = GeomProjLib::Curve2d(curve, first, last, target, reached);
        require(!pc.IsNull() && reached <= projectionTolerance,
                "Cannot project a mapped oblique boundary onto its end surface");
        builder.UpdateEdge(transformed, pc, result, std::max(precision, reached));
        builder.Range(transformed, result, first, last);
        builder.SameParameter(transformed, false);
        builder.SameRange(transformed, false);
        BRepLib::SameRange(transformed, precision);
        BRepLib::SameParameter(transformed, precision);
        require(BRep_Tool::Tolerance(transformed) <= tolerance,
                "Mapped oblique boundary exceeds the comparison tolerance");
    }
    return BRepBuilderAPI_MakeFace(target, boundary, true).Face();
}
} // namespace
TopoDS_Face mapObliqueBendEnd(const TopoDS_Face &face, const TopTools_IndexedMapOfShape &edges,
                              std::vector<TopoDS_Edge> &mapped,
                              const std::array<TopoDS_Face, 2> &skins,
                              const std::function<gp_Pnt(gp_Pnt)> &map, double tolerance,
                              std::stop_token stop, const std::function<gp_Pnt(gp_Pnt)> *splineMap,
                              bool identity) {
    const BRepAdaptor_Surface cap(face);
    const bool splineEnd = splineMap && cap.GetType() == GeomAbs_BSplineSurface;
    require(splineEnd || cap.GetType() == GeomAbs_Plane, "A compound bend end must be planar");
    const auto sourceBoundary = capBoundary(face, stop);
    if (splineEnd) {
        const double precision = std::min(1e-7, tolerance / 100);
        const double projectionTolerance = tolerance / 100;
        Handle(Geom_Surface) target;
        if (identity)
            target = Handle(Geom_Surface)::DownCast(BRep_Tool::Surface(face)->Copy());
        else
            target =
                splineSurface(cap, *splineMap, precision, stop, face, map, projectionTolerance);
        const auto boundary = mappedWire(face, sourceBoundary, edges, mapped, map, precision, stop,
                                         tolerance, identity);
        require(!boundary.IsNull(), "Cannot close mapped spline end");
        auto result =
            projectedEnd(boundary, target, precision, projectionTolerance, tolerance, stop);
        result.Orientation(face.Orientation());
        require(BRepCheck_Analyzer(result).IsValid(), "Invalid mapped spline end face");
        return result;
    }
    const auto plane = cap.Plane();
    const auto cylinder = BRepAdaptor_Surface(skins[0]).Cylinder();
    const double innerRadius = cylinder.Radius();
    const double outerRadius = BRepAdaptor_Surface(skins[1]).Cylinder().Radius();
    const auto axis = gp_Vec(cylinder.Axis().Direction());
    const auto normal = gp_Vec(plane.Axis().Direction());
    const double axialNormal = normal.Dot(axis);
    const double precision = std::min(1e-7, tolerance / 100);
    auto boundary = mappedWire(face, sourceBoundary, edges, mapped, map, precision, stop);
    if (boundary.IsNull() && splineMap && std::abs(axialNormal) <= 1e-8)
        boundary = mappedWire(face, sourceBoundary, edges, mapped, map, precision, stop, tolerance,
                              identity);
    require(!boundary.IsNull(), "Cannot close a mapped oblique end");
    if (std::abs(axialNormal) <= 1e-8) {
        BRepBuilderAPI_MakeFace make(boundary, true);
        require(make.IsDone(), "A mapped axial cap is not planar");
        auto result = make.Face();
        GProp_GProps properties;
        BRepGProp::SurfaceProperties(face, properties);
        const auto center = properties.CentreOfMass();
        const double h = 1e-5;
        const auto du =
            gp_Vec(map(center), map(center.Translated(gp_Vec(plane.XAxis().Direction()) * h)));
        const auto dv =
            gp_Vec(map(center), map(center.Translated(gp_Vec(plane.YAxis().Direction()) * h)));
        auto desired = du.Crossed(dv);
        if (face.Orientation() == TopAbs_REVERSED)
            desired.Reverse();
        const auto actual = BRepAdaptor_Surface(result).Plane().Axis().Direction();
        result.Orientation(desired.Dot(gp_Vec(actual)) > 0 ? TopAbs_FORWARD : TopAbs_REVERSED);
        require(BRepCheck_Analyzer(result).IsValid(), "Invalid mapped axial cap");
        return result;
    }
    double u0, u1, v0, v1;
    BRepTools::UVBounds(skins[0], u0, u1, v0, v1);
    const auto sourcePoint = [&](double angle, double radius) {
        const auto radial = gp_Vec(cylinder.XAxis().Direction()) * std::cos(angle) +
                            gp_Vec(cylinder.YAxis().Direction()) * std::sin(angle);
        auto point = cylinder.Location().Translated(radial * radius);
        const double axial = -gp_Vec(plane.Location(), point).Dot(normal) / axialNormal;
        return point.Translated(axis * axial);
    };
    // A planar cut is linear through the radius. The bending map preserves
    // that ruling; fit only angular variation, with common parameters.
    std::array<Handle(Geom_BSplineCurve), 2> curves;
    bool fitted = false;
    for (int count = 17; count <= 513; count = count * 2 - 1) {
        require(!stop.stop_requested(), "Oblique bend end cancelled");
        fitted = true;
        for (int side = 0; side < 2; ++side) {
            const double radius = side == 0 ? innerRadius : outerRadius;
            const PointFunction value = [&](double angle) {
                return map(sourcePoint(angle, radius));
            };
            curves[side] = interpolate(value, u0, u1, count);
            fitted &= accurate(curves[side], value, u0, u1, count, precision);
        }
        if (fitted)
            break;
    }
    require(fitted, "Oblique bend end approximation did not converge");
    require(curves[0]->Degree() == curves[1]->Degree() &&
                curves[0]->NbPoles() == curves[1]->NbPoles() &&
                curves[0]->NbKnots() == curves[1]->NbKnots(),
            "Incompatible oblique end rulings");
    for (int i = 1; i <= curves[0]->NbKnots(); ++i)
        require(curves[0]->Knot(i) == curves[1]->Knot(i) &&
                    curves[0]->Multiplicity(i) == curves[1]->Multiplicity(i),
                "Incompatible oblique end parameters");
    TColgp_Array2OfPnt poles(1, curves[0]->NbPoles(), 1, 2);
    for (int i = 1; i <= curves[0]->NbPoles(); ++i)
        for (int side = 0; side < 2; ++side)
            poles.SetValue(i, side + 1, curves[side]->Pole(i));
    TColStd_Array1OfReal vKnots(1, 2);
    vKnots.SetValue(1, 0);
    vKnots.SetValue(2, 1);
    TColStd_Array1OfInteger vMults(1, 2);
    vMults.Init(2);
    Handle(Geom_BSplineSurface) target =
        new Geom_BSplineSurface(poles, curves[0]->Knots(), vKnots, curves[0]->Multiplicities(),
                                vMults, curves[0]->Degree(), 1);
    const double middle = (u0 + u1) / 2, radius = (innerRadius + outerRadius) / 2;
    const auto sourceU =
        gp_Vec(sourcePoint(middle - 1e-5, radius), sourcePoint(middle + 1e-5, radius));
    const auto sourceR = gp_Vec(sourcePoint(middle, innerRadius), sourcePoint(middle, outerRadius));
    double orientation = sourceU.Crossed(sourceR).Dot(normal);
    auto result = projectedEnd(boundary, target, precision, precision, tolerance, stop);
    if (face.Orientation() == TopAbs_REVERSED)
        orientation = -orientation;
    result.Orientation(orientation > 0 ? TopAbs_FORWARD : TopAbs_REVERSED);
    require(BRepCheck_Analyzer(result).IsValid(), "Invalid mapped oblique end face");
    return result;
}
} // namespace bending::cad
