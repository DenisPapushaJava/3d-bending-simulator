#pragma once

#include <BRepAdaptor_Curve.hxx>
#include <BRep_Tool.hxx>
#include <GeomConvert_BSplineCurveToBezierCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Edge.hxx>
#include <gp_Lin.hxx>

#include <algorithm>
#include <cmath>

namespace bending::cad {
inline bool withinRailHull(const Handle(Geom_BezierCurve) & arc, const gp_Lin &reference,
                           double tolerance, int remainingSplits) {
    bool hullWithin = true;
    for (int i = 1; i <= arc->NbPoles(); ++i)
        hullWithin &= reference.Distance(arc->Pole(i)) <= tolerance;
    if (hullWithin)
        return true;
    if (remainingSplits == 0 || !(reference.Distance(arc->Value(.5)) <= tolerance))
        return false;
    // shortcut: stop after bounded exact subdivision, deepen only for a proven
    // false rejection.
    const auto second = Handle(Geom_BezierCurve)::DownCast(arc->Copy());
    arc->Segment(0., .5);
    second->Segment(.5, 1.);
    return withinRailHull(arc, reference, tolerance, remainingSplits - 1) &&
           withinRailHull(second, reference, tolerance, remainingSplits - 1);
}

inline bool straightSplineRail(const BRepAdaptor_Curve &curve, const TopoDS_Edge &edge,
                               const gp_Dir &axis, double tolerance, double angularTolerance) {
    if (curve.GetType() != GeomAbs_BSplineCurve)
        return false;
    const double first = curve.FirstParameter(), last = curve.LastParameter();
    const double localTolerance = std::min(tolerance, BRep_Tool::Tolerance(edge));
    if (!std::isfinite(first) || !std::isfinite(last) || last <= first || !(localTolerance > 0.))
        return false;
    try {
        constexpr int maximumPoles = 128, maximumSplits = 3;
        // The adaptor returns a located copy, so trimming leaves the source edge
        // intact.
        const auto spline = curve.BSpline();
        if (spline.IsNull() || spline->IsRational() || spline->IsPeriodic() ||
            spline->NbPoles() > maximumPoles || first < spline->FirstParameter() ||
            last > spline->LastParameter())
            return false;
        spline->Segment(first, last);
        const auto start = spline->StartPoint();
        const gp_Vec chord(start, spline->EndPoint());
        const double length = chord.Magnitude();
        if (!std::isfinite(length) || length <= 20. * tolerance ||
            !gp_Dir(chord).IsParallel(axis, angularTolerance))
            return false;
        gp_Vec forward(axis);
        if (forward.Dot(chord) < 0.)
            forward.Reverse();
        const gp_Lin reference(start, gp_Dir(forward));
        // The control hull bounds the full edge. Increasing axial poles preclude
        // backtracking.
        double previous = 0.;
        bool hullWithin = true;
        for (int i = 1; i <= spline->NbPoles(); ++i) {
            const auto pole = spline->Pole(i);
            const double along = gp_Vec(start, pole).Dot(forward);
            const double distance = reference.Distance(pole);
            if (!std::isfinite(along) || !std::isfinite(distance) || (i > 1 && along <= previous))
                return false;
            previous = along;
            hullWithin &= distance <= localTolerance;
        }
        if (hullWithin)
            return true;
        GeomConvert_BSplineCurveToBezierCurve spans(spline);
        if (spans.NbArcs() < 1 || spans.NbArcs() > maximumPoles)
            return false;
        for (int i = 1; i <= spans.NbArcs(); ++i)
            if (!withinRailHull(spans.Arc(i), reference, localTolerance, maximumSplits))
                return false;
        return true;
    } catch (const Standard_Failure &) {
        return false;
    }
}
} // namespace bending::cad
