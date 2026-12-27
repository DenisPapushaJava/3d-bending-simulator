#pragma once

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Geom_BSplineCurve.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <stdexcept>

namespace bending::fixtures {
inline TopoDS_Shape splineRails(const TopoDS_Shape &source, double bow = 0.,
                                double edgeTolerance = 0.) {
    const auto shape = BRepBuilderAPI_Copy(source, true, false).Shape();
    int changed = 0;
    for (TopExp_Explorer face(shape, TopAbs_FACE); face.More(); face.Next()) {
        const BRepAdaptor_Surface cylinder(TopoDS::Face(face.Current()));
        if (cylinder.GetType() != GeomAbs_Cylinder)
            continue;
        const auto surface = cylinder.Cylinder();
        const auto axis = surface.Axis().Direction();
        for (TopExp_Explorer explorer(face.Current(), TopAbs_EDGE); explorer.More();
             explorer.Next()) {
            const auto edge = TopoDS::Edge(explorer.Current());
            const BRepAdaptor_Curve curve(edge);
            if (curve.GetType() != GeomAbs_Line ||
                !curve.Line().Direction().IsParallel(axis, 1.e-9))
                continue;
            const double first = curve.FirstParameter(), last = curve.LastParameter();
            TColgp_Array1OfPnt poles(1, 4);
            for (int i = 1; i <= 4; ++i)
                poles.SetValue(i, curve.Value(first + (last - first) * (i - 1) / 3.));
            const gp_Vec fromAxis(surface.Location(), poles.Value(2));
            const auto radial = fromAxis - gp_Vec(axis) * fromAxis.Dot(gp_Vec(axis));
            poles.ChangeValue(2).Translate(radial.Normalized() * bow);
            TColStd_Array1OfReal knots(1, 2);
            knots.SetValue(1, first);
            knots.SetValue(2, last);
            TColStd_Array1OfInteger multiplicities(1, 2);
            multiplicities.Init(4);
            BRep_Builder{}.UpdateEdge(edge, new Geom_BSplineCurve(poles, knots, multiplicities, 3),
                                      std::max(edgeTolerance, BRep_Tool::Tolerance(edge)));
            ++changed;
        }
    }
    if (changed != 4)
        throw std::runtime_error("The fixture did not replace all four longitudinal edges");
    return shape;
}
} // namespace bending::fixtures
