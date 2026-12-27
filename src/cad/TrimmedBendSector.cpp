#include "TrimmedBendSector.h"
#include "bending/application/DocumentImporter.h"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFill.hxx>
#include <BRepLib.hxx>
#include <BRep_Builder.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomProjLib.hxx>
#include <Precision.hxx>
#include <ShapeAnalysis_ShapeTolerance.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shell.hxx>
#include <algorithm>

namespace bending::cad {
namespace {
using application::ImportError;
using application::ImportErrorCode;

void checkStopped(std::stop_token stop) {
    if (stop.stop_requested())
        throw ImportError{ImportErrorCode::Cancelled, "Изменение радиуса отменено.", {}};
}

void require(bool valid) {
    if (!valid)
        throw ImportError{
            ImportErrorCode::InvalidGeometry, "Не удалось подтвердить геометрию нового сгиба.", {}};
}

TopoDS_Face seam(const BendSectorSeam &points) {
    BRepBuilderAPI_MakeWire wire;
    for (std::size_t edge = 0; edge < points.size(); ++edge)
        wire.Add(BRepBuilderAPI_MakeEdge(points[edge], points[(edge + 1) % points.size()]).Edge());
    require(wire.IsDone());
    BRepBuilderAPI_MakeFace face(wire.Wire(), true);
    require(face.IsDone());
    return face.Face();
}
} // namespace

TopoDS_Edge projectBendSectorEdge(const Handle(Geom_Surface) & surface,
                                  const Handle(Geom_Curve) & curve, double first, double last,
                                  const BendSectorProjection &projection, double tolerance,
                                  std::stop_token stop) {
    checkStopped(stop);
    auto edge = BRepBuilderAPI_MakeEdge(curve, first, last).Edge();
    auto precision = std::min(1.e-8, tolerance / 100.);
    const auto pcurve =
        GeomProjLib::Curve2d(curve, first, last, surface, -.1, projection.maxAngle + .1,
                             projection.minAxial - 1., projection.maxAxial + 1., precision);
    require(!pcurve.IsNull() && precision <= tolerance);
    const auto check = [&](double at) {
        const auto mapped = pcurve->Value(at);
        require(surface->Value(mapped.X(), mapped.Y()).Distance(curve->Value(at)) <= tolerance);
    };
    check(first);
    if (projection.checkMidpoint)
        check((first + last) / 2.);
    check(last);
    const BRep_Builder builder;
    builder.UpdateEdge(edge, pcurve, surface, {}, std::max(precision, Precision::Confusion()));
    builder.Range(edge, surface, {}, first, last);
    return edge;
}

BendSectorSkin makeBendSectorSkin(const Handle(Geom_Surface) & surface, const TopoDS_Edge &low,
                                  const TopoDS_Edge &high, const TopoDS_Edge &from,
                                  const TopoDS_Edge &to) {
    BRepBuilderAPI_MakeWire wire;
    wire.Add(low);
    wire.Add(to);
    wire.Add(TopoDS::Edge(high.Reversed()));
    wire.Add(TopoDS::Edge(from.Reversed()));
    require(wire.IsDone());
    BRepBuilderAPI_MakeFace face(surface, wire.Wire(), true);
    require(face.IsDone());
    BRepLib::SameParameter(face.Face(), Precision::Confusion(), true);
    require(BRepCheck_Analyzer(face.Face()).IsValid());
    return {face.Face(), low, high};
}

TopoDS_Solid sewBendSector(const BendSectorSkin &inner, const BendSectorSkin &outer,
                           const BendSectorSeam &first, const BendSectorSeam &second,
                           double tolerance, std::stop_token stop) {
    BRepBuilderAPI_Sewing sewing(tolerance, true, true, true, false);
    sewing.Add(inner.face);
    sewing.Add(outer.face.Reversed());
    sewing.Add(BRepFill::Face(inner.low, outer.low));
    sewing.Add(BRepFill::Face(inner.high, outer.high));
    sewing.Add(seam(first));
    sewing.Add(seam(second));
    checkStopped(stop);
    sewing.Perform();
    const auto shell = sewing.SewedShape();
    require(!shell.IsNull() && shell.ShapeType() == TopAbs_SHELL && shell.Closed());
    auto solid = BRepBuilderAPI_MakeSolid(TopoDS::Shell(shell)).Solid();
    require(BRepLib::OrientClosedSolid(solid) && BRepCheck_Analyzer(solid).IsValid() &&
            ShapeAnalysis_ShapeTolerance{}.Tolerance(solid, 1) <= tolerance);
    return solid;
}
} // namespace bending::cad
