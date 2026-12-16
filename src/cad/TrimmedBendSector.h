#pragma once

#include <Geom_Curve.hxx>
#include <Geom_Surface.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Solid.hxx>
#include <array>
#include <gp_Pnt.hxx>
#include <stop_token>

namespace bending::cad {

struct BendSectorProjection {
    double maxAngle;
    double minAxial;
    double maxAxial;
    bool checkMidpoint = false;
};

struct BendSectorSkin {
    TopoDS_Face face;
    TopoDS_Edge low;
    TopoDS_Edge high;
};

using BendSectorSeam = std::array<gp_Pnt, 4>;

[[nodiscard]] TopoDS_Edge projectBendSectorEdge(const Handle(Geom_Surface) & surface,
                                                const Handle(Geom_Curve) & curve, double first,
                                                double last, const BendSectorProjection &,
                                                double tolerance, std::stop_token);
[[nodiscard]] BendSectorSkin makeBendSectorSkin(const Handle(Geom_Surface) & surface,
                                                const TopoDS_Edge &low, const TopoDS_Edge &high,
                                                const TopoDS_Edge &from, const TopoDS_Edge &to);
[[nodiscard]] TopoDS_Solid sewBendSector(const BendSectorSkin &inner, const BendSectorSkin &outer,
                                         const BendSectorSeam &first, const BendSectorSeam &second,
                                         double tolerance, std::stop_token);
} // namespace bending::cad
