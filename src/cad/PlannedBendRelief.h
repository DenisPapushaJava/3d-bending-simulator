#pragma once

#include "bending/application/DocumentImporter.h"
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <array>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>
#include <span>
#include <stop_token>
#include <variant>
#include <vector>

namespace bending::application {
class FlatPattern;
}

namespace bending::cad {
class CadDocument;

struct BendRadiusTransition {
    gp_Pnt start;
    gp_Vec length;
    std::array<gp_Vec, 3> radial;
    std::array<gp_Vec, 2> wallAlong;
    std::array<TopoDS_Face, 2> outsideWalls;
    gp_Vec shift;
    double radius;
    double newRadius;
    double thickness;
    double pad;
};

struct PlannedBendRelief {
    TopoDS_Shape solid;
    // Distances from the two original ends, in the source bend order.
    std::vector<std::array<double, 2>> axialTrimsMm;
    double volumeBudgetMm3;
};

[[nodiscard]] std::variant<PlannedBendRelief, application::ImportError>
planBendRelief(const CadDocument &, const application::FlatPattern &,
               std::span<const BendRadiusTransition>, double clearanceMm, double supportWidthMm,
               double tolerance, std::stop_token);
} // namespace bending::cad
