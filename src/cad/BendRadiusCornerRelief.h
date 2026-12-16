#pragma once

#include <TopoDS_Shape.hxx>
#include <cstddef>
#include <functional>
#include <gp_Trsf.hxx>
#include <optional>
#include <stop_token>

namespace bending::cad {
struct SheetBendRegion;
struct SheetLayout;

struct CornerReliefPlan {
    TopoDS_Shape parentStripToRemove;
    TopoDS_Shape replacement;
    std::size_t adjacentBendIndex;
    double clearanceMm;
};

// Only for a proven quarter-turn sector, with its edited end along +X and
// the parent seam in y=parentSeamAt. All supplied shapes are in toBendFrame.
[[nodiscard]] std::optional<CornerReliefPlan> planBendRadiusCornerRelief(
    const SheetLayout &layout, const SheetBendRegion &edited, const gp_Trsf &toBendFrame,
    const TopoDS_Shape &parentStrip, const TopoDS_Shape &untrimmedReplacement,
    const TopoDS_Shape &overlap, const TopoDS_Shape &retained, double parentNewSeamEndAxial,
    double parentSeamAt, double tolerance, double volumeBudget,
    const std::function<TopoDS_Shape(double)> &rebuildReplacementWithParentEnd,
    std::stop_token stop);
} // namespace bending::cad
