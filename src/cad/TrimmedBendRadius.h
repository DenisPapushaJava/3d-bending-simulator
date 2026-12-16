#pragma once

#include "bending/application/BendRadiusBuilder.h"
#include "bending/application/DocumentImporter.h"
#include <TopoDS_Shape.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>
#include <span>
#include <stop_token>
#include <variant>

namespace bending::cad {
struct SheetLayout;

struct TrimmedRadiusResult {
    TopoDS_Shape solid;
    gp_Vec axisShift;
    gp_Trsf toBendFrame;
    double volumeBudgetMm3;
    std::optional<application::BendRadiusCornerChange> cornerChange{};
    TopoDS_Shape displacedStock{};
    TopoDS_Shape replacement{};
};

[[nodiscard]] bool trimmedRadiusCandidate(const SheetLayout &,
                                          std::span<const application::RecognizedBend>,
                                          std::size_t bendIndex, double tolerance,
                                          std::stop_token = {});
[[nodiscard]] std::variant<TrimmedRadiusResult, application::ImportError>
rebuildTrimmedRadius(const TopoDS_Shape &source, const SheetLayout &,
                     std::span<const application::RecognizedBend>, std::size_t bendIndex,
                     double newRadiusMm, double tolerance, std::stop_token, bool allowCornerRelief,
                     bool materialPlanOnly = false);
[[nodiscard]] bool verifyTrimmedRadius(const TrimmedRadiusResult &, const TopoDS_Shape &reimported,
                                       double tolerance, std::stop_token);
} // namespace bending::cad
