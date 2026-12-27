#pragma once

#include "bending/application/FlatCutProfile.h"
#include "bending/cad/occt/FlatPatternAccess.h"
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Circ.hxx>
#include <map>
#include <span>

namespace bending::cad {
enum class CutJoinPolicy { LinearOnly, LinearAndSpline };

struct NominalCircleSource {
    TopoDS_Wire opening;
    gp_Circ circle;
};

struct FlatStockOutput {
    TopoDS_Face *face = nullptr;
    bool prismaticOpeningsOnly = false;
};

std::shared_ptr<const application::FlatCutProfile>
buildFlatCutProfile(const TopoDS_Face &flat, const TopoDS_Shape &original,
                    const application::ClosedCutouts &cutouts, const SheetLayout &layout,
                    const std::map<std::size_t, std::size_t> &owners, const gp_Trsf &origin,
                    double thickness, double tolerance, std::stop_token stop,
                    bool midThickness = false, CutJoinPolicy joinPolicy = CutJoinPolicy::LinearOnly,
                    FlatStockOutput stock = {}, std::optional<double> maximumInnerCutError = {},
                    std::span<const NominalCircleSource> nominalCircles = {},
                    bool useNominalCircles = false);
} // namespace bending::cad
