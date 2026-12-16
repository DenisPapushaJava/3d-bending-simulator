#pragma once

#include "CrossBendCutouts.h"
#include "bending/cad/occt/FlatPatternAccess.h"
#include <TopoDS_Wire.hxx>
#include <gp_Circ.hxx>
#include <optional>

namespace bending::cad {
struct DevelopedCrossBendOpening {
    TopoDS_Wire wire;
    std::optional<gp_Circ> nominalCircle;
    std::size_t bendIndex;
};

// Develop both BRep rims and the mid-thickness bore section in the same flat frame.
// Every opening must yield one closed wire and agree with both source skins.
std::optional<std::vector<DevelopedCrossBendOpening>>
reconstructCrossBendOpeningWires(const std::vector<CrossBendOpening> &openings,
                                 const SheetLayout &layout, const gp_Trsf &origin, double tolerance,
                                 std::stop_token stop);
} // namespace bending::cad
