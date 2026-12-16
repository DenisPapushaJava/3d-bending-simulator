#pragma once

#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Solid.hxx>
#include <array>
#include <cstddef>
#include <stop_token>
#include <vector>

namespace bending::cad {
struct CrossBendOpening {
    TopoDS_Solid plug;
    // Skin and rim pairs are ordered by bend radius, inner first.
    std::array<TopoDS_Face, 2> flangeSkins, bendSkins;
    std::array<std::vector<TopoDS_Edge>, 2> flangeRims;
    std::array<TopoDS_Edge, 2> bendRims;
    std::vector<TopoDS_Face> cutWalls;
};

struct CrossBendCutouts {
    TopoDS_Shape shape;
    std::size_t count = 0;
    std::vector<CrossBendOpening> openings;
};

// Detect enclosed round through-holes split by a straight bend tangent.
// Only repair mode constructs a separate solid, after validating both skin boundaries.
CrossBendCutouts prepareCrossBendCutouts(const TopoDS_Shape &source, double tolerance,
                                         std::stop_token stop, bool repair);
} // namespace bending::cad
