#pragma once

#include <array>
#include <cstddef>

namespace bending::core {
struct DrawingPoint {
    double x = 0;
    double y = 0;
    bool operator==(const DrawingPoint &) const = default;
};

// Projection of an adjacent planar flange when the active bend is flat and the
// neighbour is formed. XY uses the active inner surface at Y=0; thickness is below.
// A bounded, approximate ranking hint, never a collision/support certificate.
struct ToolFlangeHint {
    std::size_t bendIndex, neighbourBendIndex;
    std::array<DrawingPoint, 4> section;
    bool operator==(const ToolFlangeHint &) const = default;
};
} // namespace bending::core
