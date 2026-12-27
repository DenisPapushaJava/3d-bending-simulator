#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stop_token>
#include <vector>

namespace bending::cad {
class CadDocument;
struct SheetLayout;

struct RouteState {
    std::shared_ptr<const CadDocument> document;
    std::vector<std::optional<std::size_t>> indices;
};

// Reconstruct and bind the bends in one state of a verified route layout.
[[nodiscard]] RouteState buildRouteState(const CadDocument &, const SheetLayout &,
                                         std::uint64_t mask, double tolerance,
                                         double expectedVolume, double budget, std::stop_token);
} // namespace bending::cad
