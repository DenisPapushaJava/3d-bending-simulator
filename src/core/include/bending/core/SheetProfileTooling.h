#pragma once

#include "bending/core/ToolCatalog.h"
#include "bending/core/UnfoldRule.h"

namespace bending::core {

struct SheetProfileToolSuggestion {
    std::string dieId;
    std::string dieName;
    std::size_t grooveIndex;
    double openingMm;
    std::optional<double> estimatedRadiusMm;
};

// Available die grooves, ranked by proximity to the reference opening. The first is the default.
[[nodiscard]] std::vector<SheetProfileToolSuggestion>
sheetProfileToolOptions(const ToolCatalog &, double thicknessMm, double lengthMm,
                        std::optional<double> minInternalAngleDeg = {},
                        SheetMaterial material = SheetMaterial::Unknown);

} // namespace bending::core
