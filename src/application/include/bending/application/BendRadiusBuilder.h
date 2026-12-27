#pragma once

#include "bending/application/DocumentImporter.h"
#include "bending/application/FlatPattern.h"

namespace bending::application {
struct BendRadiusCornerChange {
    std::size_t sourceBendIndex;
    std::size_t adjacentBendIndex;
    double clearanceMm;
};

struct BendRadiusVariant {
    DocumentPtr document;
    FlatPatternPtr flat;
    // Strict flat checked against the original STEP and the same part inputs.
    FlatPatternPtr verifiedSourceFlat{};
    // A verified edit changed the corner relief of the cut contour.
    std::optional<BendRadiusCornerChange> cornerChange{};
};

using BendRadiusResult = std::variant<BendRadiusVariant, ImportError>;

class BendRadiusBuilder {
  public:
    virtual ~BendRadiusBuilder() = default;
    // Targets use the source document's recognised bend order. A missing target keeps its R.
    // If all targets are absent, return the original source with a strictly checked flat.
    // The builder may reuse an exact prepared flat of the original source.
    // When allowed, include a verified corner relief after a confirmed intersection.
    [[nodiscard]] virtual BendRadiusResult build(DocumentPtr source,
                                                 const std::vector<std::optional<double>> &radiusMm,
                                                 FlatPatternRequest flat, std::stop_token stop,
                                                 FlatPatternPtr preparedSource = {},
                                                 bool allowCornerRelief = false) const = 0;
    // Empty insets request a new plan. Nonempty insets require the previously approved plan.
    [[nodiscard]] virtual BendRadiusResult
    buildWithAxialRelief(DocumentPtr, const std::vector<std::optional<double>> &,
                         FlatPatternRequest, const BendRadiusAxialRelief &, std::stop_token,
                         FlatPatternPtr = {}) const {
        return ImportError{
            ImportErrorCode::InvalidGeometry, "Подрезка торцов для этой модели недоступна.", {}};
    }
};
} // namespace bending::application
