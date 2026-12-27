#pragma once

#include "bending/application/Document.h"
#include <TopTools_IndexedMapOfShape.hxx>
#include <stop_token>

namespace bending::cad {
// Match reimported bends to their original recipe zones, independent of STEP face order.
[[nodiscard]] std::vector<std::optional<std::size_t>>
bindRadiusVariantBends(const application::AppliedBendRadius &,
                       const application::DocumentMetadata &variant,
                       const TopTools_IndexedMapOfShape &variantFaces, std::stop_token);
} // namespace bending::cad
