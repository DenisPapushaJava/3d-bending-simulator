#pragma once

#include "bending/application/SheetProfileBuilder.h"

namespace bending::cad {
class SheetProfileBuilder final : public application::SheetProfileBuilder {
  public:
    [[nodiscard]] application::ImportResult
    build(const core::SheetProfile &, const std::filesystem::path &, std::stop_token,
          const application::ImportProgress &) const override;
};
} // namespace bending::cad
