#pragma once

#include "bending/application/DocumentImporter.h"
#include "bending/core/SheetProfile.h"

namespace bending::application {
class SheetProfileBuilder {
  public:
    virtual ~SheetProfileBuilder() = default;
    [[nodiscard]] virtual ImportResult build(const core::SheetProfile &profile,
                                             const std::filesystem::path &logicalPath,
                                             std::stop_token stop,
                                             const ImportProgress &progress) const = 0;
};
} // namespace bending::application
