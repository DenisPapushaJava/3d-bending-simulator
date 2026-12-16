#pragma once

#include "bending/application/DocumentImporter.h"
#include "bending/cad/CadDocument.h"
#include "bending/core/SheetProfile.h"

#include <variant>

namespace bending::cad {
using StepImportErrorCode = application::ImportErrorCode;
using StepImportError = application::ImportError;

// Success always contains a non-null document. A failure never changes an existing document.
using StepImportResult = std::variant<std::unique_ptr<const CadDocument>, StepImportError>;

class StepImporter final : public application::DocumentImporter {
  public:
    static constexpr std::size_t maximumSourceBytes = 64 * 1024 * 1024;
    [[nodiscard]] StepImportResult readBytes(std::string source,
                                             const std::filesystem::path &logicalPath,
                                             std::stop_token stop = {},
                                             const application::ImportProgress &progress = {},
                                             std::optional<core::SheetProfile> profile = {}) const;
    [[nodiscard]] StepImportResult
    readBendRadiusVariant(std::string source, const std::filesystem::path &logicalPath,
                          std::stop_token stop = {},
                          const application::ImportProgress &progress = {},
                          std::shared_ptr<const application::AppliedBendRadius> recipe = {}) const;
    // Reads a single-file, single-part .step/.stp; assemblies are unsupported.
    // Calls are serialized at the OCCT boundary (7.6 compatibility).
    // This is synchronous; the application layer must schedule it outside the GUI thread.
    [[nodiscard]] StepImportResult read(const std::filesystem::path &path,
                                        std::stop_token stop = {},
                                        const application::ImportProgress &progress = {}) const;
    [[nodiscard]] application::ImportResult
    load(const std::filesystem::path &path, std::stop_token stop,
         const application::ImportProgress &progress) const override;

  private:
    [[nodiscard]] StepImportResult
    readSnapshot(std::string source, const std::filesystem::path &logicalPath, std::stop_token,
                 const application::ImportProgress &, std::optional<core::SheetProfile>,
                 bool bendRadiusVariant,
                 std::shared_ptr<const application::AppliedBendRadius> recipe = {}) const;
};
} // namespace bending::cad
