#pragma once

#include "bending/application/BendPreparation.h"
#include "bending/application/ProjectDrawingSettings.h"
#include "bending/application/ProjectDxf.h"
#include "bending/core/UnfoldRule.h"

#include <functional>
#include <memory>
#include <optional>
#include <stop_token>
#include <variant>

namespace bending::application {
enum class ImportPhase { Waiting, Reading, Transferring, Validating, Analyzing, Preparing };
enum class ImportErrorCode {
    UnsupportedFormat,
    FileNotFound,
    ReadFailed,
    EmptyFile,
    InvalidStep,
    NoGeometry,
    UnsupportedUnits,
    UnsupportedComposition,
    TransferFailed,
    InvalidGeometry,
    KernelFailure,
    Cancelled,
    PreparationFailed,
    PresentationFailed,
    InvalidProject,
    UnsupportedProjectVersion,
    UnexpectedFailure,
    BendRadiusAxialReliefAvailable
};
struct ImportError {
    ImportErrorCode code;
    std::string detail;
    std::vector<ImportDiagnostic> diagnostics;
    std::optional<std::size_t> sourceBendIndex{}; // Original zone of a failed radius edit.
};
struct OpenedProject {
    DocumentPtr document;
    std::optional<double> manualThicknessMm;
    std::filesystem::path path;
    std::vector<BendPreparation> bends{};
    core::UnfoldSettings unfold{};
    std::optional<ProjectDrawingSettings> drawing = {};
    ProjectDxf dxf = {};
    double sheetProfileOrientationRadians = 0.;
    std::optional<core::PreferredDieGroove> preferredDieGroove = {};
};
[[nodiscard]] bool validSheetProfileOrientation(double radians) noexcept;
[[nodiscard]] std::optional<std::string> projectSettingsError(const OpenedProject &project);
using ImportResult = std::variant<DocumentPtr, OpenedProject, ImportError>;
[[nodiscard]] inline DocumentPtr resultDocument(const ImportResult &result) {
    if (const auto *document = std::get_if<DocumentPtr>(&result)) {
        return *document;
    }
    if (const auto *project = std::get_if<OpenedProject>(&result)) {
        return project->document;
    }
    return {};
}
using ImportProgress = std::function<void(ImportPhase)>;

class DocumentImporter {
  public:
    virtual ~DocumentImporter() = default;
    [[nodiscard]] virtual ImportResult load(const std::filesystem::path &path, std::stop_token stop,
                                            const ImportProgress &progress) const = 0;
};
} // namespace bending::application
