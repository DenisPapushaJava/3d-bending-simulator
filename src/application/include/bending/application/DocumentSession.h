#pragma once

#include "bending/application/BendRoute.h"
#include "bending/application/DocumentImporter.h"

#include <cstdint>
#include <optional>
#include <vector>

namespace bending::application {
struct ImportRequest {
    std::uint64_t id;
    std::uint64_t baseRevision;
    std::filesystem::path source;
};

struct SheetProfilePublication {
    core::UnfoldSettings unfold;
    bool editExisting = false;
    double sheetProfileOrientationRadians = 0.;
    std::optional<core::PreferredDieGroove> preferredDieGroove = {};
};

struct BendToolUpdate {
    std::size_t bendIndex;
    std::optional<core::PressTools> tools;
    std::optional<core::ToolAssignment> assignment;
};

struct StrokeEdit {
    BendStroke zones;
    BendStroke detached;
    std::optional<std::size_t> setupSource; // A merge when present, a split otherwise.
};

// GUI-independent state machine. Its owner serializes calls; no Qt, SDK or worker ownership here.
class DocumentSession final {
  public:
    [[nodiscard]] ImportRequest beginImport(std::filesystem::path source);
    [[nodiscard]] bool isCurrent(const ImportRequest &request) const noexcept;
    bool updateProgress(const ImportRequest &request, ImportPhase phase);
    bool complete(const ImportRequest &request, ImportResult result,
                  std::optional<SheetProfilePublication> profile = {});
    // Publishes a checked shape for the current imported part while retaining its project.
    bool applyBendRadiusVariant(std::uint64_t revision, std::uint64_t editRevision,
                                DocumentPtr document);
    void cancel();
    void close();
    [[nodiscard]] ThicknessValidation setManualThickness(double valueMm);
    void useAutomaticThickness();
    bool setUnfoldSettings(core::UnfoldSettings);
    bool setSheetProfileOrientationRadians(double radians);
    [[nodiscard]] double sheetProfileOrientationRadians() const {
        return sheetProfileOrientationRadians_;
    }
    bool setSheetProfileRadiusPolicy(core::SheetProfileRadiusPolicy);
    [[nodiscard]] const std::optional<core::SheetProfileRadiusPolicy> &
    sheetProfileRadiusPolicy() const {
        return sheetProfileRadiusPolicy_;
    }
    bool setPreferredDieGroove(std::optional<core::PreferredDieGroove>);
    [[nodiscard]] const std::optional<core::PreferredDieGroove> &preferredDieGroove() const {
        return preferredDieGroove_;
    }
    // One revision-checked transaction for the part-input form. nullopt preserves auto origin.
    bool setPartInputs(std::uint64_t revision, std::uint64_t editRevision,
                       std::optional<double> manualThicknessMm, core::UnfoldSettings,
                       std::optional<int> partQuantity = {},
                       std::optional<std::string> partMaterialGrade = {});
    [[nodiscard]] bool hasPartInputs() const;
    [[nodiscard]] const core::UnfoldSettings &unfoldSettings() const {
        return unfold_;
    }
    bool setBendWorkpieceOrientation(std::size_t recognizedIndex, bool reversed);
    bool setBendWorkpieceOffset(std::size_t recognizedIndex, double offsetMm);
    bool setBendReview(std::size_t recognizedIndex, BendReview review);
    bool setBendTools(std::size_t recognizedIndex, std::optional<core::PressTools> tools);
    bool setBendToolAssignment(std::size_t recognizedIndex, core::ToolAssignment assignment);
    // Validate the entire batch before publishing it; a change advances one edit revision.
    bool setBendToolAssignments(const std::vector<BendToolUpdate> &updates);
    [[nodiscard]] std::vector<BendStroke> bendStrokes(std::span<const std::size_t> order) const;
    [[nodiscard]] bool canSplitStroke(std::span<const std::size_t> selected,
                                      std::span<const std::size_t> remainder) const;
    bool splitStroke(const BendStroke &stroke, const BendStroke &selected);
    bool mergeStrokes(const BendStroke &zones, std::size_t setupSource);
    [[nodiscard]] std::optional<core::BendTarget> bendTarget(std::size_t recognizedIndex) const;
    bool setBendTarget(std::size_t recognizedIndex, std::optional<core::BendTarget> target);
    [[nodiscard]] std::vector<std::size_t> orderedBends() const;
    // The existing preparation array carries the preferred order, not a validation result.
    bool setBendOrder(const std::vector<std::string> &ids);
    [[nodiscard]] const std::vector<BendPreparation> &bends() const {
        return bends_;
    }
    [[nodiscard]] const BendBindings &bendBindings() const {
        return bendBindings_;
    }
    [[nodiscard]] const BendPreparation *bend(std::size_t recognizedIndex) const;
    bool setDrawingSettings(std::uint64_t revision, ProjectDrawingSettings);
    [[nodiscard]] int partQuantity() const;
    bool setPartQuantity(std::uint64_t revision, int quantity);
    [[nodiscard]] std::string partMaterialGrade() const;
    bool setPartMaterialGrade(std::uint64_t revision, std::string grade);
    [[nodiscard]] const std::optional<ProjectDrawingSettings> &drawingSettings() const {
        return drawing_;
    }
    [[nodiscard]] std::uint64_t drawingRevision() const {
        return drawingRevision_;
    }
    bool markSaved(std::uint64_t editRevision, std::filesystem::path path);
    [[nodiscard]] const std::optional<double> &manualThicknessMm() const {
        return manualThickness_;
    }
    [[nodiscard]] const std::filesystem::path &projectPath() const {
        return projectPath_;
    }
    [[nodiscard]] bool modified() const {
        return modified_;
    }
    [[nodiscard]] std::uint64_t editRevision() const {
        return editRevision_;
    }

    [[nodiscard]] const DocumentPtr &document() const noexcept {
        return document_;
    }
    [[nodiscard]] std::uint64_t revision() const noexcept {
        return revision_;
    }
    [[nodiscard]] const std::optional<ImportRequest> &activeRequest() const noexcept {
        return active_;
    }
    [[nodiscard]] ImportPhase phase() const noexcept {
        return phase_;
    }
    [[nodiscard]] const std::optional<ImportError> &error() const noexcept {
        return error_;
    }

  private:
    void applyUnfoldSettings(core::UnfoldSettings settings);
    std::uint64_t nextRequest_ = 0;
    std::uint64_t revision_ = 0;
    DocumentPtr document_;
    std::optional<ImportRequest> active_;
    std::optional<ImportError> error_;
    ImportPhase phase_ = ImportPhase::Waiting;
    std::optional<double> manualThickness_;
    std::filesystem::path projectPath_;
    std::uint64_t editRevision_ = 0;
    bool modified_ = false;
    std::vector<BendPreparation> bends_;
    BendBindings bendBindings_;
    core::UnfoldSettings unfold_;
    double sheetProfileOrientationRadians_ = 0.;
    std::optional<core::SheetProfileRadiusPolicy> sheetProfileRadiusPolicy_;
    std::optional<core::PreferredDieGroove> preferredDieGroove_;
    std::optional<ProjectDrawingSettings> drawing_;
    std::uint64_t drawingRevision_ = 0;
};
} // namespace bending::application
