#pragma once
#include "bending/application/ToolProfileImport.h"

#include "bending/application/BendRadiusBuilder.h"
#include "bending/application/BendingDrawing.h"
#include "bending/application/DocumentSession.h"
#include "bending/application/FlatPattern.h"
#include "bending/application/ProjectWriter.h"
#include "bending/application/SheetProfileBuilder.h"
#include "bending/application/SingleBendPreview.h"

#include <QObject>
#include <QString>

#include <functional>
#include <memory>
#include <span>

namespace bending::ui {
class ImportController final : public QObject {
    Q_OBJECT
  public:
    // Invoked on the GUI thread before committing the candidate. Empty text means success.
    using Presenter = std::function<QString(application::DocumentPtr, std::uint64_t)>;
    ImportController(std::shared_ptr<const application::DocumentImporter> importer,
                     Presenter presenter, QObject *parent = nullptr);
    ~ImportController() override;
    void open(std::filesystem::path path);
    bool prepareSheetProfile(std::shared_ptr<const application::SheetProfileBuilder>,
                             std::filesystem::path name, core::SheetProfile,
                             application::SheetProfilePublication);
    bool setBendRadiusDraft(std::shared_ptr<const application::BendRadiusBuilder>,
                            std::span<const std::optional<double>> radiusMm,
                            std::optional<application::BendRadiusAxialRelief> relief = {});
    bool prepareBendRadiusVariant();
    void setBendRadiusBuilder(std::shared_ptr<const application::BendRadiusBuilder>);
    [[nodiscard]] bool isPreparingBendRadiusVariant() const;
    [[nodiscard]] const std::optional<application::BendRadiusResult> &bendRadiusProposal() const;
    bool applyBendRadiusVariant();
    void cancelBendRadiusDraft();
    [[nodiscard]] bool isBendRadiusEditing() const;
    bool setSheetProfileOrientationRadians(double radians);
    bool setSheetProfileRadiusPolicy(core::SheetProfileRadiusPolicy);
    bool setPreferredDieGroove(std::optional<core::PreferredDieGroove>);
    // Cancelling a placement check preserves the last verified route.
    void cancel();
    void closeDocument();
    void shutdown();
    application::ThicknessValidation setManualThickness(double valueMm);
    void useAutomaticThickness();
    bool setBendWorkpieceOrientation(std::size_t recognizedIndex, bool reversed);
    bool setBendReview(std::size_t recognizedIndex, application::BendReview review);
    bool setBendReview(std::span<const std::size_t> zones, application::BendReview review);
    bool setBendTools(std::size_t recognizedIndex, std::optional<core::PressTools> tools);
    bool setBendToolAssignment(std::size_t recognizedIndex, core::ToolAssignment assignment);
    bool setBendToolAssignments(const std::vector<application::BendToolUpdate> &updates);
    bool editStrokes(std::uint64_t revision, std::uint64_t editRevision,
                     std::span<const application::StrokeEdit> edits);
    // One transaction for included, assigned bends. A shared setup replaces their assignments;
    // without one, only orientation changes and each bend retains its own tools.
    bool setAllBendPunchOrientations(bool reversed,
                                     std::optional<core::PressTools> sharedTools = {},
                                     std::optional<core::ToolAssignment> sharedAssignment = {});
    bool setBendTarget(std::size_t recognizedIndex, std::optional<core::BendTarget> target);
    bool setBendTarget(std::span<const std::size_t> zones, std::optional<core::BendTarget> target);
    bool setDrawingSettings(std::uint64_t revision, application::ProjectDrawingSettings);
    bool setPartQuantity(std::uint64_t revision, int quantity);
    bool setPartMaterialGrade(std::uint64_t revision, std::string grade);
    void saveProject(std::filesystem::path path,
                     std::shared_ptr<const application::ProjectWriter> writer);
    [[nodiscard]] bool isSaving() const;
    [[nodiscard]] QString saveError() const;
    [[nodiscard]] const application::DocumentSession &session() const;
    [[nodiscard]] application::FlatPatternPtr dxfFlatPattern() const;
    [[nodiscard]] const std::optional<application::DxfExportReference> &dxfExport() const;
    void recordDxfExport(application::DxfExportReference);
    [[nodiscard]] bool hasWork() const;
    bool prepareToolProfile(application::ToolProfileInput,
                            std::shared_ptr<const application::ToolProfileImporter>,
                            std::function<void(application::ToolProfileResult)>);
    void cancelToolProfile();
    bool
    prepareBendPreview(std::size_t recognizedIndex, bool fixedSecond,
                       std::shared_ptr<const application::SingleBendPreviewBuilder> builder,
                       application::BendPreviewMode mode = application::BendPreviewMode::Kinematic,
                       std::optional<double> maximumEndSupportLossMm = 0);
    void discardBendPreview();
    bool prepareBendRoute(application::BendRouteRequest,
                          std::shared_ptr<const application::SingleBendPreviewBuilder>,
                          bool keepPreviousPreview = false);
    void discardBendRoute();
    void discardToolChecks();
    bool setBendOrder(const std::vector<std::string> &);
    [[nodiscard]] application::BendRoutePtr bendRoute() const;
    [[nodiscard]] std::optional<application::BendRouteError> bendRouteError() const;
    [[nodiscard]] const std::optional<application::BendRouteError> &placementCheckError() const;
    [[nodiscard]] bool isPreparingRoute() const;
    [[nodiscard]] std::optional<application::BendRouteProgress> bendRouteProgress() const;
    bool prepareRouteDraft(application::RouteDraftRequest,
                           std::shared_ptr<const application::SingleBendPreviewBuilder>);
    // Warm only the next draft in the existing CAD cache. Never publishes a scene or marks
    // foreground work busy; an explicit matching request follows the normal acceptance path.
    bool prefetchNextRouteDraft(std::shared_ptr<const application::SingleBendPreviewBuilder>);
    // Cancels speculation, preserving work already needed by an explicit draft request.
    void cancelRouteDraftPrefetch();
    [[nodiscard]] bool isPrefetchingRouteDraft() const;
    void discardRouteDraft();
    [[nodiscard]] application::RouteDraftPtr routeDraft() const;
    [[nodiscard]] std::optional<application::BendRouteError> routeDraftError() const;
    [[nodiscard]] bool isPreparingDraft() const;
    [[nodiscard]] const std::optional<application::RouteDraftPose> &routeDraftPose() const;
    [[nodiscard]] application::BendPreviewPtr bendPreview() const;
    [[nodiscard]] const std::optional<application::BendPreviewError> &bendPreviewError() const;
    [[nodiscard]] bool isPreparingPreview() const;
    bool prepareDrawing(std::shared_ptr<const application::BendingDrawingBuilder> builder,
                        application::DrawingRequest request);
    [[nodiscard]] bool canPrepareDrawing() const;
    [[nodiscard]] application::BendingDrawingPtr drawing() const;
    [[nodiscard]] std::optional<application::DrawingError> drawingError() const;
    [[nodiscard]] bool isPreparingDrawing() const;
    void cancelDrawing();
    bool setUnfoldSettings(core::UnfoldSettings);
    bool setPartInputs(std::uint64_t revision, std::uint64_t editRevision,
                       std::optional<double> manualThicknessMm, core::UnfoldSettings,
                       std::function<void(QString)> completion = {},
                       std::optional<int> partQuantity = {},
                       std::optional<std::string> partMaterialGrade = {});
    [[nodiscard]] std::size_t crossBendCutouts() const;
    [[nodiscard]] bool allowCrossBendCutouts() const;
    bool setAllowCrossBendCutouts(bool allow);
    bool prepareFlatPattern(std::shared_ptr<const application::FlatPatternBuilder>);
    bool prefetchFlatPattern(std::shared_ptr<const application::FlatPatternBuilder>);
    [[nodiscard]] bool canPrepareFlatPattern() const;
    [[nodiscard]] application::FlatPatternPtr flatPattern() const;
    [[nodiscard]] std::optional<application::FlatPatternError> flatPatternError() const;
    [[nodiscard]] bool isPreparingFlatPattern() const;

  signals:
    void stateChanged();
    void routeDraftPoseChanged();

  private:
    void cancelDocumentWork();
    class Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace bending::ui
