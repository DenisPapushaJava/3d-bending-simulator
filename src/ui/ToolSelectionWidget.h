#pragma once

#include "bending/application/ToolLibrary.h"
#include "bending/application/ToolProfileImport.h"
#include "bending/core/ToolCatalog.h"
#include "bending/core/ToolSelection.h"
#include <QPointer>
#include <QWidget>
#include <array>
#include <filesystem>
#include <functional>
#include <optional>
#include <variant>

class QComboBox;
class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QToolButton;
class QDialog;
class QAction;

namespace bending::application {
struct BendRouteToolLengthIssue;
}

namespace bending::ui {
// UI drafts and local preferences; only MainWindow commits a choice to DocumentSession.
class ImportController;
class ToolSelectionWidget final : public QWidget {
  public:
    enum class Change { Parameters, Punch, Die, Pair };
    ToolSelectionWidget(core::ToolCatalog catalog, QWidget *parent);
    void setChoice(const std::optional<core::PressTools> &tools,
                   const std::optional<core::ToolAssignment> &assignment);
    [[nodiscard]] std::optional<core::PressTools> parameters() const;
    // Display only: a geometrically valid profile may still fail the die/thickness rule.
    [[nodiscard]] std::optional<core::PressTools> previewParameters() const {
        return rawParameters();
    }
    [[nodiscard]] std::optional<core::ToolAssignment> assignment() const;
    [[nodiscard]] bool usesCatalog() const;
    [[nodiscard]] QString summary() const;
    [[nodiscard]] QString openingIssue() const;
    [[nodiscard]] QString shortSummary() const;
    void rememberChoice();
    [[nodiscard]] std::optional<core::ToolPreset> selectedTool(core::ToolKind) const;
    [[nodiscard]] std::size_t selectedGroove() const;
    [[nodiscard]] std::optional<core::ToolAssembly> selectedAssembly(core::ToolKind kind) const {
        return kind == core::ToolKind::Punch ? punchAssembly_ : dieAssembly_;
    }
    [[nodiscard]] bool punchReversed() const {
        return punchReversed_;
    }
    [[nodiscard]] QString optionIssue(const core::ToolPreset &, std::size_t groove) const;
    [[nodiscard]] static QString profileIssue(const core::ToolPreset &, std::size_t groove,
                                              std::optional<double> thicknessMm);
    [[nodiscard]] core::ToolCatalog workshopCatalog() const;
    [[nodiscard]] QString geometryIssue() const;
    [[nodiscard]] QString lengthIssue() const;
    [[nodiscard]] static QString lengthIssue(const application::BendRouteToolLengthIssue &);
    [[nodiscard]] std::optional<double> maximumEndSupportLossMm() const;
    [[nodiscard]] double maximumSegmentGapMm() const;
    [[nodiscard]] static QString assignmentIssue(const std::optional<core::ToolAssignment> &);
    void showPicker(core::ToolKind, QWidget *anchor);
    void editAssembly(core::ToolKind, std::optional<std::size_t> selectedPiece = {});
    QString fitSelectedAssemblies();
    QString setPunchEnd(const core::ToolPreset &expected, bool right,
                        std::optional<std::size_t> row);
    void useInlineAssemblyControls();
    [[nodiscard]] bool canFitAssemblies() const;
    [[nodiscard]] bool canEditAssemblies() const;
    [[nodiscard]] std::optional<double> requiredAssemblyLength() const {
        return selectionRequest_ ? std::optional{selectionRequest_->bendLengthMm} : std::nullopt;
    }
    [[nodiscard]] std::optional<double> compactSectionMinimumMm() const;
    [[nodiscard]] std::optional<double> compactPunchMaximumMm() const;
    bool chooseTool(const core::ToolPreset &, std::size_t groove);
    void setSelectionRequest(std::optional<core::ToolSelectionRequest> request,
                             bool allBends = false, double lengthToleranceMm = 1.e-5,
                             std::optional<double> compactSectionMinimumMm = {},
                             std::optional<double> compactPunchMaximumMm = {});
    [[nodiscard]] std::vector<core::ToolAssignment>
    checkedCandidates(const std::optional<core::PreferredDieGroove> &preferred = {}) const;
    void suggestForNewPart(const std::optional<core::PreferredDieGroove> &preferred = {});
    void setCheckedSearchState(bool busy, const QString &status = {}, bool resumable = false);
    void setToolProfileImport(ImportController &,
                              std::shared_ptr<const application::ToolProfileImporter>,
                              application::ToolLibraryStorage, core::ToolCatalog starter = {});
    std::function<std::variant<core::ToolCatalog, std::string>(const std::filesystem::path &)>
        loadCatalog;
    std::function<void(Change)> onChanged;
    std::function<void()> onAppearanceChanged;
    std::function<void()> onCheckedRecommend;
    std::function<void()> onCheckedAssemblies;
    std::function<void()> onCancelChecked;

  private:
    bool checkedBusy_ = false;
    struct Pair {
        QString punchId;
        QString dieId;
        int groove = 0;
        bool operator==(const Pair &) const = default;
    };
    [[nodiscard]] std::optional<core::PressTools> rawParameters() const;
    bool chooseDrawingGeometry();
    void changed(Change selected = Change::Parameters);
    void updateDetails();
    void populateGrooves(std::size_t selected = 0);
    void selectPreset(QComboBox *combo, const core::ToolPreset &preset);
    [[nodiscard]] const core::ToolPreset *preset(const QComboBox *combo) const;
    [[nodiscard]] Pair currentPair() const;
    void selectPair(const Pair &pair);
    void resetPunchOrientation();
    void refreshFavorites();
    void recommend();
    std::array<core::SegmentPlan, 2> fitAssemblies(std::optional<core::ToolKind> only = {},
                                                   bool preservePunchEnds = false,
                                                   bool compact = false);
    void importCatalog();
    void importDxf(std::optional<core::ToolKind> initialKind = {});
    void showLibrary(std::optional<core::ToolKind> kind = {}, bool add = false);
    void refreshWorkshop();
    std::unique_ptr<application::ToolLibrary> library_;
    core::ToolCatalog catalog_;
    std::size_t workshopSize_ = 0;
    QCheckBox *realGeometry_;
    QCheckBox *demoMachine_;
    QPushButton *upgradeFloor_;
    QLabel *geometryScope_;
    QComboBox *mode_;
    QComboBox *punch_;
    QComboBox *die_;
    QComboBox *groove_;
    QComboBox *favorites_;
    QPushButton *favorite_;
    QLabel *details_;
    QLabel *sources_;
    QLineEdit *machine_;
    QWidget *catalogPanel_;
    QWidget *catalogDetails_;
    QToolButton *detailsToggle_;
    QPushButton *recommend_;
    QAction *quickRecommend_;
    QPushButton *fitSections_;
    QPushButton *stock_;
    QDoubleSpinBox *segmentGap_;
    QLabel *assemblySummary_;
    QLabel *lengthWarning_;
    QLabel *recommendation_;
    std::optional<core::ToolSelectionRequest> selectionRequest_;
    bool allBends_ = false;
    std::optional<double> compactSectionMinimumMm_;
    std::optional<double> compactPunchMaximumMm_;
    double lengthToleranceMm_ = 1.e-5;
    QDoubleSpinBox *clearance_;
    QDoubleSpinBox *endSupportLimit_;
    QCheckBox *allowEndReliefs_;
    QCheckBox *backgauge_;
    core::BackgaugeSetup backgaugeSetup_;
    std::vector<Pair> favoritePairs_;
    bool updating_ = false;
    QPointer<QDialog> picker_;
    bool punchReversed_ = false;
    core::MachineModel machineModel_ = core::MachineModel::DemoPressV3;
    std::optional<core::ToolAssembly> punchAssembly_, dieAssembly_;
    ImportController *controller_ = nullptr;
    std::shared_ptr<const application::ToolProfileImporter> profileImporter_;
    application::ToolLibraryStorage libraryStorage_;
};
} // namespace bending::ui
