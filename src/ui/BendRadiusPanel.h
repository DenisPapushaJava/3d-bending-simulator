#pragma once

#include "bending/application/BendRadiusBuilder.h"
#include <QString>
#include <QWidget>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QTimer;
class QToolButton;

namespace bending::ui {
class ImportController;

class BendRadiusPanel final : public QWidget {
  public:
    BendRadiusPanel(ImportController &, QWidget *parent);
    void setBuilder(std::shared_ptr<const application::BendRadiusBuilder>);
    void setSelectedBend(std::optional<std::size_t>);
    void refresh(bool showingFlat);
    std::function<void()> prepareSource;
    std::function<void()> applyVariant;

  private:
    void resetForSource(application::DocumentPtr, bool keepEditor = false);
    void openEditor(int scopeIndex);
    void updateSelectedBend();
    void showScope();
    void changeRadius(double value, int scope, bool defer);
    void finishTyping(bool defer);
    void schedule(bool defer);
    void prepare();
    void finishDraft();
    void startAxialRelief();
    void rejectAxialRelief(QString);
    void updateAxialReliefControls();
    void showAxialReliefPreview();
    void fitStatusText();
    [[nodiscard]] const application::BendRadiusVariant *readyAxialRelief() const;
    [[nodiscard]] QString axialReliefText(const application::BendRadiusVariant &) const;
    [[nodiscard]] QString radiusFailureText(const application::ImportError &) const;
    void cancelDraft(QString failure = {});
    bool eventFilter(QObject *, QEvent *) override;
    [[nodiscard]] const application::Document &original() const;
    [[nodiscard]] std::optional<std::size_t> sourceBendForScope(int scope) const;
    [[nodiscard]] bool trimmedScopeConfirmed(int scope) const;
    [[nodiscard]] bool scopeHasEditableRadius(int scope) const;
    [[nodiscard]] double activeRadius(std::size_t) const;
    [[nodiscard]] double draftRadius(std::size_t) const;
    [[nodiscard]] std::vector<std::optional<double>> targets() const;

    ImportController &controller_;
    std::shared_ptr<const application::BendRadiusBuilder> builder_;
    application::DocumentPtr source_;
    std::uint64_t sourceEditRevision_ = 0;
    QToolButton *summary_;
    QToolButton *editSelected_;
    QWidget *editor_;
    QComboBox *scope_;
    QDoubleSpinBox *radius_;
    QLabel *readOnlyRadius_;
    QToolButton *useCommon_;
    QLabel *status_;
    QToolButton *offerRelief_;
    QWidget *reliefInputs_;
    QDoubleSpinBox *clearance_;
    QDoubleSpinBox *support_;
    QToolButton *checkRelief_;
    QToolButton *previewRelief_;
    QToolButton *confirmRelief_;
    QToolButton *cancelRelief_;
    QTimer *delay_;
    std::optional<std::size_t> selectedBend_;
    std::optional<double> common_;
    std::vector<std::optional<double>> individual_;
    std::vector<std::optional<double>> requested_;
    struct AxialReliefEdit {
        enum class Phase { Offer, Parameters, Checking, Ready };
        Phase phase;
        std::vector<std::optional<double>> radii;
    };
    std::optional<AxialReliefEdit> relief_;
    QString failure_;
    bool showingFlat_ = false;
    struct TypedRadius {
        int scope;
        bool acceptable;
    };
    std::optional<TypedRadius> typing_;
    bool draft_ = false;
    bool queued_ = false;
    bool finishing_ = false;
};
} // namespace bending::ui
