#pragma once
#include "bending/application/DocumentSession.h"
#include <QDialog>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
namespace bending::ui {
class ImportController;
class PartQuantityInput;
[[nodiscard]] QString partInputsSummary(const application::DocumentSession &session, bool includeK);
class PartInputDialog final : public QDialog {
  public:
    PartInputDialog(ImportController &controller, QWidget *parent);

  private:
    void refreshDraft();
    void applyMaterialRule();
    [[nodiscard]] std::optional<core::UnfoldSettings> selectedMaterialRule() const;
    void refreshFactor();
    void refreshGrades(const QString &grade);
    ImportController &controller_;
    application::DocumentPtr document_;
    std::uint64_t revision_, editRevision_;
    std::optional<double> manual_, automatic_;
    core::UnfoldSettings settings_;
    std::optional<core::UnfoldSettings> categoryRule_;
    int initialQuantity_;
    QString initialGrade_;
    bool applying_ = false;
    bool validFactor_ = true;
    QComboBox *material_, *grade_;
    QDoubleSpinBox *thickness_;
    PartQuantityInput *quantity_;
    QLabel *origin_, *error_;
    QLineEdit *factor_;
    QPushButton *continue_, *automaticButton_, *categoryFactorButton_;
};
} // namespace bending::ui
