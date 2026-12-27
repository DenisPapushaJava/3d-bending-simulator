#pragma once

#include "bending/core/SheetProfile.h"
#include "bending/core/ToolCatalog.h"
#include "bending/core/UnfoldRule.h"
#include <QDialog>
#include <memory>

class QKeyEvent;

namespace bending::ui {
class SheetProfileDialog final : public QDialog {
    Q_OBJECT

  public:
    SheetProfileDialog(std::optional<core::SheetProfile> initial,
                       core::UnfoldSettings initialUnfold, const QString &name,
                       QWidget *parent = nullptr, double orientationRadians = 0.,
                       std::optional<core::PreferredDieGroove> preferredDieGroove = {});
    ~SheetProfileDialog() override;

    [[nodiscard]] core::SheetProfile profile() const;
    [[nodiscard]] core::UnfoldSettings unfoldSettings() const;
    [[nodiscard]] QString profileName() const;
    [[nodiscard]] double orientationRadians() const;
    [[nodiscard]] std::optional<core::PreferredDieGroove> preferredDieGroove() const;
    void setBuildError(const QString &message);
    void setToolCatalog(core::ToolCatalog catalog);

  public slots:
    void accept() override;

  protected:
    bool eventFilter(QObject *watched, QEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;

  private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};
} // namespace bending::ui
