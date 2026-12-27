#pragma once

#include "bending/application/ProjectDrawingSettings.h"
#include <QSignalBlocker>
#include <QSpinBox>

namespace bending::ui {
class PartQuantityInput final : public QSpinBox {
  public:
    PartQuantityInput(QWidget *parent, const QString &name, int quantity) : QSpinBox(parent) {
        setObjectName(name);
        setAccessibleName(QStringLiteral("Количество в партии, штук"));
        setRange(0, application::maximumPartQuantity);
        setSpecialValueText(QStringLiteral("Не указано"));
        setKeyboardTracking(false);
        setValue(quantity);
    }
    void showQuantity(int quantity) {
        if (quantity == value())
            return;
        const QSignalBlocker block(this);
        setValue(quantity);
    }

  protected:
    QValidator::State validate(QString &text, int &position) const override {
        return text.trimmed().isEmpty() ? QValidator::Acceptable
                                        : QSpinBox::validate(text, position);
    }
    int valueFromText(const QString &text) const override {
        return text.trimmed().isEmpty() ? 0 : QSpinBox::valueFromText(text);
    }
};
} // namespace bending::ui
