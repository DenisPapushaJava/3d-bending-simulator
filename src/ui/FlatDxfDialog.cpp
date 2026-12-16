#include "FlatDxfDialog.h"
#include "ExportFileDialog.h"
#include "FlatDxfExport.h"
#include "FlatDxfPreview.h"
#include "MeasurementText.h"
#include "PreviewIcons.h"
#include "bending/ui/ImportController.h"
#include "bending/ui/Preferences.h"

#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDesktopServices>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileInfo>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QIcon>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPushButton>
#include <QScreen>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStringList>
#include <QTimer>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>
#include <QWidgetAction>
#include <algorithm>
#include <array>
#include <cmath>

namespace bending::ui {
namespace {
constexpr auto layerKey = "flatDxf/bendLayerName";
constexpr auto legacyLayerKey = "flatDxf/bendLayer";
constexpr auto colorKey = "flatDxf/bendColor";
constexpr auto markCountKey = "flatDxf/bendMarkCount";
constexpr auto notchDiameterKey = "flatDxf/bendNotchDiameterMm";
constexpr double defaultNotchDiameterMm = 2.;

enum class BendMarking { Off, Full, Marks, Notches };

struct BendColor {
    int aci;
    const char *name;
    QRgb rgb;
};

constexpr std::array<BendColor, 18> bendColors{{
    {1, "Красный", 0xFF0000},
    {2, "Жёлтый", 0xFFFF00},
    {3, "Зелёный", 0x00FF00},
    {4, "Голубой", 0x00FFFF},
    {5, "Синий", 0x0000FF},
    {6, "Пурпурный", 0xFF00FF},
    {30, "Оранжевый", 0xFF7F00},
    {40, "Янтарный", 0xFFBF00},
    {70, "Салатовый", 0x7FFF00},
    {112, "Изумрудный", 0x00A552},
    {120, "Бирюзовый", 0x00FFBF},
    {150, "Лазурный", 0x007FFF},
    {190, "Фиолетовый", 0x7F00FF},
    {230, "Розовый", 0xFF007F},
    {11, "Коралловый", 0xFF7F7F},
    {32, "Коричневый", 0xA55200},
    {8, "Серый", 0x808080},
    {9, "Светло-серый", 0xC0C0C0},
}};

const BendColor &bendColor(int aci) {
    const auto found = std::find_if(bendColors.begin(), bendColors.end(),
                                    [aci](const auto &entry) { return entry.aci == aci; });
    return found != bendColors.end() ? *found : bendColors.front();
}

QIcon swatch(const QColor &color) {
    QPixmap pixmap(24, 18);
    pixmap.fill(color);
    return QIcon(pixmap);
}
} // namespace

void FlatDxfDialog::setDimensionDecimals(int decimals) {
    if (dimensionDecimals_ == decimals)
        return;
    dimensionDecimals_ = decimals;
    preview_->setDimensionDecimals(decimals);
    refreshSize();
}
void FlatDxfDialog::refreshSize() {
    const auto dimensions = preview_->drawingSize();
    size_->setText(!dimensions.isEmpty()
                       ? QStringLiteral("%1 × %2 мм")
                             .arg(measurementText(dimensions.width(), dimensionDecimals_),
                                  measurementText(dimensions.height(), dimensionDecimals_))
                       : QString{});
}
void FlatDxfDialog::keyPressEvent(QKeyEvent *event) {
    const auto key = event->key();
    // An editor can commit its value and still pass Enter to the dialog.
    if (key == Qt::Key_Escape || key == Qt::Key_Return || key == Qt::Key_Enter) {
        event->accept();
        return;
    }
    QDialog::keyPressEvent(event);
}

FlatDxfDialog::FlatDxfDialog(ImportController &controller,
                             std::shared_ptr<const application::FlatPatternBuilder> builder,
                             const QString &modelPath, QWidget *parent)
    : QDialog(parent), dimensionDecimals_(dimensionDecimalPlaces()) {
    setObjectName(QStringLiteral("flatDxfDialog"));
    const auto &session = controller.session();
    const auto document = session.document();
    const bool planar = document && isPlanarCutCandidate(document->metadata().bendAnalysis);
    const auto &savedExport = controller.dxfExport();
    setWindowTitle(QStringLiteral("Развёртка / DXF"));
    setSizeGripEnabled(true);
    const auto *display = parent ? parent->screen() : screen();
    const auto available = display ? display->availableGeometry().size() : QSize(1080, 750);
    resize(std::min(1080, available.width() - 48), std::min(750, available.height() - 64));
    auto *root = new QVBoxLayout(this);
    auto *content = new QHBoxLayout;
    root->addLayout(content, 1);
    auto *canvas = new QVBoxLayout;
    content->addLayout(canvas, 1);
    auto *tools = new QHBoxLayout;
    canvas->addLayout(tools);
    auto *fit = new QPushButton(previewIcons::fit(), QString{}, this);
    auto *measure = new QPushButton(previewIcons::ruler(), QString{}, this);
    fit->setObjectName(QStringLiteral("flatDxfFit"));
    fit->setAccessibleName(QStringLiteral("Вписать развёртку"));
    fit->setToolTip(QStringLiteral("Вписать развёртку целиком"));
    measure->setObjectName(QStringLiteral("flatDxfMeasure"));
    measure->setAccessibleName(QStringLiteral("Измерить"));
    measure->setCheckable(true);
    measure->setToolTip(QStringLiteral("Измерить"));
    for (auto *button : {fit, measure}) {
        button->setAutoDefault(false);
        button->setIconSize(QSize(24, 24));
        button->setFixedSize(34, 34);
    }
    tools->addWidget(fit);
    tools->addWidget(measure);
    tools->addStretch();
    auto *preview = preview_ = new FlatDxfPreview(this);
    preview->setDimensionDecimals(dimensionDecimals_);
    canvas->addWidget(preview, 1);
    auto *measurement = new QLabel(this);
    measurement->setObjectName(QStringLiteral("flatDxfMeasurement"));
    measurement->setWordWrap(true);
    measurement->setMinimumHeight(measurement->fontMetrics().height() + 4);
    canvas->addWidget(measurement);
    auto *measurementHint =
        new QLabel(QStringLiteral("Ctrl или Alt + клик — свободная точка · "
                                  "Shift + клик — точка на контуре или квадрант · Esc — сбросить"),
                   this);
    measurementHint->setObjectName(QStringLiteral("flatDxfMeasurementHint"));
    measurementHint->setTextFormat(Qt::PlainText);
    measurementHint->setWordWrap(true);
    measurementHint->setForegroundRole(QPalette::WindowText);
    auto hintPolicy = measurementHint->sizePolicy();
    hintPolicy.setRetainSizeWhenHidden(true);
    measurementHint->setSizePolicy(hintPolicy);
    measurementHint->hide();
    canvas->addWidget(measurementHint);
    connect(fit, &QPushButton::clicked, preview, &FlatDxfPreview::fitDrawing);
    connect(measure, &QPushButton::toggled, preview, &FlatDxfPreview::setMeasuring);
    connect(measure, &QPushButton::toggled, measurementHint, &QLabel::setVisible);
    connect(preview, &FlatDxfPreview::measurementChanged, measurement, &QLabel::setText);

    auto *sidebar = new QWidget(this);
    sidebar->setFixedWidth(252);
    content->addWidget(sidebar);
    auto *layout = new QFormLayout(sidebar);
    auto *status = new QLabel(this);
    status->setObjectName(QStringLiteral("flatDxfStatus"));
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    layout->addRow(status);
    auto *openFolder = new QPushButton(QStringLiteral("Открыть папку"), this);
    openFolder->setObjectName(QStringLiteral("flatDxfOpenFolder"));
    openFolder->hide();
    auto *size = size_ = new QLabel(this);
    size->setWordWrap(true);
    layout->addRow(size);
    auto *nominalCircleHoles =
        new QCheckBox(QStringLiteral("Круглые отверстия на заготовке"), sidebar);
    nominalCircleHoles->setObjectName(QStringLiteral("flatDxfNominalCircleHoles"));
    nominalCircleHoles->setToolTip(QStringLiteral(
        "Для отверстий, проходящих через гиб. Диаметры и центры взяты с плоских полок STEP."));
    nominalCircleHoles->hide();
    layout->addRow(nominalCircleHoles);
    auto *nominalCircleHint = new QLabel(sidebar);
    nominalCircleHint->setWordWrap(true);
    nominalCircleHint->hide();
    layout->addRow(nominalCircleHint);

    const auto settings = preferences();
    auto *bendMode = new QComboBox(this);
    bendMode->setObjectName(QStringLiteral("flatDxfBendMode"));
    bendMode->addItem(QStringLiteral("Без разметки"), int(BendMarking::Off));
    bendMode->addItem(QStringLiteral("Сплошные линии"), int(BendMarking::Full));
    bendMode->addItem(QStringLiteral("Короткие метки"), int(BendMarking::Marks));
    bendMode->addItem(QStringLiteral("Метки-вырезы"), int(BendMarking::Notches));
    const auto previousMarkCount = savedExport ? savedExport->bendMarkCount : 0;
    const auto *previousNotchDiameter = savedExport && savedExport->bendNotchDiameterMm
                                            ? &*savedExport->bendNotchDiameterMm
                                            : nullptr;
    auto defaultMode = BendMarking::Full;
    if (planar)
        defaultMode = BendMarking::Off;
    else if (previousNotchDiameter)
        defaultMode = BendMarking::Notches;
    else if (savedExport && !savedExport->includeBends)
        defaultMode = BendMarking::Off;
    else if (previousMarkCount >= 2)
        defaultMode = BendMarking::Marks;
    bendMode->setCurrentIndex(bendMode->findData(int(defaultMode)));
    bendMode->setEnabled(!planar);
    auto *bendModeLabel = new QLabel(QStringLiteral("Разметка гибов"), sidebar);
    bendModeLabel->setBuddy(bendMode);
    layout->addRow(bendModeLabel);
    layout->addRow(bendMode);
    const auto parameterRow = layout->rowCount();
    auto *markCount = new QSpinBox(this);
    markCount->setObjectName(QStringLiteral("flatDxfBendMarkCount"));
    markCount->setKeyboardTracking(false);
    const auto initialMarkCount = previousMarkCount >= 2
                                      ? previousMarkCount
                                      : std::max(2, settings->value(markCountKey, 2).toInt());
    markCount->setRange(2, initialMarkCount);
    markCount->setValue(initialMarkCount);
    markCount->setToolTip(QStringLiteral("До указанного числа меток на гиб. "
                                         "Длина метки — 15 мм. Зазор до реза — не менее 1 мм, "
                                         "между метками — не менее 5 мм."));
    auto *markCountLabel = new QLabel(QStringLiteral("Меток на гиб"), sidebar);
    markCountLabel->setBuddy(markCount);
    markCountLabel->hide();
    markCount->hide();
    auto *notchDiameter = new QDoubleSpinBox(this);
    notchDiameter->setObjectName(QStringLiteral("flatDxfBendNotchDiameter"));
    notchDiameter->setKeyboardTracking(false);
    notchDiameter->setDecimals(2);
    notchDiameter->setRange(.01, 1.e8);
    notchDiameter->setSingleStep(.1);
    notchDiameter->setSuffix(QStringLiteral(" мм"));
    const auto initialDiameter =
        previousNotchDiameter
            ? *previousNotchDiameter
            : settings->value(notchDiameterKey, defaultNotchDiameterMm).toDouble();
    notchDiameter->setValue(std::isfinite(initialDiameter) &&
                                    initialDiameter >= notchDiameter->minimum() &&
                                    initialDiameter <= notchDiameter->maximum()
                                ? initialDiameter
                                : defaultNotchDiameterMm);
    notchDiameter->setToolTip(QStringLiteral("Диаметр основной дуги. Переходы к кромке R0,2 мм."));
    auto *notchDiameterLabel = new QLabel(QStringLiteral("Диаметр ⌀"), sidebar);
    notchDiameterLabel->setBuddy(notchDiameter);
    notchDiameterLabel->hide();
    notchDiameter->hide();
    const auto defaultLayer = FlatDxfOptions{}.bendLayer;
    auto savedLayer = settings->value(layerKey).toString();
    if (!settings->contains(layerKey)) {
        savedLayer = settings->value(legacyLayerKey).toString();
        if (savedLayer == QStringLiteral("BENDING"))
            savedLayer = defaultLayer;
    }
    if (savedExport)
        savedLayer = QString::fromStdString(savedExport->bendLayer);
    auto *layer = new QLineEdit(validBendLayer(savedLayer) ? savedLayer : defaultLayer, this);
    layer->setObjectName(QStringLiteral("flatDxfBendLayer"));
    layer->setMaxLength(63);
    layer->setToolTip(QStringLiteral("Латинские буквы, цифры, дефис и подчёркивание"));
    layout->addRow(QStringLiteral("Слой"), layer);
    auto *color = new QToolButton(this);
    color->setObjectName(QStringLiteral("flatDxfColor"));
    color->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    color->setPopupMode(QToolButton::InstantPopup);
    auto *palette = new QMenu(color);
    color->setMenu(palette);
    auto *paletteAction = new QWidgetAction(palette);
    auto *swatches = new QWidget(palette);
    auto *grid = new QGridLayout(swatches);
    grid->setContentsMargins(6, 6, 6, 6);
    grid->setSpacing(4);
    auto *colors = new QButtonGroup(palette);
    for (int i = 0; i < static_cast<int>(bendColors.size()); ++i) {
        const auto &entry = bendColors[static_cast<std::size_t>(i)];
        const auto name = QString::fromUtf8(entry.name);
        auto *button = new QToolButton(swatches);
        button->setObjectName(QStringLiteral("flatDxfColor%1").arg(entry.aci));
        button->setAccessibleName(name);
        button->setToolTip(QStringLiteral("%1 (ACI %2)").arg(name).arg(entry.aci));
        button->setIcon(swatch(QColor::fromRgb(entry.rgb)));
        button->setIconSize(QSize(24, 18));
        button->setFixedSize(38, 32);
        button->setCheckable(true);
        button->setFocusPolicy(Qt::StrongFocus);
        colors->addButton(button, entry.aci);
        grid->addWidget(button, i / 6, i % 6);
    }
    paletteAction->setDefaultWidget(swatches);
    palette->addAction(paletteAction);
    const auto updateColor = [color](int index) {
        const auto &entry = bendColor(index);
        const auto name = QString::fromUtf8(entry.name);
        color->setText(name);
        color->setIcon(swatch(QColor::fromRgb(entry.rgb)));
        color->setAccessibleName(QStringLiteral("Цвет линий гиба — %1").arg(name));
    };
    const int initialColor =
        bendColor(savedExport ? savedExport->bendColor : settings->value(colorKey, 1).toInt()).aci;
    colors->button(initialColor)->setChecked(true);
    updateColor(initialColor);
    connect(palette, &QMenu::aboutToShow, this, [palette, colors] {
        QTimer::singleShot(0, palette, [palette, colors] {
            if (palette->isVisible())
                colors->checkedButton()->setFocus(Qt::PopupFocusReason);
        });
    });
    connect(colors, &QButtonGroup::idClicked, this, [palette, updateColor](int index) {
        updateColor(index);
        palette->close();
    });
    layout->addRow(QStringLiteral("Цвет"), color);

    auto *buttons = new QHBoxLayout;
    auto *save = new QPushButton(QStringLiteral("Сохранить DXF…"), this);
    save->setObjectName(QStringLiteral("flatDxfSave"));
    save->setDefault(true);
    auto *close = new QPushButton(QStringLiteral("Закрыть"), this);
    close->setObjectName(QStringLiteral("flatDxfClose"));
    buttons->addStretch();
    buttons->addWidget(save);
    buttons->addWidget(openFolder);
    buttons->addSpacing(8);
    buttons->addWidget(close);
    root->addLayout(buttons);
    connect(close, &QPushButton::clicked, this, &QDialog::reject);

    const auto revision = session.revision();
    const auto request = [&controller] {
        const auto &active = controller.session();
        return application::FlatPatternRequest{active.unfoldSettings(), active.manualThicknessMm()};
    };
    const auto inputsCurrent = [&controller, revision, planar] {
        const auto &active = controller.session();
        return active.revision() == revision && !active.activeRequest() &&
               (planar || active.hasPartInputs());
    };
    const auto current = [inputsCurrent, &controller] {
        return inputsCurrent() ? controller.dxfFlatPattern() : nullptr;
    };
    const auto saveDialogName = QStringLiteral("flatDxfFileDialog");
    const auto marking = [bendMode] {
        return static_cast<BendMarking>(bendMode->currentData().toInt());
    };
    const auto options = [=] {
        const auto mode = marking();
        return FlatDxfOptions{mode == BendMarking::Full || mode == BendMarking::Marks,
                              layer->text().trimmed(),
                              colors->checkedId(),
                              mode == BendMarking::Marks ? markCount->value() : 0,
                              mode == BendMarking::Notches ? std::optional{notchDiameter->value()}
                                                           : std::nullopt,
                              nominalCircleHoles->isChecked()};
    };
    const auto setParameter = [=](BendMarking mode) {
        QWidget *wanted = mode == BendMarking::Marks     ? static_cast<QWidget *>(markCount)
                          : mode == BendMarking::Notches ? notchDiameter
                                                         : nullptr;
        const auto *item = layout->itemAt(parameterRow, QFormLayout::FieldRole);
        auto *currentField = item ? item->widget() : nullptr;
        if (currentField == wanted)
            return;
        // Recreate the layout row because unhiding it can retain zero height.
        if (currentField == markCount || currentField == notchDiameter) {
            const QSignalBlocker blocker(currentField);
            layout->labelForField(currentField)->hide();
            currentField->hide();
            const auto row = layout->takeRow(currentField);
            delete row.labelItem;
            delete row.fieldItem;
        }
        if (wanted) {
            auto *label = wanted == markCount ? markCountLabel : notchDiameterLabel;
            layout->insertRow(parameterRow, label, wanted);
            label->show();
            wanted->show();
        }
    };
    const auto setExportStatus = [status](QString message, const DxfBendMarkLayout *marks) {
        if (marks && marks->maximumCount >= 2 && !marks->unmarkedBends.empty()) {
            QStringList names;
            for (const auto index : marks->unmarkedBends) {
                if (index >= application::maximumFlatBendSegments) {
                    names.push_back(QStringLiteral("гибы без номера"));
                    break;
                }
                names.push_back(QStringLiteral("B%1").arg(index + 1, 2, 10, QLatin1Char('0')));
            }
            message += QStringLiteral("\nБез меток — %1").arg(names.join(QStringLiteral(", ")));
        }
        status->setText(message);
    };
    const auto refresh = [=, &controller, this] {
        const auto flat = current();
        const auto profile = flat ? flat->info().cutProfile : nullptr;
        const auto candidateCount =
            profile ? std::count_if(profile->nominalCircles.begin(), profile->nominalCircles.end(),
                                    [&](const auto &circle) {
                                        return circle.loopIndex < profile->loops.size() &&
                                               profile->loops[circle.loopIndex].radiusMm == 0;
                                    })
                    : 0;
        nominalCircleHoles->setVisible(candidateCount != 0);
        if (!candidateCount) {
            const QSignalBlocker blocker(nominalCircleHoles);
            nominalCircleHoles->setChecked(false);
        }
        const bool roundHoles = nominalCircleHoles->isChecked();
        preview->setPattern(profile ? flat : nullptr, roundHoles);
        const bool validHoles = !roundHoles || preview->usesNominalCircleHoles();
        nominalCircleHint->setVisible(roundHoles && validHoles);
        if (roundHoles && validHoles)
            nominalCircleHint->setText(QStringLiteral("Круглых контуров на гибах — %1.\n"
                                                      "Форма после гибки может отличаться.")
                                           .arg(candidateCount));
        const auto mode = marking();
        const bool useMarks = mode == BendMarking::Marks;
        const bool useNotches = mode == BendMarking::Notches;
        const auto *marks = useMarks && profile ? &preview->bendMarkLayout() : nullptr;
        const bool validMarks = !useMarks || (marks && marks->maximumCount >= 2);
        setParameter(mode);
        markCount->setEnabled(useMarks && validMarks);
        if (marks) {
            const QSignalBlocker blocker(markCount);
            markCount->setMaximum(std::max(2, marks->maximumCount));
        }
        const auto selected = options();
        const auto *notches = preview->setBendNotches(selected.bendNotchDiameterMm);
        const bool validNotches = !useNotches || (notches && notches->exterior);
        notchDiameter->setEnabled(useNotches && profile);
        const auto &saved = controller.dxfExport();
        const bool useBends = selected.includeBends;
        const bool validLayer = !useBends || validBendLayer(selected.bendLayer);
        const bool editingRadius = controller.isBendRadiusEditing();
        const bool canSave =
            !editingRadius && profile && validHoles && validLayer && validMarks && validNotches;
        const bool matchesMarking =
            saved && saved->includeBends == useBends &&
            saved->bendNotchDiameterMm == selected.bendNotchDiameterMm &&
            (!useBends || (saved->bendLayer == selected.bendLayer.toStdString() &&
                           saved->bendColor == selected.bendColor &&
                           saved->bendMarkCount == selected.bendMarkCount));
        const bool matchesHoles = saved && saved->nominalCircleHoles == roundHoles;
        const bool showExport = canSave && matchesMarking && matchesHoles;
        const bool showLastExport = candidateCount && matchesMarking && !matchesHoles;
        openFolder->setVisible(showExport || showLastExport);
        if (showExport || showLastExport) {
            openFolder->setText(showLastExport ? QStringLiteral("Папка последнего DXF")
                                               : QStringLiteral("Открыть папку"));
            auto path = QDir::toNativeSeparators(QFileInfo(saved->path).filePath());
            if (showLastExport)
                path.prepend(saved->nominalCircleHoles ? QStringLiteral("Круглые отверстия\n")
                                                       : QStringLiteral("Расчётный контур\n"));
            openFolder->setToolTip(path);
        }
        preview->setBends(useBends && validMarks,
                          QColor::fromRgb(bendColor(selected.bendColor).rgb),
                          selected.bendMarkCount);
        fit->setEnabled(bool(profile));
        measure->setEnabled(bool(profile));
        if (!profile)
            measure->setChecked(false);
        refreshSize();
        save->setEnabled(canSave);
        layer->setEnabled(useBends);
        color->setEnabled(useBends);
        if (editingRadius)
            status->setText(QStringLiteral("Примените или отмените правку радиуса для экспорта."));
        else if (!inputsCurrent())
            status->setText(controller.session().activeRequest()
                                ? QStringLiteral("Загружаем деталь…")
                                : QStringLiteral("Задайте материал и толщину."));
        else if (!profile && controller.isPreparingFlatPattern())
            status->setText(planar ? QStringLiteral("Проверяем плоский контур…")
                                   : QStringLiteral("Готовим развёртку…"));
        else if (!flat)
            status->setText(planar ? QStringLiteral("Плоский контур резки недоступен.")
                                   : QStringLiteral("Развёртка недоступна для этой детали."));
        else if (!profile)
            status->setText(QStringLiteral("Не удалось подтвердить контуры сквозной резки."));
        else if (!validHoles)
            status->setText(QStringLiteral("Вариант с круглыми отверстиями недоступен."));
        else if (!validLayer)
            status->setText(QStringLiteral("Укажите допустимое имя слоя гибов."));
        else if (!validMarks) {
            const auto problem = marks && !marks->unmarkedBends.empty()
                                     ? QStringLiteral("Две метки не помещаются ни на одном гибе.")
                                     : QStringLiteral("Не удалось подтвердить короткие метки.");
            status->setText(problem +
                            QStringLiteral("\nВыберите сплошные линии или экспорт без разметки."));
        } else if (!validNotches) {
            const auto limited = notches ? notches->limitingBend : std::nullopt;
            const auto problem = limited && *limited < application::maximumFlatBendSegments
                                     ? QStringLiteral("Нельзя разместить вырезы для гиба B%1.")
                                           .arg(*limited + 1, 2, 10, QLatin1Char('0'))
                                     : QStringLiteral("Не удалось подтвердить вырезы на контуре.");
            using Failure = DxfBendNotchLayout::Failure;
            auto hint = QStringLiteral("\nВыберите другой режим.");
            if (notches && notches->failure == Failure::Clearance &&
                notchDiameter->value() > notchDiameter->minimum() &&
                preview->canFitBendNotches(notchDiameter->minimum()))
                hint = QStringLiteral("\nУменьшите диаметр или выберите другой режим.");
            else if (notches && notches->failure == Failure::Crossing)
                hint = QStringLiteral("\nПроверьте, что концы оси пересекают прямые кромки, "
                                      "или выберите другой режим.");
            status->setText(problem + hint);
        } else {
            QString message;
            if (showExport) {
                const QFileInfo file(saved->path);
                message = file.isAbsolute() && file.isFile()
                              ? QStringLiteral("DXF сохранён.")
                              : QStringLiteral("Сохранённый DXF не найден.");
            } else {
                message = QStringLiteral("Контуры резки в слое 0 · 1:1, мм");
                if (planar)
                    message.prepend(QStringLiteral("Деталь без гибов\n"));
                if (marks)
                    message += QStringLiteral("\nМетки по 15 мм · до %1 на гиб")
                                   .arg(selected.bendMarkCount);
                if (useNotches)
                    message += QStringLiteral("\nМетки-вырезы входят в контур резки");
                if (profile->midThickness && !roundHoles)
                    message += QStringLiteral("\nРасчётный контур по середине толщины");
                if (profile->blindOpenings)
                    message += QStringLiteral("\nГлухих вырезов исключено: %1")
                                   .arg(profile->blindOpenings);
            }
            setExportStatus(std::move(message), marks);
        }
    };
    connect(openFolder, &QPushButton::clicked, this, [=, this, &controller] {
        const auto &saved = controller.dxfExport();
        if (!saved)
            return;
        const auto *marks = marking() == BendMarking::Marks ? &preview->bendMarkLayout() : nullptr;
        const QFileInfo file(saved->path);
        if (!file.isAbsolute() || !file.isFile()) {
            const auto message = QStringLiteral("Сохранённый DXF не найден.");
            setExportStatus(message, marks);
            auto *warning = new QMessageBox(QMessageBox::Warning, windowTitle(), message,
                                            QMessageBox::Ok, this);
            warning->setObjectName(QStringLiteral("flatDxfMissingFile"));
            warning->setAttribute(Qt::WA_DeleteOnClose);
            warning->button(QMessageBox::Ok)->setText(QStringLiteral("ОК"));
            warning->open();
        } else if (!QDesktopServices::openUrl(QUrl::fromLocalFile(file.absolutePath()))) {
            setExportStatus(QStringLiteral("Не удалось открыть папку сохранения."), marks);
        } else {
            refresh();
        }
    });
    auto *rebuildTimer = new QTimer(this);
    rebuildTimer->setSingleShot(true);
    connect(rebuildTimer, &QTimer::timeout, this, [=, this, &controller] {
        if (!isVisible() || !rebuildPending_ || !inputsCurrent() ||
            !controller.canPrepareFlatPattern())
            return;
        rebuildPending_ = false;
        if (!controller.flatPattern() && !controller.isPreparingFlatPattern())
            controller.prepareFlatPattern(builder);
    });
    connect(&controller, &ImportController::stateChanged, this,
            [=, this, &controller, lastRequest = request()]() mutable {
                if (!isVisible())
                    return;
                const auto flat = current();
                if (!flat)
                    closeExportFileDialogs(this, saveDialogName);
                if (controller.session().revision() != revision) {
                    reject();
                    return;
                }
                const auto nextRequest = request();
                const bool needsRebuild =
                    lastRequest != nextRequest || controller.session().activeRequest();
                if (needsRebuild)
                    rebuildPending_ = true;
                lastRequest = nextRequest;
                refresh();
                // A close or a successful import can still change the document in this turn.
                if (rebuildPending_ && inputsCurrent() && controller.canPrepareFlatPattern() &&
                    !rebuildTimer->isActive())
                    rebuildTimer->start(0);
            });
    connect(bendMode, &QComboBox::currentIndexChanged, this, refresh);
    connect(nominalCircleHoles, &QCheckBox::toggled, this, refresh);
    connect(markCount, &QSpinBox::valueChanged, this, refresh);
    connect(notchDiameter, &QDoubleSpinBox::valueChanged, this, refresh);
    connect(layer, &QLineEdit::textChanged, this, refresh);
    connect(colors, &QButtonGroup::idClicked, this, refresh);
    connect(save, &QPushButton::clicked, this, [=, this, &controller] {
        const auto flat = current();
        if (!flat || !flat->info().cutProfile || controller.isBendRadiusEditing())
            return;
        const auto selected = options();
        chooseExportFile(
            this, saveDialogName, QStringLiteral("Сохранить развёртку для резки"),
            suggestedFlatDxfPath(modelPath), QStringLiteral("DXF (*.dxf)"), QStringLiteral("dxf"),
            [=, this, &controller](const QString &path) {
                if (!isVisible())
                    return;
                if (flat != current() || controller.isBendRadiusEditing()) {
                    status->setText(QStringLiteral("Развёртка изменилась. Повторите сохранение."));
                    return;
                }
                if (selected != options()) {
                    status->setText(QStringLiteral("Настройки изменились. Повторите сохранение."));
                    return;
                }
                const auto error = writeFlatDxf(path, flat->info(), selected);
                if (!error.isEmpty()) {
                    status->setText(error);
                    return;
                }
                rememberFlatDxfDirectory(path);
                if (selected.includeBends || selected.bendNotchDiameterMm) {
                    auto saved = preferences();
                    if (selected.includeBends) {
                        saved->setValue(layerKey, selected.bendLayer);
                        saved->setValue(colorKey, selected.bendColor);
                        if (selected.bendMarkCount)
                            saved->setValue(markCountKey, selected.bendMarkCount);
                    }
                    if (selected.bendNotchDiameterMm)
                        saved->setValue(notchDiameterKey, *selected.bendNotchDiameterMm);
                    saved->sync();
                }
                controller.recordDxfExport(
                    {QFileInfo(path).filesystemAbsoluteFilePath(), selected.includeBends,
                     selected.bendLayer.toStdString(), selected.bendColor, selected.bendMarkCount,
                     selected.bendNotchDiameterMm, selected.nominalCircleHoles});
                refresh();
            });
    });
    refresh();
}
} // namespace bending::ui
