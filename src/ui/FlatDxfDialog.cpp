#include "FlatDxfDialog.h"
#include "ExportFileDialog.h"
#include "FlatDxfExport.h"
#include "FlatDxfPreview.h"
#include "MeasurementText.h"
#include "PartQuantityInput.h"
#include "PreviewIcons.h"
#include "bending/ui/ImportController.h"
#include "bending/ui/Preferences.h"

#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QCryptographicHash>
#include <QDesktopServices>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileInfo>
#include <QFileSystemWatcher>
#include <QFormLayout>
#include <QFutureWatcher>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QIcon>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPromise>
#include <QPushButton>
#include <QScreen>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStringList>
#include <QThreadPool>
#include <QTimer>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>
#include <QWidgetAction>
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <functional>
#include <utility>

namespace bending::ui {
namespace {
constexpr auto layerKey = "flatDxf/bendLayerName";
constexpr auto legacyLayerKey = "flatDxf/bendLayer";
constexpr auto colorKey = "flatDxf/bendColor";
constexpr auto bendModeKey = "flatDxf/bendMode";
constexpr auto groupByThicknessKey = "flatDxf/groupByThickness";
constexpr auto markCountKey = "flatDxf/bendMarkCount";
constexpr auto notchDiameterKey = "flatDxf/bendNotchDiameterMm";
constexpr double defaultNotchDiameterMm = 2.;

enum class BendMarking { Off = 0, Full = 1, Marks = 2, Notches = 3 };
enum class SavedDxfState { Unverified, Checking, Matches, Missing, Changed };

BendMarking exportedBendMarking(const application::DxfExportReference &reference) {
    if (reference.bendNotchDiameterMm)
        return BendMarking::Notches;
    if (!reference.includeBends)
        return BendMarking::Off;
    return reference.bendMarkCount >= 2 ? BendMarking::Marks : BendMarking::Full;
}

int dxfOrientationKey(int turns, bool mirrorX, bool mirrorY) {
    // A Y reflection equals a half-turn followed by an X reflection.
    return (turns + (mirrorY ? 2 : 0)) % 4 + (mirrorX != mirrorY ? 4 : 0);
}

SavedDxfState readSavedDxf(const QString &path, const QByteArray &expected,
                           const QPromise<SavedDxfState> &job) {
    if (!QFileInfo(path).isFile())
        return SavedDxfState::Missing;
    QFile file(path);
    if (expected.isEmpty() || !file.open(QIODevice::ReadOnly))
        return SavedDxfState::Unverified;
    QCryptographicHash hash(QCryptographicHash::Sha256);
    QByteArray chunk(128 * 1024, Qt::Uninitialized);
    while (!job.isCanceled()) {
        const auto count = file.read(chunk.data(), chunk.size());
        if (count < 0)
            return SavedDxfState::Unverified;
        if (count == 0)
            return hash.result().toHex() == expected ? SavedDxfState::Matches
                                                     : SavedDxfState::Changed;
        hash.addData(QByteArrayView(chunk.constData(), count));
    }
    return SavedDxfState::Unverified;
}

QString savedDxfStatus(SavedDxfState state) {
    switch (state) {
    case SavedDxfState::Checking:
        return QStringLiteral("Проверяем сохранённый DXF…");
    case SavedDxfState::Matches:
        return QStringLiteral("DXF сохранён.");
    case SavedDxfState::Missing:
        return QStringLiteral("Сохранённый DXF не найден.");
    case SavedDxfState::Changed:
        return QStringLiteral("Сохранённый DXF изменился.");
    case SavedDxfState::Unverified:
        return QStringLiteral("Содержимое сохранённого DXF не подтверждено.");
    }
    return {};
}

class SavedDxfCheck final : public QObject {
  public:
    explicit SavedDxfCheck(QObject *parent) : QObject(parent) {
        const auto invalidated = [this] {
            request();
            onChanged();
        };
        connect(&watcher_, &QFileSystemWatcher::fileChanged, this, invalidated);
        connect(&watcher_, &QFileSystemWatcher::directoryChanged, this, invalidated);
        connect(&check_, &QFutureWatcher<SavedDxfState>::finished, this, [this] {
            active_ = false;
            if (std::exchange(retry_, false))
                start();
            else
                state_ = check_.future().result();
            onChanged();
        });
    }

    ~SavedDxfCheck() override {
        check_.cancel();
    }

    void setReference(const application::DxfExportReference *reference, bool rewritten = false) {
        const auto path = reference ? QFileInfo(reference->path).filePath() : QString{};
        const auto digest = reference ? QByteArray::fromStdString(reference->sha256) : QByteArray{};
        if (!rewritten && path_ == path && digest_ == digest)
            return;
        if (path_ != path) {
            const auto paths = watcher_.files() + watcher_.directories();
            if (!paths.isEmpty())
                watcher_.removePaths(paths);
        }
        path_ = path;
        digest_ = digest;
        request();
    }

    [[nodiscard]] SavedDxfState state() const {
        return state_;
    }
    std::function<void()> onChanged = [] {};

  private:
    void request() {
        state_ = path_.isEmpty() ? SavedDxfState::Unverified : SavedDxfState::Checking;
        if (active_) {
            retry_ = true;
            check_.cancel();
        } else
            start();
    }

    void start() {
        if (path_.isEmpty())
            return;
        const auto folders = watcher_.directories();
        if (watcher_.files().contains(path_) || watcher_.addPath(path_)) {
            if (!folders.isEmpty())
                watcher_.removePaths(folders);
        } else {
            const auto folder = QFileInfo(path_).absolutePath();
            if (!folders.contains(folder))
                watcher_.addPath(folder);
        }

        auto job = std::make_shared<QPromise<SavedDxfState>>();
        job->start();
        active_ = true;
        check_.setFuture(job->future());
        QThreadPool::globalInstance()->start([job, path = path_, expected = digest_] {
            if (!job->isCanceled())
                job->addResult(readSavedDxf(path, expected, *job));
            job->finish();
        });
    }

    QFileSystemWatcher watcher_;
    QFutureWatcher<SavedDxfState> check_;
    QString path_;
    QByteArray digest_;
    SavedDxfState state_ = SavedDxfState::Unverified;
    bool active_ = false;
    bool retry_ = false;
};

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
    auto *rotate = new QPushButton(previewIcons::rotate90(true), QString{}, this);
    rotate->setObjectName(QStringLiteral("flatDxfRotate"));
    rotate->setAccessibleName(QStringLiteral("Повернуть на 90° по часовой стрелке"));
    const auto updateRotateHint = [this, rotate] {
        rotate->setToolTip(QStringLiteral("%1\nТекущий угол — %2°")
                               .arg(rotate->accessibleName())
                               .arg(clockwiseQuarterTurns_ * 90));
    };
    updateRotateHint();
    auto *mirrorX = new QPushButton(previewIcons::mirror(false), QString{}, this);
    auto *mirrorY = new QPushButton(previewIcons::mirror(true), QString{}, this);
    mirrorX->setObjectName(QStringLiteral("flatDxfMirrorX"));
    mirrorY->setObjectName(QStringLiteral("flatDxfMirrorY"));
    mirrorX->setToolTip(QStringLiteral("Отразить сверху вниз относительно оси X"));
    mirrorY->setToolTip(QStringLiteral("Отразить слева направо относительно оси Y"));
    for (auto *button : {mirrorX, mirrorY}) {
        button->setCheckable(true);
        button->setAccessibleName(button->toolTip());
        button->setStyleSheet(QStringLiteral(
            "QPushButton:checked{background:#E5F3F3;border:1px solid #087F83;border-radius:4px;}"
            "QPushButton:checked:focus{border:2px solid #087F83;}"));
    }
    for (auto *button : {fit, measure, rotate, mirrorX, mirrorY}) {
        button->setAutoDefault(false);
        button->setIconSize(QSize(24, 24));
        button->setFixedSize(34, 34);
    }
    tools->addWidget(fit);
    tools->addWidget(measure);
    tools->addSpacing(6);
    tools->addWidget(rotate);
    tools->addWidget(mirrorX);
    tools->addWidget(mirrorY);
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
    PartQuantityInput *quantityInput = nullptr;
    if (planar) {
        quantityInput = new PartQuantityInput(sidebar, QStringLiteral("flatDxfQuantity"),
                                              session.partQuantity());
        layout->addRow(QStringLiteral("Количество, шт."), quantityInput);
    }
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
    bool validRememberedMode = false;
    const int rememberedMode = settings->value(bendModeKey).toInt(&validRememberedMode);
    const int rememberedIndex =
        !planar && validRememberedMode ? bendMode->findData(rememberedMode) : -1;
    const auto fallbackMode = savedExport ? exportedBendMarking(*savedExport) : BendMarking::Full;
    bendMode->setCurrentIndex(
        rememberedIndex >= 0 ? rememberedIndex
                             : bendMode->findData(int(planar ? BendMarking::Off : fallbackMode)));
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
    auto *groupByThickness = new QCheckBox(QStringLiteral("Папки по толщине и марке"), this);
    groupByThickness->setObjectName(QStringLiteral("flatDxfGroupByThickness"));
    groupByThickness->setToolTip(QStringLiteral("DXF сохраняется в подпапку выбранной папки.\n"
                                                "Для листа 2 мм с маркой Ст-3 — «2 мм (Ст-3)».\n"
                                                "Без марки — «2 мм»."));
    groupByThickness->setChecked(settings->value(groupByThicknessKey, false).toBool());
    connect(groupByThickness, &QCheckBox::toggled, this, [](bool enabled) {
        auto groupingSettings = preferences();
        groupingSettings->setValue(groupByThicknessKey, enabled);
        groupingSettings->sync();
    });
    auto *save = new QPushButton(QStringLiteral("Сохранить DXF…"), this);
    save->setObjectName(QStringLiteral("flatDxfSave"));
    save->setDefault(true);
    auto *close = new QPushButton(QStringLiteral("Закрыть"), this);
    close->setObjectName(QStringLiteral("flatDxfClose"));
    buttons->addStretch();
    buttons->addWidget(groupByThickness);
    buttons->addWidget(save);
    buttons->addWidget(openFolder);
    buttons->addSpacing(8);
    buttons->addWidget(close);
    root->addLayout(buttons);
    connect(close, &QPushButton::clicked, this, &QDialog::reject);

    const auto revision = session.revision();
    if (quantityInput)
        connect(quantityInput, &QSpinBox::valueChanged, this,
                [quantityInput, revision, &controller](int value) {
                    if (!controller.setPartQuantity(revision, value))
                        quantityInput->showQuantity(controller.session().partQuantity());
                });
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
    const auto recognizedThickness =
        [document](const application::FlatPattern &flat) -> std::optional<double> {
        if (!document)
            return {};
        const auto &metadata = document->metadata();
        if (metadata.thickness.status == application::ThicknessStatus::Detected &&
            metadata.thickness.thicknessMm)
            return metadata.thickness.thicknessMm;
        const auto thickness = flat.info().thicknessMm;
        if (std::isfinite(thickness) && thickness > 0)
            return thickness;
        // A restored cut cache contains the contours without their thickness.
        return metadata.sheetProfile ? std::optional{metadata.sheetProfile->thicknessMm}
                                     : application::suggestThickness(metadata.thickness);
    };
    const auto saveDialogName = QStringLiteral("flatDxfFileDialog");
    connect(this, &QDialog::finished, this,
            [this, saveDialogName] { closeExportFileDialogs(this, saveDialogName); });
    const auto marking = [bendMode] {
        return static_cast<BendMarking>(bendMode->currentData().toInt());
    };
    const auto options = [=, this] {
        const auto mode = marking();
        return FlatDxfOptions{mode == BendMarking::Full || mode == BendMarking::Marks,
                              layer->text().trimmed(),
                              colors->checkedId(),
                              mode == BendMarking::Marks ? markCount->value() : 0,
                              mode == BendMarking::Notches ? std::optional{notchDiameter->value()}
                                                           : std::nullopt,
                              nominalCircleHoles->isChecked(),
                              mirrorX->isChecked(),
                              mirrorY->isChecked(),
                              clockwiseQuarterTurns_};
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
    auto *fileCheck = new SavedDxfCheck(this);
    const auto refresh = [=, &controller, this] {
        const auto flat = current();
        const auto profile = flat ? flat->info().cutProfile : nullptr;
        if (quantityInput) {
            quantityInput->showQuantity(controller.session().partQuantity());
            quantityInput->setEnabled(inputsCurrent() &&
                                      !controller.isPreparingBendRadiusVariant());
        }
        groupByThickness->setEnabled(profile &&
                                     !flatDxfSubdirectory(recognizedThickness(*flat)).isEmpty());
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
        const bool matchesOrientation =
            saved &&
            dxfOrientationKey(saved->clockwiseQuarterTurns, saved->mirrorX, saved->mirrorY) ==
                dxfOrientationKey(selected.clockwiseQuarterTurns, selected.mirrorX,
                                  selected.mirrorY);
        const bool showExport = canSave && matchesMarking && matchesHoles && matchesOrientation;
        const auto savedMode = saved ? exportedBendMarking(*saved) : mode;
        const bool historyForRememberedMode = savedMode != mode && rememberedIndex >= 0 &&
                                              bendMode->currentIndex() == rememberedIndex;
        const bool showLastExport =
            profile &&
            (historyForRememberedMode ||
             (matchesMarking && ((candidateCount && !matchesHoles) || !matchesOrientation)));
        fileCheck->setReference(saved ? &*saved : nullptr);
        const auto fileState = fileCheck->state();
        const bool verified = fileState == SavedDxfState::Matches;
        openFolder->setVisible(showExport || showLastExport);
        if (showExport || showLastExport) {
            openFolder->setText(showExport && verified ? QStringLiteral("Открыть папку")
                                                       : QStringLiteral("Папка последнего DXF"));
            auto path = QDir::toNativeSeparators(QFileInfo(saved->path).filePath());
            if (historyForRememberedMode && verified)
                path.prepend(QStringLiteral("Разметка в файле — %1\n")
                                 .arg(bendMode->itemText(bendMode->findData(int(savedMode)))));
            if (showLastExport && verified && !matchesHoles)
                path.prepend(saved->nominalCircleHoles ? QStringLiteral("Круглые отверстия\n")
                                                       : QStringLiteral("Расчётный контур\n"));
            if (showLastExport && verified && !matchesOrientation) {
                QStringList orientation;
                if (saved->clockwiseQuarterTurns)
                    orientation.push_back(
                        QStringLiteral("Поворот %1°").arg(saved->clockwiseQuarterTurns * 90));
                QStringList axes;
                if (saved->mirrorX)
                    axes.push_back(QStringLiteral("X"));
                if (saved->mirrorY)
                    axes.push_back(QStringLiteral("Y"));
                if (!axes.isEmpty())
                    orientation.push_back(
                        QStringLiteral("Отражение по %1").arg(axes.join(QStringLiteral(" и "))));
                if (orientation.isEmpty())
                    orientation.push_back(QStringLiteral("Исходная ориентация"));
                path.prepend(orientation.join(u'\n') + u'\n');
            }
            openFolder->setToolTip(path);
        }
        preview->setBends(useBends && validMarks,
                          QColor::fromRgb(bendColor(selected.bendColor).rgb),
                          selected.bendMarkCount);
        preview->setOrientation(selected.clockwiseQuarterTurns, selected.mirrorX, selected.mirrorY);
        for (auto *button : {fit, measure, rotate, mirrorX, mirrorY})
            button->setEnabled(bool(profile));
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
            if (showExport || (showLastExport && fileState == SavedDxfState::Changed)) {
                message = savedDxfStatus(fileState);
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
    fileCheck->onChanged = refresh;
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
    connect(bendMode, &QComboBox::activated, this, [bendMode, planar](int index) {
        if (planar)
            return;
        auto markingSettings = preferences();
        markingSettings->setValue(bendModeKey, bendMode->itemData(index));
        markingSettings->sync();
    });
    connect(rotate, &QPushButton::clicked, this, [=, this] {
        clockwiseQuarterTurns_ = (clockwiseQuarterTurns_ + 1) % 4;
        const QSignalBlocker blockX(mirrorX);
        const QSignalBlocker blockY(mirrorY);
        // Keep the reflection aligned with the rotated view.
        const bool reflectedX = mirrorX->isChecked();
        mirrorX->setChecked(mirrorY->isChecked());
        mirrorY->setChecked(reflectedX);
        updateRotateHint();
        refresh();
    });
    connect(mirrorX, &QPushButton::toggled, this, refresh);
    connect(mirrorY, &QPushButton::toggled, this, refresh);
    connect(nominalCircleHoles, &QCheckBox::toggled, this, refresh);
    connect(markCount, &QSpinBox::valueChanged, this, refresh);
    connect(notchDiameter, &QDoubleSpinBox::valueChanged, this, refresh);
    connect(layer, &QLineEdit::textChanged, this, refresh);
    connect(colors, &QButtonGroup::idClicked, this, refresh);
    connect(save, &QPushButton::clicked, this, [=, this, &controller] {
        if (quantityInput)
            quantityInput->interpretText();
        const auto flat = current();
        if (!document || !flat || !flat->info().cutProfile || controller.isBendRadiusEditing())
            return;
        const auto selected = options();
        const auto quantity = controller.session().partQuantity();
        const auto grade = controller.session().partMaterialGrade();
        const bool groupRequested = groupByThickness->isChecked();
        const auto thickness = recognizedThickness(*flat);
        const auto gradeText = QString::fromStdString(grade);
        const auto subdirectory =
            groupRequested ? flatDxfSubdirectory(thickness, gradeText) : QString{};
        const bool grouped = !subdirectory.isEmpty();
        chooseExportFile(
            this, saveDialogName, QStringLiteral("Сохранить развёртку для резки"),
            suggestedFlatDxfPath(modelPath, thickness, quantity, gradeText),
            QStringLiteral("DXF (*.dxf)"), QStringLiteral("dxf"),
            [=, this, &controller](const QString &path) {
                if (!isVisible())
                    return;
                if (flat != current() || controller.isBendRadiusEditing()) {
                    status->setText(QStringLiteral("Развёртка изменилась. Повторите сохранение."));
                    return;
                }
                if (quantity != controller.session().partQuantity()) {
                    status->setText(QStringLiteral("Количество изменилось. Повторите сохранение."));
                    return;
                }
                if (grade != controller.session().partMaterialGrade()) {
                    status->setText(QStringLiteral("Марка изменилась. Повторите сохранение."));
                    return;
                }
                if (selected != options() || groupRequested != groupByThickness->isChecked()) {
                    status->setText(QStringLiteral("Настройки изменились. Повторите сохранение."));
                    return;
                }
                if (grouped) {
                    const QFileInfo target(path);
                    if (target.isDir()) {
                        status->setText(QStringLiteral("Путь «%1» занят папкой.")
                                            .arg(QDir::toNativeSeparators(path)));
                        return;
                    }
                    const QFileInfo folder(target.absolutePath());
                    if (!folder.isDir()) {
                        std::error_code reason;
                        std::filesystem::create_directory(folder.filesystemFilePath(), reason);
                        if (reason && !QFileInfo(folder.filePath()).isDir()) {
                            const auto message =
                                reason == std::errc::file_exists
                                    ? QStringLiteral("На этом месте уже есть файл.")
                                    : QString::fromStdString(reason.message());
                            status->setText(
                                QStringLiteral("Не удалось создать папку «%1».\n%2")
                                    .arg(QDir::toNativeSeparators(folder.filePath()), message));
                            return;
                        }
                    }
                }
                std::string digest;
                const auto error = writeFlatDxf(path, flat->info(), selected, &digest);
                if (!error.isEmpty()) {
                    status->setText(error);
                    return;
                }
                rememberFlatDxfDirectory(path, grouped);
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
                     selected.bendNotchDiameterMm, selected.nominalCircleHoles, selected.mirrorX,
                     selected.mirrorY, selected.clockwiseQuarterTurns, std::move(digest)});
                fileCheck->setReference(&*controller.dxfExport(), true);
                refresh();
            },
            false, subdirectory);
    });
    refresh();
}
} // namespace bending::ui
