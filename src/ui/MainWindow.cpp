#include "bending/ui/MainWindow.h"
#include "BendMessagePanel.h"
#include "BendPlacementCoverage.h"
#include "BendRadiusPanel.h"
#include "DrawingDialog.h"
#include "ExportFileDialog.h"
#include "FlatDxfDialog.h"
#include "MaterialPresets.h"
#include "MeasurementText.h"
#include "PartInputDialog.h"
#include "ProcessNavigationBar.h"
#include "SheetProfileDialog.h"
#include "StepModelExport.h"
#include "StrokeSegmentsDialog.h"
#include "ToolSearchDialog.h"
#include "ToolSelectionWidget.h"
#include "ToolWorkspace.h"
#include "UpdateDialog.h"
#include "bending/core/ToolGeometry.h"
#include "bending/ui/Preferences.h"
#include "bending/update/UpdateClient.h"

#include "bending/ui/ImportController.h"
#include "bending/viewer/ViewerWidget.h"

#include "RoutePanel.h"
#include "RouteToolDialog.h"
#include "ToolSegmentColorPreferences.h"
#include <QAction>
#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDir>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QDropEvent>
#include <QEventLoop>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHelpEvent>
#include <QIcon>
#include <QInputDialog>
#include <QLabel>
#include <QListView>
#include <QListWidget>
#include <QLocale>
#include <QMenuBar>
#include <QMessageBox>
#include <QMimeData>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QPlainTextEdit>
#include <QPointer>
#include <QProgressBar>
#include <QPushButton>
#include <QScopedValueRollback>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSlider>
#include <QStackedWidget>
#include <QStandardItemModel>
#include <QStatusBar>
#include <QStyle>
#include <QStyleOptionButton>
#include <QStyledItemDelegate>
#include <QTabBar>
#include <QTabWidget>
#include <QTimer>
#include <QToolButton>
#include <QToolTip>
#include <QUrl>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <utility>

namespace bending::ui {
namespace {
using namespace application;
constexpr int strokeEditorRole = Qt::UserRole + 1;
const auto stepModelFileDialogName = QStringLiteral("stepModelFileDialog");

bool canExportStepModel(const DocumentPtr &document) {
    return document &&
           (document->metadata().sheetProfile || document->metadata().bendRadiusVariant) &&
           !document->sourceStep().empty();
}

class BendListDelegate final : public QStyledItemDelegate {
  public:
    BendListDelegate(QListView *view, std::function<void(const QModelIndex &)> editStroke)
        : QStyledItemDelegate(view), editStroke_(std::move(editStroke)) {}

    void paint(QPainter *painter, const QStyleOptionViewItem &option,
               const QModelIndex &index) const override {
        if (!index.data(strokeEditorRole).toBool()) {
            QStyledItemDelegate::paint(painter, option, index);
            return;
        }
        auto textOption = option;
        textOption.rect.adjust(0, 0, -buttonSpace, 0);
        QStyledItemDelegate::paint(painter, textOption, index);

        QStyleOptionButton button;
        button.rect = buttonRect(option.rect);
        button.state = QStyle::State_Raised | (option.state & QStyle::State_Enabled);
        const bool selected = option.state.testFlag(QStyle::State_Selected);
        painter->save();
        painter->fillRect(QRect(textOption.rect.right() + 1, option.rect.top(), buttonSpace,
                                option.rect.height()),
                          option.palette.brush(selected ? QPalette::Highlight : QPalette::Base));
        auto *style = option.widget ? option.widget->style() : QApplication::style();
        style->drawControl(QStyle::CE_PushButton, &button, painter, option.widget);
        const auto c = button.rect.center();
        const bool enabled = option.state.testFlag(QStyle::State_Enabled);
        const auto outline = option.palette.color(enabled ? QPalette::Active : QPalette::Disabled,
                                                  QPalette::ButtonText);
        painter->setRenderHint(QPainter::Antialiasing);
        painter->setPen(QPen(outline, 1.25));
        painter->setBrush(Qt::NoBrush);
        painter->drawPolygon(QPolygon{c + QPoint(-9, -7), c + QPoint(9, -7), c + QPoint(9, 7),
                                      c + QPoint(2, 7), c + QPoint(2, -2), c + QPoint(-2, -2),
                                      c + QPoint(-2, 7), c + QPoint(-9, 7)});
        painter->setPen(QPen(enabled ? QColor("#087E83") : outline, 1.5));
        painter->drawLine(c + QPoint(-7, 2), c + QPoint(-4, 2));
        painter->drawLine(c + QPoint(4, 2), c + QPoint(7, 2));
        painter->restore();
    }

    bool editorEvent(QEvent *event, QAbstractItemModel *, const QStyleOptionViewItem &option,
                     const QModelIndex &index) override {
        const auto type = event->type();
        if (type != QEvent::MouseButtonPress && type != QEvent::MouseButtonRelease &&
            type != QEvent::MouseButtonDblClick)
            return false;
        const auto *mouse = static_cast<QMouseEvent *>(event);
        if (mouse->button() != Qt::LeftButton)
            return false;
        const bool hit = option.state.testFlag(QStyle::State_Enabled) &&
                         index.data(strokeEditorRole).toBool() &&
                         buttonRect(option.rect).contains(mouse->position().toPoint());
        if (type != QEvent::MouseButtonRelease) {
            pressed_ = hit ? QPersistentModelIndex(index) : QPersistentModelIndex{};
            return hit;
        }
        const auto pressed = std::exchange(pressed_, {});
        if (!hit || pressed != index)
            return false;
        QTimer::singleShot(0, this, [this, pressed] {
            if (pressed.isValid())
                editStroke_(pressed);
        });
        return true;
    }

    bool helpEvent(QHelpEvent *event, QAbstractItemView *view, const QStyleOptionViewItem &option,
                   const QModelIndex &index) override {
        if (event->type() == QEvent::ToolTip && index.data(strokeEditorRole).toBool() &&
            buttonRect(option.rect).contains(event->pos())) {
            QToolTip::showText(event->globalPos(), QStringLiteral("Ходы гибки…"), view->viewport(),
                               buttonRect(option.rect));
            return true;
        }
        return QStyledItemDelegate::helpEvent(event, view, option, index);
    }

  private:
    static constexpr int buttonSpace = 32;
    static QRect buttonRect(const QRect &row) {
        return {row.right() - 28, row.center().y() - 11, 25, 23};
    }

    std::function<void(const QModelIndex &)> editStroke_;
    QPersistentModelIndex pressed_;
};

QString strokeLabel(const BendStroke &stroke) {
    if (stroke.size() > 3)
        return QStringLiteral("B%1 · участков %2")
            .arg(stroke.front() + 1, 2, 10, QLatin1Char('0'))
            .arg(stroke.size());
    QStringList labels;
    for (const auto index : stroke)
        labels << QStringLiteral("B%1").arg(index + 1, 2, 10, QLatin1Char('0'));
    return labels.join(QStringLiteral(" + "));
}
QIcon playbackIcon(bool playing) {
    QIcon icon;
    for (int ratio : {1, 2})
        for (const auto mode : {QIcon::Normal, QIcon::Disabled}) {
            QPixmap pixmap(24 * ratio, 24 * ratio);
            pixmap.setDevicePixelRatio(ratio);
            pixmap.fill(Qt::transparent);
            QPainter painter(&pixmap);
            painter.setRenderHint(QPainter::Antialiasing);
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(mode == QIcon::Disabled ? "#7B8D97" : "#FFFFFF"));
            if (playing) {
                painter.drawRoundedRect(QRectF(6, 5, 4, 14), 0.7, 0.7);
                painter.drawRoundedRect(QRectF(14, 5, 4, 14), 0.7, 0.7);
            } else {
                QPainterPath triangle;
                triangle.moveTo(8, 4);
                triangle.lineTo(21, 12);
                triangle.lineTo(8, 20);
                triangle.closeSubpath();
                painter.drawPath(triangle);
            }
            painter.end();
            icon.addPixmap(pixmap, mode);
        }
    return icon;
}
QIcon workpieceOrientationIcon(bool reversed) {
    QIcon icon;
    for (int ratio : {1, 2}) {
        QPixmap pixmap(48 * ratio, 32 * ratio);
        pixmap.setDevicePixelRatio(ratio);
        pixmap.fill(Qt::transparent);
        QPainter painter(&pixmap);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.setPen(QPen(QColor("#087F83"), 1.5));
        painter.drawArc(QRectF(6, 2, 36, 12), 20 * 16, 285 * 16);
        painter.setBrush(QColor("#087F83"));
        QPolygonF arrow{QPointF(39, 8), QPointF(43, 4), QPointF(43, 10)};
        painter.drawPolygon(arrow);
        if (!reversed) {
            painter.translate(48, 0);
            painter.scale(-1, 1);
        }
        QPainterPath sheet;
        sheet.moveTo(9, 17);
        sheet.lineTo(13, 17);
        sheet.lineTo(13, 26);
        sheet.lineTo(38, 26);
        sheet.lineTo(38, 30);
        sheet.lineTo(9, 30);
        sheet.closeSubpath();
        painter.setPen(QPen(QColor("#075F65"), 1));
        painter.setBrush(QColor(reversed ? "#087F83" : "#718894"));
        painter.drawPath(sheet);
        painter.end();
        icon.addPixmap(pixmap);
    }
    return icon;
}
QIcon punchOrientationIcon(bool reversed) {
    // Simplified gooseneck punch: mounting tang, deep relief and long tapered nose.
    QPainterPath profile;
    profile.moveTo(6.5, 2);
    profile.lineTo(9.7, 2);
    profile.lineTo(9.7, 4.3);
    profile.lineTo(8.8, 4.3);
    profile.lineTo(8.8, 5.4);
    profile.lineTo(9.7, 5.4);
    profile.lineTo(9.7, 6.1);
    profile.lineTo(17.1, 6.1);
    profile.lineTo(22, 8.8);
    profile.lineTo(22, 19.4);
    profile.lineTo(6.4, 29);
    profile.lineTo(4.8, 30);
    profile.lineTo(3.1, 29);
    profile.lineTo(13.2, 21.1);
    profile.cubicTo(14.4, 20, 14.8, 19.1, 14.8, 17.9);
    profile.lineTo(14.8, 13.3);
    profile.cubicTo(14.8, 11.9, 13.8, 10.9, 12, 10.3);
    profile.lineTo(3.1, 8.4);
    profile.lineTo(3.1, 6.1);
    profile.lineTo(6.5, 6.1);
    profile.closeSubpath();
    QIcon icon;
    for (int ratio : {1, 2}) {
        QPixmap pixmap(48 * ratio, 32 * ratio);
        pixmap.setDevicePixelRatio(ratio);
        pixmap.fill(Qt::transparent);
        QPainter painter(&pixmap);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.setPen(QPen(QColor("#94A3AE"), 1, Qt::DashDotLine));
        painter.drawLine(QPointF(24, 1), QPointF(24, 31));
        for (bool mirrored : {false, true}) {
            painter.save();
            if (mirrored) {
                painter.translate(48, 0);
                painter.scale(-1, 1);
            }
            painter.scale(0.75, 1);
            const bool active = mirrored == reversed;
            painter.setPen(QPen(QColor(active ? "#075F65" : "#8595A2"), 1));
            painter.setBrush(QColor(active ? "#087F83" : "#B9C4CD"));
            painter.drawPath(profile);
            painter.restore();
        }
        painter.end();
        icon.addPixmap(pixmap);
    }
    return icon;
}

QString text(std::string_view value) {
    return QString::fromUtf8(value.data(), static_cast<qsizetype>(value.size()));
}
QString displayPath(const std::filesystem::path &path) {
#ifdef _WIN32
    return QString::fromStdWString(path.native());
#else
    return text(path.native());
#endif
}
QString partDisplayName(const DocumentMetadata &metadata) {
    return displayPath(metadata.sheetProfile ? metadata.sourcePath.stem()
                                             : metadata.sourcePath.filename());
}
std::filesystem::path nativePath(const QString &path) {
#ifdef _WIN32
    return std::filesystem::path(path.toStdWString());
#else
    const auto utf8 = path.toUtf8();
    return std::filesystem::path(
        std::string(utf8.constData(), static_cast<std::size_t>(utf8.size())));
#endif
}
QString fileDropPath(const QMimeData *mime, bool inspectFile) {
    if (!mime || !mime->hasUrls())
        return {};
    const auto urls = mime->urls();
    if (urls.size() != 1 || !urls.front().isLocalFile())
        return {};
    const QFileInfo file(urls.front().toLocalFile());
    const auto suffix = file.suffix().toLower();
    if (suffix != QStringLiteral("step") && suffix != QStringLiteral("stp") &&
        suffix != QStringLiteral("bend"))
        return {};
    return !inspectFile || file.isFile() ? file.filePath() : QString{};
}
QString compactValue(double value) {
    return QLocale::system().toString(value, 'g', 8);
}
QString number(double value) {
    return measurementText(value);
}
QString partStageStatus(const DocumentSession &session, std::size_t bends) {
    const auto &document = session.document();
    if (!document)
        return QStringLiteral("Открыть STEP");
    const auto &metadata = document->metadata();
    QString result;
    if (bends == 0) {
        result = isPlanarCutCandidate(metadata.bendAnalysis) ? QStringLiteral("Без гибов")
                                                             : QStringLiteral("Гибы не распознаны");
    } else {
        const auto ending = bends % 10;
        const bool teens = bends % 100 >= 11 && bends % 100 <= 14;
        const auto unit = !teens && ending == 1                  ? QStringLiteral("гиб")
                          : !teens && ending >= 2 && ending <= 4 ? QStringLiteral("гиба")
                                                                 : QStringLiteral("гибов");
        result = QStringLiteral("%1 %2").arg(bends).arg(unit);
    }
    const auto &manual = session.manualThicknessMm();
    const auto thickness = manual ? manual : suggestThickness(metadata.thickness);
    if (thickness)
        result += QStringLiteral(" · %1 мм").arg(nonzeroMeasurementText(*thickness));
    if (const auto &drawing = session.drawingSettings(); drawing) {
        const auto grade = text(drawing->material).simplified();
        if (!grade.isEmpty())
            result += QStringLiteral(" · ") + grade;
    }
    return result;
}
QString surfaceName(SurfaceKind kind) {
    switch (kind) {
    case SurfaceKind::Plane:
        return QStringLiteral("Плоскость");
    case SurfaceKind::Cylinder:
        return QStringLiteral("Цилиндр");
    case SurfaceKind::Cone:
        return QStringLiteral("Конус");
    case SurfaceKind::Sphere:
        return QStringLiteral("Сфера");
    case SurfaceKind::Torus:
        return QStringLiteral("Тор");
    case SurfaceKind::Bezier:
        return QStringLiteral("Поверхность Безье");
    case SurfaceKind::BSpline:
        return QStringLiteral("B-сплайн");
    case SurfaceKind::Other:
        return QStringLiteral("Другая поверхность");
    }
    return {};
}
QString phaseName(ImportPhase phase) {
    switch (phase) {
    case ImportPhase::Waiting:
        return QStringLiteral("Ожидание загрузки");
    case ImportPhase::Reading:
        return QStringLiteral("Чтение STEP");
    case ImportPhase::Transferring:
        return QStringLiteral("Построение CAD-геометрии");
    case ImportPhase::Validating:
        return QStringLiteral("Проверка геометрии");
    case ImportPhase::Analyzing:
        return QStringLiteral("Анализ толщины и сгибов");
    case ImportPhase::Preparing:
        return QStringLiteral("Подготовка 3D-модели");
    }
    return {};
}
QString errorText(ImportErrorCode code) {
    switch (code) {
    case ImportErrorCode::UnsupportedFormat:
        return QStringLiteral("Выберите STEP (.step, .stp) или проект (.bend). Родные форматы CAD "
                              "пока не поддерживаются.");
    case ImportErrorCode::FileNotFound:
        return QStringLiteral("Файл не найден.");
    case ImportErrorCode::ReadFailed:
        return QStringLiteral("Не удалось прочитать файл. Проверьте путь и права доступа.");
    case ImportErrorCode::EmptyFile:
        return QStringLiteral("Выбранный файл пуст.");
    case ImportErrorCode::InvalidStep:
        return QStringLiteral("Файл содержит ошибки STEP и не может быть открыт.");
    case ImportErrorCode::NoGeometry:
        return QStringLiteral("В файле не найдена геометрия для просмотра.");
    case ImportErrorCode::UnsupportedUnits:
        return QStringLiteral("Единицы длины в STEP отсутствуют или заданы некорректно.");
    case ImportErrorCode::UnsupportedComposition:
        return QStringLiteral("Поддерживается отдельная деталь из одного объёмного тела. Сборки, "
                              "несколько тел и свободные поверхности пока не поддерживаются.");
    case ImportErrorCode::TransferFailed:
        return QStringLiteral("Не удалось полностью перенести геометрию STEP.");
    case ImportErrorCode::InvalidGeometry:
        return QStringLiteral("Геометрия детали некорректна.");
    case ImportErrorCode::BendRadiusAxialReliefAvailable:
        return QStringLiteral("Нужен зазор у торца сгиба.");
    case ImportErrorCode::KernelFailure:
        return QStringLiteral("Геометрическое ядро не смогло обработать файл.");
    case ImportErrorCode::Cancelled:
        return QStringLiteral("Загрузка отменена.");
    case ImportErrorCode::PreparationFailed:
        return QStringLiteral("Не удалось подготовить деталь для 3D-просмотра.");
    case ImportErrorCode::PresentationFailed:
        return QStringLiteral("Не удалось показать новую деталь. Предыдущая модель сохранена.");
    case ImportErrorCode::InvalidProject:
        return QStringLiteral(
            "Не удалось открыть проект: файл повреждён или параметры не согласованы с геометрией.");
    case ImportErrorCode::UnsupportedProjectVersion:
        return QStringLiteral("Эта версия формата проекта не поддерживается.");
    case ImportErrorCode::UnexpectedFailure:
        return QStringLiteral("Неожиданная ошибка загрузки.");
    }
    return {};
}
QString diagnosticsText(const std::vector<ImportDiagnostic> &diagnostics) {
    QStringList lines;
    for (const auto &entry : diagnostics) {
        lines.append(QStringLiteral("%1 · %2 · #%3: %4")
                         .arg(entry.stage == ImportStage::Read ? QStringLiteral("Чтение")
                                                               : QStringLiteral("Перенос"),
                              entry.severity == DiagnosticSeverity::Error
                                  ? QStringLiteral("Ошибка")
                                  : QStringLiteral("Предупреждение"))
                         .arg(entry.entityNumber)
                         .arg(text(entry.message)));
    }
    return lines.join(QLatin1Char('\n'));
}
QString reviewText(BendReview review) {
    switch (review) {
    case BendReview::Automatic:
        return QStringLiteral("Распознано автоматически");
    case BendReview::Pending:
        return QStringLiteral("Не проверен");
    case BendReview::Confirmed:
        return QStringLiteral("Подтверждён");
    case BendReview::Excluded:
        return QStringLiteral("Исключён");
    }
    return {};
}
} // namespace

class MainWindow::Impl {
  public:
    explicit Impl(MainWindow *parentWindow) : window(parentWindow) {}

    void refresh() {
        const auto &session = controller->session();
        const auto &document = session.document();
        if (!shownRevision || *shownRevision != session.revision()) {
            shownRevision = session.revision();
            selection->setText(QStringLiteral("Грань не выбрана. Нажмите ЛКМ на модели."));
            project->clear();
            if (document) {
                const auto &metadata = document->metadata();
                project->addItem(partDisplayName(metadata));
                project->setToolTip(metadata.sheetProfile
                                        ? QStringLiteral("Нарисованный профиль")
                                        : displayPath(metadata.sourcePath).toHtmlEscaped());
                project->addItem(
                    QStringLiteral("Одно объёмное тело · %1 граней").arg(metadata.faceCount));

                QStringList units;
                for (const auto &unit : metadata.sourceLengthUnits) {
                    units.append(text(unit));
                }
                const auto &bounds = metadata.bounds;
                properties->setText(
                    QStringLiteral(
                        "%1\n\nГабариты: %2 × %3 × %4 мм\nОбъём: %5 мм³\nГраней: "
                        "%6\n\nЕдиницы источника: %7\nВ программе: мм\nДопуск BRep (макс.): %8 мм")
                        .arg((metadata.sheetProfile ? QStringLiteral("Профиль: %1")
                                                    : QStringLiteral("Файл: %1"))
                                 .arg(partDisplayName(metadata)),
                             number(bounds.maximum.x - bounds.minimum.x),
                             number(bounds.maximum.y - bounds.minimum.y),
                             number(bounds.maximum.z - bounds.minimum.z),
                             number(metadata.volumeMm3))
                        .arg(metadata.faceCount)
                        .arg(units.join(QStringLiteral(", ")),
                             compactValue(metadata.maximumToleranceMm)));
                window->setWindowTitle(partDisplayName(metadata) + QStringLiteral(" — ") + title);
            } else {
                project->addItem(QStringLiteral("Деталь не загружена"));
                project->setToolTip({});
                properties->setText(
                    QStringLiteral("Откройте STEP или проект .bend либо нарисуйте профиль.\n\n"
                                   "Поддерживается одно "
                                   "корректное объёмное тело.\nЕдиницы будут приведены к мм."));
                window->setWindowTitle(title);
            }
        }
        const bool newGeometry = shownBendRevision != session.revision();
        if (newGeometry) {
            closeExportFileDialogs(window, stepModelFileDialogName);
            wantFlat = applyingRadiusVariant && wantFlat;
            displayedFlat.reset();
            if (!applyingRadiusVariant)
                measurementsToggle->setChecked(false);
            shownBendRevision = session.revision();
            fillBends();
        }
        if (shownThicknessRevision != session.revision() ||
            shownManualThickness != session.manualThicknessMm()) {
            shownThicknessRevision = session.revision();
            shownManualThickness = session.manualThicknessMm();
            fillThicknessControls();
        }
        if (newGeometry) {
            if (document && !document->metadata().bendAnalysis.bends.empty())
                bendList->setCurrentIndex(bendModel->index(0, 0));
            viewingSource = true;
            viewingDraft = false;
            viewingRoute = false;
            setupAttempt.reset();
            pendingBendStage.reset();
            propertyTabs->setCurrentIndex(0);
        }
        promptPartInputs(newGeometry);
        const bool editable = document && !controller->hasWork();
        const bool drawnPart = document && document->metadata().sheetProfile.has_value();
        thicknessInput->setEnabled(editable && !drawnPart);
        applyThickness->setVisible(!drawnPart);
        applyThickness->setEnabled(editable && !drawnPart && thicknessInput->value() > 0.0);
        automaticThickness->setVisible(!drawnPart);
        automaticThickness->setEnabled(editable && !drawnPart &&
                                       session.manualThicknessMm().has_value());
        pairs->setEnabled(editable && pairs->count() > 0);
        showPair->setEnabled(editable && viewer->isReady() && pairs->count() > 0);
        showCutouts->setEnabled(editable && viewer->isReady());
        const bool canSave = editable && writer && !controller->isBendRadiusEditing();
        saveAction->setEnabled(canSave);
        saveAsAction->setEnabled(canSave);
        const bool stepExportAvailable = canExportStepModel(document);
        exportStepModelAction->setEnabled(editable && stepExportAvailable &&
                                          !controller->isBendRadiusEditing());
        exportStepModelToolbarAction->setVisible(stepExportAvailable);
        if (document) {
            const auto &analysis = document->metadata().thickness;
            QString description;
            if (drawnPart) {
                description = QStringLiteral("Толщина: %1 мм · из эскиза")
                                  .arg(number(document->metadata().sheetProfile->thicknessMm));
            } else if (session.manualThicknessMm()) {
                description = QStringLiteral("Толщина: %1 мм · задана вручную")
                                  .arg(number(*session.manualThicknessMm()));
            } else if (analysis.status == ThicknessStatus::Detected && analysis.thicknessMm) {
                description = QStringLiteral("Толщина: %1 мм · определена по геометрии")
                                  .arg(number(*analysis.thicknessMm));
            } else if (const auto suggestion = suggestThickness(analysis)) {
                description = QStringLiteral("Толщина: %1 мм · по измерениям в модели")
                                  .arg(number(*suggestion));
            } else {
                description =
                    analysis.status == ThicknessStatus::LimitReached
                        ? QStringLiteral("Автоопределение: превышен лимит сложности.")
                    : analysis.status == ThicknessStatus::Failed
                        ? QStringLiteral(
                              "Автоопределение: геометрический анализ завершился ошибкой.")
                    : analysis.status == ThicknessStatus::Ambiguous
                        ? QStringLiteral("Толщина определена неоднозначно.")
                        : QStringLiteral("Согласованная толщина по стенкам и гибам не найдена.");
                description += QStringLiteral("\nУкажите толщину вручную.");
            }
            thickness->setText(description);
            const auto name = session.projectPath().empty()
                                  ? partDisplayName(document->metadata())
                                  : displayPath(session.projectPath().filename());
            window->setWindowTitle((session.modified() ? QStringLiteral("* ") : QString{}) + name +
                                   QStringLiteral(" — ") + title);
            projectState->setText(session.projectPath().empty()
                                      ? QStringLiteral("Проект ещё не сохранён")
                                      : QStringLiteral("Проект: %1%2")
                                            .arg(displayPath(session.projectPath().filename()),
                                                 session.modified()
                                                     ? QStringLiteral(" · есть изменения")
                                                     : QStringLiteral(" · сохранён")));
        } else {
            thickness->setText(QStringLiteral("Толщина: —"));
            projectState->clear();
        }
        bendList->setEnabled(document && !controller->hasWork());
        updateBendReviews();
        showSelectedBend(false);
        closeAction->setEnabled(document != nullptr || session.activeRequest().has_value());
        if (drawingAction)
            drawingAction->setEnabled(
                !controller->isBendRadiusEditing() &&
                (drawingDialog || (drawingBuilder && controller->canPrepareDrawing())));
        const bool cancellable =
            session.activeRequest().has_value() || controller->isPreparingPreview() ||
            controller->isPreparingDrawing() || controller->isPreparingFlatPattern() ||
            controller->isPreparingRoute() || controller->isBendRadiusEditing();
        cancelAction->setVisible(cancellable);
        cancelAction->setEnabled(cancellable);
        progress->setVisible(session.activeRequest().has_value() || controller->isSaving() ||
                             controller->isPreparingPreview() || controller->isPreparingDrawing() ||
                             controller->isPreparingFlatPattern() ||
                             controller->isPreparingRoute() ||
                             controller->isPreparingBendRadiusVariant());
        if (controller->isPreparingBendRadiusVariant()) {
            window->statusBar()->showMessage(QStringLiteral("Перестраиваем гибы и развёртку…"));
        } else if (controller->isPreparingRoute()) {
            window->statusBar()->showMessage(QStringLiteral("Подготовка 3D-порядка гибов…"));
        } else if (controller->isPreparingFlatPattern()) {
            window->statusBar()->showMessage(QStringLiteral("Подготовка теоретической развёртки…"));
        } else if (controller->isPreparingDrawing()) {
            window->statusBar()->showMessage(
                QStringLiteral("Подготовка проекций и размеров листа…"));
        } else if (controller->isPreparingPreview()) {
            window->statusBar()->showMessage(
                QStringLiteral("Восстановление заготовки и подготовка состояний сгиба…"));
        } else if (controller->isSaving()) {
            window->statusBar()->showMessage(QStringLiteral("Сохранение проекта…"));
        } else if (session.activeRequest()) {
            window->statusBar()->showMessage(
                profileBuilding ? QStringLiteral("Строим 3D-модель профиля…")
                                : QStringLiteral("%1 · %2").arg(
                                      phaseName(session.phase()),
                                      displayPath(session.activeRequest()->source.filename())));
        } else if (session.error()) {
            window->statusBar()->showMessage(errorText(session.error()->code));
        } else if (controller->hasWork()) {
            window->statusBar()->showMessage(
                QStringLiteral("Отмена запрошена · ожидаем завершения текущего вызова CAD"));
        } else if (!viewer->errorString().isEmpty()) {
            window->statusBar()->showMessage(
                QStringLiteral("3D-просмотр недоступен: %1").arg(viewer->errorString()));
        } else if (controller->bendPreview()) {
            window->statusBar()->showMessage(QStringLiteral("Просмотр операции"));
        } else {
            window->statusBar()->showMessage(
                document ? QStringLiteral("Деталь готова")
                         : QStringLiteral("Откройте деталь или нарисуйте профиль"));
        }
        const bool hasFailure = session.error().has_value() || !controller->saveError().isEmpty();
        error->setVisible(hasFailure);
        if (hasFailure && !showingFailure) {
            propertyTabs->setCurrentIndex(0);
        }
        showingFailure = hasFailure;
        QString detail;
        if (!controller->saveError().isEmpty()) {
            error->setText(
                QStringLiteral("Не удалось сохранить проект. Изменения остались в памяти."));
            detail = controller->saveError();
        } else if (session.error()) {
            error->setText(errorText(session.error()->code));
            detail = text(session.error()->detail) + QLatin1Char('\n') +
                     diagnosticsText(session.error()->diagnostics);
        } else if (document) {
            detail = diagnosticsText(document->metadata().diagnostics);
            if (document->metadata().closedCutouts.status == ClosedCutoutStatus::Filled) {
                if (!detail.isEmpty())
                    detail += QLatin1Char('\n');
                detail += QStringLiteral(
                    "Для проверки гибки используется копия с заполненными вырезами.");
            }
        }
        diagnostics->setPlainText(detail);
        diagnostics->setVisible(!detail.isEmpty());
        measurementsToggle->setVisible(document || !detail.isEmpty());
        refreshPreview();
        refreshFlat();
        scheduleFlatPrefetch();
        if (pendingBendStage && !controller->hasWork()) {
            const auto revision = *pendingBendStage;
            pendingBendStage.reset();
            QTimer::singleShot(0, window, [this, revision] {
                if (controller->session().revision() == revision &&
                    propertyTabs->currentIndex() == 2)
                    enterBendingStage();
            });
        }
    }

    std::optional<std::size_t> toolContextIndex() const {
        const auto &session = controller->session();
        for (const auto index : session.orderedBends())
            if ((toolContextId.empty() && included(session.bend(index)->review)) ||
                session.bend(index)->id == toolContextId)
                return index;
        return std::nullopt;
    }
    bool inToolContext(const std::string &id) const {
        return toolContextId.empty() || id == toolContextId ||
               std::find(toolContextMembers.begin(), toolContextMembers.end(), id) !=
                   toolContextMembers.end();
    }
    bool setToolContext(std::optional<std::size_t> index, bool includeJoint = true) {
        const auto &session = controller->session();
        const auto *entry = index ? session.bend(*index) : nullptr;
        const auto id = entry ? entry->id : std::string{};
        std::vector<std::string> members;
        double span = 0;
        if (includeJoint && index && viewingRoute) {
            if (const auto route = controller->bendRoute();
                route && routePanel->selected() > 0 &&
                routePanel->operation() < route->steps.size()) {
                const auto &step = route->steps[routePanel->operation()];
                if (step.bendIndex == *index && !step.additionalBends.empty()) {
                    for (const auto &member : step.additionalBends)
                        members.push_back(member.id);
                    span = step.preview->model().widthMm;
                }
            }
        }
        if (includeJoint && index && members.empty() && session.document()) {
            const auto &analysis = session.document()->metadata().bendAnalysis;
            for (const auto &stroke : session.bendStrokes(session.orderedBends()))
                if (stroke.size() > 1 &&
                    std::find(stroke.begin(), stroke.end(), *index) != stroke.end()) {
                    for (const auto member : stroke)
                        if (member != *index)
                            members.push_back(session.bend(member)->id);
                    span = application::routeStrokeLengthMm(analysis, stroke);
                    break;
                }
        }
        if ((id != toolContextId || members != toolContextMembers) && toolDraftChanged &&
            !commitStageTools())
            return false;
        toolContextId = id;
        toolContextMembers = std::move(members);
        toolContextSpan = span;
        if (const auto selected = toolContextIndex()) {
            const QSignalBlocker block(bendList->selectionModel());
            bendList->setCurrentIndex(bendRow(*selected));
        }
        showSelectedBend(false);
        refreshPreview();
        return true;
    }
    bool assignSelectedTool() {
        return commitStageTools();
    }
    void editRouteTool(std::size_t index) {
        const auto order = controller->session().orderedBends();
        const auto found = std::find(order.begin(), order.end(), index);
        if (const auto route = controller->bendRoute(); route) {
            const auto step =
                std::find_if(route->steps.begin(), route->steps.end(),
                             [&](const auto &value) { return value.bendIndex == index; });
            if (step != route->steps.end())
                routePanel->select(static_cast<int>(step - route->steps.begin()) + 1, false);
        } else if (found != order.end()) {
            const auto strokes = controller->session().bendStrokes(order);
            const auto stroke =
                std::find_if(strokes.begin(), strokes.end(), [&](const auto &group) {
                    return std::find(group.begin(), group.end(), index) != group.end();
                });
            if (stroke != strokes.end())
                routePanel->select(static_cast<int>(stroke - strokes.begin()) + 1, false);
        }
        if (!setToolContext(index))
            return;
        propertyTabs->setCurrentIndex(3);
        refreshPreview();
    }

    bool requireRealTool(const std::optional<core::ToolAssignment> &assignment, std::size_t index) {
        const auto issue = ToolSelectionWidget::assignmentIssue(assignment);
        if (issue.isEmpty())
            return true;
        stageSetupIssue = QStringLiteral("B%1: %2").arg(index + 1).arg(issue);
        stageToolIssueIndex = index;
        refreshPreview();
        return false;
    }
    void prepareRoute(bool automatic, bool withTools, bool expanded = false,
                      std::vector<application::RouteToolVariant> variants = {}) {
        const auto &session = controller->session();
        if (!session.document() || controller->hasWork())
            return;
        stageSetupIssue.clear();
        stageToolIssueIndex.reset();
        application::BendRouteRequest request;
        request.automatic = automatic;
        request.allowWorkpieceRotation = automatic;
        request.allowAxialPlacement = automatic && withTools;
        request.withTools = withTools;
        request.manualExtraction = withTools;
        request.toolVariants = std::move(variants);
        const bool checkedTooling = !request.toolVariants.empty();
        request.continueAfterProgress = checkedTooling && !request.toolVariants.front().bendIndex;
        request.allowPartialEndSupport = withTools;
        if (withTools)
            request.maximumEndSupportLossMm = toolSelection->maximumEndSupportLossMm();
        if (expanded || checkedTooling) {
            request.maximumChecks = 512;
            request.maximumTimeMs = 120000;
        }
        const bool perBend = withTools && (!checkedTooling || !toolContextId.empty());
        if (!checkedTooling && withTools && toolContextId.empty() && session.preferredDieGroove())
            suggestInitialTools();
        if (!checkedTooling && withTools && !commitStageTools()) {
            propertyTabs->setCurrentIndex(3);
            return;
        }
        auto tools = toolSelection->parameters();
        auto assignment = toolSelection->assignment();
        if (checkedTooling && !perBend) {
            assignment = request.toolVariants.front().assignment;
            tools = core::toolParameters(*assignment);
        }
        routePanel->setWithTools(withTools);
        if (!checkedTooling)
            propertyTabs->setCurrentIndex(2);
        if (withTools && !perBend && !tools) {
            refreshPreview();
            return;
        }
        for (auto index : session.orderedBends()) {
            const auto *entry = session.bend(index);
            const auto target = session.bendTarget(index);
            if (!entry || !application::included(entry->review) || !target) {
                refreshPreview();
                return;
            }
            const bool replacing = checkedTooling && application::routeToolVariantApplies(
                                                         request.toolVariants.front(), index);
            const auto operationAssignment =
                replacing ? std::optional{request.toolVariants.front().assignment}
                : perBend ? entry->catalogTools
                          : assignment;
            const auto operationTools = replacing ? core::toolParameters(*operationAssignment)
                                        : perBend ? entry->tools
                                                  : tools;
            if (perBend && !operationTools) {
                editRouteTool(index);
                return;
            }
            if (withTools && !requireRealTool(operationAssignment, index))
                return;
            request.operations.push_back(
                {entry->id, index, *target, !withTools ? std::nullopt : operationTools,
                 !withTools ? std::nullopt : operationAssignment, entry->workpieceReversed,
                 withTools ? entry->workpieceOffsetMm : 0, entry->strokePartition});
        }
        if (checkedTooling) {
            application::RouteAssemblySearch scope;
            scope.maximumGapMm = toolSelection->maximumSegmentGapMm();
            scope.allowDieWindows = true;
            for (const auto &operation : request.operations)
                if (application::routeToolVariantApplies(request.toolVariants.front(),
                                                         operation.bendIndex))
                    scope.bendIndices.push_back(operation.bendIndex);
            request.assemblySearch = std::move(scope);
        } else if (automatic && withTools &&
                   allowsShortToolEndSupport(request.allowPartialEndSupport,
                                             request.maximumEndSupportLossMm)) {
            application::RouteAssemblySearch scope;
            scope.maximumGapMm = 0;
            scope.compactOnly = true;
            const auto &bends = session.document()->metadata().bendAnalysis.bends;
            for (const auto &operation : request.operations)
                if (operation.bendIndex < bends.size() &&
                    trimmedAxialCore(bends[operation.bendIndex]) && operation.assignment &&
                    (operation.assignment->punch.segments || operation.assignment->die.segments) &&
                    core::hasCompleteDrawingToolGeometry(*operation.assignment))
                    scope.bendIndices.push_back(operation.bendIndex);
            if (!scope.bendIndices.empty())
                request.assemblySearch = std::move(scope);
        }
        if (!checkedTooling) {
            beginPreviewReplacement();
            stopPlayback();
            viewingDraft = false;
            draftAutoPlay = false;
            viewingRoute = true;
            viewingSource = false;
            wantFlat = false;
        } else {
            checkedToolVariants = request.toolVariants;
            checkedToolJob = true;
            checkedToolCancelled = checkedToolManualOverride = false;
            checkedToolDocument = session.revision();
            checkedToolEdit = session.editRevision();
            checkedToolDialog->begin();
            toolSelection->setCheckedSearchState(true,
                                                 QStringLiteral("Проверяем инструмент и порядок…"));
        }
        lastRouteAutomatic = automatic;
        routePanel->setExpandedSearch(expanded);
        if (controller->prepareBendRoute(std::move(request), previewBuilder)) {
            if (withTools && !checkedTooling) {
                toolDraftChanged = false;
                toolSelection->rememberChoice();
            }
            if (!checkedTooling)
                showPlaybackPanel();
        } else if (checkedTooling) {
            checkedToolJob = false;
            checkedToolVariants.clear();
            checkedToolDialog->finish(application::BendRouteErrorCode::Failed);
            toolSelection->setCheckedSearchState(
                false, QStringLiteral(
                           "Полная проверка недоступна. Используйте быстрый или ручной выбор."));
        }
    }
    void cancelCheckedToolSelection(bool editing = false) {
        if (!checkedToolJob && checkedToolVariants.empty())
            return;
        checkedToolVariants.clear();
        checkedToolCancelled = true;
        checkedToolManualOverride |= editing;
        if (checkedToolDialog)
            checkedToolDialog->hide();
        if (checkedToolJob && controller->hasWork())
            controller->cancel();
        else
            toolSelection->setCheckedSearchState(false, editing ? QString{}
                                                                : QStringLiteral("Подбор отменён"));
    }
    void prepareCheckedToolSelection(bool sectionsOnly = false) {
        if (checkedToolJob && controller->hasWork()) {
            cancelCheckedToolSelection();
            return;
        }
        const auto &session = controller->session();
        if (controller->hasWork() || !session.document())
            return;
        const bool perBend = !toolContextId.empty();
        const auto target = perBend ? toolContextIndex() : std::nullopt;
        if (perBend && !target)
            return;
        std::vector<std::size_t> members;
        for (const auto index : session.orderedBends())
            if (const auto *entry = session.bend(index);
                entry && std::find(toolContextMembers.begin(), toolContextMembers.end(),
                                   entry->id) != toolContextMembers.end())
                members.push_back(index);
        if (sectionsOnly == checkedSectionsOnly && !checkedToolVariants.empty() &&
            checkedToolDocument == session.revision() &&
            checkedToolEdit == session.editRevision() &&
            checkedToolVariants.front().bendIndex == target &&
            checkedToolVariants.front().additionalBendIndices == members) {
            prepareRoute(true, true, true, checkedToolVariants);
            return;
        }
        std::vector<application::RouteToolVariant> variants;
        if (sectionsOnly) {
            const auto selected = toolSelection->assignment();
            if (selected && toolSelection->parameters())
                variants.push_back({*selected, target, members});
        } else {
            const auto preferred = perBend ? std::nullopt : session.preferredDieGroove();
            auto candidates = toolSelection->checkedCandidates(preferred);
            // The candidate list puts both orientations of the best preferred pair first.
            const bool startsWithPreferred =
                preferred && !candidates.empty() &&
                core::preferredDieGrooveIndex(candidates.front().die, *preferred) ==
                    candidates.front().groove;
            for (auto &assignment : candidates) {
                const bool preferredFirst = startsWithPreferred && variants.size() < 2;
                variants.push_back({std::move(assignment), target, members, preferredFirst});
            }
        }
        checkedSectionsOnly = sectionsOnly;
        if (variants.empty()) {
            toolSelection->setCheckedSearchState(
                false, QStringLiteral("Нет подходящих DXF-профилей. Доступен ручной выбор."));
            return;
        }
        prepareRoute(true, true, true, std::move(variants));
    }
    void suggestInitialTools(bool preferenceChanged = false) {
        const auto &session = controller->session();
        if (!session.document() || controller->hasWork() ||
            (!preferenceChanged && initialToolSuggestion == session.revision()))
            return;
        initialToolSuggestion = session.revision();
        const auto order = session.orderedBends();
        if ((toolDraftChanged && (!preferenceChanged || !toolDraftSuggested)) ||
            std::any_of(order.begin(), order.end(),
                        [&](auto index) { return session.bend(index)->tools.has_value(); }))
            return;
        refresh();
        toolSelection->suggestForNewPart(toolContextId.empty() ? session.preferredDieGroove()
                                                               : std::nullopt);
        toolDraftSuggested = true;
    }

    void checkTools() {
        if (controller->hasWork())
            return;
        const auto &document = controller->session().document();
        if (toolMode->currentIndex() == 0 && document &&
            document->metadata().bendAnalysis.bends.size() > 1) {
            prepareRoute(lastRouteAutomatic, true);
            return;
        }
        viewingRoute = false;
        const auto row = selectedSourceBend();
        const auto tools = toolSelection->parameters();
        if (!tools) {
            propertyTabs->setCurrentIndex(3);
            refreshPreview();
            return;
        }
        if (!applyTools->isEnabled() || row < 0) {
            propertyTabs->setCurrentIndex(2);
            refreshPreview();
            return;
        }
        beginPreviewReplacement();
        if (!commitStageTools())
            return;
        viewingSource = false;
        propertyTabs->setCurrentIndex(2);
        if (controller->prepareBendPreview(static_cast<std::size_t>(row), false, previewBuilder,
                                           toolMode->currentIndex() == 0
                                               ? BendPreviewMode::ToolMotion
                                               : BendPreviewMode::ToolSetup,
                                           toolSelection->maximumEndSupportLossMm()))
            showPlaybackPanel();
    }

    void showSource() {
        manualDraftWarmup.stop();
        warmDraftAfterSelection = false;
        controller->cancelRouteDraftPrefetch();
        stopPlayback();
        previewReplacement.reset();
        draftAutoPlay = false;
        viewingSource = true;
        wantFlat = false;
        if (displayedPreview || displayedFlat) {
            displayedPreview.reset();
            displayedFlat.reset();
            previewDisplayError = viewer->endBendPreview();
        }
        refreshFlat();
    }

    bool commitStageTools() {
        const auto &session = controller->session();
        const auto selected = toolContextIndex();
        const auto tools = toolSelection->parameters();
        const auto assignment = toolSelection->assignment();
        if (!selected || !tools || controller->hasWork())
            return false;
        const auto *current = session.bend(*selected);
        const bool upgrade = current && current->catalogTools &&
                             !current->catalogTools->useDrawingGeometry && assignment &&
                             core::hasCompleteDrawingToolGeometry(*assignment);
        if (!toolDraftChanged && current && current->tools && !upgrade)
            return true;
        std::vector<application::BendToolUpdate> toolUpdates;
        for (const auto index : session.orderedBends()) {
            const auto *entry = session.bend(index);
            if (!entry || !included(entry->review) || !inToolContext(entry->id))
                continue;
            auto actual = assignment;
            // The global editor patches only fields the user changed. Local setups keep
            // their other tool, sections, orientation and independent workpiece position.
            if (toolContextId.empty() && assignment && shownAssignment && entry->catalogTools) {
                actual = entry->catalogTools;
                const auto copyChanged = [&](auto member) {
                    if ((*assignment).*member != (*shownAssignment).*member)
                        (*actual).*member = (*assignment).*member;
                };
                copyChanged(&core::ToolAssignment::punch);
                copyChanged(&core::ToolAssignment::die);
                copyChanged(&core::ToolAssignment::groove);
                if (actual->punch == assignment->punch)
                    copyChanged(&core::ToolAssignment::punchAssembly);
                if (actual->die == assignment->die)
                    copyChanged(&core::ToolAssignment::dieAssembly);
                copyChanged(&core::ToolAssignment::clearanceMm);
                copyChanged(&core::ToolAssignment::machineName);
                copyChanged(&core::ToolAssignment::useDrawingGeometry);
                copyChanged(&core::ToolAssignment::machineModel);
                copyChanged(&core::ToolAssignment::punchReversed);
                copyChanged(&core::ToolAssignment::backgauge);
                // A different profile cannot retain sections belonging to the old profile.
                if (toolDraftPunchSelected || assignment->punch != shownAssignment->punch) {
                    actual->punch = assignment->punch;
                    actual->punchAssembly = assignment->punchAssembly;
                    actual->punchReversed = assignment->punchReversed;
                    actual->useDrawingGeometry = assignment->useDrawingGeometry;
                }
                if (toolDraftDieSelected || assignment->die != shownAssignment->die) {
                    actual->die = assignment->die;
                    actual->dieAssembly = assignment->dieAssembly;
                    actual->groove = assignment->groove;
                    actual->useDrawingGeometry = assignment->useDrawingGeometry;
                }
            }
            const auto parameters = actual ? core::toolParameters(*actual) : tools;
            if (!parameters)
                return false;
            toolUpdates.push_back({index, parameters, std::move(actual)});
        }
        if (toolUpdates.empty())
            return false;
        const bool wasDirty = toolDraftChanged;
        toolDraftChanged = false;
        if (!controller->setBendToolAssignments(toolUpdates)) {
            toolDraftChanged = wasDirty;
            return false;
        }
        toolDraftPunchSelected = toolDraftDieSelected = false;
        toolSelection->rememberChoice();
        return true;
    }

    void enterBendingStage(bool applySelection = false) {
        stopPlayback();
        stageSetupIssue.clear();
        stageToolIssueIndex.reset();
        if (controller->hasWork()) {
            if (!controller->isPreparingPreview() && !controller->isPreparingRoute() &&
                !controller->isPreparingDraft() && !controller->session().activeRequest())
                pendingBendStage = controller->session().revision();
            viewingSource = false;
            wantFlat = false;
            propertyTabs->setCurrentIndex(2);
            refreshPreview();
            return;
        }
        pendingBendStage.reset();
        if (!controller->session().document()) {
            propertyTabs->setCurrentIndex(2);
            refreshPreview();
            return;
        }
        if (toolContextId.empty() && controller->session().preferredDieGroove())
            suggestInitialTools();
        const bool committed = commitStageTools();
        if (committed && applySelection) {
            if (const auto previous = scenePreview(); previous && !previous->toolSetup()) {
                beginPreviewReplacement();
                controller->discardBendRoute();
                controller->discardBendPreview();
                viewingDraft = false;
                viewingRoute = false;
                setupAttempt.reset();
            }
        }
        if (!committed)
            stageSetupIssue = toolSelection->geometryIssue().isEmpty()
                                  ? toolSelection->openingIssue()
                                  : toolSelection->geometryIssue();
        if (committed)
            for (auto index : controller->session().orderedBends()) {
                const auto *entry = controller->session().bend(index);
                if (entry && included(entry->review) && !entry->tools) {
                    stageSetupIssue =
                        QStringLiteral("Для гиба B%1 не выбран инструмент.").arg(index + 1);
                    stageToolIssueIndex = index;
                    break;
                }
            }
        if (controller->bendRoute()) {
            viewingRoute = true;
            viewingDraft = false;
        } else if (controller->routeDraft()) {
            viewingDraft = true;
            viewingRoute = false;
        }
        viewingSource = false;
        wantFlat = false;
        propertyTabs->setCurrentIndex(2);
        refreshPreview();
        if (scenePreview() || !stageSetupIssue.isEmpty() || !previewBuilder)
            return;
        const auto key =
            std::pair{controller->session().revision(), controller->session().editRevision()};
        if (setupAttempt == key)
            return;
        setupAttempt = key;
        if (controller->session().document()->metadata().bendAnalysis.bends.size() > 1) {
            routePanel->setWithTools(true);
            routePanel->select(routePanel->selected());
        } else if (preparePreview->isEnabled()) {
            // Keep the existing complete single-bend cycle and its collision/return checks.
            checkTools();
        }
    }

    enum class PartInputAction { Edit, PrepareRadius };

    void editPartInputs(PartInputAction action = PartInputAction::Edit) {
        if (partInputDialog) {
            partInputDialog->raise();
            partInputDialog->activateWindow();
            return;
        }
        if (!controller->session().document() || controller->hasWork())
            return;
        partInputDialog = new PartInputDialog(*controller, window);
        auto *dialog = partInputDialog.data();
        const bool restoreFlatView = wantFlat;
        const bool reopenDrawing = drawingDialog && drawingDialog->isVisible();
        const bool reopenDxf = flatDxfDialog && flatDxfDialog->isVisible();
        const auto revision = controller->session().revision();
        QObject::connect(dialog, &QDialog::finished, window,
                         [this, dialog, revision, restoreFlatView, reopenDrawing, reopenDxf,
                          action](int result) {
                             if (partInputDialog == dialog)
                                 partInputDialog.clear();
                             if (result == QDialog::Accepted) {
                                 if (restoreFlatView)
                                     showFlat();
                                 else if (action == PartInputAction::PrepareRadius)
                                     prepareRadiusSource();
                                 if (controller->session().revision() != revision)
                                     reopenRadiusExports(reopenDrawing, reopenDxf);
                             }
                         });
        dialog->show();
    }
    void showSheetProfile(bool editExisting) {
        if (profileDialog) {
            if (profileDialog->isVisible()) {
                profileDialog->raise();
                profileDialog->activateWindow();
            }
            return;
        }
        const auto &session = controller->session();
        const auto &document = session.document();
        if (!profileBuilder || controller->hasWork() || session.activeRequest() ||
            (editExisting && (!document || !document->metadata().sheetProfile)))
            return;
        const auto source =
            editExisting ? document->metadata().sourcePath : std::filesystem::path{};
        auto editableProfile = editExisting ? document->metadata().sheetProfile : std::nullopt;
        if (editableProfile)
            editableProfile->radiusPolicy = session.sheetProfileRadiusPolicy();
        auto *dialog = new SheetProfileDialog(
            std::move(editableProfile),
            editExisting ? session.unfoldSettings() : core::UnfoldSettings{},
            editExisting ? displayPath(source.stem()) : QStringLiteral("Профиль"), window,
            editExisting ? session.sheetProfileOrientationRadians() : 0.,
            editExisting ? session.preferredDieGroove() : std::nullopt);
        dialog->setToolCatalog(toolSelection->workshopCatalog());
        dialog->setAttribute(Qt::WA_DeleteOnClose, false);
        profileDialog = dialog;
        const auto revision = session.revision();
        QObject::connect(
            dialog, &QDialog::finished, window,
            [this, dialog, editExisting, revision, source](int result) {
                if (result != QDialog::Accepted || controller->session().revision() != revision) {
                    dialog->deleteLater();
                    return;
                }
                const auto name = dialog->profileName().trimmed();
                if (!editExisting && !canDiscard()) {
                    dialog->open();
                    return;
                }
                if (controller->hasWork()) {
                    dialog->setBuildError(QStringLiteral("Дождитесь завершения операции."));
                    dialog->open();
                    return;
                }
                const auto filename = nativePath(name + QStringLiteral(".step"));
                auto profile = dialog->profile();
                const auto settings = dialog->unfoldSettings();
                const auto orientation = dialog->orientationRadians();
                auto preferred = dialog->preferredDieGroove();
                const auto &current = controller->session().document();
                const auto *existing = editExisting ? &*current->metadata().sheetProfile : nullptr;
                if (existing && filename == source.filename() &&
                    existing->thicknessMm == profile.thicknessMm &&
                    existing->lengthMm == profile.lengthMm &&
                    existing->flangeMm == profile.flangeMm && existing->bends == profile.bends) {
                    if (profile.radiusPolicy)
                        controller->setSheetProfileRadiusPolicy(std::move(*profile.radiusPolicy));
                    controller->setSheetProfileOrientationRadians(orientation);
                    if (settings != controller->session().unfoldSettings())
                        controller->setUnfoldSettings(settings);
                    if (controller->setPreferredDieGroove(std::move(preferred)) &&
                        toolContextId.empty())
                        suggestInitialTools(true);
                    dialog->deleteLater();
                    return;
                }
                stopPlayback();
                profileBuilding = true;
                const auto logicalPath = editExisting ? source.parent_path() / filename : filename;
                if (!controller->prepareSheetProfile(
                        profileBuilder, logicalPath, std::move(profile),
                        {settings, editExisting, orientation, std::move(preferred)})) {
                    profileBuilding = false;
                    dialog->setBuildError(QStringLiteral("Дождитесь завершения операции."));
                    dialog->open();
                }
            });
        QObject::connect(controller, &ImportController::stateChanged, dialog,
                         [this, dialog, revision] {
                             if (!profileBuilding || controller->hasWork() ||
                                 controller->session().activeRequest())
                                 return;
                             profileBuilding = false;
                             if (controller->session().revision() != revision) {
                                 dialog->deleteLater();
                                 return;
                             }
                             const auto &failure = controller->session().error();
                             dialog->setBuildError(failure ? errorText(failure->code) : QString{});
                             dialog->setToolTip(failure ? text(failure->detail) : QString{});
                             dialog->open();
                         });
        dialog->open();
    }
    void promptPartInputs(bool newGeometry) {
        // A new request invalidates queued prompts, including a request later cancelled/failed.
        if (controller->session().activeRequest())
            ++inputPromptSerial;
        if (!newGeometry || applyingRadiusVariant || !automaticInputPrompt ||
            !controller->session().document())
            return;
        const auto &session = controller->session();
        if (isPlanarCutCandidate(session.document()->metadata().bendAnalysis))
            return;
        if ((!session.projectPath().empty() || session.document()->metadata().sheetProfile ||
             session.document()->metadata().bendRadiusVariant) &&
            session.hasPartInputs())
            return;
        const auto serial = ++inputPromptSerial;
        const auto revision = session.revision();
        const auto edit = session.editRevision();
        QTimer::singleShot(0, window, [this, serial, revision, edit] {
            const auto &current = controller->session();
            if (automaticInputPrompt && serial == inputPromptSerial &&
                current.revision() == revision && current.editRevision() == edit &&
                !controller->hasWork() && !current.activeRequest())
                editPartInputs();
        });
    }
    void scheduleFlatPrefetch() {
        const auto &s = controller->session();
        if (!flatBuilder || !viewer->isReady() || !s.hasPartInputs() || controller->hasWork() ||
            propertyTabs->currentIndex() != 0)
            return;
        const auto inputs =
            std::pair{s.revision(), FlatPatternRequest{s.unfoldSettings(), s.manualThicknessMm()}};
        if (scheduledFlatPrefetch == inputs)
            return;
        scheduledFlatPrefetch = inputs;
        // The native source presentation redraws synchronously before publication. Give
        // the event loop a short window for the first input before starting optional CAD.
        QTimer::singleShot(350, window, [this, inputs] {
            if (scheduledFlatPrefetch != inputs)
                return;
            const auto &current = controller->session();
            if (current.revision() != inputs.first || !viewer->isReady() ||
                propertyTabs->currentIndex() != 0 || controller->hasWork() ||
                FlatPatternRequest{current.unfoldSettings(), current.manualThicknessMm()} !=
                    inputs.second) {
                scheduledFlatPrefetch.reset();
                return;
            }
            controller->prefetchFlatPattern(flatBuilder);
        });
    }
    void prepareRadiusSource() {
        if (!controller->session().hasPartInputs()) {
            editPartInputs(PartInputAction::PrepareRadius);
        } else if (flatBuilder && !controller->flatPattern()) {
            controller->prepareFlatPattern(flatBuilder);
        }
    }

    void showFlat() {
        const auto flat = controller->flatPattern();
        if (!flat && (!flatBuilder || !controller->canPrepareFlatPattern()))
            return;
        if (!controller->session().hasPartInputs()) {
            refreshFlat();
            editPartInputs();
            return;
        }
        stopPlayback();
        previewReplacement.reset();
        viewingSource = true;
        wantFlat = true;
        if (displayedPreview) {
            displayedPreview.reset();
            (void)viewer->endBendPreview();
        }
        if (flat) {
            refreshPreview();
            refreshFlat();
        } else {
            controller->prepareFlatPattern(flatBuilder);
        }
    }
    void refreshFlat() {
        const auto &s = controller->session();
        const auto document = s.document();
        const bool planar = document && isPlanarCutCandidate(document->metadata().bendAnalysis);
        const bool tube = document && document->metadata().confirmedTubeProfile;
        const bool canViewFlat = document && !planar && !tube;
        const bool editable = document && !controller->hasWork();
        const auto crossBendCutouts = controller->crossBendCutouts();
        const bool allowCrossBendCutouts = controller->allowCrossBendCutouts();
        const bool offerCrossBendCutouts =
            document && !planar && !s.activeRequest() && crossBendCutouts != 0;
        ignoreCrossBendCutouts->setVisible(offerCrossBendCutouts);
        ignoreCrossBendCutouts->setEnabled(offerCrossBendCutouts && editable && flatBuilder &&
                                           s.hasPartInputs());
        ignoreCrossBendCutouts->setChecked(allowCrossBendCutouts);
        const auto inputs = partInputsSummary(s, canViewFlat);
        editInputs->setText(inputs + QStringLiteral("  ›"));
        editInputs->setToolTip(inputs);
        editInputs->setAccessibleDescription(inputs);
        editInputs->setMinimumHeight(canViewFlat ? 46 : 32);
        editInputs->setVisible(document != nullptr);
        editInputs->setEnabled(editable);
        const auto flat = controller->flatPattern();
        if (!flat && !controller->isPreparingFlatPattern())
            wantFlat = false;
        flatAction->setEnabled(canViewFlat &&
                               (flat || (flatBuilder && controller->canPrepareFlatPattern() &&
                                         (!wantFlat || !controller->isPreparingFlatPattern()))));
        flatAction->setText(controller->isPreparingFlatPattern()
                                ? QStringLiteral("Готовим развёртку…")
                            : flat ? QStringLiteral("Показать развёртку")
                            : !s.hasPartInputs() ? QStringLiteral("Развёртка: исходные данные…")
                                                 : QStringLiteral("Подготовить развёртку"));
        partViewSwitch->setVisible(canViewFlat);
        flatButton->setEnabled(flatAction->isEnabled());
        flatButton->setToolTip(flatAction->text());
        (wantFlat ? flatButton : flatSource)->setChecked(true);
        if (checkFlatButton) {
            checkFlatButton->setText(flatAction->text());
            checkFlatButton->setEnabled(flatAction->isEnabled());
        }
        if (flatDxfAction) {
            const bool ready = bool(controller->dxfFlatPattern());
            const bool bent = document && !document->metadata().bendAnalysis.bends.empty();
            const bool failed = !ready && (flat || controller->flatPatternError().has_value());
            const bool canExport = controller->canPrepareFlatPattern();
            flatDxfAction->setEnabled(
                !controller->isBendRadiusEditing() &&
                (flatDxfDialog ||
                 (canExport && (planar ? ready || (flatBuilder && !failed &&
                                                   !controller->isPreparingFlatPattern())
                                       : ready && s.hasPartInputs()))));
            flatDxfAction->setStatusTip(
                !document ? QStringLiteral("Откройте деталь")
                : crossBendCutouts ? QStringLiteral("Контуры отверстий на гибе требуют проверки")
                : failed ? QStringLiteral("Контуры резки недоступны")
                : planar && !ready && controller->isPreparingFlatPattern()
                    ? QStringLiteral("Проверяем контур резки…")
                : planar ? QStringLiteral("Деталь без гибов")
                : !bent  ? QStringLiteral("Контуры резки недоступны")
                : !s.hasPartInputs() ? QStringLiteral("Задайте материал и толщину")
                : ready ? QStringLiteral("Контуры для резки")
                : controller->isPreparingFlatPattern() ? QStringLiteral("Готовим развёртку…")
                                                       : QStringLiteral("Нужна готовая развёртка"));
        }
        if (displayedFlat && !flat) {
            (void)viewer->endBendPreview();
            displayedFlat.reset();
        }
        QString status, details;
        if (!planar && controller->isPreparingFlatPattern())
            status = allowCrossBendCutouts
                         ? QStringLiteral("Пересчитываем развёртку с заполненными отверстиями…")
                         : QStringLiteral("Раскладываем стенки и проверяем полный контур…");
        else if (const auto flatError = controller->flatPatternError(); !planar && flatError) {
            if (flatError->code == FlatPatternErrorCode::ThicknessConflict)
                status = QStringLiteral("Толщина отличается от CAD.");
            else if (flatError->code == FlatPatternErrorCode::MissingMaterial)
                status = QStringLiteral("Выберите материал или свой K.");
            else if (offerCrossBendCutouts)
                status = allowCrossBendCutouts
                             ? QStringLiteral("Не удалось построить развёртку с заполненными "
                                              "отверстиями на гибе.")
                             : QStringLiteral("Отверстий на гибе — %1. Контуры требуют проверки.")
                                   .arg(crossBendCutouts);
            else
                status = QStringLiteral("Развёртка этой формы пока не поддерживается.");
            details = text(flatError->detail);
        } else if (canViewFlat && wantFlat && flat) {
            QString displayError;
            if (displayedFlat != flat) {
                displayError = viewer->presentFlatPattern(flat, s.revision());
                if (displayError.isEmpty()) {
                    displayedFlat = flat;
                    viewer->setDimensionsVisible(true);
                }
            }
            const auto &statusFlat = displayedFlat ? displayedFlat : flat;
            const auto &info = statusFlat->info();
            const auto bendCount = statusFlat != flat || info.ignoredCrossBendCutouts
                                       ? info.bends.size()
                                       : bendRows.size();
            status = QStringLiteral(
                         "Расчётная развёртка %1 × %2 мм · t %3 · гибов %4\nСвободная гибка · %5")
                         .arg(number(info.bounds.maximum.x - info.bounds.minimum.x),
                              number(info.bounds.maximum.y - info.bounds.minimum.y),
                              number(info.thicknessMm))
                         .arg(bendCount)
                         .arg(info.settings.manualK ? QStringLiteral("K задан вручную")
                                                    : QStringLiteral("справочник Wiz Parts v1"));
            details =
                QStringLiteral("Теоретический расчёт без калибровки станка. Координаты линий гибов "
                               "— от края заготовки, не X упора.");
            if (info.ignoredCrossBendCutouts && info.cutProfile) {
                status += QStringLiteral("\nКонтуры отверстий проверены для DXF (%1 шт.).")
                              .arg(info.ignoredCrossBendCutouts);
                details += QStringLiteral(" Проверка относится к контурам резки.");
            } else if (info.ignoredCrossBendCutouts) {
                status += QStringLiteral("\nВлияние отверстий на гибку не учтено (%1 шт.).")
                              .arg(info.ignoredCrossBendCutouts);
                details += QStringLiteral(" Для расчёта использована копия с заполненными "
                                          "отверстиями. Контуры на гибе показаны условно.");
            } else if (info.cutoutsIgnored) {
                status +=
                    QStringLiteral("\nОтверстия показаны; их влияние на гибку не учитывается.");
                details += QStringLiteral(" Проверена отдельная копия без замкнутых вырезов. "
                                          "Форма вырезов в зоне гиба показана условно.");
            }
            for (const auto &b : info.bends)
                details += QStringLiteral("\nB%1: Ri %2 · K %3 · BA %4 мм · L %5 мм")
                               .arg(b.bendIndex + 1, 2, 10, QLatin1Char('0'))
                               .arg(number(b.radiusMm), compactValue(b.k), number(b.allowanceMm),
                                    number(b.lengthMm()));
            if (!displayError.isEmpty()) {
                status =
                    QStringLiteral("Развёртка рассчитана; ошибка показа: %1").arg(displayError);
                details.prepend(displayedFlat ? QStringLiteral("Во вьюпорте прежняя развёртка. ")
                                              : QStringLiteral("Параметры расчётной развёртки. "));
            }
        } else if (offerCrossBendCutouts && !flat) {
            status = QStringLiteral("Отверстия на гибе требуют проверки.");
        } else if (canViewFlat && !s.hasPartInputs()) {
            status = QStringLiteral("Укажите материал и толщину для развёртки.");
        }
        flatStatus->setText(status);
        flatStatus->setToolTip(details);
        flatStatus->setVisible(!status.isEmpty());
        if (checkFlatStatus) {
            checkFlatStatus->setVisible(displayedFlat || controller->isPreparingFlatPattern() ||
                                        controller->flatPatternError().has_value());
            checkFlatStatus->setText(status);
            checkFlatStatus->setToolTip(details);
        }
        if (checkFlatButton)
            checkFlatButton->setVisible(displayedFlat != nullptr);
        if (checkFlatSource)
            checkFlatSource->setVisible(displayedFlat != nullptr);
        if (radiusPanel)
            radiusPanel->refresh(wantFlat && displayedFlat);
    }

    void applyBendRadiusVariant() {
        const bool reopenDrawing = drawingDialog && drawingDialog->isVisible();
        const bool reopenDxf = flatDxfDialog && flatDxfDialog->isVisible();
        const auto &proposal = controller->bendRadiusProposal();
        const auto *verified = proposal ? std::get_if<BendRadiusVariant>(&*proposal) : nullptr;
        const bool cornerChanged = verified && verified->cornerChange;
        const QScopedValueRollback applying(applyingRadiusVariant, true);
        if (controller->applyBendRadiusVariant()) {
            reopenRadiusExports(reopenDrawing, reopenDxf);
            if (cornerChanged)
                window->statusBar()->showMessage(QStringLiteral("Подрезка угла пересчитана."),
                                                 4500);
        }
    }

    void reopenRadiusExports(bool reopenDrawing, bool reopenDxf) {
        if (drawingDialog)
            drawingDialog->reject();
        if (flatDxfDialog)
            flatDxfDialog->reject();
        if (!reopenDrawing && !reopenDxf)
            return;
        const auto revision = controller->session().revision();
        QTimer::singleShot(0, window, [this, revision, reopenDrawing, reopenDxf] {
            if (controller->session().revision() != revision)
                return;
            if (reopenDxf)
                flatDxfAction->trigger();
            if (reopenDrawing)
                drawingAction->trigger();
        });
    }

    void refreshWorkflow() {
        const auto &session = controller->session();
        const auto &document = session.document();
        const auto row = selectedSourceBend();
        const auto *entry = row < 0 ? nullptr : session.bend(static_cast<std::size_t>(row));
        const auto preview = scenePreview();
        const auto tools = toolSelection->parameters();
        const bool chosen =
            tools && (toolSelection->usesCatalog() || toolDraftChanged || (entry && entry->tools));
        partName->setText(document ? partDisplayName(document->metadata())
                                   : QStringLiteral("Перетащите STEP/STP или .bend в окно"));
        partReadiness->setText(checkBlocker);
        partReadiness->setVisible(document && !document->metadata().confirmedTubeProfile &&
                                  !isPlanarCutCandidate(document->metadata().bendAnalysis) &&
                                  !checkBlocker.isEmpty() &&
                                  (!bendGeometryCheckable || !matchingBendThickness || !entry ||
                                   !included(entry->review)));
        projectState->setVisible(document &&
                                 (session.modified() || !session.projectPath().empty()));
        const bool hasBendDetails =
            bendModel->rowCount() > 0 || !session.bendBindings().unresolved.empty();
        partBendsTitle->setText(bendRows.empty()
                                    ? QStringLiteral("Зоны гиба")
                                    : QStringLiteral("Гибы · %1").arg(bendRows.size()));
        partBendsTitle->setVisible(hasBendDetails);
        bendList->setVisible(bendModel->rowCount() > 0);
        editBend->setVisible(document && (row >= 0 || !session.bendBindings().unresolved.empty()));
        const bool radiusPending = controller->isBendRadiusEditing();
        editBend->setEnabled(!controller->hasWork() && !radiusPending);
        partPrimary->setEnabled(!controller->hasWork() && !radiusPending);
        processNavigation->setStageEnabled(1, !radiusPending);
        processNavigation->setStageEnabled(2, !radiusPending);
        partPrimary->setVisible(!document ||
                                (!document->metadata().confirmedTubeProfile &&
                                 !isPlanarCutCandidate(document->metadata().bendAnalysis)));
        partPrimary->setToolTip(chosen ? toolSelection->summary() : QString{});
        partPrimary->setText(document ? QStringLiteral("К инструменту →")
                                      : QStringLiteral("Открыть деталь…"));
        const bool drawnPart = document && document->metadata().sheetProfile.has_value();
        const bool canDraw = profileBuilder && !controller->hasWork();
        profileAction->setEnabled(canDraw);
        profileButton->setVisible(profileBuilder && (!document || drawnPart));
        profileButton->setEnabled(canDraw);
        profileButton->setText(drawnPart ? QStringLiteral("Редактировать профиль…")
                                         : QStringLiteral("Нарисовать профиль…"));
        const auto bendCount = document ? document->metadata().bendAnalysis.bends.size() : 0;
        processNavigation->setStageStatus(0, partStageStatus(session, bendRows.size()));
        if (document && bendCount > 1 && !toolContextId.empty()) {
            const auto assigned =
                std::count_if(bendRows.begin(), bendRows.end(), [&](const auto &stroke) {
                    return std::all_of(stroke.begin(), stroke.end(), [&](auto index) {
                        const auto *strokeBend = session.bend(index);
                        return strokeBend && strokeBend->tools.has_value();
                    });
                });
            processNavigation->setStageStatus(
                1, QStringLiteral("По гибам: %1 из %2").arg(assigned).arg(bendRows.size()));
        } else
            processNavigation->setStageStatus(1, chosen && document
                                                     ? toolSelection->shortSummary()
                                                     : QStringLiteral("Выбрать пару"));
        const auto bendingStatus =
            controller->isPreparingDraft() ? QStringLiteral("Проверяем столкновения…")
            : viewingDraft && controller->routeDraft() ? QStringLiteral("Ручной порядок")
            : controller->isPreparingRoute() ? QStringLiteral("Подбираем порядок…")
            : controller->bendRoute() && controller->bendRoute()->partialEndSupport
                ? QStringLiteral("Торцевые подрезы")
            : scenePreview() && scenePreview()->hasPartialEndSupport()
                ? QStringLiteral("Торцевые подрезы")
            : controller->bendRoute()
                ? QStringLiteral("Порядок: %1 шагов").arg(controller->bendRoute()->steps.size())
            : controller->isPreparingPreview() ? QStringLiteral("Проверяем…")
            : !document                        ? QStringLiteral("Нужна деталь")
            : document->metadata().bendAnalysis.bends.empty() ? QStringLiteral("Нет гибов")
            : !entry                 ? QStringLiteral("Выберите гиб")
            : !bendGeometryCheckable ? QStringLiteral("Проверка недоступна")
            : !matchingBendThickness || !included(entry->review) ? QStringLiteral("Нужно уточнение")
            : controller->bendPreviewError() || controller->bendRouteError() ||
                    !previewDisplayError.isEmpty()
                ? QStringLiteral("Есть проблема")
            : preview && preview->pressMotion() ? QStringLiteral("Проверено в модели")
            : preview ? QStringLiteral("Просмотр подготовлен")
            : !chosen ? QStringLiteral("Нужен инструмент")
                      : QStringLiteral("Нужна проверка");
        const auto activeBends =
            std::count_if(bendRows.begin(), bendRows.end(), [&](const auto &stroke) {
                return std::all_of(stroke.begin(), stroke.end(), [&](auto index) {
                    const auto *strokeBend = session.bend(index);
                    return strokeBend && included(strokeBend->review);
                });
            });
        processNavigation->setStageStatus(
            2, document ? QStringLiteral("Гибов: %1 · %2").arg(activeBends).arg(bendingStatus)
                        : bendingStatus);
        const bool checking = propertyTabs->currentIndex() == 2 && !viewingSource;
        const bool transport =
            checking && (preview || previewReplacement || controller->isPreparingPreview() ||
                         controller->isPreparingDraft());
        playbackControls->setVisible(transport);
        operationOverlay->setVisible(checking && (transport || (document && bendCount > 1)));
        if (bendMessages)
            bendMessages->setActive(checking && document && !viewingSource && !wantFlat);
    }

    void showPlaybackPanel() {
        playbackControls->show();
        operationOverlay->show();
    }
    void refreshPlaybackAction() {
        const bool playing =
            playback->isActive() || (draftAutoPlay && controller->isPreparingDraft());
        viewer->setAnimationRunning(playing);
        const auto action = playing ? QStringLiteral("Пауза") : QStringLiteral("Воспроизвести");
        const auto &icon = playbackIcons[playing ? 1 : 0];
        if (playBend->icon().cacheKey() != icon.cacheKey())
            playBend->setIcon(icon);
        if (playBend->accessibleName() != action)
            playBend->setAccessibleName(action);
        const auto context = bendFrame->toolTip();
        if (!playing)
            playBend->setAccessibleDescription(context);
        playBend->setToolTip(context.isEmpty() ? action : action + QLatin1Char('\n') + context);
    }
    void startPlayback() {
        viewer->setBendToolPicking(false);
        viewer->setBendPlacementHandle(false);
        playback->start();
        refreshPlaybackAction();
    }
    void stopPlayback() {
        const bool wasPlaying = playback->isActive();
        playback->stop();
        viewer->finishReposition();
        refreshPlaybackAction();
        if (wasPlaying)
            refreshPlacementEditor();
    }
    void advancePlaybackStep() {
        const QScopedValueRollback advancing(advancingPlayback, true);
        routePanel->select(routePanel->selected() + 1);
    }
    void startDraftReposition() {
        if (!draftAutoPlay || !viewingDraft || viewingSource || propertyTabs->currentIndex() != 2 ||
            !previewReplacement || !previewReplacement->reposition || !previewReplacement->frame ||
            previewReplacement->editRevision != controller->session().editRevision())
            return;
        if (const auto &pose = controller->routeDraftPose())
            viewer->startDraftReposition(*pose, controller->session().revision());
    }
    static bool canChainDraft(const application::RouteDraftPtr &draft) {
        // A small nominal deficit affects only playback continuity. It does
        // not certify end support or bridge gaps between sections.
        constexpr double playbackLengthAllowanceMm = .5;
        return draft && (!draft->toolLengths ||
                         (draft->request.step > 0 && draft->checkedToolPositions > 0 &&
                          draft->toolLengths->coversBend(playbackLengthAllowanceMm)));
    }
    void prefetchDraftStep() {
        if (!viewingDraft || viewingSource || placementEdit || propertyTabs->currentIndex() != 2 ||
            !previewDisplayError.isEmpty() || shortToolPlaybackBlocked())
            return;
        if (const auto draft = controller->routeDraft();
            !canChainDraft(draft) ||
            draft->request.step != static_cast<std::size_t>(routePanel->selected()))
            return;
        const auto preview = scenePreview();
        if (!preview)
            return;
        // A known stop cannot reach the next step. Do not spend CAD time past that stop.
        for (std::size_t frame = 0; frame < preview->frameCount(); ++frame)
            if (collisionAt(preview, frame))
                return;
        controller->prefetchNextRouteDraft(previewBuilder);
    }
    bool shortToolPlaybackBlocked() const {
        const auto draft = viewingDraft ? controller->routeDraft() : nullptr;
        return draft && draft->toolLengths && draft->request.step == 0;
    }
    static bool collisionAt(const application::BendPreviewPtr &preview, std::size_t frame) {
        return preview &&
               (preview->collisionAtFrame(frame) || preview->machineCollisionAtFrame(frame));
    }
    void refreshPlaybackAvailability(const application::BendPreviewPtr &preview) {
        const bool lengthBlocked = shortToolPlaybackBlocked();
        if (lengthBlocked) {
            controller->cancelRouteDraftPrefetch();
            stopPlayback();
            draftAutoPlay = false;
        }
        const bool animated =
            preview && (preview->frameCount() > 1 || preview->unverifiedDraft() || viewingRoute);
        const bool awaiting = draftAutoPlay && viewingDraft && controller->isPreparingDraft();
        playBend->setEnabled(
            !placementEdit &&
            (awaiting || (animated && !lengthBlocked && !viewingSource && !controller->hasWork() &&
                          previewDisplayError.isEmpty() && stageSetupIssue.isEmpty() &&
                          !collisionAt(preview, static_cast<std::size_t>(bendFrame->value())))));
        playbackSpeedControls->setEnabled(playBend->isEnabled());
    }
    void setFrameText(const QString &text) {
        frameLabel->setText(text);
        const auto tooltip = shortToolPlaybackBlocked()
                                 ? QStringLiteral("Инструмент короче линии гиба. Подберите секции "
                                                  "или откройте нужный шаг для просмотра.")
                                 : text;
        bendFrame->setToolTip(tooltip);
        refreshPlaybackAction();
    }
    std::optional<std::size_t> selectedOperationIndex() const {
        if (const auto route = controller->bendRoute();
            viewingRoute && route && routePanel->selected() > 0 &&
            routePanel->operation() < route->steps.size())
            return route->steps[routePanel->operation()].bendIndex;
        if (controller->session().document() &&
            controller->session().document()->metadata().bendAnalysis.bends.size() > 1)
            return routePanel->selectedBend();
        const auto row = selectedSourceBend();
        return row >= 0 ? std::optional{static_cast<std::size_t>(row)} : std::nullopt;
    }
    bool blankSetupSelected() const {
        return (viewingRoute || viewingDraft) && routePanel->selected() == 0;
    }
    std::optional<std::size_t> selectedPunchIndex() const {
        if (!blankSetupSelected())
            return selectedOperationIndex();
        if (const auto route = controller->bendRoute();
            viewingRoute && route && !route->steps.empty())
            return route->steps.front().bendIndex;
        const auto indices = controller->session().orderedBends();
        return indices.empty() ? std::nullopt : std::optional{indices.front()};
    }
    std::vector<std::size_t> selectedJointBends(bool includeBlank = false) const {
        if (!includeBlank && routePanel->selected() <= 0)
            return {};
        const auto route = controller->bendRoute();
        if (viewingRoute && route && routePanel->selected() > 0 &&
            routePanel->operation() < route->steps.size()) {
            const auto &step = route->steps[routePanel->operation()];
            if (step.additionalBends.empty())
                return {};
            std::vector<std::size_t> result{step.bendIndex};
            for (const auto &member : step.additionalBends)
                result.push_back(member.bendIndex);
            return result;
        }
        const auto &session = controller->session();
        if (session.document()) {
            auto strokes = session.bendStrokes(session.orderedBends());
            const auto index = routePanel->operation();
            if (index < strokes.size() && strokes[index].size() > 1)
                return std::move(strokes[index]);
        }
        return {};
    }
    void closePlacementEditor() {
        placementEdit.reset();
        viewer->setBendPlacement(false);
    }
    bool canPickSceneTool(const application::BendPreviewPtr &preview) const {
        return propertyTabs->currentIndex() == 2 && !viewingSource && !wantFlat && preview &&
               preview->toolSetup() && preview == displayedPreview && previewDisplayError.isEmpty();
    }
    bool canEditInstallation(const application::BendPreviewPtr &preview) const {
        return canPickSceneTool(preview) && !blankSetupSelected() &&
               (!preview->pressMotion() || routePanel->selected() > 0) &&
               selectedOperationIndex().has_value();
    }
    void openRouteTools(std::optional<core::ToolKind> kind = {},
                        std::optional<std::size_t> piece = {}) {
        const auto &session = controller->session();
        const auto document = session.document();
        if (!document || propertyTabs->currentIndex() != 2 || controller->hasWork() ||
            placementEdit || toolDraftChanged)
            return;
        const int step = routePanel->selected();
        const bool all = step == 0;
        const auto &analysis = document->metadata().bendAnalysis;
        const auto order = session.orderedBends();
        auto strokes = session.bendStrokes(order);
        const auto route = controller->bendRoute();
        if (viewingRoute && route) {
            strokes.clear();
            for (const auto &operation : route->steps) {
                strokes.push_back({operation.bendIndex});
                for (const auto &member : operation.additionalBends)
                    strokes.back().push_back(member.bendIndex);
            }
        }
        const auto operation = routePanel->operation();
        if (operation >= strokes.size() || strokes[operation].empty())
            return;
        const auto representative = strokes[operation].front();
        std::vector<std::size_t> scope;
        double span = 0, maximumThickness = 0;
        for (std::size_t i = 0; i < strokes.size(); ++i) {
            if (!all && i != operation)
                continue;
            for (const auto index : strokes[i])
                if (included(session.bend(index)->review)) {
                    scope.push_back(index);
                    maximumThickness =
                        std::max(maximumThickness, analysis.bends[index].thicknessMm);
                }
            span = std::max(span, application::routeStrokeLengthMm(analysis, strokes[i]));
        }
        if (scope.empty())
            return;
        const auto toTools = [](const auto &entry) -> RouteToolDialog::Changes {
            if (!entry.catalogTools)
                return {};
            const auto &a = *entry.catalogTools;
            return {RouteToolDialog::Tool{a.punch, a.punchAssembly, 0, a.punchReversed},
                    RouteToolDialog::Tool{a.die, a.dieAssembly, a.groove}};
        };
        const auto displayed = toTools(*session.bend(representative));
        std::array<bool, 2> mixed{};
        for (const auto index : scope) {
            const auto tools = toTools(*session.bend(index));
            for (std::size_t i = 0; i < mixed.size(); ++i)
                mixed[i] |= tools[i] != displayed[i];
        }
        const auto identity = std::pair{session.revision(), session.editRevision()};
        const auto current = [&] {
            return identity == std::pair{session.revision(), session.editRevision()} &&
                   propertyTabs->currentIndex() == 2 && routePanel->selected() == step &&
                   !controller->hasWork();
        };
        std::vector<application::BendToolUpdate> toolUpdates;
        RouteToolDialog dialog(
            window, all ? QStringLiteral("Все гибы") : QStringLiteral("Шаг %1").arg(step),
            toolSelection->workshopCatalog(), displayed, mixed, span, maximumThickness,
            toolSelection->maximumSegmentGapMm(), true,
            [&](const RouteToolDialog::Changes &changes) {
                if (!current())
                    return QStringLiteral("Деталь изменилась. Откройте оснастку заново.");
                toolUpdates.clear();
                toolUpdates.reserve(scope.size());
                for (const auto index : scope) {
                    const auto &entry = *session.bend(index);
                    auto a = entry.catalogTools.value_or(core::ToolAssignment{});
                    if (!entry.catalogTools && entry.tools) {
                        a.clearanceMm = entry.tools->clearanceMm;
                        a.machineModel = entry.tools->machineModel;
                        a.backgauge = entry.tools->backgauge;
                    }
                    if (const auto &punch = changes[0]) {
                        if (a.punch != punch->profile)
                            a.punchReversed = punch->reversed;
                        a.punch = punch->profile;
                        a.punchAssembly = punch->assembly;
                    }
                    if (const auto &die = changes[1]) {
                        a.die = die->profile;
                        a.dieAssembly = die->assembly;
                        a.groove = die->groove;
                    }
                    if (a.punch.id.empty() || a.die.id.empty())
                        return QStringLiteral("Выберите пуансон и матрицу.");
                    if (!core::hasLibraryProfile(a.punch) || !core::hasLibraryProfile(a.die))
                        return QStringLiteral("Выберите рабочие профили из библиотеки.");
                    if (!core::toolLength(a.punch, a.punchAssembly) ||
                        !core::toolLength(a.die, a.dieAssembly))
                        return QStringLiteral("Подберите секции.");
                    a.useDrawingGeometry = true;
                    const auto issue = ToolSelectionWidget::profileIssue(
                        a.die, a.groove, analysis.bends[index].thicknessMm);
                    if (!issue.isEmpty())
                        return issue;
                    const auto tools = core::toolParameters(a);
                    if (!tools)
                        return QStringLiteral("Проверьте параметры оснастки.");
                    toolUpdates.push_back({index, tools, std::move(a)});
                }
                return QString{};
            });
        if (kind)
            dialog.openFor(*kind, piece);
        stopPlayback();
        const auto decision = dialog.exec();
        if (!current())
            return;
        if (decision == RouteToolDialog::Advanced) {
            if (!all)
                editRouteTool(representative);
            else if (setToolContext(std::nullopt))
                propertyTabs->setCurrentIndex(3);
            return;
        }
        if (decision != QDialog::Accepted || toolUpdates.empty())
            return;
        beginPreviewReplacement();
        if (!controller->setBendToolAssignments(toolUpdates) ||
            session.editRevision() == identity.second)
            return;
        routePanel->select(step, false);
        if (analysis.bends.size() > 1) {
            prepareManualDraft();
        } else {
            viewingRoute = false;
            viewingDraft = false;
            viewingSource = false;
            wantFlat = false;
            if (controller->prepareBendPreview(representative, false, previewBuilder,
                                               BendPreviewMode::ToolMotion,
                                               toolSelection->maximumEndSupportLossMm()))
                showPlaybackPanel();
        }
    }
    void refreshPlacementEditor() {
        const auto &session = controller->session();
        if (placementEdit && placementEdit->checking && !controller->isPreparingRoute()) {
            if (const auto &failure = controller->placementCheckError()) {
                const auto reason = routeFailureReason(*failure).trimmed();
                returnToVerifiedPlacement(
                    reason.isEmpty() ? QStringLiteral("Положение не подтверждено.") : reason);
            } else if (controller->bendRoute() &&
                       session.editRevision() != placementEdit->editRevision) {
                acceptedPlacementBend = placementEdit->bend;
                closePlacementEditor();
                routePanel->setWithTools(true);
                viewingRoute = true;
                viewingDraft = false;
                positionedPreview.reset();
            } else {
                closePlacementEditor();
            }
        }
        const auto preview = scenePreview();
        const bool available = canEditInstallation(preview);
        if (placementEdit && (!available || placementEdit->preview != preview ||
                              placementEdit->revision != session.revision() ||
                              placementEdit->editRevision != session.editRevision() ||
                              selectedOperationIndex() != std::optional{placementEdit->bend} ||
                              bendFrame->value() != 0))
            closePlacementEditor();
        const bool idle = !controller->hasWork() && !playback->isActive();
        viewer->setBendToolPicking(canPickSceneTool(preview) && idle && !placementEdit);
        const bool initialFrame =
            available && displayedPreviewFrame == 0 && bendFrame->value() == 0;
        if (!initialFrame || placementNotice.preview != preview ||
            placementNotice.bend != selectedOperationIndex())
            placementNotice = {};
        const bool handle = initialFrame && idle;
        if (!placementEdit) {
            viewer->setBendPlacementHandle(handle, handle ? placementNotice.message : QString{});
            return;
        }
        const double offset = placementEdit->offsetMm;
        const auto coverage = placementEdit->coverage.at(offset);
        viewer->setBendPlacement(true, offset - preview->workpieceOffsetMm(), coverage.uncovered);
        if (placementEdit->checking) {
            viewer->setBendPlacementHandle(false, QStringLiteral("Проверяем положение…"));
            return;
        }
        auto hint = QStringLiteral("Смещение %1 мм").arg(number(offset));
        if (coverage.missingMm[0] > 0)
            hint += QStringLiteral("\nВне матрицы %1 мм")
                        .arg(nonzeroMeasurementText(coverage.missingMm[0]));
        if (coverage.missingMm[1] > 0)
            hint += QStringLiteral("\nВне пуансона %1 мм")
                        .arg(nonzeroMeasurementText(coverage.missingMm[1]));
        viewer->setBendPlacementHandle(handle, hint);
    }
    void returnToVerifiedPlacement(const QString &message) {
        placementNotice = {placementEdit->preview, placementEdit->bend, message};
        closePlacementEditor();
    }
    void beginPlacementEdit() {
        const auto preview = scenePreview();
        const auto index = selectedOperationIndex();
        if (placementEdit || !canEditInstallation(preview) || !index || controller->hasWork() ||
            bendFrame->value() != 0 || displayedPreviewFrame != 0 || playback->isActive() ||
            viewer->isRepositioning())
            return;
        placementNotice = {};
        controller->cancelRouteDraftPrefetch();
        const auto &session = controller->session();
        const auto *bend = session.bend(*index);
        const auto *assignment = bend && bend->catalogTools ? &*bend->catalogTools : nullptr;
        const double offset = preview->workpieceOffsetMm();
        const double limit = std::min(
            1.e6, std::max(std::abs(offset),
                           (preview->model().widthMm + preview->toolSetup()->tools.lengthMm) / 2));
        placementEdit = PlacementEdit{session.revision(),
                                      session.editRevision(),
                                      *index,
                                      preview,
                                      BendPlacementCoverage::prepare(*preview, assignment),
                                      offset,
                                      limit};
        refreshPreview();
    }
    void finishPlacementDrag() {
        if (!placementEdit || placementEdit->checking)
            return;
        const auto &session = controller->session();
        const auto &edit = *placementEdit;
        if (controller->hasWork() || session.revision() != edit.revision ||
            session.editRevision() != edit.editRevision || scenePreview() != edit.preview ||
            selectedOperationIndex() != std::optional{edit.bend} ||
            edit.offsetMm == edit.preview->workpieceOffsetMm()) {
            closePlacementEditor();
            refreshPreview();
            return;
        }
        auto stroke = selectedJointBends();
        if (stroke.empty())
            stroke.push_back(edit.bend);
        application::BendRouteRequest request;
        request.withTools = true;
        request.manualExtraction = controller->bendRoute()
                                       ? controller->bendRoute()->manualExtraction
                                       : viewingDraft || edit.preview->manualExtraction();
        request.allowPartialEndSupport = true;
        request.maximumEndSupportLossMm = viewingDraft ? toolSelection->maximumEndSupportLossMm()
                                                       : edit.preview->endSupportLimitMm();
        request.maximumChecks = 512;
        request.maximumTimeMs = 120000;
        for (const auto index : session.orderedBends()) {
            const auto *entry = session.bend(index);
            const auto target = session.bendTarget(index);
            if (!entry || !target || !entry->tools ||
                !ToolSelectionWidget::assignmentIssue(entry->catalogTools).isEmpty()) {
                returnToVerifiedPlacement(
                    QStringLiteral("Для гиба B%1 нужна оснастка.").arg(index + 1));
                refreshPreview();
                return;
            }
            const double offset = std::find(stroke.begin(), stroke.end(), index) != stroke.end()
                                      ? edit.offsetMm
                                      : entry->workpieceOffsetMm;
            request.operations.push_back({entry->id, index, *target, entry->tools,
                                          entry->catalogTools, entry->workpieceReversed, offset,
                                          entry->strokePartition});
        }
        lastRouteAutomatic = false;
        placementEdit->checking = true;
        if (!controller->prepareBendRoute(std::move(request), previewBuilder, true)) {
            returnToVerifiedPlacement(QStringLiteral("Проверку установки не удалось запустить."));
            refreshPreview();
        }
    }
    void beginPreviewReplacement(bool preserveFrame = false) {
        manualDraftWarmup.stop();
        warmDraftAfterSelection = false;
        if (previewReplacement && !advancingPlayback)
            previewReplacement->reposition = false;
        if (!viewingSource && displayedPreview && !previewReplacement) {
            previewReplacement = PreviewReplacement{controller->session().document(),
                                                    controller->session().revision(),
                                                    controller->session().editRevision(),
                                                    displayedPreview,
                                                    displayedPreviewFrame,
                                                    preserveFrame,
                                                    advancingPlayback};
            stopPlayback();
            setFrameText({});
        }
    }
    void toggleWorkpieceOrientation() {
        const auto index = selectedPunchIndex(); // Blank uses the first operation's installation.
        if (!index || controller->hasWork())
            return;
        const auto *entry = controller->session().bend(*index);
        if (!entry)
            return;
        const bool reversed = !entry->workpieceReversed;
        const bool multiple =
            controller->session().document()->metadata().bendAnalysis.bends.size() > 1;
        const int step = routePanel->selected();
        const auto joint = selectedJointBends(true);
        const auto oldRoute = controller->bendRoute();
        beginPreviewReplacement(true);
        stopPlayback();
        if (!joint.empty()) {
            for (const auto member : joint)
                if (!controller->setBendWorkpieceOrientation(
                        member, oldRoute && step > 0
                                    ? !controller->session().bend(member)->workpieceReversed
                                    : reversed))
                    return;
            if (oldRoute)
                prepareRoute(false, oldRoute->withTools);
            else
                refreshOrientedDraft(step);
            return;
        }
        if (!controller->setBendWorkpieceOrientation(*index, reversed))
            return;
        if (multiple) {
            refreshOrientedDraft(step);
        } else {
            toolMode->setCurrentIndex(0);
            checkTools();
        }
    }
    void setPunchOrientation(bool reversed) {
        const auto index = selectedPunchIndex();
        if (!index || controller->hasWork() || (toolDraftChanged && !commitStageTools()))
            return;
        const auto &session = controller->session();
        const bool multi = session.document()->metadata().bendAnalysis.bends.size() > 1;
        const auto *entry = session.bend(*index);
        if (!entry || !entry->tools)
            return;
        auto tools = *entry->tools;
        auto assignment = entry->catalogTools;
        const bool all = multi && blankSetupSelected();
        const auto joint = selectedJointBends();
        if (!all && tools.punchReversed == reversed)
            return;
        beginPreviewReplacement(true);
        const int step = routePanel->selected();
        stopPlayback();
        if (!joint.empty()) {
            std::vector<application::BendToolUpdate> jointUpdates;
            for (const auto member : joint) {
                const auto *part = session.bend(member);
                if (!part || !part->tools)
                    return;
                auto actual = part->catalogTools;
                auto parameters = *part->tools;
                parameters.punchReversed = reversed;
                if (actual)
                    actual->punchReversed = reversed;
                jointUpdates.push_back({member, parameters, std::move(actual)});
            }
            const bool verified = viewingRoute && controller->bendRoute();
            if (controller->setBendToolAssignments(jointUpdates)) {
                if (verified)
                    prepareRoute(false, true);
                else
                    refreshOrientedDraft(step);
            }
            return;
        }
        if (all) {
            if (!controller->setAllBendPunchOrientations(reversed))
                return;
            refreshOrientedDraft(0);
            return;
        }
        tools.punchReversed = reversed;
        if (tools.machineModel == core::MachineModel::DemoPressV1)
            tools.machineModel = core::MachineModel::DemoPressV2;
        if (assignment) {
            assignment->punchReversed = reversed;
            assignment->machineModel = tools.machineModel;
        }
        if (!controller->setBendToolAssignments({{*index, tools, assignment}}))
            return;
        bendList->setCurrentIndex(bendRow(*index));
        if (multi)
            refreshOrientedDraft(step);
        else {
            toolMode->setCurrentIndex(0);
            checkTools();
        }
    }
    void refreshCheckResult() {
        const auto &session = controller->session();
        const auto preview = scenePreview();
        const auto route = controller->bendRoute();
        const auto frame = static_cast<std::size_t>(bendFrame->value());
        const auto machineCollision =
            preview ? preview->machineCollisionAtFrame(frame) : std::nullopt;
        const bool collision = preview && (preview->collision() ||
                                           preview->collisionAtFrame(frame) || machineCollision);
        const bool partial = (preview && preview->hasPartialEndSupport()) ||
                             (viewingRoute && route && route->partialEndSupport);
        const bool preparing = controller->isPreparingDraft() || controller->isPreparingRoute() ||
                               controller->isPreparingPreview();
        QString result;
        if (placementEdit)
            result = placementEdit->checking ? QStringLiteral("Проверяем установку…")
                                             : QStringLiteral("Ручное положение · нужна проверка");
        else if (!stageSetupIssue.isEmpty() && !preparing)
            result = stageSetupIssue;
        else if (controller->isPreparingDraft())
            result = QStringLiteral("Проверяем столкновения выбранного шага…");
        else if (controller->isPreparingRoute())
            result = lastRouteAutomatic ? QStringLiteral("Подбираем порядок гибов…")
                                        : QStringLiteral("Проверяем ваш порядок…");
        else if (controller->isPreparingPreview())
            result = QStringLiteral("Проверяем гибку…");
        else if (!previewDisplayError.isEmpty())
            result = QStringLiteral("Не удалось показать положение.\n%1").arg(previewDisplayError);
        else if (viewingDraft && controller->routeDraftError()) {
            const auto draftError = *controller->routeDraftError();
            result = draftError.operationError == BendPreviewErrorCode::NarrowDieOpening
                         ? QStringLiteral("Раскрытие V слишком мало для этой толщины.")
                         : QStringLiteral("Положение не проверено.");
        } else if (machineCollision && machineCollision->secondId == "floor")
            result = QStringLiteral("Столкновение с полом.");
        else if (machineCollision)
            result =
                QStringLiteral("Столкновение: %1 — %2.")
                    .arg(text(machineCollision->firstName), text(machineCollision->secondName));
        else if (preview && preview->unverifiedDraft()) {
            result = collision ? QStringLiteral("Столкновение с инструментом.")
                     : controller->routeDraft() && controller->routeDraft()->checkedToolPositions
                         ? QStringLiteral("Просмотр шага. В текущем кадре столкновений нет.")
                         : QStringLiteral("Инструмент не выбран.");
        } else if (controller->bendRouteError())
            result = routePanel->statusText();
        else if (collision)
            result = QStringLiteral("Столкновение с инструментом.");
        else if (controller->bendPreviewError())
            result = operationFailureSummary;
        else if (partial) {
            result = viewingRoute
                         ? QStringLiteral("Маршрут найден.\nТорцевые подрезы: возможна деформация.")
                         : QStringLiteral("Торцевые подрезы: возможна деформация.");
            if (preview)
                for (const auto &interval : preview->endSupportIntervals()) {
                    const auto &s = interval.material;
                    if (s.supportedFromMm == 0 && s.supportedToMm == s.bendLengthMm)
                        continue;
                    if (preview->activeBendCount() > 1)
                        result += QStringLiteral("\nУчасток %1–%2 мм:")
                                      .arg(number(interval.fromMm))
                                      .arg(number(interval.fromMm + s.bendLengthMm));
                    result += QStringLiteral("\nНехватка опоры у торцов: %1 / %2 мм.")
                                  .arg(nonzeroMeasurementText(s.supportedFromMm))
                                  .arg(nonzeroMeasurementText(s.bendLengthMm - s.supportedToMm));
                    if (const auto limit = preview->endSupportLimitMm())
                        result += QStringLiteral(" Допуск %1 мм на каждый.").arg(number(*limit));
                }
        } else if (preview && preview->pressMotion())
            result = preview->manualExtraction()
                         ? QStringLiteral("Гибка проверена до заданного угла.")
                     : viewingRoute ? QStringLiteral("Порядок проверен в модели.")
                                    : QStringLiteral("Геометрическая проверка пройдена.");
        else if (preview && preview->toolSetup())
            result = QStringLiteral("Начальная установка проверена.");
        else if (preview)
            result = QStringLiteral("Просмотр без инструмента.");
        else if (!checkBlocker.isEmpty())
            result = checkBlocker;
        else
            result = toolDraftChanged ? QStringLiteral("Параметры изменились. Повторите проверку.")
                                      : QStringLiteral("Можно проверить гибку.");
        const auto primaryMessage = result;
        const auto draft = viewingDraft ? controller->routeDraft() : nullptr;
        const bool shortTools = draft && draft->toolLengths && !preparing;
        const auto lengthPlaybackNotice =
            shortTools ? (shortToolPlaybackBlocked() ? QStringLiteral("Выберите шаг для просмотра.")
                          : canChainDraft(draft) ? QString{}
                                                 : QStringLiteral("Диагностический просмотр."))
                       : QString{};
        const auto addSummary = [&](const QString &line) {
            if (!line.isEmpty())
                result += QLatin1Char('\n') + line;
        };
        if (shortTools) {
            addSummary(ToolSelectionWidget::lengthIssue(*draft->toolLengths));
            addSummary(lengthPlaybackNotice);
        }
        QString supportDetail;
        if (preview && !preparing) {
            const auto missing = preview->uncoveredToolLengthMm();
            QStringList unsupported;
            if (missing[1] > 1.e-5)
                unsupported
                    << QStringLiteral("пуансон %1 мм").arg(nonzeroMeasurementText(missing[1]));
            if (missing[0] > 1.e-5)
                unsupported
                    << QStringLiteral("матрица %1 мм").arg(nonzeroMeasurementText(missing[0]));
            if (!unsupported.isEmpty()) {
                supportDetail = unsupported.join(QStringLiteral(" · "));
                addSummary(QStringLiteral("Без оснастки по линии гиба: %1.").arg(supportDetail));
            }
            if (const auto *gauge = preview->backgauge()) {
                if (gauge->status == application::BackgaugeStatus::NoReference)
                    addSummary(QStringLiteral("База заднего упора не найдена."));
                else if (gauge->status == application::BackgaugeStatus::Collision && !collision)
                    addSummary(QStringLiteral("Столкновение с задним упором."));
                else if (gauge->appliedRetractionMm > gauge->setup.retractMm)
                    addSummary(QStringLiteral("Отвод упора увеличен до %1 мм.")
                                   .arg(nonzeroMeasurementText(gauge->appliedRetractionMm)));
            }
            if ((preview->machineModel() == core::MachineModel::DemoPressV2 ||
                 preview->machineModel() == core::MachineModel::DemoPressV3) &&
                preview->usesDrawingPunch() && !preview->seatedPunchMount())
                addSummary(QStringLiteral("Посадка пуансона условная."));
            if (preview->ignoresClosedCutouts())
                addSummary(QStringLiteral("Вырезы исключены из проверки."));
        }
        if (bendMessages && !preparing) {
            std::vector<BendMessage> messages;
            const auto lengths = draft && draft->toolLengths ? draft->toolLengths
                                 : controller->bendRouteError()
                                     ? controller->bendRouteError()->toolLengths
                                     : std::nullopt;
            if (collision)
                messages.push_back(
                    {BendMessageKind::Collision, BendMessageSeverity::Error,
                     machineCollision && machineCollision->secondId == "floor"
                         ? QStringLiteral("Столкновение с полом")
                     : machineCollision ? QStringLiteral("Столкновение")
                                        : QStringLiteral("Столкновение с инструментом"),
                     machineCollision && machineCollision->secondId != "floor" ? primaryMessage
                                                                               : QString{}});
            else if (!lengths && (!stageSetupIssue.isEmpty() || !previewDisplayError.isEmpty() ||
                                  controller->routeDraftError() || controller->bendRouteError() ||
                                  controller->bendPreviewError())) {
                const auto routeError = controller->bendRouteError();
                const bool limited =
                    routeError &&
                    (routeError->code == application::BendRouteErrorCode::SearchLimit ||
                     routeError->code == application::BendRouteErrorCode::NoRoute);
                messages.push_back(
                    {BendMessageKind::CheckIssue,
                     limited ? BendMessageSeverity::Warning : BendMessageSeverity::Error,
                     limited ? QStringLiteral("Порядок пока не найден")
                             : QStringLiteral("Проверка не пройдена"),
                     primaryMessage});
            }
            if (lengths) {
                const auto lengthText = ToolSelectionWidget::lengthIssue(*lengths);
                const bool bothShort = lengths->punchLengthMm < lengths->bendLengthMm &&
                                       lengths->dieLengthMm < lengths->bendLengthMm;
                messages.push_back(
                    {BendMessageKind::ToolLength,
                     draft ? BendMessageSeverity::Warning : BendMessageSeverity::Error,
                     bothShort ? QStringLiteral("Не хватает длины инструмента") : lengthText,
                     bothShort ? lengthText : QString{}});
            }
            if (partial)
                messages.push_back({BendMessageKind::Support, BendMessageSeverity::Warning,
                                    QStringLiteral("Торцевые подрезы"),
                                    QStringLiteral("У торцов возможна деформация.")});
            if (!supportDetail.isEmpty())
                messages.push_back({BendMessageKind::Support, BendMessageSeverity::Warning,
                                    QStringLiteral("Участки без оснастки"),
                                    supportDetail + QStringLiteral(" суммарно по линии гиба.")});
            if (preview && preview->backgauge()) {
                const auto status = preview->backgauge()->status;
                if (status == application::BackgaugeStatus::NoReference)
                    messages.push_back({BendMessageKind::Backgauge,
                                        BendMessageSeverity::Warning,
                                        QStringLiteral("База заднего упора не найдена"),
                                        {}});
                else if (status == application::BackgaugeStatus::Collision && !machineCollision)
                    messages.push_back({BendMessageKind::Backgauge,
                                        BendMessageSeverity::Error,
                                        QStringLiteral("Столкновение с задним упором"),
                                        {}});
            }
            if (preview && preview->ignoresClosedCutouts())
                messages.push_back({BendMessageKind::Approximation,
                                    BendMessageSeverity::Information,
                                    QStringLiteral("Вырезы исключены из проверки"),
                                    {}});
            if (viewingRoute && route && routePanel->selected() > 1 &&
                routePanel->operation() < route->steps.size()) {
                const auto *current = session.bend(route->steps[routePanel->operation()].bendIndex);
                const auto *previous =
                    session.bend(route->steps[routePanel->operation() - 1].bendIndex);
                const auto changedAssembly = [&] {
                    if (!current || !previous || !current->catalogTools || !previous->catalogTools)
                        return false;
                    const auto &a = *current->catalogTools, &b = *previous->catalogTools;
                    return a.punch != b.punch || a.die != b.die || a.groove != b.groove ||
                           a.punchReversed != b.punchReversed ||
                           a.punchAssembly != b.punchAssembly || a.dieAssembly != b.dieAssembly;
                };
                if (changedAssembly())
                    messages.push_back({BendMessageKind::SetupChange,
                                        BendMessageSeverity::Information,
                                        QStringLiteral("Перед гибом смените сборку инструмента"),
                                        {}});
            }
            if (messages.empty() && preview && preview->unverifiedDraft())
                messages.push_back({BendMessageKind::Scope,
                                    draft && !draft->checkedToolPositions
                                        ? BendMessageSeverity::Warning
                                        : BendMessageSeverity::Information,
                                    draft && !draft->checkedToolPositions
                                        ? QStringLiteral("Инструмент не выбран")
                                        : QStringLiteral("Просмотр шага · порядок не проверен"),
                                    {}});
            bendMessages->setMessages(std::move(messages));
        }
        checkSummary->setText(result);
        checkSummary->setVisible(!placementEdit);
        checkSummary->setStyleSheet(
            collision && !preparing
                ? QStringLiteral("background:#FBE9E7;color:#8F2318;border-radius:4px;padding:10px;")
            : partial || shortTools || controller->bendRouteError() || controller->routeDraftError()
                ? QStringLiteral("background:#FFF2CC;color:#704500;border-radius:4px;padding:10px;")
                : QStringLiteral(
                      "background:#F0F3F6;color:#1C2938;border-radius:4px;padding:10px;"));
        checkSummary->setMinimumHeight(0);
        const auto index = selectedOperationIndex();
        const auto punchIndex = selectedPunchIndex();
        const auto *selected = punchIndex ? session.bend(*punchIndex) : nullptr;
        const auto *selectedTools = selected && selected->tools ? &*selected->tools : nullptr;
        if (reversePunchButton) {
            const QSignalBlocker block(reversePunchButton);
            reversePunchButton->setEnabled(punchIndex && selected && included(selected->review) &&
                                           selectedTools && !controller->hasWork());
            const bool reversed = selectedTools && selectedTools->punchReversed;
            reversePunchButton->setChecked(reversed);
            reversePunchButton->setIcon(punchOrientationIcons[reversed ? 1 : 0]);
            const auto scope = blankSetupSelected()
                                   ? QStringLiteral("\nШаг 0: для всех гибов с инструментом.")
                                   : QStringLiteral("\nТолько выбранный гиб.");
            std::optional<bool> frontPreference;
            if (selected && selected->catalogTools) {
                const auto &assigned = *selected->catalogTools;
                if (!facingPunch || *facingPunch != assigned.punch) {
                    facingPunch = assigned.punch;
                    facingPreference = core::defaultPunchOrientation(assigned.punch);
                }
                frontPreference = facingPreference;
            }
            const auto facing =
                frontPreference
                    ? (reversed == *frontPreference ? QStringLiteral("Выемка к открытому зеву.")
                                                    : QStringLiteral("Выемка к задней раме."))
                    : (reversed ? QStringLiteral("Пуансон: положение 2.")
                                : QStringLiteral("Пуансон: положение 1."));
            reversePunchButton->setToolTip(
                facing + QStringLiteral(" Нажмите, чтобы развернуть на 180°.") + scope);
            reversePunchButton->setAccessibleDescription(
                reversed ? QStringLiteral("Развёрнутая установка")
                         : QStringLiteral("Обычная установка"));
        }
        if (reverseWorkpieceButton) {
            const QSignalBlocker block(reverseWorkpieceButton);
            const auto *part = punchIndex ? session.bend(*punchIndex) : nullptr;
            const auto &document = session.document();
            // The imported setup can already include a half-turn to face the operator.
            const bool turnedFromDefault =
                part &&
                part->workpieceReversed !=
                    document->metadata().bendAnalysis.bends[*punchIndex].preferWorkpieceReversed;
            reverseWorkpieceButton->setEnabled(part && preview && preview->toolSetup() &&
                                               !controller->hasWork());
            reverseWorkpieceButton->setChecked(turnedFromDefault);
            reverseWorkpieceButton->setIcon(workpieceOrientationIcons[turnedFromDefault ? 1 : 0]);
            reverseWorkpieceButton->setToolTip(
                QStringLiteral(
                    "%1. Развернуть деталь на 180° вокруг вертикали Y.\n"
                    "Инструмент остаётся на месте. Только текущий гиб; шаг 0 — первый гиб.\n"
                    "«Проверить мой порядок» сохраняет положение; «Подобрать порядок» может его "
                    "изменить.")
                    .arg(turnedFromDefault ? QStringLiteral("Развёрнутое положение")
                                           : QStringLiteral("Исходное положение")));
        }
        operationSummary->clear();
        if (const auto &document = session.document(); document) {
            if (index && *index < document->metadata().bendAnalysis.bends.size()) {
                const auto &bend = document->metadata().bendAnalysis.bends[*index];
                const auto target = session.bendTarget(*index);
                const auto length = preview && preview->activeBendCount() > 1
                                        ? preview->model().widthMm
                                        : bend.lengthMm;
                operationSummary->setText(
                    QStringLiteral("Шаг %1 из %2 · %3° · %4 мм")
                        .arg(std::max(1, routePanel->selected()))
                        .arg(std::max(1, routePanel->stepCount()))
                        .arg(number((std::numbers::pi -
                                     (target ? target->angleRadians : bend.angleRadians)) *
                                    180 / std::numbers::pi),
                             number(length)));
                if (const auto *entry = session.bend(*index); entry && entry->tools) {
                    const auto name = entry->catalogTools
                                          ? text(entry->catalogTools->punch.code) + " / " +
                                                text(entry->catalogTools->die.code)
                                          : QStringLiteral("Инструмент");
                    operationSummary->setText(operationSummary->text() +
                                              QStringLiteral("\n%1 · V %2 мм")
                                                  .arg(name, number(entry->tools->openingMm)));
                    if (entry->workpieceOffsetMm != 0)
                        operationSummary->setText(operationSummary->text() +
                                                  QStringLiteral("\nСмещение %1 мм")
                                                      .arg(number(entry->workpieceOffsetMm)));
                }
            } else {
                const int count = routePanel->stepCount();
                const auto unit = count % 100 >= 11 && count % 100 <= 14 ? QStringLiteral("ходов")
                                  : count % 10 == 1                    ? QStringLiteral("ход")
                                  : count % 10 >= 2 && count % 10 <= 4 ? QStringLiteral("хода")
                                                                       : QStringLiteral("ходов");
                operationSummary->setText(
                    count > 0 ? QStringLiteral("Заготовка · %1 %2").arg(count).arg(unit)
                              : QStringLiteral("Заготовка"));
            }
        }
    }
    application::BendPreviewPtr scenePreview() const {
        if (viewingDraft) {
            const auto draft = controller->routeDraft();
            return draft ? draft->visual : nullptr;
        }
        if (viewingRoute) {
            if (const auto route = controller->bendRoute(); route && !route->steps.empty())
                return route->steps[std::min(routePanel->operation(), route->steps.size() - 1)]
                    .preview;
            return nullptr;
        }
        if (const auto p = controller->bendPreview())
            return p;
        const auto &e = controller->bendPreviewError();
        return e ? e->diagnostic : nullptr;
    }
    void refreshOrientedDraft(int step) {
        routePanel->select(step, false);
        draftAutoPlay = false;
        prepareManualDraft();
    }
    void prepareManualDraft(bool warmNext = false) {
        const auto &session = controller->session();
        if (!session.document() || !previewBuilder)
            return;
        stageSetupIssue.clear();
        stageToolIssueIndex.reset();
        beginPreviewReplacement();
        lastRouteAutomatic = false;
        viewer->highlightPreviewBend(std::nullopt);
        application::RouteDraftRequest request;
        request.step = static_cast<std::size_t>(routePanel->selected());
        // Manual preview never offers a switch that suppresses tool intersections.
        request.withTools = true;
        request.allowPartialEndSupport = true;
        request.maximumEndSupportLossMm = toolSelection->maximumEndSupportLossMm();
        if (toolDraftChanged && !commitStageTools())
            return;
        if (const auto index = routePanel->selectedBend()) {
            const QSignalBlocker block(bendList->selectionModel());
            bendList->setCurrentIndex(bendRow(*index));
        }
        for (auto index : session.orderedBends()) {
            const auto *entry = session.bend(index);
            const auto target = session.bendTarget(index);
            if (!entry || !included(entry->review) || !target)
                return;
            const auto tools = entry->tools;
            const auto assignment = entry->catalogTools;
            // Explicit geometry-only inspection has no tool body. Existing/partial tools
            // must never be replaced with a generated wedge.
            if ((tools || assignment) && !requireRealTool(assignment, index))
                return;
            request.operations.push_back({entry->id, index, *target, entry->tools,
                                          entry->catalogTools, entry->workpieceReversed,
                                          entry->workpieceOffsetMm, entry->strokePartition});
        }
        stopPlayback();
        viewingDraft = true;
        viewingRoute = false;
        viewingSource = false;
        wantFlat = false;
        positionedPreview.reset();
        warmDraftAfterSelection = warmNext;
        if (controller->prepareRouteDraft(std::move(request), previewBuilder))
            showPlaybackPanel();
        else
            warmDraftAfterSelection = false;
    }
    void showPreviewFrame() {
        const auto preview = scenePreview();
        if (!preview || viewingSource) {
            return;
        }
        wantFlat = false;
        displayedFlat.reset();
        if (shortToolPlaybackBlocked() && bendFrame->value() != 0) {
            const QSignalBlocker block(bendFrame);
            bendFrame->setValue(0);
        }
        const auto index = static_cast<std::size_t>(bendFrame->value());
        if (index > 0 && routePanel->selected() == 0 && !viewingDraft && !viewingRoute &&
            preview->pressMotion() && controller->session().orderedBends().size() == 1)
            routePanel->select(1, false);
        if (displayedPreview != preview || displayedPreviewFrame != index ||
            displayedPreviewRevision != controller->session().revision()) {
            const bool reposition =
                previewReplacement && previewReplacement->reposition &&
                previewReplacement->editRevision == controller->session().editRevision() &&
                index == 0 && (!viewingDraft || draftAutoPlay) && !collisionAt(preview, index);
            std::span<const PointMm> bendLabelAnchors;
            if (viewingRoute)
                if (const auto route = controller->bendRoute();
                    route && routePanel->operation() < route->steps.size()) {
                    const auto &step = route->steps[routePanel->operation()];
                    if (step.preview == preview && index < step.bendLabelAnchors.size())
                        bendLabelAnchors = step.bendLabelAnchors[index];
                }
            const auto failure = viewer->presentBendPreview(
                preview, index, controller->session().revision(), reposition, bendLabelAnchors);
            if (!failure.isEmpty()) {
                previewDisplayError = failure;
                controller->cancelRouteDraftPrefetch();
                stopPlayback();
                previewStatus->setText(
                    QStringLiteral("Не удалось показать состояние: %1").arg(failure));
                return;
            }
            displayedPreview = preview;
            displayedPreviewFrame = index;
            displayedPreviewRevision = controller->session().revision();
        }
        if (propertyTabs->currentIndex() == 2)
            viewer->setPreviewBendLabels(routePanel->previewBendLabels());
        previewReplacement.reset();
        previewDisplayError.clear();
        if (collisionAt(preview, index)) {
            controller->cancelRouteDraftPrefetch();
            stopPlayback();
            draftAutoPlay = false;
        }
        refreshPlaybackAvailability(preview);
        refreshCheckResult();
        const double progressValue =
            preview->frameCount() > 1
                ? static_cast<double>(index) / static_cast<double>(preview->frameCount() - 1)
                : 0.0;
        const auto approximation =
            preview->ignoresClosedCutouts() ? QStringLiteral("Проверка без вырезов · ") : QString{};
        const auto gaps = preview->toolSegmentGaps();
        const auto segmented = (gaps[0] > 0 || gaps[1] > 0)
                                   ? QStringLiteral("Зазоры инструмента — без расчёта влияния · ")
                                   : QString{};
        if (preview->unverifiedDraft()) {
            const auto draft = controller->routeDraft();
            const bool collision = collisionAt(preview, index);
            const auto message =
                collision
                    ? QStringLiteral(
                          "Столкновение — место отмечено красным, воспроизведение остановлено")
                : draft && draft->checkedToolPositions
                    ? QStringLiteral("В этом положении пересечений с инструментом не найдено")
                    : QStringLiteral("Инструмент не задан — столкновения не проверены");
            setFrameText(QStringLiteral("Ручной просмотр · %1% · %2")
                             .arg(qRound(progressValue * 100))
                             .arg(message));
            return;
        }
        if (collisionAt(preview, index)) {
            setFrameText(QStringLiteral("Обнаружено столкновение · диагностическое положение"));
            return;
        }
        if (preview->manualExtraction() && index + 1 == preview->frameCount()) {
            setFrameText(approximation + segmented + QStringLiteral("Заданный угол достигнут"));
            return;
        }
        if (const auto *state = preview->pressState(index)) {
            setFrameText(
                approximation + segmented +
                QStringLiteral("%1 · %2% · поворот %3° · ход пуансона %4 мм")
                    .arg(state->phase == simulation::PressPhase::Approach ? QStringLiteral("Подвод")
                         : state->phase == simulation::PressPhase::Retracting
                             ? QStringLiteral("Отвод пуансона")
                             : QStringLiteral("Гибка"),
                         QLocale::system().toString(progressValue * 100.0, 'f', 0),
                         QLocale::system().toString(
                             state->section.angleRadians * 180.0 / std::numbers::pi, 'f', 1),
                         number(state->punchTravelMm)));
            return;
        }
        setFrameText(approximation +
                     (preview->toolSetup()
                          ? QStringLiteral("Начальное положение · статичный просмотр")
                          : QStringLiteral("%1% · поворот %2°")
                                .arg(compactValue(progressValue * 100.0),
                                     number(progressValue * preview->model().angleRadians * 180.0 /
                                            std::numbers::pi))));
    }
    void refreshPreview() {
        const auto &session = controller->session();
        const auto &document = session.document();
        // Resolve the check before choosing which snapshot to present.
        if (placementEdit && placementEdit->checking && !controller->isPreparingRoute())
            refreshPlacementEditor();
        if (previewReplacement &&
            (previewReplacement->document != document ||
             previewReplacement->revision != session.revision() || viewingSource))
            previewReplacement.reset();
        const bool multiple = document && document->metadata().bendAnalysis.bends.size() > 1;
        if (toolScopeRevision != session.revision()) {
            toolScopeRevision = session.revision();
            toolContextId.clear();
            toolContextMembers.clear();
            toolContextSpan = 0;
            toolDraftChanged = false;
            lastRouteAutomatic = true;
            routePanel->setWithTools(true);
        }
        toolAssignmentScope->setVisible(multiple);
        toolAssignmentScope->setEnabled(!controller->hasWork());
        {
            const QSignalBlocker block(toolAssignmentScope);
            toolAssignmentScope->clear();
            toolAssignmentScope->addItem(QStringLiteral("Вся деталь"), QString{});
            int position = 0;
            if (document)
                for (const auto &stroke : session.bendStrokes(session.orderedBends())) {
                    const auto *entry = session.bend(stroke.front());
                    ++position;
                    const bool joint = stroke.size() > 1;
                    toolAssignmentScope->addItem(
                        joint ? QStringLiteral("Совместный гиб %1").arg(strokeLabel(stroke))
                              : QStringLiteral("Гиб %1").arg(position),
                        text(entry->id));
                    if (joint)
                        toolAssignmentScope->setItemData(toolAssignmentScope->count() - 1, true,
                                                         Qt::UserRole + 1);
                }
            auto at = toolAssignmentScope->findData(text(toolContextId));
            if (!toolContextMembers.empty() &&
                (at < 0 || !toolAssignmentScope->itemData(at, Qt::UserRole + 1).toBool())) {
                QString label = QStringLiteral("Совместный гиб");
                for (const auto index : session.orderedBends()) {
                    const auto *entry = session.bend(index);
                    if (entry && inToolContext(entry->id))
                        label += QStringLiteral(" B%1").arg(index + 1, 2, 10, QLatin1Char('0'));
                }
                toolAssignmentScope->addItem(label, text(toolContextId));
                at = toolAssignmentScope->count() - 1;
                toolAssignmentScope->setItemData(at, true, Qt::UserRole + 1);
            }
            if (at < 0) {
                toolContextId.clear();
                at = 0;
            }
            toolAssignmentScope->setCurrentIndex(at);
        }
        const bool perBend = !toolContextId.empty();
        assignBendTool->setVisible(toolDraftChanged);
        toolAssignmentStatus->setVisible(multiple && perBend);
        toolAssignmentStatus->setText(QStringLiteral("Переналадка между гибами не проверяется."));
        const auto stagePreview = scenePreview();
        const bool singleCycle =
            !multiple && document &&
            ((stagePreview && stagePreview->pressMotion()) ||
             (controller->isPreparingPreview() && toolMode->currentIndex() == 0));
        const bool showSteps =
            propertyTabs->currentIndex() == 2 && document && (multiple || singleCycle);
        routePanel->stepStrip()->setVisible(showSteps);
        bendLabels->setVisible(showSteps);
        routePanel->refresh(session, controller->bendRoute(), controller->bendRouteError(),
                            controller->hasWork() &&
                                (!controller->isPreparingDraft() || session.activeRequest()),
                            controller->isPreparingRoute(), toolSelection->parameters().has_value(),
                            controller->routeDraft(), controller->routeDraftError(),
                            controller->isPreparingDraft());
        bool showAcceptedPlacement = false;
        if (const auto bend = std::exchange(acceptedPlacementBend, std::nullopt)) {
            if (const auto route = controller->bendRoute()) {
                const auto step =
                    std::find_if(route->steps.begin(), route->steps.end(),
                                 [&](const auto &value) { return value.bendIndex == *bend; });
                if (step != route->steps.end()) {
                    routePanel->select(static_cast<int>(step - route->steps.begin()) + 1, false);
                    showAcceptedPlacement = true;
                }
            }
        }
        const auto row = selectedSourceBend();
        const auto *entry = row < 0 ? nullptr : session.bend(static_cast<std::size_t>(row));
        const bool hasInteriorContours =
            document && !document->metadata().bendAnalysis.interiorContourDiagnostics.empty() &&
            document->metadata().closedCutouts.status != ClosedCutoutStatus::Filled;
        const auto *selectedBend =
            document && row >= 0 &&
                    static_cast<std::size_t>(row) < document->metadata().bendAnalysis.bends.size()
                ? &document->metadata().bendAnalysis.bends[static_cast<std::size_t>(row)]
                : nullptr;
        const bool canPreviewSingleBend =
            selectedBend && !hasInteriorContours && !selectedBend->trimmedEnds;
        const bool canCheckBends =
            selectedBend && !hasInteriorContours && (multiple || canPreviewSingleBend);
        const bool matchingThickness =
            !canCheckBends || !session.manualThicknessMm() ||
            std::abs(*session.manualThicknessMm() - selectedBend->thicknessMm) <=
                document->metadata().bendAnalysis.lengthToleranceMm;
        const auto geometryBlocker =
            !document ? QStringLiteral("Откройте STEP, чтобы проверить гибку.")
            : hasInteriorContours
                ? QStringLiteral("Вырез прерывает зону сгиба. Проверка гибки для неё пока "
                                 "недоступна.")
            : document->metadata().bendAnalysis.bends.empty()
                ? QStringLiteral("На детали нет распознанных гибов.")
            : !selectedBend ? QStringLiteral("Выберите гиб в списке.")
            : !canCheckBends
                ? QStringLiteral("Проверка движения этого гиба с подрезанными торцами пока "
                                 "недоступна.")
                : QString{};
        preparePreview->setEnabled(previewBuilder && canPreviewSingleBend && matchingThickness &&
                                   entry && included(entry->review) &&
                                   session.bendTarget(static_cast<std::size_t>(row)) &&
                                   !controller->hasWork());
        fixedSide->setEnabled(document && !controller->hasWork());
        toolMode->setEnabled(document && !controller->hasWork());
        const bool toolEditable = entry && included(entry->review) && !controller->hasWork();
        const bool allBends = multiple && !perBend && toolMode->currentIndex() == 0;
        std::optional<core::ToolSelectionRequest> selectionRequest;
        std::optional<double> compactSectionMinimum;
        std::optional<double> compactPunchMaximum;
        if (document && entry && included(entry->review) && matchingThickness && row >= 0 &&
            static_cast<std::size_t>(row) < document->metadata().bendAnalysis.bends.size()) {
            const auto &bend =
                document->metadata().bendAnalysis.bends[static_cast<std::size_t>(row)];
            if (const auto target = session.bendTarget(static_cast<std::size_t>(row)))
                selectionRequest = core::ToolSelectionRequest{
                    bend.thicknessMm, target->angleRadians, target->innerRadiusMm,
                    std::max(bend.lengthMm, toolContextSpan)};
            if (selectionRequest && perBend && toolContextMembers.empty() &&
                toolContextSpan <= bend.lengthMm) {
                const auto core = trimmedAxialCore(bend);
                const auto limit = toolSelection->maximumEndSupportLossMm();
                if (core && allowsShortToolEndSupport(true, limit)) {
                    const double loss = std::min(
                        {(*core)[0], bend.lengthMm - (*core)[1], limit.value_or(bend.lengthMm)});
                    const double minimum = bend.lengthMm - 2 * loss;
                    if (minimum >= 1)
                        compactSectionMinimum = minimum;
                }
                const auto draft = controller->routeDraft();
                if (compactSectionMinimum && draft && draft->source == document &&
                    draft->centredPunchOpeningMm && draft->request.step > 0) {
                    const auto &operations = draft->request.operations;
                    const auto step = draft->request.step;
                    const auto order = session.orderedBends();
                    const auto &analysis = document->metadata().bendAnalysis;
                    const auto strokes = application::routeDraftStrokes(draft->request, analysis);
                    const auto current = session.bendStrokes(order);
                    const double tolerance = analysis.lengthToleranceMm;
                    if (step <= strokes.size() && step <= current.size() &&
                        operations[strokes[step - 1].front()].bendIndex ==
                            static_cast<std::size_t>(row) &&
                        std::abs(operations[strokes[step - 1].front()].workpieceOffsetMm) <=
                            tolerance &&
                        std::equal(strokes.begin(), strokes.begin() + step, current.begin(),
                                   [&](const auto &positions, const auto &group) {
                                       return std::equal(
                                           positions.begin(), positions.end(), group.begin(),
                                           group.end(), [&](auto position, auto index) {
                                               return operations[position].bendIndex == index;
                                           });
                                   })) {
                        const double clearance = std::max(.1, tolerance);
                        compactPunchMaximum = *draft->centredPunchOpeningMm - 2 * clearance;
                    }
                }
                if (compactSectionMinimum && !compactPunchMaximum &&
                    *compactSectionMinimum + document->metadata().bendAnalysis.lengthToleranceMm >=
                        bend.lengthMm)
                    compactSectionMinimum.reset();
            }
            if (allBends && selectionRequest) {
                const auto &analysis = document->metadata().bendAnalysis;
                const auto &bends = analysis.bends;
                for (std::size_t i = 0; i < bends.size(); ++i)
                    if (const auto target = session.bendTarget(i)) {
                        selectionRequest->bendLengthMm =
                            std::max(selectionRequest->bendLengthMm, bends[i].lengthMm);
                        selectionRequest->bendAngleRadians =
                            std::max(selectionRequest->bendAngleRadians, target->angleRadians);
                        selectionRequest->innerRadiusMm =
                            std::min(selectionRequest->innerRadiusMm, target->innerRadiusMm);
                    }
                for (const auto &stroke : session.bendStrokes(session.orderedBends()))
                    if (stroke.size() > 1)
                        selectionRequest->bendLengthMm =
                            std::max(selectionRequest->bendLengthMm,
                                     application::routeStrokeLengthMm(analysis, stroke));
            }
            if (selectionRequest) {
                const auto &analysis = document->metadata().bendAnalysis;
                for (const auto &hint : document->metadata().toolShapeHints) {
                    if ((!allBends && hint.bendIndex != static_cast<std::size_t>(row)) ||
                        hint.bendIndex >= analysis.bends.size() ||
                        hint.neighbourBendIndex >= analysis.bends.size())
                        continue;
                    const auto *active = session.bend(hint.bendIndex);
                    const auto *neighbour = session.bend(hint.neighbourBendIndex);
                    const auto matchesCad = [&](std::size_t index) {
                        const auto target = session.bendTarget(index);
                        const auto &measured = analysis.bends[index];
                        return target &&
                               std::abs(target->angleRadians - measured.angleRadians) <=
                                   analysis.angleToleranceRadians &&
                               std::abs(target->innerRadiusMm - measured.innerRadiusMm) <=
                                   analysis.lengthToleranceMm;
                    };
                    if (active && neighbour && included(active->review) &&
                        included(neighbour->review) && matchesCad(hint.bendIndex) &&
                        matchesCad(hint.neighbourBendIndex))
                        selectionRequest->shapeHints.push_back(hint);
                }
            }
        }
        toolSelection->setSelectionRequest(
            selectionRequest, allBends,
            document ? document->metadata().bendAnalysis.lengthToleranceMm : 1.e-5,
            compactSectionMinimum, compactPunchMaximum);
        if (checkedToolJob && controller->hasWork() && !controller->isPreparingRoute()) {
            // Toolbar cancellation or another command can stop the worker too.
            checkedToolCancelled = true;
            checkedToolVariants.clear();
            checkedToolDialog->hide();
        }
        if (checkedToolDocument != session.revision() &&
            (checkedToolJob || !checkedToolVariants.empty())) {
            checkedToolVariants.clear();
            checkedToolCancelled = true;
            checkedToolDialog->hide();
            if (!controller->isPreparingRoute()) {
                checkedToolJob = false;
                toolSelection->setCheckedSearchState(false);
            }
        }
        toolSelection->setEnabled(!controller->hasWork() || checkedToolJob);
        toolWorkspace->setEnabled(!controller->hasWork() || checkedToolJob);
        applyTools->setEnabled(toolEditable && previewBuilder && canCheckBends &&
                               matchingThickness &&
                               session.bendTarget(static_cast<std::size_t>(row)).has_value());
        assignBendTool->setText(QStringLiteral("Применить выбор"));
        clearTools->setEnabled(toolEditable && entry->tools.has_value());
        const auto context = toolContextIndex();
        const auto *toolEntry = context ? session.bend(*context) : nullptr;
        const auto entryId = toolEntry ? toolEntry->id : std::string{};
        const auto savedTools = toolEntry ? toolEntry->tools : std::nullopt;
        const auto savedAssignment = toolEntry ? toolEntry->catalogTools : std::nullopt;
        const bool acceptedToolSearch = checkedToolJob && !controller->hasWork() &&
                                        !checkedToolManualOverride && controller->bendRoute() &&
                                        controller->bendRoute()->selectedToolVariant.has_value();
        const bool savedChoiceChanged =
            shownTools != savedTools || shownAssignment != savedAssignment;
        if (toolsDocumentRevision != session.revision() ||
            (savedChoiceChanged && toolsEntryId == entryId) ||
            ((!toolDraftChanged || acceptedToolSearch) &&
             (toolsEntryId != entryId || savedChoiceChanged))) {
            toolsDocumentRevision = session.revision();
            toolsEntryId = entryId;
            shownTools = savedTools;
            shownAssignment = savedAssignment;
            toolDraftChanged = false;
            toolDraftPunchSelected = toolDraftDieSelected = false;
            toolSelection->setChoice(savedTools, savedAssignment);
        }
        if (checkedToolJob && !controller->hasWork()) {
            checkedToolJob = false;
            QString status;
            bool resumable = false;
            if (checkedToolCancelled) {
                checkedToolDialog->hide();
                if (!checkedToolManualOverride)
                    status = QStringLiteral("Подбор отменён");
            } else if (const auto route = controller->bendRoute();
                       route && route->selectedToolVariant) {
                checkedToolDialog->hide();
                checkedToolVariants.clear();
                toolSelection->rememberChoice();
                status =
                    route->partialEndSupport
                        ? QStringLiteral("Маршрут найден · торцевые подрезы")
                        : QStringLiteral("Проверенный порядок · %1 гибов").arg(route->steps.size());
            } else {
                const auto routeError = controller->bendRouteError();
                resumable =
                    routeError && routeError->code == application::BendRouteErrorCode::SearchLimit;
                if (!resumable)
                    checkedToolVariants.clear();
                const bool sheetPreparationFailed =
                    routeError && routeError->sheetPreparationFailed;
                status =
                    sheetPreparationFailed
                        ? QStringLiteral("Не удалось подготовить деталь для гибки.")
                    : resumable
                        ? QStringLiteral("Проверка не завершена. Продолжите подбор или выберите "
                                         "инструмент вручную.")
                    : routeError && routeError->code == application::BendRouteErrorCode::Unsupported
                        ? QStringLiteral("Не все установки удалось проверить. Доступен быстрый "
                                         "и ручной выбор.")
                        : QStringLiteral(
                              "Проверенный вариант не найден. Доступен быстрый и ручной выбор.");
                checkedToolDialog->finish(routeError ? routeError->code
                                                     : application::BendRouteErrorCode::Failed,
                                          routeError ? routeFailureReason(*routeError) : QString{},
                                          sheetPreparationFailed);
            }
            toolSelection->setCheckedSearchState(false, status, resumable);
        } else if (checkedToolJob) {
            if (const auto routeProgress = controller->bendRouteProgress()) {
                QString tool;
                if (routeProgress->variant < checkedToolVariants.size()) {
                    const auto &a = checkedToolVariants[routeProgress->variant].assignment;
                    tool = QString::fromStdString(a.punch.code + " / " + a.die.code);
                    if (a.groove < a.die.openingsMm.size())
                        tool += QStringLiteral(" · V %1 мм").arg(a.die.openingsMm[a.groove]);
                }
                checkedToolDialog->progress(*routeProgress, tool);
            }
        }
        // Capturing an assembly is not a cycle certificate. Trimmed zones can use
        // the shared route checker; the old single-bend UI gate must not prevent editing.
        assignBendTool->setEnabled(toolEditable && !hasInteriorContours && matchingThickness &&
                                   toolSelection->parameters().has_value());
        toolWorkspace->setContext(multiple ? toolAssignmentScope->currentText() : QString{});
        toolWorkspace->refresh();
        const auto preview = scenePreview();
        const auto draft = viewingDraft ? controller->routeDraft() : nullptr;
        if (draftAutoPlay && draft && !controller->hasWork())
            prefetchDraftStep();
        const bool diagnostic =
            preview && !preview->unverifiedDraft() &&
            (preview->collision() || preview->machineCollisionAtFrame(preview->frameCount() - 1));
        if (!preview) {
            previewDisplayError.clear();
            positionedPreview.reset();
        }
        if (!preview && displayedPreview && !previewReplacement &&
            !(viewingDraft && controller->isPreparingDraft())) {
            stopPlayback();
            displayedPreview.reset();
            const auto failure = viewer->endBendPreview();
            if (!failure.isEmpty()) {
                previewStatus->setToolTip(failure);
            }
        }
        if (preview &&
            (displayedPreview != preview || positionedPreview != preview ||
             (shortToolPlaybackBlocked() && bendFrame->value() != 0)) &&
            !viewingSource) {
            if (positionedPreview != preview) {
                const QSignalBlocker block(bendFrame);
                bendFrame->setRange(0, static_cast<int>(preview->frameCount() - 1));
                const bool restoreFrame =
                    previewReplacement && previewReplacement->preserveFrame &&
                    previewReplacement->previous->frameCount() == preview->frameCount() &&
                    previewReplacement->previous->unverifiedDraft() == preview->unverifiedDraft() &&
                    bool(previewReplacement->previous->pressMotion()) ==
                        bool(preview->pressMotion());
                std::optional<int> matchedAngle;
                if (!restoreFrame && previewReplacement && previewReplacement->preserveFrame) {
                    const auto *old =
                        previewReplacement->previous->pressState(previewReplacement->frame);
                    double best = std::numeric_limits<double>::infinity();
                    if (old)
                        for (std::size_t f = 0; f < preview->frameCount(); ++f)
                            if (const auto *state = preview->pressState(f)) {
                                const double distance = std::abs(state->section.angleRadians -
                                                                 old->section.angleRadians);
                                if (distance < best) {
                                    best = distance;
                                    matchedAngle = static_cast<int>(f);
                                }
                            }
                }
                bendFrame->setValue(showAcceptedPlacement ? 0
                                    : restoreFrame ? static_cast<int>(previewReplacement->frame)
                                    : matchedAngle ? *matchedAngle
                                    : diagnostic   ? bendFrame->maximum()
                                                   : 0);
                positionedPreview = preview;
            }
            showPreviewFrame();
        }
        const bool staticSetup =
            preview &&
            ((diagnostic && preview->frameCount() == 1) ||
             (!preview->unverifiedDraft() && preview->toolSetup() && !preview->pressMotion()));
        previewControls->setCurrentIndex(staticSetup ? 1 : 0);
        kinematicsPanel->setVisible(!viewingDraft);
        playBend->setVisible(!staticSetup);
        playbackSpeedControls->setVisible(!staticSetup);
        showKinematics->setVisible(staticSetup && !diagnostic);
        showKinematics->setEnabled(staticSetup && preparePreview->isEnabled());
        bendFrame->setEnabled(preview && !placementEdit && !viewingSource && !staticSetup &&
                              !controller->hasWork() && !shortToolPlaybackBlocked() &&
                              !((viewingRoute || viewingDraft) && routePanel->selected() == 0) &&
                              previewDisplayError.isEmpty());
        refreshPlaybackAvailability(preview);
        refreshPlacementEditor();
        returnToCad->setEnabled(preview || previewReplacement || controller->isPreparingPreview() ||
                                controller->isPreparingDraft());
        if (!preview && !controller->isPreparingDraft())
            draftAutoPlay = false;
        if ((!preview || viewingSource || staticSetup || controller->hasWork()) &&
            !(draftAutoPlay && viewingDraft && controller->isPreparingDraft() && !viewingSource)) {
            stopPlayback();
        }
        startDraftReposition();
        if (controller->isPreparingDraft()) {
            refreshPlaybackAction();
            if (!previewReplacement)
                setFrameText(QStringLiteral("Готовим выбранный шаг и проверяем столкновения…"));
            previewStatus->setText(QStringLiteral("Проверяем столкновения на этом шаге…"));
        } else if (preview && preview->unverifiedDraft()) {
            previewStatus->setText(draft && draft->checkedToolPositions
                                       ? QStringLiteral("Столкновения проверены по кадрам. Опора и "
                                                        "отвод требуют полной проверки порядка.")
                                       : QStringLiteral("Просмотр без проверки столкновений."));
            previewStatus->setToolTip({});
        } else if (controller->isPreparingPreview()) {
            if (!previewReplacement)
                setFrameText(QStringLiteral("Подготовка просмотра…"));
            previewStatus->setText(
                QStringLiteral("Проверяем восстановление всей детали и готовим геометрию…"));
        } else if (const auto &failure = controller->bendPreviewError()) {
            previewStatus->setText(
                failure->code == BendPreviewErrorCode::TargetMismatch
                    ? QStringLiteral("Для первого просмотра целевые угол и радиус должны совпадать "
                                     "с STEP. Верните параметры из CAD.")
                : failure->code == BendPreviewErrorCode::ToolTooShort
                    ? QStringLiteral("Инструмент короче ширины заготовки. Увеличьте рабочую длину.")
                : failure->code == BendPreviewErrorCode::MissingLeftSupport
                    ? QStringLiteral("Под левой полкой нет опоры: край не перекрывает плечо "
                                     "матрицы. Уменьшите раскрытие V.")
                : failure->code == BendPreviewErrorCode::MissingRightSupport
                    ? QStringLiteral("Под правой полкой нет опоры: край не перекрывает плечо "
                                     "матрицы. Уменьшите раскрытие V.")
                : failure->code == BendPreviewErrorCode::ToolAngleConflict
                    ? QStringLiteral("Угол пуансона или паза слишком велик для целевого сгиба. "
                                     "Уменьшите угол инструмента.")
                : failure->code == BendPreviewErrorCode::NoseTooLarge
                    ? QStringLiteral("Радиус носика должен быть меньше внутреннего радиуса сгиба. "
                                     "Конформный контакт пока не поддерживается.")
                : failure->code == BendPreviewErrorCode::EndSupportLimitExceeded &&
                        failure->endSupport
                    ? QStringLiteral(
                          "Нехватка опоры у торцов %1 / %2 мм превышает допуск %3 мм. "
                          "Проверьте матрицу или измените допуск в параметрах установки.")
                          .arg(failure->endSupport->supportedFromMm, 0, 'f', 2)
                          .arg(failure->endSupport->bendLengthMm -
                                   failure->endSupport->supportedToMm,
                               0, 'f', 2)
                          .arg(toolSelection->maximumEndSupportLossMm().value_or(0), 0, 'f', 2)
                : failure->code == BendPreviewErrorCode::SupportNotProven
                    ? QStringLiteral(
                          "Не удалось подтвердить сплошной участок опоры обеих полок: проверьте "
                          "отверстия/контур около сгиба и раскрытие V. Для движения участок "
                          "опоры проверяется на всём ходе.")
                : failure->code == BendPreviewErrorCode::MachineIntersection
                    ? QStringLiteral("Столкновение с узлом демонстрационного станка: %1")
                          .arg(text(failure->detail))
                : failure->code == BendPreviewErrorCode::ToolIntersection
                    ? QStringLiteral("Обнаружено столкновение с инструментом в положении %1. "
                                     "Конфликтующие тела выделены красным.")
                          .arg(failure->frameIndex.value_or(0) + 1)
                : failure->code == BendPreviewErrorCode::SheetIntersection
                    ? QStringLiteral("Части детали пересекаются при раскрытии выбранного гиба. "
                                     "Эта зона не подтверждена как последняя операция; нужен "
                                     "другой порядок гибов.")
                : failure->code == BendPreviewErrorCode::ContactLost
                    ? QStringLiteral("Не удалось подтвердить рабочий контакт в положении %1. "
                                     "Просмотр движения не подготовлен.")
                          .arg(failure->frameIndex.value_or(0) + 1)
                : failure->code == BendPreviewErrorCode::RetractionNotProven
                    ? QStringLiteral(
                          "Не удалось подтвердить свободный отвод пуансона. "
                          "Полный цикл не подготовлен; проверьте инструмент и геометрию.")
                : failure->code == BendPreviewErrorCode::NarrowDieOpening
                    ? QStringLiteral(
                          "Раскрытие V слишком мало для толщины детали. Выберите подходящую "
                          "матрицу; ориентир обычной свободной гибки — около 8t.")
                : failure->code == BendPreviewErrorCode::UnsupportedToolGeometry
                    ? QStringLiteral(
                          "Для выбранной формы DXF не удалось подтвердить рабочие участки. Нужны "
                          "поддержанные рабочие участки у каждого загруженного контура.")
                : failure->code == BendPreviewErrorCode::UnsupportedParameters
                    ? QStringLiteral("Параметры вне диапазона первого сценария: поворот 5–175°, "
                                     "толщина/радиус 0,1–100000 мм, ширина/полки 1–100000 мм.")
                : failure->code == BendPreviewErrorCode::BendZoneInteriorContours
                    ? QStringLiteral("В зоне сгиба обнаружены внутренние контуры отверстия или "
                                     "кармана. Эта геометрия пока не поддерживается для движения. "
                                     "Выберите диагностику D слева для подсветки.")
                : failure->code == BendPreviewErrorCode::UnsupportedGeometry
                    ? QStringLiteral(
                          "Не удалось выделить две части детали по выбранному полному прямому "
                          "гибу. "
                          "Полная геометрия должна пройти проверку восстановления; "
                          "замкнутые связи и подрезанные зоны не раскрываются произвольно.")
                    : QStringLiteral("Не удалось подготовить кинематический просмотр. Исходная "
                                     "деталь сохранена."));
            previewStatus->setToolTip(text(failure->detail));
            operationFailureSummary = previewStatus->text();
        } else if (!previewDisplayError.isEmpty()) {
            previewStatus->setText(
                QStringLiteral("Не удалось показать состояние: %1").arg(previewDisplayError));
        } else if (preview && preview->pressMotion() && preview->punchRetraction()) {
            const auto &report = *preview->punchRetraction();
            previewStatus->setText(
                QStringLiteral("Отвод проверен непрерывно. Подъём %1 мм, зазор %2 мм.")
                    .arg(number(report.liftMm), number(report.finalClearanceMm)));
            previewStatus->setToolTip({});
        } else if (preview && preview->toolSetup()) {
            const auto &setup = *preview->toolSetup();
            previewStatus->setText(QStringLiteral("Опора слева %1 мм, справа %2 мм. Зазор до "
                                                  "пуансона %3 мм.")
                                       .arg(number(setup.leftOverlapMm),
                                            number(setup.rightOverlapMm),
                                            number(setup.tools.clearanceMm)));
            previewStatus->setToolTip({});
        } else if (preview) {
            const auto &m = preview->model();
            previewStatus->setText(
                QStringLiteral(
                    "Местные габариты у сгиба: %1 × %2 × %3 мм\nГабарит стороны A: %4 "
                    "мм\nГабарит стороны B: %5 "
                    "мм\nДуга средней поверхности: %6 мм\n\nСиняя — неподвижная полка; оранжевая — "
                    "зона сгиба; зелёная — подвижная полка.")
                    .arg(number(simulation::blankLengthMm(m)), number(m.widthMm),
                         number(m.thicknessMm), number(m.fixedFlangeMm), number(m.movingFlangeMm),
                         number(simulation::bendAllowanceMm(m))));
            previewStatus->setToolTip({});
        } else {
            previewStatus->setText(
                !geometryBlocker.isEmpty() ? geometryBlocker
                : entry && !included(entry->review)
                    ? QStringLiteral("Зона исключена или ожидает решения из сохранённого проекта. "
                                     "Откройте параметры выбранного сгиба и выберите участие.")
                : !matchingThickness
                    ? QStringLiteral("Ручная толщина отличается от геометрии. Для просмотра "
                                     "используйте толщину из STEP.")
                    : QStringLiteral("Выберите инструмент и запустите проверку гибки."));
            setFrameText(QStringLiteral("Исходная CAD-форма"));
        }
        bendGeometryCheckable = canCheckBends;
        matchingBendThickness = matchingThickness;
        checkBlocker =
            !geometryBlocker.isEmpty() ? geometryBlocker
            : !entry ? QStringLiteral("Не удалось привязать сгиб. Откройте параметры детали.")
            : !included(entry->review)
                ? QStringLiteral("Сгиб исключён или ожидает решения из проекта. "
                                 "Откройте параметры сгиба и выберите участие.")
            : !matchingThickness ? QStringLiteral("Ручная толщина отличается от модели. "
                                                  "В параметрах детали можно вернуть толщину CAD.")
            : !previewBuilder ? QStringLiteral("Проверка недоступна в этой сборке.")
            : !toolSelection->parameters()
                ? (toolSelection->openingIssue().isEmpty()
                       ? QStringLiteral("Выберите пуансон, матрицу и рабочий ручей.")
                       : toolSelection->openingIssue())
                : QString{};
        const bool busy = controller->isPreparingPreview() || controller->isPreparingRoute();
        const auto routeFailure = controller->bendRouteError();
        const bool failed = controller->bendPreviewError().has_value() || routeFailure ||
                            !previewDisplayError.isEmpty();
        refreshCheckResult();
        const bool overview = blankSetupSelected() && (controller->bendRoute() || draft) &&
                              routePanel->stepCount() > 0 && !viewingSource && !wantFlat;
        firstBend->setVisible(overview && !placementEdit);
        firstBend->setEnabled(!controller->hasWork());
        routePanel->setVisible(propertyTabs->currentIndex() == 2 && multiple);
        singleRouteTool->setVisible(propertyTabs->currentIndex() == 2 && document && !multiple &&
                                    row >= 0 && !placementEdit);
        singleRouteTool->setEnabled(!controller->hasWork());
        routePanel->advancedWidget()->setVisible(multiple);
        const bool detailsAvailable = document != nullptr && !placementEdit;
        bendDetailsToggle->setVisible(detailsAvailable);
        bendDetails->setVisible(detailsAvailable && bendDetailsToggle->isChecked());
        routePanel->reportWidget()->setVisible(multiple);
        if (document && document->metadata().closedCutouts.status == ClosedCutoutStatus::Filled)
            previewStatus->setText(QStringLiteral("ПРИБЛИЖЕНИЕ: вырезы исключены из проверки.\n") +
                                   previewStatus->text());
        QStringList scope;
        if (preview && preview->toolSetup()) {
            if (!overview && preview->usesDrawingTools())
                scope.push_back(QStringLiteral("Пуансон %1 · матрица %2")
                                    .arg(preview->usesDrawingPunch() ? QStringLiteral("по DXF")
                                                                     : QStringLiteral("условный"),
                                         preview->usesDrawingDie() ? QStringLiteral("по DXF")
                                                                   : QStringLiteral("условная")));
            if (preview->machineModel() != core::MachineModel::None)
                scope.push_back(
                    preview->floorChecked()
                        ? QStringLiteral("Демонстрационный станок и пол проверены по кадрам.")
                        : QStringLiteral("Демонстрационный станок · пол не проверен."));
            else if (preview->pressMotion())
                scope.push_back(QStringLiteral("Станок и держатели не проверены."));
        }
        checkScope->setText(scope.join(QLatin1Char('\n')));
        checkScope->setVisible(!scope.isEmpty());
        previewStatus->setVisible(!(overview && controller->bendRoute()));
        checkBend->setEnabled(applyTools->isEnabled() && toolSelection->parameters().has_value());
        checkBend->setVisible((!preview || preview->unverifiedDraft()) && !placementEdit);
        const auto checkTitle = !lastRouteAutomatic ? QStringLiteral("Проверить мой порядок")
                                : document && document->metadata().bendAnalysis.bends.size() > 1
                                    ? QStringLiteral("Проверить все гибы")
                                    : QStringLiteral("Проверить гибку");
        checkBend->setText(busy ? QStringLiteral("Проверяем…") : checkTitle);
        applyTools->setText(QStringLiteral("К гибке →"));
        applyTools->setEnabled(applyTools->isEnabled() && toolSelection->parameters().has_value());
        toolStatus->setText(busy ? QStringLiteral("Выполняется проверка…")
                            : !checkBlocker.isEmpty() ? checkBlocker
                            : toolDraftChanged
                                ? QStringLiteral("Выбор изменён. Нужна новая проверка.")
                                : QString{});
        toolStatus->setVisible(!toolStatus->text().isEmpty());
        checkAction = !canCheckBends                       ? CheckAction::Part
                      : !matchingThickness                 ? CheckAction::Thickness
                      : !entry || !included(entry->review) ? CheckAction::Bend
                                                           : CheckAction::Tools;
        if (const auto &failure = controller->bendPreviewError()) {
            if (failure->code == BendPreviewErrorCode::TargetMismatch)
                checkAction = CheckAction::Bend;
            else if (failure->code == BendPreviewErrorCode::UnsupportedGeometry ||
                     failure->code == BendPreviewErrorCode::BendZoneInteriorContours ||
                     failure->code == BendPreviewErrorCode::UnsupportedParameters)
                checkAction = CheckAction::Part;
        }
        if (routeFailure && routeFailure->code == BendRouteErrorCode::Unsupported)
            checkAction = CheckAction::Part;
        resolveCheck->setText(
            checkAction == CheckAction::Tools ? QStringLiteral("Изменить инструмент…")
            : checkAction == CheckAction::Thickness ? QStringLiteral("Уточнить толщину…")
            : checkAction == CheckAction::Bend ? QStringLiteral("Уточнить сгиб…")
                                               : QStringLiteral("Посмотреть деталь →"));
        resolveCheck->setVisible(document && !busy && (!preview || !stageSetupIssue.isEmpty()) &&
                                 (failed || !checkBlocker.isEmpty() || !stageSetupIssue.isEmpty()));
        resolveCheck->setEnabled(!controller->hasWork());
        checkSummary->setToolTip(routeFailure ? text(routeFailure->detail)
                                 : viewingDraft && controller->routeDraftError()
                                     ? text(controller->routeDraftError()->detail)
                                     : previewStatus->toolTip());
        if (draftAutoPlay && viewingDraft && preview && !controller->hasWork()) {
            draftAutoPlay = false;
            bendFrame->setValue(0);
            if (canChainDraft(draft) && playBend->isEnabled()) {
                startPlayback();
            }
        }
        if (warmDraftAfterSelection && !controller->isPreparingDraft()) {
            warmDraftAfterSelection = false;
            if (draft && preview && !playback->isActive())
                manualDraftWarmup.start();
        }
        refreshWorkflow();
    }

    void showThicknessEvidence(bool updateInput) {
        bendList->setCurrentIndex({});
        radiusPanel->setSelectedBend(std::nullopt);
        const auto &session = controller->session();
        const auto &document = session.document();
        if (!document) {
            return;
        }
        std::vector<std::size_t> indices;
        const auto &analysis = document->metadata().thickness;
        if (pairs->currentIndex() >= 0) {
            const int selected = pairs->currentData().toInt();
            std::optional<double> value;
            if (selected < 0) {
                value = session.manualThicknessMm() ? session.manualThicknessMm()
                                                    : suggestThickness(analysis);
                if (value) {
                    for (const auto &pair : analysis.evidence) {
                        if (std::abs(pair.distanceMm - *value) <= analysis.toleranceMm) {
                            indices.push_back(pair.firstFace);
                            indices.push_back(pair.secondFace);
                        }
                    }
                }
            } else if (static_cast<std::size_t>(selected) < analysis.evidence.size()) {
                const auto &pair = analysis.evidence[static_cast<std::size_t>(selected)];
                value = pair.distanceMm;
                indices = {pair.firstFace, pair.secondFace};
            }
            if (updateInput && value) {
                thicknessInput->setValue(*value);
            }
        }
        std::sort(indices.begin(), indices.end());
        indices.erase(std::unique(indices.begin(), indices.end()), indices.end());
        viewer->highlightFaces(indices, session.revision());
    }
    void fillThicknessControls() {
        const auto &session = controller->session();
        const auto &document = session.document();
        const QSignalBlocker block(pairs);
        pairs->clear();
        thicknessInput->setValue(0.0);
        if (!document) {
            return;
        }
        const auto &analysis = document->metadata().thickness;
        const auto value =
            session.manualThicknessMm() ? session.manualThicknessMm() : suggestThickness(analysis);
        thicknessInput->setValue(value.value_or(0.0));
        const bool hasMatchingFaces =
            value &&
            std::any_of(analysis.evidence.begin(), analysis.evidence.end(), [&](const auto &pair) {
                return std::abs(pair.distanceMm - *value) <= analysis.toleranceMm;
            });
        if (hasMatchingFaces) {
            pairs->addItem(QStringLiteral("Поверхности для %1 мм · все пары").arg(number(*value)),
                           -1);
        }
        for (std::size_t i = 0; i < analysis.evidence.size(); ++i) {
            const auto &pair = analysis.evidence[i];
            pairs->addItem((pair.kind == ThicknessEvidenceKind::BendRadii
                                ? QStringLiteral("Радиусы гиба · грани %1 и %2 · %3 мм")
                                : QStringLiteral("Стенки · грани %1 и %2 · %3 мм"))
                               .arg(pair.firstFace)
                               .arg(pair.secondFace)
                               .arg(number(pair.distanceMm)),
                           static_cast<int>(i));
        }
        pairs->setCurrentIndex(hasMatchingFaces ? 0 : -1);
        if (!bendList->currentIndex().isValid())
            showThicknessEvidence(false);
    }
    int selectedSourceBend() const {
        const auto row = bendList->currentIndex().row();
        if (row < 0)
            return -1;
        const auto position = static_cast<std::size_t>(row);
        if (position < bendRows.size())
            return static_cast<int>(bendRows[position].front());
        return static_cast<int>(bendRowBySource.size() + position - bendRows.size());
    }
    QModelIndex bendRow(std::size_t source) const {
        return source < bendRowBySource.size() ? bendModel->index(bendRowBySource[source], 0)
                                               : QModelIndex{};
    }
    BendStroke selectedBendZones() const {
        const auto row = bendList->currentIndex().row();
        return row >= 0 && static_cast<std::size_t>(row) < bendRows.size()
                   ? bendRows[static_cast<std::size_t>(row)]
                   : BendStroke{};
    }
    void editBendStroke(const QModelIndex &index) {
        if (!index.isValid() || !index.data(strokeEditorRole).toBool() || controller->hasWork())
            return;
        bendList->setCurrentIndex(index);
        const auto stroke = selectedBendZones();
        if (stroke.empty())
            return;
        const auto &session = controller->session();
        const auto revision = session.revision();
        const auto editRevision = session.editRevision();
        StrokeSegmentsDialog dialog(window);
        if (dialog.edit(session, stroke.front(), [this, revision](const auto &indices) {
                viewer->highlightBendZones(indices, revision);
            })) {
            const QSignalBlocker blockSelection(bendList->selectionModel());
            if (controller->editStrokes(revision, editRevision, dialog.edits())) {
                toolContextId.clear();
                toolContextMembers.clear();
                toolContextSpan = 0;
                fillBends();
                bendList->setCurrentIndex(bendRow(dialog.selectedBend()));
                refresh();
            }
        }
        showSelectedBend(true);
    }
    void addBendListEditor(QListView *list) {
        list->setItemDelegate(new BendListDelegate(
            list, [this](const QModelIndex &index) { editBendStroke(index); }));
    }
    void fillBends() {
        bendModel->clear();
        bendRows.clear();
        bendRowBySource.clear();
        cutoutNotice->clear();
        cutoutNotice->hide();
        showCutouts->hide();
        const auto &document = controller->session().document();
        if (!document) {
            bendSummary->setText(QStringLiteral("Сгибы: откройте деталь"));
            return;
        }
        const auto &analysis = document->metadata().bendAnalysis;
        const auto &cutouts = document->metadata().closedCutouts;
        std::vector<std::size_t> sourceOrder(analysis.bends.size());
        std::iota(sourceOrder.begin(), sourceOrder.end(), 0);
        bendRows = controller->session().bendStrokes(sourceOrder);
        std::vector<unsigned> partitions(sourceOrder.size());
        for (const auto index : sourceOrder)
            if (const auto *entry = controller->session().bend(index))
                partitions[index] = entry->strokePartition;
        viewer->setBendStrokePartitions(std::move(partitions), controller->session().revision());
        bendRowBySource.resize(sourceOrder.size());
        if (cutouts.status != ClosedCutoutStatus::None &&
            cutouts.status != ClosedCutoutStatus::Filled) {
            cutoutNotice->setText(QStringLiteral("Вырезы требуют проверки перед гибкой."));
            cutoutNotice->setToolTip(QStringLiteral("Не удалось надёжно заполнить вырезы."));
        }
        cutoutNotice->setVisible(!cutoutNotice->text().isEmpty());
        showCutouts->setVisible(!cutouts.boundaryFaces.empty());
        switch (analysis.status) {
        case BendRecognitionStatus::Completed:
            bendSummary->setText(QStringLiteral("Найдено гибов: %1").arg(bendRows.size()));
            if (analysis.unrecognizedCylindricalFaces > 0) {
                bendSummary->setText(bendSummary->text() +
                                     QStringLiteral("\nДругих цилиндрических граней: %1.")
                                         .arg(analysis.unrecognizedCylindricalFaces));
            }
            break;
        case BendRecognitionStatus::LimitReached:
            bendSummary->setText(QStringLiteral("Анализ сгибов: превышен лимит сложности."));
            break;
        case BendRecognitionStatus::Failed:
            bendSummary->setText(
                QStringLiteral("Анализ сгибов завершился ошибкой. Просмотр доступен."));
            break;
        case BendRecognitionStatus::Unsupported:
            bendSummary->setText(
                QStringLiteral("Допуски геометрии не поддерживаются анализом сгибов."));
            break;
        case BendRecognitionStatus::NotAnalyzed:
            bendSummary->setText(QStringLiteral("Сгибы не анализировались."));
            break;
        }
        bendSummary->setToolTip(QStringLiteral("Локальное распознавание прямых цилиндрических зон. "
                                               "Полнота распознавания не подтверждена."));
        if (!controller->session().bendBindings().unresolved.empty()) {
            bendSummary->setText(
                bendSummary->text() +
                QStringLiteral(
                    "\nНе привязано сохранённых записей: %1. Подробности на вкладке «Сгиб».")
                    .arg(controller->session().bendBindings().unresolved.size()));
        }
        if (!analysis.interiorContourDiagnostics.empty() &&
            cutouts.status != ClosedCutoutStatus::Filled) {
            bendSummary->setText(
                bendSummary->text() +
                QStringLiteral(
                    "\nЗон с внутренними вырезами: %1. Выберите D для просмотра причины.")
                    .arg(analysis.interiorContourDiagnostics.size()));
        }
        for (const auto &stroke : bendRows) {
            for (const auto index : stroke)
                bendRowBySource[index] = bendModel->rowCount();
            const auto &bend = analysis.bends[stroke.front()];
            auto *item = new QStandardItem(
                QStringLiteral("%1 · %2° · R%3 · %4 мм")
                    .arg(stroke.size() > 1 ? QStringLiteral("Гиб %1").arg(bendModel->rowCount() + 1)
                                           : strokeLabel(stroke),
                         number(bend.angleRadians * 180.0 / std::numbers::pi),
                         number(bend.innerRadiusMm),
                         (stroke.size() > 1 ? QStringLiteral("Охват ") : QStringLiteral("L")) +
                             number(routeStrokeLengthMm(analysis, stroke))));
            if (stroke.size() > 1)
                item->setText(item->text() +
                              QStringLiteral("\nПрерывистый · участков %1").arg(stroke.size()));
            if (cutouts.status == ClosedCutoutStatus::Filled && stroke.size() == 1)
                item->setText(item->text() + QStringLiteral(" · приближение"));
            if (std::any_of(stroke.begin(), stroke.end(),
                            [&](auto index) { return analysis.bends[index].trimmedEnds; }))
                item->setText(item->text() + QStringLiteral(" · подрезка"));
            item->setToolTip(item->text());
            item->setData(item->text(), Qt::UserRole);
            const auto *entry = controller->session().bend(stroke.front());
            item->setData(stroke.size() > 1 || (entry && entry->strokePartition), strokeEditorRole);
            item->setEditable(false);
            bendModel->appendRow(item);
        }
        for (std::size_t i = 0; cutouts.status != ClosedCutoutStatus::Filled &&
                                i < analysis.interiorContourDiagnostics.size();
             ++i) {
            auto *item = new QStandardItem(
                QStringLiteral("D%1 · Контур в зоне сгиба").arg(i + 1, 2, 10, QLatin1Char('0')));
            item->setData(item->text(), Qt::UserRole);
            item->setEditable(false);
            bendModel->appendRow(item);
        }
    }
    void updateBendReviews() {
        const auto &session = controller->session();
        for (int row = 0; row < bendModel->rowCount(); ++row) {
            auto *item = bendModel->item(row);
            const auto position = static_cast<std::size_t>(row);
            const bool diagnosticRow = position >= bendRows.size();
            const auto *entry = diagnosticRow ? nullptr : session.bend(bendRows[position].front());
            const auto status = diagnosticRow ? QStringLiteral("Движение недоступно")
                                : entry ? reviewText(entry->review)
                                        : QStringLiteral("Нет однозначной привязки");
            item->setText(item->data(Qt::UserRole).toString() +
                          (!diagnosticRow && bendRows[position].size() > 1 && entry &&
                                   entry->review == BendReview::Automatic
                               ? QString{}
                               : QLatin1Char('\n') + status));
            item->setToolTip(item->text());
        }
        constexpr int listHeightLimit = 180;
        int listHeight = 2 * bendList->frameWidth();
        for (int row = 0; row < bendModel->rowCount() && listHeight < listHeightLimit; ++row)
            listHeight += bendList->sizeHintForRow(row) + 2 * bendList->spacing();
        bendList->setFixedHeight(std::min(listHeight, listHeightLimit));

        QStringList unresolved;
        for (const auto index : session.bendBindings().unresolved) {
            const auto &entry = session.bends()[index];
            auto line = text(entry.id) + QStringLiteral(" · ") + reviewText(entry.review);
            if (entry.target) {
                line += QStringLiteral(" · задание %1° / R%2 мм")
                            .arg(number(entry.target->angleRadians * 180.0 / std::numbers::pi),
                                 number(entry.target->innerRadiusMm));
            }
            unresolved.append(line);
        }
        bendBindingWarning->setVisible(!unresolved.isEmpty());
        bendBindingWarning->setText(
            QStringLiteral("Не удалось однозначно привязать сохранённые записи. Они сохранены, "
                           "но не применяются к найденным зонам:\n%1")
                .arg(unresolved.join(QLatin1Char('\n'))));
    }
    void updateTargetButtons() {
        const auto row = selectedSourceBend();
        const auto *entry =
            row < 0 ? nullptr : controller->session().bend(static_cast<std::size_t>(row));
        const bool editable = entry && included(entry->review) && !controller->hasWork();
        targetGroup->setEnabled(editable);
        applyBendTarget->setEnabled(
            editable && core::validBendTarget({targetAngle->value() * std::numbers::pi / 180.0,
                                               targetRadius->value()}));
        resetBendTarget->setEnabled(editable && entry->target.has_value());
    }
    void showSelectedBend(bool highlight) {
        const auto &session = controller->session();
        const auto &document = session.document();
        const auto row = selectedSourceBend();
        const auto *entry = row < 0 ? nullptr : session.bend(static_cast<std::size_t>(row));
        const auto zones = selectedBendZones();
        strokeSegments->setVisible(bendList->currentIndex().data(strokeEditorRole).toBool());
        strokeSegments->setEnabled(!controller->hasWork());
        bendReview->setEnabled(entry && !controller->hasWork());
        updateTargetButtons();
        if (!document || row < 0 ||
            static_cast<std::size_t>(row) >= document->metadata().bendAnalysis.bends.size()) {
            bendProperties->setText(QStringLiteral(
                "Выберите найденный сгиб слева, чтобы посмотреть параметры и поверхности."));
            bendTargetStatus->setText(QStringLiteral("Задание сгиба не выбрано."));
            const QSignalBlocker block(bendReview);
            bendReview->setCurrentIndex(-1);
            targetAngle->setValue(90.0);
            targetRadius->setValue(0.0);
            shownBendEditRevision.reset();
            if (document && row >= 0 &&
                static_cast<std::size_t>(row) >= document->metadata().bendAnalysis.bends.size()) {
                const auto &analysis = document->metadata().bendAnalysis;
                const auto diagnosticIndex = static_cast<std::size_t>(row) - analysis.bends.size();
                if (diagnosticIndex < analysis.interiorContourDiagnostics.size()) {
                    const auto &diagnostic = analysis.interiorContourDiagnostics[diagnosticIndex];
                    const auto &candidate = diagnostic.candidate;
                    bendProperties->setText(
                        QStringLiteral(
                            "D%1 · Внутренний вырез в зоне сгиба\n\n"
                            "На цилиндрической поверхности обнаружены замкнутые внутренние "
                            "контуры: "
                            "отверстие или карман прерывает предполагаемую зону сгиба.\n\n"
                            "Параметры внешней границы по CAD:\nПоворот: %2°\nВнутренний радиус: "
                            "%3 мм\n"
                            "Расстояние между цилиндрами: %4 мм\nГабарит вдоль оси: %5 мм\n\n"
                            "Оранжевая заливка — предполагаемая зона; красные поверхности — "
                            "границы выреза.\n\n"
                            "Подтверждение и движение недоступны. Деформация отверстия, усилие и "
                            "риск трещин не рассчитываются. Это ограничение текущего алгоритма; "
                            "оно не доказывает невозможность изготовления.")
                            .arg(diagnosticIndex + 1, 2, 10, QLatin1Char('0'))
                            .arg(number(candidate.angleRadians * 180.0 / std::numbers::pi),
                                 number(candidate.innerRadiusMm), number(candidate.thicknessMm),
                                 number(candidate.lengthMm)));
                    bendTargetStatus->setText(QStringLiteral(
                        "Диагностика геометрии. Задание операции здесь не создаётся."));
                    if (highlight && !controller->hasWork()) {
                        viewer->highlightBendDiagnostic(diagnostic, session.revision());
                    }
                }
            }
            return;
        }
        const auto &analysis = document->metadata().bendAnalysis;
        const auto &bend = analysis.bends[static_cast<std::size_t>(row)];
        const auto coordinate = [&](double value) {
            return number(std::abs(value) <= document->metadata().bendAnalysis.lengthToleranceMm
                              ? 0.0
                              : value);
        };
        QString description =
            QStringLiteral(
                "B%1 · измерено по CAD\nУгол поворота полок: %2°\nВнутренний радиус: %3 мм\n"
                "Толщина зоны: %4 мм\nДлина сгиба: %5 мм\n\nОсь, мм:\n(%6; %7; %8) →\n(%9; %10; "
                "%11)\n\n"
                "Это неизменяемые измерения загруженной формы.")
                .arg(row + 1, 2, 10, QLatin1Char('0'))
                .arg(number(bend.angleRadians * 180.0 / std::numbers::pi),
                     number(bend.innerRadiusMm), number(bend.thicknessMm), number(bend.lengthMm),
                     coordinate(bend.axisStart.x), coordinate(bend.axisStart.y),
                     coordinate(bend.axisStart.z), coordinate(bend.axisEnd.x),
                     coordinate(bend.axisEnd.y), coordinate(bend.axisEnd.z));
        if (zones.size() > 1) {
            description = QStringLiteral("Прерывистый гиб · участков %1\nУгол поворота полок: %2°\n"
                                         "Внутренний радиус: %3 мм\nТолщина: %4 мм\n"
                                         "Охват инструмента: %5 мм")
                              .arg(QString::number(zones.size()),
                                   number(bend.angleRadians * 180.0 / std::numbers::pi),
                                   number(bend.innerRadiusMm), number(bend.thicknessMm),
                                   number(routeStrokeLengthMm(analysis, zones)));
        }
        description += QStringLiteral("\n\nОранжевая заливка и светлая обводка — зона сгиба. "
                                      "Тонкая голубая обводка — прилегающие полки.");
        if (zones.size() == 1 && bend.trimmedEnds) {
            description.replace(QStringLiteral("Длина сгиба:"),
                                QStringLiteral("Габарит вдоль оси:"));
            description +=
                QStringLiteral("\n\nТорцы подрезаны. Прямой участок без подрезки — не менее %1 мм.")
                    .arg(number(bend.minimumStraightLengthMm));
        }
        if (session.manualThicknessMm() &&
            std::abs(*session.manualThicknessMm() - bend.thicknessMm) >
                document->metadata().bendAnalysis.lengthToleranceMm) {
            description += QStringLiteral("\nРучная толщина отличается от толщины этой зоны.");
        }
        if (document->metadata().closedCutouts.status == ClosedCutoutStatus::Filled) {
            description += QStringLiteral("\n\nКрасные грани — распознанные замкнутые вырезы. "
                                          "В анимации вырезы остаются видимыми. Для проверок они "
                                          "заполнены в отдельной копии. "
                                          "Исходная CAD-форма не изменяется. Влияние вырезов на "
                                          "материал и реальную опору не оценивается.");
        }
        bendProperties->setText(description);
        if (highlight || shownBendEditRevision != session.editRevision() || shownTargetRow != row) {
            shownBendEditRevision = session.editRevision();
            shownTargetRow = row;
            const QSignalBlocker block(bendReview);
            bendReview->setCurrentIndex(entry ? static_cast<int>(entry->review) : -1);
            const auto target = entry && entry->target
                                    ? *entry->target
                                    : core::BendTarget{bend.angleRadians, bend.innerRadiusMm};
            targetAngle->setValue(target.angleRadians * 180.0 / std::numbers::pi);
            targetRadius->setValue(target.innerRadiusMm);
        }
        bendTargetStatus->setText(
            !entry ? QStringLiteral(
                         "Сохранённые записи не привязаны к этой зоне. Редактирование недоступно.")
            : entry->target
                ? QStringLiteral("Задание применено: %1° · R%2 мм%3")
                      .arg(number(entry->target->angleRadians * 180.0 / std::numbers::pi),
                           number(entry->target->innerRadiusMm),
                           included(entry->review) ? QString{} : QStringLiteral(" · не активно"))
                : QStringLiteral("Используются угол и радиус из CAD. Поля позволяют задать "
                                 "исключение вручную."));
        updateTargetButtons();
        if (highlight && !controller->hasWork()) {
            if (zones.size() > 1) {
                viewer->highlightBendZones(zones, session.revision());
            } else if (document->metadata().closedCutouts.status == ClosedCutoutStatus::Filled) {
                viewer->highlightBendDiagnostic(
                    {bend, document->metadata().closedCutouts.boundaryFaces}, session.revision());
            } else {
                viewer->highlightBend(bend, session.revision());
            }
        }
    }
    bool canDiscard() {
        if (!controller->session().modified()) {
            return true;
        }
        const auto &document = controller->session().document();
        const bool canSaveProfile =
            document && document->metadata().sheetProfile && writer && !controller->hasWork();
        auto buttons = QMessageBox::Discard | QMessageBox::Cancel;
        if (canSaveProfile)
            buttons |= QMessageBox::Save;
        QMessageBox dialog(
            QMessageBox::Warning, QStringLiteral("Несохранённые изменения"),
            canSaveProfile
                ? QStringLiteral("Сохранить текущий профиль?")
                : QStringLiteral(
                      "В проекте есть несохранённые параметры. Продолжить без сохранения?"),
            buttons, window);
        if (canSaveProfile)
            dialog.button(QMessageBox::Save)->setText(QStringLiteral("Сохранить"));
        dialog.button(QMessageBox::Discard)->setText(QStringLiteral("Не сохранять"));
        dialog.button(QMessageBox::Cancel)->setText(QStringLiteral("Отмена"));
        dialog.setDefaultButton(QMessageBox::Cancel);
        dialog.setEscapeButton(QMessageBox::Cancel);
        const auto choice = dialog.exec();
        if (choice != QMessageBox::Save)
            return choice == QMessageBox::Discard;
        save(false);
        if (controller->isSaving()) {
            QEventLoop saving;
            QObject::connect(controller, &ImportController::stateChanged, &saving, [this, &saving] {
                if (!controller->isSaving())
                    saving.quit();
            });
            saving.exec(QEventLoop::ExcludeUserInputEvents);
        }
        return !controller->session().modified();
    }
    void advanceUpdate() {
        if (!updatePending || !updateInstaller)
            return;
        if (controller->hasWork()) {
            if (updateDialog)
                updateDialog->exitStatus(
                    QStringLiteral("Ждём завершения текущей операции. Перезапуск можно отменить."),
                    true);
            return;
        }
        const auto stop = [&](const QString &message) {
            updatePending = false;
            updateSaving = false;
            if (updateDialog)
                updateDialog->exitStatus(message, false);
        };
        if (updateSaving) {
            updateSaving = false;
            if (!controller->saveError().isEmpty() || controller->session().modified()) {
                stop(QStringLiteral(
                    "Проект не сохранён. Перезапуск отменён; изменения остались в программе."));
                return;
            }
        }
        if (controller->session().modified() && !updateDiscard) {
            const auto choice = QMessageBox::question(
                window, QStringLiteral("Сохранить проект перед обновлением?"),
                QStringLiteral("В проекте есть несохранённые параметры."),
                QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Save);
            if (choice == QMessageBox::Cancel) {
                stop(QStringLiteral(
                    "Перезапуск отменён. Проверенный пакет сохранён до закрытия программы."));
                return;
            }
            if (choice == QMessageBox::Save) {
                updateSaving = true;
                save(false);
                if (!controller->hasWork())
                    stop(QStringLiteral("Сохранение отменено. Программа остаётся открытой."));
                return;
            }
            updateDiscard = true;
        }
        QString reopen = displayPath(controller->session().projectPath());
        if (reopen.isEmpty() && controller->session().document() &&
            !controller->session().document()->metadata().sheetProfile)
            reopen = displayPath(controller->session().document()->metadata().sourcePath);
        auto settings = preferences();
        settings->sync();
        if (settings->status() != QSettings::NoError) {
            stop(QStringLiteral("Не удалось сохранить настройки. Перезапуск отменён; проверьте "
                                "доступ к папке программы."));
            return;
        }
        const auto installError = updateInstaller(reopen);
        if (!installError.isEmpty()) {
            stop(installError);
            return;
        }
        updatePending = false;
        updateClosing = true;
        if (updateDialog)
            updateDialog->close();
        window->close();
    }
    void save(bool choosePath) {
        if (controller->isBendRadiusEditing())
            return;
        if (toolDraftChanged && !commitStageTools()) {
            propertyTabs->setCurrentIndex(3);
            refreshPreview();
            return;
        }
        const auto &session = controller->session();
        auto path = displayPath(session.projectPath());
        if (choosePath || path.isEmpty()) {
            auto suggestedPath = session.projectPath();
            if (suggestedPath.empty() && session.document()) {
                suggestedPath = session.document()->metadata().sourcePath;
                if (suggestedPath.has_filename())
                    suggestedPath.replace_extension(".bend");
            }
            QFileDialog dialog(window, QStringLiteral("Сохранить проект"), {},
                               QStringLiteral("Проект симулятора (*.bend)"));
            dialog.setAcceptMode(QFileDialog::AcceptSave);
            setSaveDialogLabels(dialog);
            dialog.setDefaultSuffix(QStringLiteral("bend"));
            if (!suggestedPath.empty()) {
                const QFileInfo suggested(displayPath(suggestedPath));
                dialog.setDirectory(session.projectPath().empty() && session.document() &&
                                            session.document()->metadata().sheetProfile
                                        ? QDir::homePath()
                                        : suggested.absolutePath());
                dialog.selectFile(suggested.fileName());
            }
            if (dialog.exec() != QDialog::Accepted || dialog.selectedFiles().isEmpty()) {
                return;
            }
            path = dialog.selectedFiles().first();
            if (!path.endsWith(QStringLiteral(".bend"), Qt::CaseInsensitive)) {
                QMessageBox::warning(window, QStringLiteral("Формат проекта"),
                                     QStringLiteral("Имя проекта должно заканчиваться на .bend."));
                return;
            }
        }
        controller->saveProject(nativePath(path), writer);
    }
    void exportStepModel() {
        const auto &session = controller->session();
        const auto document = session.document();
        if (!canExportStepModel(document) || controller->hasWork() ||
            controller->isBendRadiusEditing())
            return;
        const auto revision = session.revision();
        auto modelPath = displayPath(document->metadata().sourcePath);
        if (document->metadata().bendRadiusVariant) {
            const QFileInfo original(modelPath);
            modelPath =
                QDir(original.path())
                    .filePath(original.completeBaseName() + QStringLiteral(" — вариант R.step"));
        }
        const auto suggested =
            suggestedStepModelPath(modelPath, displayPath(session.projectPath()));
        chooseExportFile(
            window, stepModelFileDialogName, QStringLiteral("Экспорт модели в STEP"), suggested,
            QStringLiteral("Модель STEP (*.step *.stp)"), QStringLiteral("step"),
            [this, document, revision](const QString &path) {
                const auto &current = controller->session();
                if (current.revision() != revision || current.document() != document) {
                    window->statusBar()->showMessage(
                        QStringLiteral("Модель изменилась. Повторите экспорт STEP."), 6000);
                    return;
                }
                if (controller->hasWork() || controller->isBendRadiusEditing()) {
                    window->statusBar()->showMessage(
                        QStringLiteral("Завершите текущую правку и повторите экспорт STEP."), 6000);
                    return;
                }
                if (const auto exportError = writeStepModel(path, *document);
                    !exportError.isEmpty()) {
                    QMessageBox::warning(window, QStringLiteral("Ошибка экспорта STEP"),
                                         exportError);
                    return;
                }
                rememberStepModelDirectory(path);
                window->statusBar()->showMessage(QStringLiteral("Модель STEP сохранена в %1")
                                                     .arg(QDir::toNativeSeparators(path)),
                                                 6000);
            },
            /*keepExplicitSuffix=*/true);
    }
    MainWindow *window;
    RoutePanel *routePanel = nullptr;
    struct PlacementEdit {
        std::uint64_t revision, editRevision;
        std::size_t bend;
        application::BendPreviewPtr preview;
        BendPlacementCoverage coverage;
        double offsetMm, limitMm;
        bool checking = false;
    };
    std::optional<PlacementEdit> placementEdit;
    struct PlacementNotice {
        application::BendPreviewPtr preview;
        std::optional<std::size_t> bend;
        QString message;
    };
    PlacementNotice placementNotice;
    std::optional<std::size_t> acceptedPlacementBend;
    QPushButton *singleRouteTool = nullptr;
    QComboBox *toolAssignmentScope = nullptr;
    QPushButton *assignBendTool = nullptr;
    QLabel *toolAssignmentStatus = nullptr;
    std::uint64_t toolScopeRevision = 0;
    std::string toolContextId;
    std::vector<std::string> toolContextMembers;
    double toolContextSpan = 0;
    bool viewingRoute = false;
    bool viewingDraft = false, draftAutoPlay = false, advancingPlayback = false;
    bool warmDraftAfterSelection = false;
    QTimer manualDraftWarmup;
    bool lastRouteAutomatic = true;
    bool checkedToolJob = false, checkedToolCancelled = false, checkedToolManualOverride = false;
    bool checkedSectionsOnly = false;
    std::uint64_t checkedToolDocument = 0, checkedToolEdit = 0;
    std::uint64_t initialToolSuggestion = 0;
    std::vector<application::RouteToolVariant> checkedToolVariants;
    ToolSearchDialog *checkedToolDialog = nullptr;
    viewer::ViewerWidget *viewer = nullptr;
    QStackedWidget *workspaceStack = nullptr;
    ToolWorkspace *toolWorkspace = nullptr;
    std::optional<std::pair<std::uint64_t, std::uint64_t>> setupAttempt;
    std::optional<std::uint64_t> pendingBendStage;
    QString stageSetupIssue;
    std::optional<std::size_t> stageToolIssueIndex;
    ImportController *controller = nullptr;
    QListWidget *project = nullptr;
    QListView *bendList = nullptr;
    QStandardItemModel *bendModel = nullptr;
    QPushButton *strokeSegments = nullptr;
    std::vector<BendStroke> bendRows;
    std::vector<int> bendRowBySource;
    QLabel *bendSummary = nullptr;
    QLabel *bendProperties = nullptr;
    QLabel *bendBindingWarning = nullptr;
    QComboBox *bendReview = nullptr;
    QGroupBox *targetGroup = nullptr;
    QLabel *bendTargetStatus = nullptr;
    QDoubleSpinBox *targetAngle = nullptr;
    QDoubleSpinBox *targetRadius = nullptr;
    QPushButton *applyBendTarget = nullptr;
    QPushButton *resetBendTarget = nullptr;
    std::shared_ptr<const SingleBendPreviewBuilder> previewBuilder;
    std::shared_ptr<const BendingDrawingBuilder> drawingBuilder;
    std::shared_ptr<const application::FlatPatternBuilder> flatBuilder;
    std::shared_ptr<const application::SheetProfileBuilder> profileBuilder;
    std::optional<std::pair<std::uint64_t, FlatPatternRequest>> scheduledFlatPrefetch;
    application::FlatPatternPtr displayedFlat;
    BendRadiusPanel *radiusPanel = nullptr;
    bool wantFlat = false;
    bool applyingRadiusVariant = false;
    QPushButton *editInputs = nullptr;
    QWidget *partViewSwitch = nullptr;
    QPointer<PartInputDialog> partInputDialog;
    QPointer<SheetProfileDialog> profileDialog;
    bool profileBuilding = false;
    bool automaticInputPrompt = true;
    std::uint64_t inputPromptSerial = 0;
    QAction *flatAction = nullptr;
    QPushButton *flatButton = nullptr, *checkFlatButton = nullptr, *flatSource = nullptr,
                *checkFlatSource = nullptr;
    QLabel *flatStatus = nullptr, *checkFlatStatus = nullptr;
    QCheckBox *ignoreCrossBendCutouts = nullptr;
    QAction *drawingAction = nullptr;
    QAction *flatDxfAction = nullptr;
    QPointer<DrawingDialog> drawingDialog;
    QPointer<FlatDxfDialog> flatDxfDialog;
    QPointer<update::UpdateClient> updates;
    QPointer<UpdateDialog> updateDialog;
    QAction *updatesAction = nullptr;
    bool updatePending = false, updateSaving = false, updateDiscard = false, updateClosing = false;
    std::function<QString(const QString &)> updateInstaller;
    std::optional<std::size_t> drawingBase;
    std::uint64_t drawingBaseRevision = 0;
    application::BendPreviewPtr displayedPreview;
    std::size_t displayedPreviewFrame = 0;
    std::uint64_t displayedPreviewRevision = 0;
    QString previewDisplayError;
    QString operationFailureSummary;
    QComboBox *fixedSide = nullptr;
    QPushButton *preparePreview = nullptr;
    QLabel *previewStatus = nullptr;
    QLabel *checkSummary = nullptr;
    QToolButton *bendDetailsToggle = nullptr;
    QWidget *bendDetails = nullptr;
    QPushButton *firstBend = nullptr;
    QWidget *kinematicsPanel = nullptr;
    ToolSelectionWidget *toolSelection = nullptr;
    QPushButton *checkBend = nullptr;
    ProcessNavigationBar *processNavigation = nullptr;
    QPushButton *partPrimary = nullptr;
    QPushButton *profileButton = nullptr;
    QAction *profileAction = nullptr;
    QPushButton *editBend = nullptr;
    QLabel *partName = nullptr;
    QLabel *partReadiness = nullptr;
    QLabel *partBendsTitle = nullptr;
    QLabel *checkScope = nullptr;
    QPushButton *resolveCheck = nullptr;
    QString checkBlocker;
    bool toolDraftChanged = false;
    bool toolDraftSuggested = false;
    bool toolDraftPunchSelected = false, toolDraftDieSelected = false;
    bool bendGeometryCheckable = false;
    bool matchingBendThickness = true;
    enum class CheckAction { Part, Tools, Bend, Thickness };
    CheckAction checkAction = CheckAction::Part;
    bool viewingSource = false;
    application::BendPreviewPtr positionedPreview;
    struct PreviewReplacement {
        application::DocumentPtr document;
        std::uint64_t revision, editRevision;
        application::BendPreviewPtr previous;
        std::size_t frame;
        bool preserveFrame, reposition;
    };
    std::optional<PreviewReplacement> previewReplacement;
    QWidget *measurements = nullptr;
    QToolButton *measurementsToggle = nullptr;
    std::optional<core::ToolAssignment> shownAssignment;
    QPushButton *applyTools = nullptr;
    QComboBox *toolMode = nullptr;
    QPushButton *clearTools = nullptr;
    QLabel *toolStatus = nullptr;
    std::uint64_t toolsDocumentRevision = 0;
    std::string toolsEntryId;
    std::optional<core::PressTools> shownTools;
    QSlider *bendFrame = nullptr;
    QPushButton *playBend = nullptr;
    std::array<QIcon, 2> playbackIcons;
    QToolButton *reversePunchButton = nullptr;
    QToolButton *reverseWorkpieceButton = nullptr;
    std::array<QIcon, 2> workpieceOrientationIcons;
    std::array<QIcon, 2> punchOrientationIcons;
    std::optional<core::ToolPreset> facingPunch;
    std::optional<bool> facingPreference;
    QWidget *playbackSpeedControls = nullptr;
    QSlider *playbackSpeed = nullptr;
    QLabel *playbackSpeedValue = nullptr;
    QPushButton *showKinematics = nullptr;
    QLabel *setupPlaybackHint = nullptr;
    QStackedWidget *previewControls = nullptr;
    QPushButton *returnToCad = nullptr;
    QLabel *frameLabel = nullptr;
    QTimer *playback = nullptr;
    QWidget *playbackControls = nullptr;
    QWidget *operationOverlay = nullptr;
    BendMessagePanel *bendMessages = nullptr;
    QLabel *operationSummary = nullptr;
    QCheckBox *bendLabels = nullptr;
    std::optional<std::uint64_t> shownBendEditRevision;
    int shownTargetRow = -1;
    QTabWidget *propertyTabs = nullptr;
    std::optional<std::uint64_t> shownBendRevision;
    QLabel *properties = nullptr;
    QLabel *selection = nullptr;
    QLabel *thickness = nullptr;
    QLabel *projectState = nullptr;
    QDoubleSpinBox *thicknessInput = nullptr;
    QComboBox *pairs = nullptr;
    QPushButton *applyThickness = nullptr;
    QPushButton *automaticThickness = nullptr;
    QPushButton *showPair = nullptr;
    QAction *saveAction = nullptr;
    QAction *saveAsAction = nullptr;
    QAction *exportStepModelAction = nullptr;
    QAction *exportStepModelToolbarAction = nullptr;
    std::shared_ptr<const ProjectWriter> writer;
    bool showingFailure = false;
    QLabel *error = nullptr;
    QPlainTextEdit *diagnostics = nullptr;
    QLabel *cutoutNotice = nullptr;
    QPushButton *showCutouts = nullptr;
    QAction *closeAction = nullptr;
    QAction *cancelAction = nullptr;
    QProgressBar *progress = nullptr;
    QString title;
    std::optional<std::uint64_t> shownRevision;
    std::optional<std::uint64_t> shownThicknessRevision;
    std::optional<double> shownManualThickness;
};

MainWindow::MainWindow(RuntimeInfo runtime,
                       std::shared_ptr<const application::DocumentImporter> importer,
                       std::shared_ptr<const application::ProjectWriter> writer,
                       std::shared_ptr<const application::SingleBendPreviewBuilder> previewBuilder,
                       core::ToolCatalog catalog)
    : impl_(std::make_unique<Impl>(this)) {
    impl_->writer = std::move(writer);
    impl_->previewBuilder = std::move(previewBuilder);
    setObjectName(QStringLiteral("mainWindow"));
    setAcceptDrops(true);
    setStyleSheet(QStringLiteral(
        "QPushButton#partPrimaryAction,QPushButton#applyToolSetup,"
        "QPushButton#checkBend,QPushButton#playBend{background:#087F83;color:white;"
        "border:1px solid #087F83;border-radius:4px;padding:8px 12px;}"
        "QPushButton#partPrimaryAction:disabled,QPushButton#applyToolSetup:disabled,"
        "QPushButton#checkBend:disabled,QPushButton#playBend:disabled{background:#E8ECEF;"
        "color:#526171;border-color:#DCE3E9;}"
        "QPushButton:focus{outline:2px solid #087F83;}"));
    impl_->title =
        QStringLiteral("3D Bending Simulator · %1").arg(text(runtime.applicationVersion));
    resize(1440, 900);
    impl_->viewer = new viewer::ViewerWidget(this);
    impl_->viewer->setDimensionDecimals(dimensionDecimalPlaces());
    impl_->viewer->setToolSegmentColors(toolSegmentColors());
    auto *workspace = new QWidget(this);
    auto *workspaceLayout = new QVBoxLayout(workspace);
    workspaceLayout->setContentsMargins(0, 0, 0, 0);
    workspaceLayout->setSpacing(0);
    impl_->routePanel = new RoutePanel(workspace);
    impl_->routePanel->hide();
    impl_->workspaceStack = new QStackedWidget(workspace);
    impl_->workspaceStack->setObjectName("stageWorkspace");
    impl_->workspaceStack->addWidget(impl_->viewer);
    impl_->toolWorkspace = new ToolWorkspace(impl_->workspaceStack);
    impl_->workspaceStack->addWidget(impl_->toolWorkspace);
    workspaceLayout->addWidget(impl_->workspaceStack, 1);
    setCentralWidget(workspace);
    impl_->controller = new ImportController(
        std::move(importer),
        [this](application::DocumentPtr document, std::uint64_t revision) {
            if (!document) {
                impl_->viewer->clearDocument(revision);
                return QString{};
            }
            return impl_->viewer->presentDocument(std::move(document), revision,
                                                  impl_->applyingRadiusVariant);
        },
        this);

    auto *fileMenu = menuBar()->addMenu(QStringLiteral("Файл"));
    auto *open = fileMenu->addAction(QStringLiteral("Открыть STEP или проект…"));
    open->setObjectName(QStringLiteral("openStepAction"));
    open->setShortcut(QKeySequence::Open);
    connect(open, &QAction::triggered, this, [this] {
        QString folder;
        const auto &session = impl_->controller->session();
        if (!session.projectPath().empty()) {
            folder = displayPath(session.projectPath().parent_path());
        } else if (const auto &document = session.document();
                   document && !document->metadata().sheetProfile) {
            folder = displayPath(document->metadata().sourcePath.parent_path());
        } else {
            const auto installed =
                QDir(QCoreApplication::applicationDirPath())
                    .filePath(QStringLiteral("../share/3d-bending-simulator/examples"));
            const auto local = QDir::current().filePath(QStringLiteral("examples"));
            folder = QDir(installed).exists() ? installed
                     : QDir(local).exists()   ? local
                                              : QString{};
        }
        const auto path = QFileDialog::getOpenFileName(
            this, QStringLiteral("Открыть деталь или проект"), folder,
            QStringLiteral(
                "Деталь и проект (*.step *.stp *.STEP *.STP *.bend *.BEND);;Все файлы (*)"));
        if (!path.isEmpty()) {
            openStep(path);
        }
    });
    impl_->profileAction = fileMenu->addAction(QStringLiteral("Новый профиль…"));
    impl_->profileAction->setObjectName(QStringLiteral("newSheetProfileAction"));
    connect(impl_->profileAction, &QAction::triggered, this,
            [this] { impl_->showSheetProfile(false); });
    impl_->saveAction = fileMenu->addAction(QStringLiteral("Сохранить проект"));
    impl_->saveAction->setObjectName(QStringLiteral("saveProjectAction"));
    impl_->saveAction->setShortcut(QKeySequence::Save);
    connect(impl_->saveAction, &QAction::triggered, this, [this] { impl_->save(false); });
    impl_->saveAsAction = fileMenu->addAction(QStringLiteral("Сохранить проект как…"));
    impl_->saveAsAction->setObjectName(QStringLiteral("saveProjectAsAction"));
    impl_->saveAsAction->setShortcut(QKeySequence::SaveAs);
    connect(impl_->saveAsAction, &QAction::triggered, this, [this] { impl_->save(true); });
    impl_->cancelAction = fileMenu->addAction(QStringLiteral("Отменить операцию"));
    impl_->cancelAction->setObjectName(QStringLiteral("cancelImportAction"));
    impl_->cancelAction->setShortcut(QKeySequence(Qt::Key_Escape));
    connect(impl_->cancelAction, &QAction::triggered, impl_->controller, &ImportController::cancel);
    impl_->closeAction = fileMenu->addAction(QStringLiteral("Закрыть деталь"));
    impl_->closeAction->setObjectName(QStringLiteral("closeDocumentAction"));
    impl_->closeAction->setIconText(QStringLiteral("Закрыть"));
    impl_->closeAction->setIcon(style()->standardIcon(QStyle::SP_DialogCloseButton));
    impl_->closeAction->setToolTip(QStringLiteral("Закрыть деталь · Ctrl+W"));
    impl_->closeAction->setShortcuts(
        {QKeySequence(QStringLiteral("Ctrl+W")), QKeySequence(QStringLiteral("Ctrl+F4"))});
    connect(impl_->closeAction, &QAction::triggered, this, [this] {
        if (impl_->canDiscard()) {
            impl_->controller->closeDocument();
        }
    });
    impl_->drawingAction = fileMenu->addAction(QStringLiteral("Чертёж / PDF…"));
    impl_->drawingAction->setObjectName(QStringLiteral("bendingDrawingAction"));
    impl_->drawingAction->setShortcut(QKeySequence(QStringLiteral("Ctrl+Shift+E")));
    impl_->drawingAction->setEnabled(false);
    impl_->drawingAction->setStatusTip(QStringLiteral("Виды и развёртка"));
    connect(impl_->drawingAction, &QAction::triggered, this, [this] {
        if (impl_->drawingDialog) {
            impl_->drawingDialog->showAtParent();
            return;
        }
        const auto &session = impl_->controller->session();
        if (!impl_->drawingBuilder || !impl_->controller->canPrepareDrawing())
            return;
        impl_->stopPlayback();
        auto *dialog = new DrawingDialog(
            *impl_->controller, impl_->drawingBuilder,
            impl_->drawingBaseRevision == session.revision() ? impl_->drawingBase : std::nullopt,
            this);
        dialog->setAttribute(Qt::WA_DeleteOnClose);
        impl_->drawingDialog = dialog;
        connect(dialog, &QDialog::finished, this, [this, dialog] {
            if (impl_->drawingDialog == dialog)
                impl_->drawingDialog.clear();
            impl_->refresh();
        });
        dialog->showAtParent();
    });
    impl_->flatDxfAction = fileMenu->addAction(QStringLiteral("Развёртка / DXF…"));
    impl_->flatDxfAction->setObjectName(QStringLiteral("flatDxfAction"));
    impl_->flatDxfAction->setEnabled(false);
    connect(impl_->flatDxfAction, &QAction::triggered, this, [this] {
        if (auto *dialog = impl_->flatDxfDialog.data()) {
            if (dialog->isMinimized())
                dialog->setWindowState(dialog->windowState() & ~Qt::WindowMinimized);
            dialog->show();
            dialog->raise();
            dialog->activateWindow();
            return;
        }
        auto &controller = *impl_->controller;
        const auto flat = controller.dxfFlatPattern();
        const auto &session = controller.session();
        if (!session.document() || !controller.canPrepareFlatPattern())
            return;
        const bool planar = isPlanarCutCandidate(session.document()->metadata().bendAnalysis);
        if (planar) {
            if (!flat && !controller.prepareFlatPattern(impl_->flatBuilder))
                return;
        } else if (!flat || !flat->info().cutProfile || !session.hasPartInputs()) {
            return;
        }
        impl_->stopPlayback();
        auto *dialog =
            new FlatDxfDialog(controller, impl_->flatBuilder,
                              displayPath(session.document()->metadata().sourcePath), this);
        impl_->flatDxfDialog = dialog;
        dialog->setAttribute(Qt::WA_DeleteOnClose);
        connect(dialog, &QDialog::finished, this, [this, dialog] {
            if (impl_->flatDxfDialog == dialog)
                impl_->flatDxfDialog.clear();
            impl_->refreshFlat();
        });
        dialog->show();
    });
    impl_->exportStepModelAction = fileMenu->addAction(QStringLiteral("Экспорт модели в STEP…"));
    impl_->exportStepModelAction->setObjectName(QStringLiteral("exportStepModelAction"));
    impl_->exportStepModelAction->setIconText(QStringLiteral("Экспорт STEP"));
    impl_->exportStepModelAction->setToolTip(QStringLiteral("Экспорт согнутой 3D-модели в STEP"));
    impl_->exportStepModelAction->setEnabled(false);
    connect(impl_->exportStepModelAction, &QAction::triggered, this,
            [this] { impl_->exportStepModel(); });
    fileMenu->addSeparator();
    auto *exit = fileMenu->addAction(QStringLiteral("Выход"));
    exit->setShortcut(QKeySequence::Quit);
    connect(exit, &QAction::triggered, this, &QWidget::close);
    auto *viewMenu = menuBar()->addMenu(QStringLiteral("Вид"));

    auto *toolbar = addToolBar(QStringLiteral("Подготовка"));
    toolbar->setObjectName(QStringLiteral("workflowToolbar"));
    toolbar->setMovable(false);
    toolbar->addAction(open);
    auto *quickClose = new QToolButton(toolbar);
    quickClose->setObjectName(QStringLiteral("quickClosePart"));
    quickClose->setDefaultAction(impl_->closeAction);
    quickClose->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    quickClose->setToolTip(QStringLiteral("Закрыть деталь · Ctrl+W"));
    quickClose->setAccessibleName(QStringLiteral("Закрыть текущую деталь"));
    toolbar->addWidget(quickClose);
    toolbar->addAction(impl_->saveAction);
    auto *exportStepButton = new QToolButton(toolbar);
    exportStepButton->setObjectName(QStringLiteral("exportStepModelButton"));
    exportStepButton->setDefaultAction(impl_->exportStepModelAction);
    exportStepButton->setToolButtonStyle(Qt::ToolButtonTextOnly);
    exportStepButton->setAccessibleName(impl_->exportStepModelAction->text());
    impl_->exportStepModelToolbarAction = toolbar->addWidget(exportStepButton);
    impl_->exportStepModelToolbarAction->setVisible(false);
    toolbar->addAction(impl_->cancelAction);
    auto *toolSetupAction = viewMenu->addAction(QStringLiteral("Инструмент"));
    toolSetupAction->setObjectName(QStringLiteral("toolSetupAction"));
    connect(toolSetupAction, &QAction::triggered, this, [this] {
        impl_->propertyTabs->setCurrentIndex(3);
        impl_->propertyTabs->parentWidget()->show();
    });
    if (auto *navigation = impl_->viewer->navigationMenu())
        viewMenu->addMenu(navigation);

    const auto addDock = [&](const QString &name, const QString &title, QWidget *widget,
                             Qt::DockWidgetArea area) {
        auto *dock = new QDockWidget(title, this);
        dock->setObjectName(name);
        dock->setWidget(widget);
        dock->setFeatures(QDockWidget::NoDockWidgetFeatures);
        dock->setTitleBarWidget(new QWidget(dock));
        addDockWidget(area, dock);
    };
    const auto taskPage = [](QWidget *content, QPushButton *primary, QWidget *parent,
                             QPushButton *secondary = nullptr) {
        auto *page = new QWidget(parent);
        auto *pageLayout = new QVBoxLayout(page);
        pageLayout->setContentsMargins(0, 0, 0, 0);
        pageLayout->setSpacing(0);
        auto *scroll = new QScrollArea(page);
        scroll->setWidgetResizable(true);
        scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setWidget(content);
        pageLayout->addWidget(scroll, 1);
        content->layout()->removeWidget(primary);
        auto *footer = new QWidget(page);
        auto *footerLayout = new QVBoxLayout(footer);
        footerLayout->setContentsMargins(18, 12, 18, 18);
        if (secondary)
            footerLayout->addWidget(secondary);
        primary->setMinimumHeight(44);
        footerLayout->addWidget(primary);
        pageLayout->addWidget(footer);
        page->setMinimumWidth(320);
        return page;
    };
    impl_->project = new QListWidget(this);
    impl_->project->setMinimumWidth(230);
    impl_->project->setMaximumHeight(100);
    impl_->project->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    auto *panel = new QWidget(this);
    auto *layout = new QVBoxLayout(panel);
    layout->setContentsMargins(18, 18, 18, 18);
    impl_->bendSummary = new QLabel(panel);
    impl_->bendSummary->setObjectName(QStringLiteral("bendSummary"));
    impl_->bendSummary->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    impl_->bendSummary->setWordWrap(true);
    impl_->bendSummary->setTextFormat(Qt::PlainText);
    impl_->cutoutNotice = new QLabel(panel);
    impl_->cutoutNotice->setObjectName(QStringLiteral("cutoutNotice"));
    impl_->cutoutNotice->setWordWrap(true);
    impl_->cutoutNotice->setTextFormat(Qt::PlainText);
    impl_->cutoutNotice->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    impl_->cutoutNotice->setStyleSheet(QStringLiteral("color:#85530C;"));
    impl_->showCutouts = new QPushButton(QStringLiteral("Подсветка вырезов"), panel);
    impl_->showCutouts->setObjectName(QStringLiteral("showIgnoredCutouts"));
    impl_->showCutouts->setCheckable(true);
    impl_->showCutouts->setChecked(true);
    connect(impl_->showCutouts, &QPushButton::toggled, impl_->viewer,
            &viewer::ViewerWidget::setCutoutsVisible);
    impl_->bendList = new QListView(panel);
    impl_->bendList->setObjectName(QStringLiteral("bendList"));
    impl_->bendList->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    impl_->bendList->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    impl_->bendList->setAccessibleName(QStringLiteral("Гибы детали"));
    impl_->bendModel = new QStandardItemModel(impl_->bendList);
    impl_->bendList->setModel(impl_->bendModel);
    impl_->addBendListEditor(impl_->bendList);
    auto *partTitle = new QLabel(QStringLiteral("Деталь"), panel);
    partTitle->setStyleSheet(QStringLiteral("font-size:18px;font-weight:500;"));
    impl_->partName = new QLabel(panel);
    impl_->partName->setObjectName(QStringLiteral("partName"));
    impl_->partName->setWordWrap(true);
    impl_->partName->setTextFormat(Qt::PlainText);
    layout->addWidget(partTitle);
    layout->addWidget(impl_->partName);
    const auto label = [&](const QString &name) {
        auto *result = new QLabel(panel);
        result->setObjectName(name);
        result->setWordWrap(true);
        result->setTextFormat(Qt::PlainText);
        result->setTextInteractionFlags(Qt::TextSelectableByMouse);
        layout->addWidget(result);
        return result;
    };
    impl_->properties = label(QStringLiteral("documentProperties"));
    impl_->projectState = label(QStringLiteral("projectState"));
    impl_->thickness = label(QStringLiteral("thicknessProperties"));
    impl_->flatAction = new QAction(QStringLiteral("Подготовить развёртку"), this);
    impl_->flatAction->setObjectName(QStringLiteral("flatPatternAction"));
    impl_->flatAction->setShortcut(QKeySequence(QStringLiteral("Ctrl+Shift+U")));
    addAction(impl_->flatAction);
    connect(impl_->flatAction, &QAction::triggered, this, [this] { impl_->showFlat(); });
    if (auto *menu = impl_->viewer->navigationMenu()) {
        menu->addSeparator();
        menu->addAction(impl_->flatAction);
        auto *source = menu->addAction(QStringLiteral("Показать деталь (STEP)"));
        connect(source, &QAction::triggered, this, [this] { impl_->showSource(); });
    }
    auto *views = impl_->partViewSwitch = new QWidget(panel);
    auto *viewLayout = new QHBoxLayout(views);
    viewLayout->setContentsMargins(0, 0, 0, 0);
    auto *viewGroup = new QButtonGroup(views);
    impl_->flatSource = new QPushButton(QStringLiteral("3D"), views);
    impl_->flatSource->setObjectName(QStringLiteral("showPartModel"));
    impl_->flatSource->setAccessibleName(QStringLiteral("Показать деталь в 3D"));
    impl_->flatButton = new QPushButton(QStringLiteral("Развёртка"), views);
    impl_->flatButton->setObjectName(QStringLiteral("showFlatPattern"));
    for (auto *button : {impl_->flatSource, impl_->flatButton}) {
        button->setCheckable(true);
        button->setMinimumHeight(32);
        viewGroup->addButton(button);
        viewLayout->addWidget(button, 1);
    }
    impl_->flatSource->setChecked(true);
    layout->insertWidget(2, views);
    connect(impl_->flatButton, &QPushButton::clicked, impl_->flatAction, &QAction::trigger);
    connect(impl_->flatSource, &QPushButton::clicked, this, [this] { impl_->showSource(); });
    auto *sheetSides = new QCheckBox(QStringLiteral("Стороны A/B"), panel);
    sheetSides->setObjectName(QStringLiteral("sheetSidesToggle"));
    sheetSides->setMinimumHeight(32);
    sheetSides->setToolTip(
        QStringLiteral("Две стороны листа сохраняют цвет при гибке и развороте детали. Метка 1 "
                       "показывает исходный край."));
    sheetSides->hide();
    layout->insertWidget(layout->indexOf(views) + 1, sheetSides);
    if (auto *action = impl_->viewer->sheetOrientationAction()) {
        const auto sync = [action, sheetSides] {
            const QSignalBlocker blocked(sheetSides);
            const bool available = action->isEnabled();
            sheetSides->setChecked(action->isChecked());
            sheetSides->setEnabled(available);
            sheetSides->setVisible(available);
        };
        connect(action, &QAction::changed, this, sync);
        connect(sheetSides, &QCheckBox::toggled, action, &QAction::setChecked);
        sync();
    }
    impl_->flatStatus = label(QStringLiteral("flatPatternStatus"));
    impl_->editInputs = new QPushButton(panel);
    impl_->editInputs->setObjectName(QStringLiteral("editPartInputs"));
    impl_->editInputs->setAccessibleName(QStringLiteral("Изменить исходные данные детали"));
    impl_->editInputs->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    impl_->editInputs->setStyleSheet(QStringLiteral("text-align: left; padding: 5px 8px;"));
    layout->addWidget(impl_->editInputs);
    connect(impl_->editInputs, &QPushButton::clicked, this, [this] { impl_->editPartInputs(); });
    impl_->radiusPanel = new BendRadiusPanel(*impl_->controller, panel);
    layout->addWidget(impl_->radiusPanel);
    impl_->radiusPanel->applyVariant = [this] { impl_->applyBendRadiusVariant(); };
    impl_->radiusPanel->prepareSource = [this] { impl_->prepareRadiusSource(); };
    impl_->ignoreCrossBendCutouts =
        new QCheckBox(QStringLiteral("Не учитывать отверстия на гибе"), panel);
    impl_->ignoreCrossBendCutouts->setObjectName(QStringLiteral("ignoreCrossBendCutouts"));
    impl_->ignoreCrossBendCutouts->setToolTip(
        QStringLiteral("Заполнить отверстия на временной копии для расчёта развёртки"));
    impl_->ignoreCrossBendCutouts->hide();
    layout->insertWidget(layout->indexOf(impl_->flatStatus) + 1, impl_->ignoreCrossBendCutouts);
    connect(impl_->ignoreCrossBendCutouts, &QCheckBox::clicked, this, [this](bool checked) {
        if (impl_->controller->setAllowCrossBendCutouts(checked))
            impl_->showFlat();
        else
            impl_->refreshFlat();
    });
    layout->addWidget(impl_->cutoutNotice);
    layout->addWidget(impl_->showCutouts);
    impl_->partBendsTitle = label(QStringLiteral("partBendsTitle"));
    layout->addWidget(impl_->bendList);
    auto *editBend = new QPushButton(QStringLiteral("Параметры операции…"), panel);
    impl_->editBend = editBend;
    editBend->setObjectName(QStringLiteral("editSelectedBend"));
    editBend->setFlat(true);
    layout->addWidget(editBend);
    connect(editBend, &QPushButton::clicked, this,
            [this] { impl_->propertyTabs->setCurrentIndex(1); });
    impl_->partReadiness = label(QStringLiteral("partReadiness"));
    impl_->thicknessInput = new QDoubleSpinBox(panel);
    impl_->thicknessInput->setObjectName(QStringLiteral("thicknessInput"));
    impl_->thicknessInput->setAccessibleName(QStringLiteral("Толщина листа в миллиметрах"));
    impl_->thicknessInput->setDecimals(6);
    impl_->thicknessInput->setRange(0.0, 1000000.0);
    impl_->thicknessInput->setSpecialValueText(QStringLiteral("Не определена"));
    impl_->thicknessInput->setSuffix(QStringLiteral(" мм"));
    layout->addWidget(impl_->thicknessInput);
    impl_->applyThickness = new QPushButton(QStringLiteral("Применить толщину вручную"), panel);
    impl_->applyThickness->setObjectName(QStringLiteral("applyThickness"));
    layout->addWidget(impl_->applyThickness);
    connect(impl_->thicknessInput, &QDoubleSpinBox::valueChanged, this, [this](double value) {
        const auto &session = impl_->controller->session();
        impl_->applyThickness->setEnabled(session.document() && !impl_->controller->hasWork() &&
                                          value > 0.0);
    });
    connect(impl_->applyThickness, &QPushButton::clicked, this, [this] {
        const auto validation =
            impl_->controller->setManualThickness(impl_->thicknessInput->value());
        if (validation == ThicknessValidation::ConflictsWithGeometry ||
            validation == ThicknessValidation::Invalid) {
            QMessageBox::warning(
                this, QStringLiteral("Толщина не применена"),
                QStringLiteral("Значение недопустимо или противоречит определённой толщине модели. "
                               "CAD-геометрия не изменяется."));
        }
    });
    impl_->automaticThickness =
        new QPushButton(QStringLiteral("Использовать автоопределение"), panel);
    impl_->automaticThickness->setObjectName(QStringLiteral("automaticThickness"));
    layout->addWidget(impl_->automaticThickness);
    connect(impl_->automaticThickness, &QPushButton::clicked, impl_->controller,
            &ImportController::useAutomaticThickness);
    impl_->pairs = new QComboBox(panel);
    impl_->pairs->setObjectName(QStringLiteral("thicknessEvidence"));
    impl_->pairs->setAccessibleName(QStringLiteral("Пары поверхностей для измерения толщины"));
    layout->addWidget(impl_->pairs);
    impl_->showPair = new QPushButton(QStringLiteral("Показать поверхности"), panel);
    impl_->showPair->setObjectName(QStringLiteral("showThicknessFaces"));
    layout->addWidget(impl_->showPair);
    connect(impl_->showPair, &QPushButton::clicked, this, [this] {
        if (impl_->wantFlat)
            impl_->showSource();
        impl_->showThicknessEvidence(true);
    });
    connect(impl_->pairs, &QComboBox::currentIndexChanged, this,
            [this](int) { impl_->showThicknessEvidence(true); });
    connect(impl_->bendList->selectionModel(), &QItemSelectionModel::currentChanged, this, [this] {
        impl_->viewingRoute = false;
        impl_->viewingDraft = false;
        if (impl_->scenePreview() || impl_->controller->isPreparingPreview()) {
            impl_->controller->discardBendPreview();
        }
        impl_->showSelectedBend(true);
        impl_->refreshPreview();
    });
    const auto pickRadiusContext = [this](const QModelIndex &item) {
        const auto row = static_cast<std::size_t>(item.row());
        const bool single = row < impl_->bendRows.size() && impl_->bendRows[row].size() == 1;
        impl_->radiusPanel->setSelectedBend(single ? std::optional{impl_->bendRows[row].front()}
                                                   : std::nullopt);
    };
    connect(impl_->bendList, &QListView::clicked, this, pickRadiusContext);
    connect(impl_->bendList, &QListView::activated, this, pickRadiusContext);
    impl_->selection = label(QStringLiteral("faceProperties"));
    auto *measurementsToggle = new QToolButton(panel);
    impl_->measurementsToggle = measurementsToggle;
    measurementsToggle->setObjectName(QStringLiteral("measurementsToggle"));
    measurementsToggle->setText(QStringLiteral("Диагностика"));
    measurementsToggle->setCheckable(true);
    measurementsToggle->setArrowType(Qt::RightArrow);
    measurementsToggle->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    measurementsToggle->setMinimumHeight(32);
    auto *measurements = new QWidget(panel);
    measurements->setObjectName(QStringLiteral("partDiagnosticsDetails"));
    impl_->measurements = measurements;
    auto *measurementsLayout = new QVBoxLayout(measurements);
    measurementsLayout->setContentsMargins(0, 0, 0, 0);
    measurementsLayout->addWidget(impl_->project);
    for (auto *w : std::initializer_list<QWidget *>{
             impl_->thickness, impl_->pairs, impl_->showPair, impl_->thicknessInput,
             impl_->applyThickness, impl_->automaticThickness, impl_->bendSummary, impl_->selection,
             impl_->properties, impl_->projectState}) {
        layout->removeWidget(w);
        measurementsLayout->addWidget(w);
    }
    layout->addWidget(measurementsToggle);
    layout->addWidget(measurements);
    measurements->hide();
    connect(measurementsToggle, &QToolButton::toggled, measurements,
            [measurementsToggle, measurements](bool openDetails) {
                measurementsToggle->setArrowType(openDetails ? Qt::DownArrow : Qt::RightArrow);
                measurements->setVisible(openDetails);
            });
    impl_->error = label(QStringLiteral("importError"));
    impl_->error->setStyleSheet(QStringLiteral("color:#9D2828;"));
    impl_->diagnostics = new QPlainTextEdit(measurements);
    impl_->diagnostics->setObjectName(QStringLiteral("importDiagnostics"));
    impl_->diagnostics->setReadOnly(true);
    impl_->diagnostics->setMaximumHeight(150);
    impl_->diagnostics->setAccessibleName(QStringLiteral("Подробности диагностики импорта"));
    measurementsLayout->addWidget(impl_->diagnostics);
    layout->addStretch();
    impl_->partPrimary = new QPushButton(panel);
    impl_->partPrimary->setObjectName(QStringLiteral("partPrimaryAction"));
    impl_->partPrimary->setMinimumHeight(44);
    layout->addWidget(impl_->partPrimary);
    connect(impl_->partPrimary, &QPushButton::clicked, this, [this, open] {
        if (!impl_->controller->session().document()) {
            open->trigger();
        } else {
            impl_->propertyTabs->setCurrentIndex(3);
        }
    });
    impl_->profileButton = new QPushButton(panel);
    impl_->profileButton->setObjectName(QStringLiteral("sheetProfileAction"));
    impl_->profileButton->setMinimumHeight(36);
    connect(impl_->profileButton, &QPushButton::clicked, this, [this] {
        const auto &document = impl_->controller->session().document();
        impl_->showSheetProfile(document && document->metadata().sheetProfile.has_value());
    });
    auto *partPage = taskPage(panel, impl_->partPrimary, this, impl_->profileButton);
    auto *bendPanel = new QWidget(this);
    auto *bendLayout = new QVBoxLayout(bendPanel);
    auto *angleList = new QListView(bendPanel);
    angleList->setObjectName(QStringLiteral("angleBendList"));
    angleList->setAccessibleName(QStringLiteral("Гибы детали"));
    angleList->setModel(impl_->bendModel);
    angleList->setSelectionModel(impl_->bendList->selectionModel());
    impl_->addBendListEditor(angleList);
    angleList->setMinimumHeight(110);
    angleList->setMaximumHeight(180);
    angleList->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    bendLayout->addWidget(angleList);
    impl_->bendBindingWarning = new QLabel(bendPanel);
    impl_->bendBindingWarning->setObjectName(QStringLiteral("bendBindingWarning"));
    impl_->bendBindingWarning->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    impl_->bendBindingWarning->setWordWrap(true);
    impl_->bendBindingWarning->setTextFormat(Qt::PlainText);
    impl_->bendBindingWarning->setStyleSheet(QStringLiteral("color:#9D2828;"));
    bendLayout->addWidget(impl_->bendBindingWarning);
    impl_->bendProperties = new QLabel(bendPanel);
    impl_->bendProperties->setObjectName(QStringLiteral("bendProperties"));
    impl_->bendProperties->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    impl_->bendProperties->setWordWrap(true);
    impl_->bendProperties->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    impl_->bendProperties->setTextFormat(Qt::PlainText);
    impl_->bendProperties->setTextInteractionFlags(Qt::TextSelectableByMouse);
    bendLayout->addWidget(impl_->bendProperties);
    impl_->strokeSegments = new QPushButton(QStringLiteral("Ходы гибки…"), bendPanel);
    impl_->strokeSegments->setObjectName(QStringLiteral("strokeSegments"));
    bendLayout->addWidget(impl_->strokeSegments);
    connect(impl_->strokeSegments, &QPushButton::clicked, this,
            [this] { impl_->editBendStroke(impl_->bendList->currentIndex()); });
    bendLayout->addWidget(new QLabel(QStringLiteral("Решение по зоне сгиба"), bendPanel));
    impl_->bendReview = new QComboBox(bendPanel);
    impl_->bendReview->setObjectName(QStringLiteral("bendReview"));
    impl_->bendReview->setAccessibleName(QStringLiteral("Подтверждение зоны сгиба"));
    for (const auto review : {BendReview::Pending, BendReview::Confirmed, BendReview::Excluded,
                              BendReview::Automatic}) {
        impl_->bendReview->addItem(reviewText(review));
    }
    bendLayout->addWidget(impl_->bendReview);
    connect(impl_->bendReview, &QComboBox::activated, this, [this](int index) {
        if (index >= 0 && index <= 3)
            impl_->controller->setBendReview(impl_->selectedBendZones(),
                                             static_cast<BendReview>(index));
    });
    impl_->bendTargetStatus = new QLabel(bendPanel);
    impl_->bendTargetStatus->setObjectName(QStringLiteral("bendTargetStatus"));
    impl_->bendTargetStatus->setTextFormat(Qt::PlainText);
    impl_->bendTargetStatus->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    impl_->bendTargetStatus->setWordWrap(true);
    bendLayout->addWidget(impl_->bendTargetStatus);
    impl_->targetGroup = new QGroupBox(QStringLiteral("Целевые параметры сгиба"), bendPanel);
    auto *targetLayout = new QFormLayout(impl_->targetGroup);
    targetLayout->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    targetLayout->setRowWrapPolicy(QFormLayout::WrapLongRows);
    impl_->targetAngle = new QDoubleSpinBox(impl_->targetGroup);
    impl_->targetAngle->setObjectName(QStringLiteral("bendTargetAngle"));
    impl_->targetAngle->setAccessibleName(QStringLiteral("Целевой угол поворота в градусах"));
    impl_->targetAngle->setDecimals(6);
    impl_->targetAngle->setRange(1.0, 179.0);
    impl_->targetAngle->setSuffix(QStringLiteral("°"));
    targetLayout->addRow(QStringLiteral("Поворот от плоскости:"), impl_->targetAngle);
    impl_->targetRadius = new QDoubleSpinBox(impl_->targetGroup);
    impl_->targetRadius->setObjectName(QStringLiteral("bendTargetRadius"));
    impl_->targetRadius->setAccessibleName(
        QStringLiteral("Целевой внутренний радиус в миллиметрах"));
    impl_->targetRadius->setDecimals(6);
    impl_->targetRadius->setRange(0.0, 1000000.0);
    impl_->targetRadius->setSuffix(QStringLiteral(" мм"));
    targetLayout->addRow(QStringLiteral("Внутренний радиус:"), impl_->targetRadius);
    auto *targetHint = new QLabel(
        QStringLiteral("0° — плоский лист, 90° — прямой сгиб. Поддерживаемое задание: 1–179°. "
                       "Это целевая форма, не угол хода пресса.\n\n"
                       "Для распознанной зоны автоматически используются параметры CAD. "
                       "Исключённая зона не участвует в проверке. Сохранённые неподтверждённые "
                       "решения требуют выбора режима зоны."),
        bendPanel);
    targetHint->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    targetHint->setWordWrap(true);
    impl_->applyBendTarget =
        new QPushButton(QStringLiteral("Применить задание"), impl_->targetGroup);
    impl_->applyBendTarget->setObjectName(QStringLiteral("applyBendTarget"));
    impl_->resetBendTarget =
        new QPushButton(QStringLiteral("Сбросить задание"), impl_->targetGroup);
    impl_->resetBendTarget->setObjectName(QStringLiteral("resetBendTarget"));
    targetLayout->addRow(impl_->applyBendTarget);
    targetLayout->addRow(impl_->resetBendTarget);
    bendLayout->addWidget(impl_->targetGroup);
    bendLayout->addWidget(targetHint);
    auto *backToPart = new QPushButton(QStringLiteral("← К детали"), bendPanel);
    bendLayout->insertWidget(0, backToPart);
    connect(backToPart, &QPushButton::clicked, this,
            [this] { impl_->propertyTabs->setCurrentIndex(0); });
    bendLayout->addStretch();
    connect(impl_->targetAngle, &QDoubleSpinBox::valueChanged, this,
            [this] { impl_->updateTargetButtons(); });
    connect(impl_->targetRadius, &QDoubleSpinBox::valueChanged, this,
            [this] { impl_->updateTargetButtons(); });
    connect(impl_->applyBendTarget, &QPushButton::clicked, this, [this] {
        impl_->controller->setBendTarget(
            impl_->selectedBendZones(),
            core::BendTarget{impl_->targetAngle->value() * std::numbers::pi / 180.0,
                             impl_->targetRadius->value()});
    });
    connect(impl_->resetBendTarget, &QPushButton::clicked, this,
            [this] { impl_->controller->setBendTarget(impl_->selectedBendZones(), {}); });
    auto *bendScroll = new QScrollArea(this);
    bendScroll->setWidgetResizable(true);
    bendScroll->setMinimumWidth(300);
    bendScroll->setWidget(bendPanel);
    impl_->propertyTabs = new QTabWidget(this);
    impl_->propertyTabs->setObjectName(QStringLiteral("propertiesTabs"));
    impl_->propertyTabs->tabBar()->hide();
    impl_->propertyTabs->addTab(partPage, QStringLiteral("Деталь"));
    impl_->propertyTabs->addTab(bendScroll, QStringLiteral("Углы"));
    auto *operationPanel = new QWidget(this);
    auto *operationLayout = new QVBoxLayout(operationPanel);
    operationLayout->setContentsMargins(18, 18, 18, 8);
    auto *operationTitle = new QLabel(QStringLiteral("Гибка"), operationPanel);
    operationTitle->setStyleSheet(QStringLiteral("font-size:18px;font-weight:500;"));
    operationTitle->setWordWrap(true);
    operationLayout->addWidget(operationTitle);
    impl_->operationSummary = new QLabel(operationPanel);
    impl_->operationSummary->setObjectName("selectedOperationSummary");
    impl_->operationSummary->setWordWrap(true);
    impl_->operationSummary->setTextFormat(Qt::PlainText);
    operationLayout->addWidget(impl_->operationSummary);
    auto *bendLabels = impl_->bendLabels =
        new QCheckBox(QStringLiteral("Метки гибов"), operationPanel);
    bendLabels->setObjectName(QStringLiteral("showBendLabels"));
    bendLabels->setToolTip(QStringLiteral("Показать буквы гибов в ленте шагов и на детали"));
    const auto bendLabelsKey = QStringLiteral("display/bendLabels");
    const bool showBendLabels = preferences()->value(bendLabelsKey, true).toBool();
    bendLabels->setChecked(showBendLabels);
    impl_->routePanel->setBendLabelsVisible(showBendLabels);
    operationLayout->addWidget(bendLabels);
    connect(bendLabels, &QCheckBox::toggled, this, [this, bendLabelsKey](bool visible) {
        preferences()->setValue(bendLabelsKey, visible);
        impl_->routePanel->setBendLabelsVisible(visible);
        if (!visible ||
            (!impl_->controller->isPreparingDraft() && !impl_->controller->isPreparingRoute() &&
             !impl_->viewingSource && impl_->displayedPreview == impl_->scenePreview()))
            impl_->viewer->setPreviewBendLabels(impl_->routePanel->previewBendLabels());
    });
    impl_->checkFlatButton = new QPushButton(operationPanel);
    impl_->checkFlatButton->setObjectName(QStringLiteral("checkFlatPattern"));
    connect(impl_->checkFlatButton, &QPushButton::clicked, impl_->flatAction, &QAction::trigger);
    operationLayout->addWidget(impl_->checkFlatButton);
    impl_->checkFlatSource = new QPushButton(QStringLiteral("Показать деталь"), operationPanel);
    connect(impl_->checkFlatSource, &QPushButton::clicked, this, [this] { impl_->showSource(); });
    operationLayout->addWidget(impl_->checkFlatSource);
    impl_->checkFlatStatus = new QLabel(operationPanel);
    impl_->checkFlatStatus->setWordWrap(true);
    operationLayout->addWidget(impl_->checkFlatStatus);
    impl_->checkBend = new QPushButton(QStringLiteral("Проверить гибку"), operationPanel);
    impl_->checkBend->setObjectName(QStringLiteral("checkBend"));
    impl_->checkBend->setMinimumHeight(40);

    impl_->fixedSide = new QComboBox(operationPanel);
    impl_->fixedSide->setObjectName(QStringLiteral("fixedBendSide"));
    impl_->fixedSide->setAccessibleName(QStringLiteral("Неподвижная полка сгиба"));
    impl_->fixedSide->addItems(
        {QStringLiteral("Полка 1 неподвижна"), QStringLiteral("Полка 2 неподвижна")});

    impl_->preparePreview = new QPushButton(QStringLiteral("Показать движение"), operationPanel);
    impl_->preparePreview->setObjectName(QStringLiteral("prepareBendPreview"));

    impl_->previewStatus = new QLabel(operationPanel);
    impl_->previewStatus->setObjectName(QStringLiteral("bendPreviewStatus"));
    impl_->previewStatus->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    impl_->previewStatus->setWordWrap(true);
    impl_->previewStatus->setTextFormat(Qt::PlainText);
    impl_->previewStatus->setTextInteractionFlags(Qt::TextSelectableByMouse);
    impl_->checkSummary = new QLabel(operationPanel);
    impl_->checkSummary->setObjectName(QStringLiteral("bendCheckSummary"));
    impl_->checkSummary->setTextFormat(Qt::PlainText);
    impl_->checkSummary->setWordWrap(true);
    impl_->checkSummary->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    impl_->checkSummary->setStyleSheet(
        QStringLiteral("background:#F0F3F6;color:#1C2938;border-radius:4px;padding:12px;"));
    operationLayout->addWidget(impl_->checkSummary);
    impl_->resolveCheck = new QPushButton(operationPanel);
    impl_->resolveCheck->setObjectName(QStringLiteral("resolveCheckProblem"));
    operationLayout->addWidget(impl_->resolveCheck);
    connect(impl_->resolveCheck, &QPushButton::clicked, this, [this] {
        if (impl_->checkAction == Impl::CheckAction::Tools) {
            if (impl_->stageToolIssueIndex && !impl_->stageSetupIssue.isEmpty())
                impl_->editRouteTool(*impl_->stageToolIssueIndex);
            else
                impl_->propertyTabs->setCurrentIndex(3);
        } else if (impl_->checkAction == Impl::CheckAction::Bend) {
            impl_->propertyTabs->setCurrentIndex(1);
        } else {
            impl_->showSource();
            impl_->propertyTabs->setCurrentIndex(0);
            if (impl_->checkAction == Impl::CheckAction::Thickness) {
                impl_->measurementsToggle->setChecked(true);
                impl_->thicknessInput->setFocus();
            }
        }
        impl_->refreshPreview();
    });
    impl_->checkScope = new QLabel(operationPanel);
    impl_->checkScope->setObjectName(QStringLiteral("bendCheckScope"));
    impl_->checkScope->setWordWrap(true);
    impl_->checkScope->setTextFormat(Qt::PlainText);
    impl_->checkScope->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    impl_->checkScope->setStyleSheet(QStringLiteral("color:#526171;font-size:12px;"));
    auto *reportToggle = impl_->bendDetailsToggle = new QToolButton(operationPanel);
    reportToggle->setObjectName(QStringLiteral("routeActionsToggle"));
    reportToggle->setText(QStringLiteral("Дополнительно"));
    reportToggle->setArrowType(Qt::RightArrow);
    reportToggle->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    reportToggle->setCheckable(true);
    reportToggle->setMinimumHeight(32);
    auto *report = impl_->bendDetails = new QWidget(operationPanel);
    report->setObjectName("checkReportDetails");
    auto *reportLayout = new QVBoxLayout(report);
    reportLayout->setContentsMargins(0, 0, 0, 0);
    reportLayout->addWidget(impl_->routePanel->advancedWidget());
    reportLayout->addWidget(impl_->checkScope);
    reportLayout->addWidget(impl_->previewStatus);
    reportLayout->addWidget(impl_->routePanel->reportWidget());
    report->hide();
    connect(reportToggle, &QToolButton::toggled, report, [report, reportToggle](bool expanded) {
        reportToggle->setArrowType(expanded ? Qt::DownArrow : Qt::RightArrow);
        report->setVisible(expanded);
    });
    impl_->firstBend = new QPushButton(QStringLiteral("Показать первый гиб"), operationPanel);
    impl_->firstBend->setObjectName(QStringLiteral("openFirstBend"));
    impl_->firstBend->hide();
    connect(impl_->firstBend, &QPushButton::clicked, this,
            [this] { impl_->routePanel->select(1); });
    operationLayout->addWidget(impl_->firstBend);
    operationLayout->addWidget(impl_->routePanel);
    impl_->singleRouteTool = new QPushButton(QStringLiteral("Инструмент…"), operationPanel);
    impl_->singleRouteTool->setObjectName("singleRouteEditTool");
    impl_->singleRouteTool->hide();
    operationLayout->addWidget(impl_->singleRouteTool);
    connect(impl_->singleRouteTool, &QPushButton::clicked, this,
            [this] { impl_->openRouteTools(); });
    auto *advanced = new QWidget(report);
    impl_->kinematicsPanel = advanced;
    auto *advancedLayout = new QVBoxLayout(advanced);
    advancedLayout->setContentsMargins(0, 0, 0, 0);
    advancedLayout->addWidget(new QLabel(QStringLiteral("Просмотр без инструмента"), advanced));
    advancedLayout->addWidget(impl_->fixedSide);
    advancedLayout->addWidget(impl_->preparePreview);
    reportLayout->addWidget(advanced);
    operationLayout->addWidget(reportToggle, 0, Qt::AlignLeft);
    operationLayout->addWidget(report);
    operationLayout->addStretch();
    operationLayout->addWidget(impl_->checkBend);
    auto *operationPage = taskPage(operationPanel, impl_->checkBend, this);
    impl_->propertyTabs->addTab(operationPage, QStringLiteral("Операция"));
    auto *toolPanel = new QWidget(this);
    auto *toolLayout = new QVBoxLayout(toolPanel);
    toolLayout->setContentsMargins(18, 18, 18, 8);
    auto *toolHeading = new QLabel(QStringLiteral("Гибочный инструмент"), toolPanel);
    toolLayout->addWidget(toolHeading);
    impl_->toolAssignmentScope = new QComboBox(toolPanel);
    impl_->toolAssignmentScope->setObjectName("toolAssignmentScope");
    impl_->toolAssignmentScope->setAccessibleName(QStringLiteral("Назначение инструмента"));
    impl_->toolAssignmentScope->setToolTip(
        QStringLiteral("Шаг 0 — вся деталь. Другие шаги — выбранный гиб. "
                       "Здесь можно изменить область назначения без расчёта."));
    impl_->toolAssignmentScope->addItem(QStringLiteral("Вся деталь"), QString{});
    toolLayout->addWidget(impl_->toolAssignmentScope);
    impl_->applyTools = new QPushButton(QStringLiteral("Проверить гибку"), toolPanel);
    impl_->applyTools->setObjectName(QStringLiteral("applyToolSetup"));
    impl_->applyTools->setMinimumHeight(40);

    impl_->toolSelection = new ToolSelectionWidget(std::move(catalog), toolPanel);
    impl_->toolWorkspace->bindSelection(impl_->toolSelection);
    impl_->toolSelection->onAppearanceChanged = [this] {
        impl_->viewer->setToolSegmentColors(toolSegmentColors());
    };
    toolLayout->addWidget(impl_->toolSelection);
    impl_->assignBendTool = new QPushButton(toolPanel);
    impl_->assignBendTool->setObjectName("assignBendTool");
    impl_->assignBendTool->setToolTip(
        QStringLiteral("Сохранить только выбранному гибу без расчёта"));
    toolLayout->addWidget(impl_->assignBendTool);
    impl_->toolAssignmentStatus = new QLabel(toolPanel);
    impl_->toolAssignmentStatus->setObjectName("toolAssignmentStatus");
    impl_->toolAssignmentStatus->setWordWrap(true);
    toolLayout->addWidget(impl_->toolAssignmentStatus);
    impl_->toolMode = new QComboBox(toolPanel);
    impl_->toolMode->setObjectName(QStringLiteral("toolPreviewMode"));
    impl_->toolMode->setAccessibleName(QStringLiteral("Режим просмотра инструмента"));
    impl_->toolMode->setToolTip(QStringLiteral("Режим применяется кнопкой подготовки"));
    impl_->toolMode->addItems(
        {QStringLiteral("Гибка с инструментом"), QStringLiteral("Начальная установка")});
    auto *extraTools = new QWidget(toolPanel);
    auto *extraToolsLayout = new QVBoxLayout(extraTools);
    extraToolsLayout->setContentsMargins(0, 0, 0, 0);
    auto *extraToolsToggle = new QToolButton(toolPanel);
    extraToolsToggle->setText(QStringLiteral("Другие виды просмотра ▸"));
    extraToolsToggle->setCheckable(true);
    extraToolsToggle->setMinimumHeight(30);
    toolLayout->addWidget(extraToolsToggle);
    toolLayout->addWidget(extraTools);
    extraToolsLayout->addWidget(impl_->toolMode);
    extraTools->hide();
    connect(extraToolsToggle, &QToolButton::toggled, extraTools, &QWidget::setVisible);
    connect(impl_->toolMode, &QComboBox::currentIndexChanged, this, [this](int) {
        impl_->setupAttempt.reset();
        impl_->controller->discardBendPreview();
    });
    impl_->clearTools = new QPushButton(QStringLiteral("Удалить настройку инструмента"), toolPanel);
    impl_->clearTools->setObjectName(QStringLiteral("clearToolSetup"));
    extraToolsLayout->addWidget(impl_->clearTools);
    impl_->toolStatus = new QLabel(toolPanel);
    impl_->toolStatus->setObjectName(QStringLiteral("toolSetupStatus"));
    impl_->toolStatus->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    impl_->toolStatus->setWordWrap(true);
    impl_->toolStatus->setTextFormat(Qt::PlainText);
    impl_->toolStatus->setTextInteractionFlags(Qt::TextSelectableByMouse);
    toolLayout->addWidget(impl_->toolStatus);
    toolLayout->addStretch();
    toolLayout->addWidget(impl_->applyTools);
    auto *toolPage = taskPage(toolPanel, impl_->applyTools, this);
    impl_->propertyTabs->addTab(toolPage, QStringLiteral("Инструмент"));
    connect(impl_->applyTools, &QPushButton::clicked, this,
            [this] { impl_->enterBendingStage(true); });
    connect(impl_->assignBendTool, &QPushButton::clicked, this,
            [this] { impl_->assignSelectedTool(); });
    connect(impl_->toolAssignmentScope, &QComboBox::currentIndexChanged, this, [this](int at) {
        if (at < 0)
            return;
        const auto id = impl_->toolAssignmentScope->itemData(at).toString().toStdString();
        const bool joint = impl_->toolAssignmentScope->itemData(at, Qt::UserRole + 1).toBool();
        if (id == impl_->toolContextId && joint == !impl_->toolContextMembers.empty())
            return;
        impl_->cancelCheckedToolSelection(true);
        std::optional<std::size_t> index;
        for (const auto i : impl_->controller->session().orderedBends())
            if (impl_->controller->session().bend(i)->id == id)
                index = i;
        impl_->setToolContext(index, joint);
        impl_->refreshPreview();
    });
    connect(impl_->checkBend, &QPushButton::clicked, this, [this] {
        impl_->toolMode->setCurrentIndex(0);
        impl_->checkTools();
    });
    impl_->toolSelection->onChanged = [this](ToolSelectionWidget::Change selected) {
        impl_->cancelCheckedToolSelection(true);
        impl_->beginPreviewReplacement(true);
        impl_->setupAttempt.reset();
        const bool firstChange = !impl_->toolDraftChanged;
        impl_->toolDraftChanged = true;
        impl_->toolDraftSuggested = false;
        impl_->toolDraftPunchSelected |= selected == ToolSelectionWidget::Change::Punch ||
                                         selected == ToolSelectionWidget::Change::Pair;
        impl_->toolDraftDieSelected |= selected == ToolSelectionWidget::Change::Die ||
                                       selected == ToolSelectionWidget::Change::Pair;
        impl_->stageSetupIssue.clear();
        impl_->stageToolIssueIndex.reset();
        if (firstChange)
            impl_->controller->discardToolChecks();
        else
            impl_->refreshPreview();
    };
    impl_->checkedToolDialog = new ToolSearchDialog(this);
    impl_->checkedToolDialog->onCancel = [this] { impl_->cancelCheckedToolSelection(); };
    impl_->checkedToolDialog->onContinue = [this] {
        impl_->prepareCheckedToolSelection(impl_->checkedSectionsOnly);
    };
    impl_->checkedToolDialog->onQuick = [this] {
        impl_->checkedToolDialog->hide();
        findChild<QAction *>("recommendToolsQuick")->trigger();
        impl_->propertyTabs->setCurrentIndex(3);
    };
    impl_->checkedToolDialog->onManual = [this] {
        impl_->cancelCheckedToolSelection(true);
        impl_->checkedToolDialog->hide();
        impl_->propertyTabs->setCurrentIndex(3);
        impl_->toolWorkspace->setFocus();
    };
    impl_->toolSelection->onCheckedRecommend = [this] {
        impl_->prepareCheckedToolSelection(!impl_->checkedToolVariants.empty() &&
                                           impl_->checkedSectionsOnly);
    };
    impl_->toolSelection->onCheckedAssemblies = [this] {
        impl_->prepareCheckedToolSelection(true);
    };
    impl_->toolSelection->onCancelChecked = [this] { impl_->cancelCheckedToolSelection(true); };
    connect(impl_->clearTools, &QPushButton::clicked, this, [this] {
        std::vector<application::BendToolUpdate> updates;
        for (const auto i : impl_->controller->session().orderedBends()) {
            const auto *entry = impl_->controller->session().bend(i);
            if (included(entry->review) && impl_->inToolContext(entry->id))
                updates.push_back({i, {}, {}});
        }
        impl_->beginPreviewReplacement();
        impl_->toolDraftChanged = false;
        impl_->controller->setBendToolAssignments(updates);
        impl_->refreshPreview();
    });
    addDock(QStringLiteral("propertiesDock"), QStringLiteral("Текущая задача"), impl_->propertyTabs,
            Qt::RightDockWidgetArea);
    impl_->propertyTabs->setStyleSheet(QStringLiteral(
        "QTabWidget::pane{border:0;background:white;}QScrollArea{border:0;background:white;}"));
    resizeDocks({findChild<QDockWidget *>(QStringLiteral("propertiesDock"))}, {350},
                Qt::Horizontal);
    impl_->operationOverlay = new QWidget(this);
    impl_->operationOverlay->setObjectName("operationOverlay");
    impl_->operationOverlay->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    auto *overlayLayout = new QVBoxLayout(impl_->operationOverlay);
    overlayLayout->setContentsMargins(6, 6, 6, 6);
    overlayLayout->setSpacing(2);
    overlayLayout->addWidget(impl_->routePanel->stepStrip());
    auto *sequence = new QWidget(impl_->operationOverlay);
    sequence->setObjectName("playbackControls");
    impl_->playbackControls = sequence;
    overlayLayout->addWidget(sequence);
    auto *sequenceLayout = new QVBoxLayout(sequence);
    sequenceLayout->setContentsMargins(0, 0, 0, 0);
    sequenceLayout->setSpacing(0);
    impl_->frameLabel = new QLabel(sequence);
    impl_->frameLabel->setObjectName(QStringLiteral("bendFrameLabel"));
    impl_->frameLabel->hide(); // Full frame detail is available as a transport tooltip.
    impl_->setupPlaybackHint =
        new QLabel(QStringLiteral("Здесь показано одно начальное "
                                  "положение. Для движения выберите «Гибка с инструментом» на "
                                  "вкладке «Инструмент» и подготовьте просмотр."),
                   sequence);
    impl_->setupPlaybackHint->setObjectName(QStringLiteral("setupPlaybackHint"));
    impl_->setupPlaybackHint->setToolTip(impl_->setupPlaybackHint->text());
    impl_->setupPlaybackHint->setText(QStringLiteral("Показано одно начальное положение"));
    impl_->setupPlaybackHint->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);

    impl_->bendFrame = new QSlider(Qt::Horizontal, sequence);
    impl_->bendFrame->setObjectName(QStringLiteral("bendFrame"));
    impl_->bendFrame->setAccessibleName(QStringLiteral("Промежуточное состояние сгиба"));
    impl_->bendFrame->setRange(0, 20);
    impl_->bendFrame->setTickPosition(QSlider::NoTicks);
    impl_->bendFrame->setTickInterval(5);
    impl_->previewControls = new QStackedWidget(sequence);
    impl_->previewControls->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    impl_->previewControls->setFixedHeight(34);
    impl_->previewControls->addWidget(impl_->bendFrame);
    impl_->previewControls->addWidget(impl_->setupPlaybackHint);

    auto *playLayout = new QHBoxLayout;
    playLayout->setSpacing(6);
    impl_->playBend = new QPushButton(sequence);
    impl_->playbackIcons = {playbackIcon(false), playbackIcon(true)};
    impl_->playBend->setIcon(impl_->playbackIcons[0]);
    impl_->playBend->setIconSize(QSize(20, 20));
    impl_->playBend->setFixedSize(40, 34);
    impl_->playBend->setAccessibleName(QStringLiteral("Воспроизвести"));
    impl_->playBend->setToolTip(QStringLiteral("Воспроизвести"));
    impl_->playBend->setStyleSheet(QStringLiteral("QPushButton#playBend{padding:0;}"));
    auto playPolicy = impl_->playBend->sizePolicy();
    playPolicy.setRetainSizeWhenHidden(true);
    impl_->playBend->setSizePolicy(playPolicy);
    impl_->playBend->setObjectName(QStringLiteral("playBend"));
    impl_->returnToCad = new QPushButton(QStringLiteral("Деталь"), sequence);
    impl_->returnToCad->setObjectName(QStringLiteral("returnToCad"));
    impl_->returnToCad->setFixedHeight(34);
    playLayout->addWidget(impl_->playBend);
    impl_->reversePunchButton = new QToolButton(sequence);
    impl_->reversePunchButton->setObjectName("reversePunch");
    impl_->punchOrientationIcons = {punchOrientationIcon(false), punchOrientationIcon(true)};
    impl_->reversePunchButton->setIcon(impl_->punchOrientationIcons[0]);
    impl_->reversePunchButton->setCheckable(true);
    impl_->reversePunchButton->setIconSize(QSize(42, 28));
    impl_->reversePunchButton->setFixedSize(50, 34);
    impl_->reversePunchButton->setAccessibleName(QStringLiteral("Переключить ориентацию пуансона"));
    impl_->reversePunchButton->setStyleSheet(QStringLiteral(
        "QToolButton{background:#F7F9FA;border:1px solid #C5CFD8;border-radius:4px;padding:1px;}"
        "QToolButton:checked{background:#D8EEEE;border:2px solid #087F83;}"
        "QToolButton:hover:!checked{background:#E8EEF2;}QToolButton:disabled{border-color:#DCE3E9;"
        "}"));
    playLayout->addWidget(impl_->reversePunchButton);
    impl_->reverseWorkpieceButton = new QToolButton(sequence);
    impl_->reverseWorkpieceButton->setObjectName("reverseWorkpiece");
    impl_->workpieceOrientationIcons = {workpieceOrientationIcon(false),
                                        workpieceOrientationIcon(true)};
    impl_->reverseWorkpieceButton->setIcon(impl_->workpieceOrientationIcons[0]);
    impl_->reverseWorkpieceButton->setCheckable(true);
    impl_->reverseWorkpieceButton->setIconSize(QSize(42, 28));
    impl_->reverseWorkpieceButton->setFixedSize(50, 34);
    impl_->reverseWorkpieceButton->setAccessibleName(QStringLiteral("Развернуть деталь на 180°"));
    impl_->reverseWorkpieceButton->setStyleSheet(impl_->reversePunchButton->styleSheet());
    playLayout->addWidget(impl_->reverseWorkpieceButton);
    connect(impl_->reverseWorkpieceButton, &QToolButton::clicked, this,
            [this] { impl_->toggleWorkpieceOrientation(); });
    connect(impl_->reversePunchButton, &QToolButton::clicked, this,
            [this](bool reversed) { impl_->setPunchOrientation(reversed); });
    playLayout->addWidget(impl_->previewControls, 1);
    impl_->showKinematics =
        new QPushButton(QStringLiteral("Подготовить движение без инструмента"), sequence);
    impl_->showKinematics->setObjectName(QStringLiteral("showKinematics"));
    connect(impl_->showKinematics, &QPushButton::clicked, impl_->preparePreview,
            &QPushButton::click);
    playLayout->addWidget(impl_->showKinematics);
    impl_->playbackSpeedControls = new QWidget(sequence);
    impl_->playbackSpeedControls->setFixedHeight(34);
    auto speedPolicy = impl_->playbackSpeedControls->sizePolicy();
    speedPolicy.setRetainSizeWhenHidden(true);
    impl_->playbackSpeedControls->setSizePolicy(speedPolicy);
    auto *speedLayout = new QHBoxLayout(impl_->playbackSpeedControls);
    speedLayout->setSpacing(6);
    speedLayout->setContentsMargins(8, 0, 8, 0);
    auto *speedTitle = new QLabel(QStringLiteral("Скорость"), impl_->playbackSpeedControls);
    impl_->playbackSpeed = new QSlider(Qt::Horizontal, impl_->playbackSpeedControls);
    impl_->playbackSpeed->setObjectName(QStringLiteral("bendPlaybackSpeed"));
    impl_->playbackSpeed->setAccessibleName(QStringLiteral("Скорость воспроизведения"));
    impl_->playbackSpeed->setRange(0, 36); // 1x to 10x, in quarter steps.
    impl_->playbackSpeed->setPageStep(2);
    impl_->playbackSpeed->setTickPosition(QSlider::NoTicks);
    impl_->playbackSpeed->setTickInterval(1);
    impl_->playbackSpeed->setMinimumWidth(80);
    impl_->playbackSpeed->setMaximumWidth(95);
    speedTitle->setBuddy(impl_->playbackSpeed);
    impl_->playbackSpeedValue = new QLabel(QStringLiteral("1×"), impl_->playbackSpeedControls);
    impl_->playbackSpeedValue->setObjectName(QStringLiteral("bendPlaybackSpeedValue"));
    impl_->playbackSpeedValue->setMinimumWidth(40);
    speedLayout->addWidget(speedTitle);
    speedLayout->addWidget(impl_->playbackSpeed);
    speedLayout->addWidget(impl_->playbackSpeedValue);
    playLayout->addWidget(impl_->playbackSpeedControls);
    playLayout->addWidget(impl_->returnToCad);
    playLayout->addStretch();
    sequenceLayout->addLayout(playLayout);
    impl_->playback = new QTimer(this);
    impl_->playback->setObjectName(QStringLiteral("bendPlaybackTimer"));
    impl_->playback->setInterval(50); // New 1x equals the former 3x.
    impl_->manualDraftWarmup.setSingleShot(true);
    // Give another click priority when the user is quickly browsing the strip.
    impl_->manualDraftWarmup.setInterval(180);
    connect(&impl_->manualDraftWarmup, &QTimer::timeout, this, [this] {
        if (!impl_->playback->isActive())
            impl_->prefetchDraftStep();
    });
    const auto updatePlaybackSpeed = [this](int step) {
        const double multiplier = 1.0 + static_cast<double>(step) / 4.0;
        const auto value = compactValue(multiplier) + QStringLiteral("×");
        impl_->playback->setInterval(qRound(50.0 / multiplier));
        impl_->playbackSpeedValue->setText(value);
        const auto description = QStringLiteral("Скорость показа %1. Диапазон 1×–10×, шаг 0,25×. "
                                                "Скорость пресса не рассчитывается.")
                                     .arg(value);
        impl_->playbackSpeed->setToolTip(description);
        impl_->playbackSpeed->setAccessibleDescription(description);
    };
    connect(impl_->playbackSpeed, &QSlider::valueChanged, this, updatePlaybackSpeed);
    updatePlaybackSpeed(impl_->playbackSpeed->value());
    connect(impl_->bendFrame, &QSlider::valueChanged, this, [this] {
        impl_->showPreviewFrame();
        if (!impl_->playback->isActive())
            impl_->refreshPlacementEditor();
    });
    connect(impl_->playback, &QTimer::timeout, this, [this] {
        if (impl_->shortToolPlaybackBlocked() ||
            Impl::collisionAt(impl_->scenePreview(),
                              static_cast<std::size_t>(impl_->bendFrame->value()))) {
            impl_->controller->cancelRouteDraftPrefetch();
            impl_->stopPlayback();
            return;
        }
        if (impl_->viewer->isRepositioning())
            return;
        if (impl_->bendFrame->value() >= impl_->bendFrame->maximum()) {
            if (impl_->viewingRoute)
                if (const auto route = impl_->controller->bendRoute();
                    route &&
                    impl_->routePanel->selected() < static_cast<int>(route->steps.size())) {
                    impl_->advancePlaybackStep();
                    if (impl_->playBend->isEnabled())
                        impl_->startPlayback();
                    return;
                }
            const auto draft = impl_->viewingDraft ? impl_->controller->routeDraft() : nullptr;
            if (Impl::canChainDraft(draft) &&
                impl_->routePanel->selected() < impl_->routePanel->stepCount()) {
                impl_->advancePlaybackStep();
                return;
            }
            impl_->stopPlayback();
        } else {
            impl_->bendFrame->setValue(impl_->bendFrame->value() + 1);
        }
    });
    connect(impl_->playBend, &QPushButton::clicked, this, [this] {
        impl_->manualDraftWarmup.stop();
        if (impl_->playback->isActive() ||
            (impl_->draftAutoPlay && impl_->controller->isPreparingDraft())) {
            impl_->draftAutoPlay = false;
            impl_->controller->cancelRouteDraftPrefetch();
            impl_->stopPlayback();
            return;
        }
        if (!impl_->playBend->isEnabled() || impl_->shortToolPlaybackBlocked())
            return;
        if (impl_->viewingRoute && impl_->routePanel->selected() == 0)
            impl_->advancePlaybackStep();
        if (impl_->viewingDraft && impl_->routePanel->selected() == 0) {
            impl_->advancePlaybackStep();
            return;
        }
        if (impl_->bendFrame->value() == impl_->bendFrame->maximum()) {
            impl_->bendFrame->setValue(0);
        }
        if (!impl_->playBend->isEnabled())
            return;
        impl_->startPlayback();
        impl_->prefetchDraftStep();
    });
    connect(impl_->returnToCad, &QPushButton::clicked, this, [this] {
        impl_->showSource();
        impl_->propertyTabs->setCurrentIndex(0);
        impl_->refreshPreview();
    });
    connect(impl_->fixedSide, &QComboBox::currentIndexChanged, this, [this] {
        impl_->setupAttempt.reset();
        impl_->controller->discardBendPreview();
    });
    connect(impl_->preparePreview, &QPushButton::clicked, this, [this] {
        impl_->stageSetupIssue.clear();
        impl_->stageToolIssueIndex.reset();
        impl_->viewingRoute = false;
        impl_->viewingSource = false;
        const auto row = impl_->selectedSourceBend();
        if (row >= 0) {
            impl_->propertyTabs->setCurrentIndex(2);
            if (impl_->controller->prepareBendPreview(static_cast<std::size_t>(row),
                                                      impl_->fixedSide->currentIndex() == 1,
                                                      impl_->previewBuilder)) {
                impl_->showPlaybackPanel();
            }
        }
    });
    impl_->operationOverlay->setStyleSheet(QStringLiteral(
        "QWidget#operationOverlay{background:#F4F7F9;border:1px solid #526171;border-radius:6px;}"
        "QWidget#routeStepStrip{border:0;}QWidget#playbackControls{background:transparent;}"));
    impl_->viewer->setBottomOverlay(impl_->operationOverlay);
    impl_->operationOverlay->hide();
    impl_->bendMessages = new BendMessagePanel(this);
    impl_->viewer->setTopLeftOverlay(impl_->bendMessages);
    impl_->routePanel->onSelect = [this](int step) {
        if (impl_->placementEdit && !impl_->placementEdit->checking)
            impl_->closePlacementEditor();
        const auto previous = impl_->controller->routeDraft();
        const bool manualAdvance = !impl_->playback->isActive() && previous && step > 0 &&
                                   static_cast<std::size_t>(step) == previous->request.step + 1;
        impl_->beginPreviewReplacement();
        if (impl_->previewReplacement)
            impl_->previewReplacement->preserveFrame = false;
        impl_->stopPlayback();
        impl_->draftAutoPlay = false;
        if (impl_->controller->session().document() &&
            impl_->controller->session().document()->metadata().bendAnalysis.bends.size() == 1 &&
            !impl_->controller->bendRoute()) {
            const auto preview = impl_->controller->bendPreview();
            if (preview && preview->pressMotion()) {
                impl_->viewingDraft = false;
                impl_->viewingRoute = false;
                impl_->viewingSource = false;
                impl_->wantFlat = false;
                const QSignalBlocker block(impl_->bendFrame);
                impl_->bendFrame->setValue(0);
                impl_->showPreviewFrame();
                impl_->refreshPreview();
            }
            return;
        }
        if (impl_->controller->bendRoute()) {
            impl_->viewingDraft = false;
            impl_->viewer->highlightPreviewBend(std::nullopt);
            impl_->viewingRoute = true;
            impl_->viewingSource = false;
            impl_->wantFlat = false;
            impl_->positionedPreview.reset();
        } else {
            impl_->draftAutoPlay = impl_->advancingPlayback;
            impl_->prepareManualDraft(manualAdvance);
            return;
        }
        impl_->refreshPreview();
        if (impl_->controller->bendRoute())
            impl_->showPlaybackPanel();
    };
    impl_->routePanel->onHover = [this](std::optional<std::size_t> i, const QString &caption) {
        bool activeZone = false;
        if (i) {
            const auto route = impl_->controller->bendRoute();
            const auto draft = impl_->controller->routeDraft();
            const auto document = impl_->controller->session().document();
            if (impl_->viewingRoute && route &&
                impl_->routePanel->operation() < route->steps.size())
                activeZone = *i == route->steps[impl_->routePanel->operation()].bendIndex;
            else if (!draft && document)
                activeZone = *i == 0 && document->metadata().bendAnalysis.bends.size() == 1;
        }
        impl_->viewer->highlightPreviewBend(i, activeZone, caption);
    };
    impl_->routePanel->onModeChanged = [this] {
        impl_->controller->discardBendRoute();
        if (impl_->viewingDraft)
            impl_->prepareManualDraft();
        else
            impl_->refreshPreview();
    };
    impl_->routePanel->onEditTool = [this] { impl_->openRouteTools(); };
    impl_->routePanel->onExpandSearch = [this] {
        if (!impl_->checkedToolVariants.empty())
            impl_->prepareCheckedToolSelection(impl_->checkedSectionsOnly);
        else
            impl_->prepareRoute(impl_->lastRouteAutomatic, impl_->routePanel->withTools(), true);
    };
    impl_->routePanel->onReorder = [this](std::vector<std::string> ids, bool grouped) {
        const auto previous = impl_->controller->bendRoute();
        const bool joint =
            grouped || (previous && std::any_of(previous->steps.begin(), previous->steps.end(),
                                                [](const auto &step) {
                                                    return !step.additionalBends.empty();
                                                }));
        impl_->beginPreviewReplacement();
        impl_->stopPlayback();
        impl_->draftAutoPlay = false;
        if (!impl_->controller->setBendOrder(ids))
            return false;
        if (joint)
            impl_->prepareRoute(false, impl_->routePanel->withTools());
        else
            impl_->prepareManualDraft();
        return true;
    };
    impl_->routePanel->onPrepare = [this](bool automatic, bool withTools) {
        impl_->prepareRoute(automatic, withTools);
    };
    impl_->processNavigation =
        new ProcessNavigationBar(*impl_->drawingAction, *impl_->flatDxfAction, this);
    addToolBar(Qt::BottomToolBarArea, impl_->processNavigation);
    connect(impl_->processNavigation, &ProcessNavigationBar::stageRequested, this,
            [this](int stage) {
                if (stage == 0)
                    impl_->showSource();
                else if (stage == 2) {
                    impl_->enterBendingStage();
                    return;
                }
                constexpr std::array<int, 3> pages{0, 3, 2};
                impl_->propertyTabs->setCurrentIndex(pages[static_cast<std::size_t>(stage)]);
                impl_->propertyTabs->parentWidget()->show();
                impl_->refreshPreview();
            });
    connect(impl_->propertyTabs, &QTabWidget::currentChanged, this, [this](int page) {
        const int stage = page == 3 ? 1 : page == 2 ? 2 : 0;
        impl_->processNavigation->setCurrentStage(stage);
        if (page != 2) {
            impl_->viewer->setPreviewBendLabels({});
            impl_->viewer->highlightPreviewBend(std::nullopt);
            impl_->manualDraftWarmup.stop();
            impl_->warmDraftAfterSelection = false;
            impl_->controller->cancelRouteDraftPrefetch();
            impl_->draftAutoPlay = false;
            impl_->stopPlayback();
            impl_->pendingBendStage.reset();
        }
        impl_->workspaceStack->setCurrentIndex(page == 3 ? 1 : 0);
        if (stage == 0)
            impl_->showSource();
        impl_->refreshWorkflow();
        if (page == 3) {
            const auto index =
                impl_->routePanel->selected() == 0 ? std::nullopt : impl_->selectedPunchIndex();
            impl_->setToolContext(index);
            impl_->suggestInitialTools();
        }
    });

    impl_->progress = new QProgressBar(this);
    impl_->progress->setObjectName(QStringLiteral("importProgress"));
    impl_->progress->setRange(0, 0);
    impl_->progress->setMaximumWidth(140);
    impl_->progress->setAccessibleName(QStringLiteral("Подготовка детали"));
    statusBar()->addPermanentWidget(impl_->progress);

    connect(impl_->controller, &ImportController::stateChanged, this, [this] {
        impl_->refresh();
        impl_->advanceUpdate();
    });
    connect(impl_->controller, &ImportController::routeDraftPoseChanged, this,
            [this] { impl_->startDraftReposition(); });
    connect(impl_->viewer, &viewer::ViewerWidget::renderingChanged, this,
            [this](bool) { impl_->refresh(); });
    connect(impl_->viewer, &viewer::ViewerWidget::bendPlacementDragStarted, this,
            [this] { impl_->beginPlacementEdit(); });
    connect(impl_->viewer, &viewer::ViewerWidget::bendPlacementDragFinished, this,
            [this] { impl_->finishPlacementDrag(); });
    connect(impl_->viewer, &viewer::ViewerWidget::bendPlacementDragCancelled, this, [this] {
        if (const auto &edit = impl_->placementEdit; edit && !edit->checking) {
            impl_->closePlacementEditor();
            impl_->refreshPreview();
        }
    });
    connect(impl_->viewer, &viewer::ViewerWidget::bendPlacementDragged, this, [this](double delta) {
        if (auto &edit = impl_->placementEdit; edit && !edit->checking) {
            const double offset = std::clamp(edit->preview->workpieceOffsetMm() + delta,
                                             -edit->limitMm, edit->limitMm);
            if (edit->offsetMm != offset) {
                edit->offsetMm = offset;
                impl_->refreshPlacementEditor();
            }
        }
    });
    connect(impl_->viewer, &viewer::ViewerWidget::bendToolPicked, this,
            [this](quint64 revision, bool punch, int section) {
                const auto preview = impl_->scenePreview();
                if (impl_->controller->session().revision() != revision ||
                    !impl_->canPickSceneTool(preview) || impl_->playback->isActive())
                    return;
                impl_->openRouteTools(
                    punch ? core::ToolKind::Punch : core::ToolKind::Die,
                    section >= 0 ? std::optional{static_cast<std::size_t>(section)} : std::nullopt);
            });
    connect(impl_->viewer, &viewer::ViewerWidget::bendSelectionChanged, this,
            [this](quint64 revision, int index) {
                const auto &session = impl_->controller->session();
                if (revision != session.revision() || !session.document() ||
                    impl_->controller->hasWork() || impl_->controller->isBendRadiusEditing())
                    return;
                if (index < -1 ||
                    (index >= 0 && static_cast<std::size_t>(index) >=
                                       session.document()->metadata().bendAnalysis.bends.size()))
                    return;
                const auto item =
                    index >= 0 ? impl_->bendRow(static_cast<std::size_t>(index)) : QModelIndex{};
                // Canvas has already applied the source selection. Reflect it without
                // starting another scene update or invoking the route/tool workflow.
                const QSignalBlocker block(impl_->bendList->selectionModel());
                impl_->bendList->setCurrentIndex(item);
                const auto zones = impl_->selectedBendZones();
                impl_->radiusPanel->setSelectedBend(zones.size() == 1 ? std::optional{zones.front()}
                                                                      : std::nullopt);
                impl_->showSelectedBend(zones.size() > 1);
            });
    connect(impl_->viewer, &viewer::ViewerWidget::selectionChanged, this,
            [this](quint64 revision, int index) {
                const auto &session = impl_->controller->session();
                if (revision == session.revision() && session.document() && index > 0 &&
                    static_cast<std::size_t>(index) <= session.document()->faces().size()) {
                    const auto &face =
                        session.document()->faces()[static_cast<std::size_t>(index - 1)];
                    impl_->drawingBase = face.surface == SurfaceKind::Plane
                                             ? std::optional{face.index}
                                             : std::nullopt;
                    impl_->drawingBaseRevision = session.revision();
                    impl_->selection->setText(
                        QStringLiteral("Грань №%1\nПоверхность: %2\nПлощадь: %3 мм²")
                            .arg(face.index)
                            .arg(surfaceName(face.surface), number(face.areaMm2)));
                } else {
                    impl_->drawingBase.reset();
                    impl_->selection->setText(
                        QStringLiteral("Грань не выбрана. Нажмите ЛКМ на модели."));
                }
            });

    auto *settingsMenu = menuBar()->addMenu(QStringLiteral("Настройки"));
    auto *materials = settingsMenu->addAction(QStringLiteral("Материалы…"));
    materials->setObjectName(QStringLiteral("materialPresetsAction"));
    connect(materials, &QAction::triggered, this, [this] { editMaterialPresets(this); });
    auto *precision = settingsMenu->addAction(QStringLiteral("Точность размеров…"));
    precision->setObjectName(QStringLiteral("dimensionPrecisionAction"));
    connect(precision, &QAction::triggered, this, [this] {
        const int current = dimensionDecimalPlaces();
        const QStringList formats{QStringLiteral("0"), QStringLiteral("0,0"),
                                  QStringLiteral("0,00"), QStringLiteral("0,000")};
        QInputDialog dialog(this);
        dialog.setObjectName(QStringLiteral("dimensionPrecisionDialog"));
        dialog.setWindowTitle(QStringLiteral("Точность размеров"));
        dialog.setLabelText(QStringLiteral("Максимум знаков после запятой"));
        dialog.setComboBoxItems(formats);
        dialog.setComboBoxEditable(false);
        dialog.setTextValue(formats[current]);
        dialog.setOkButtonText(QStringLiteral("Сохранить"));
        dialog.setCancelButtonText(QStringLiteral("Отмена"));
        if (dialog.exec() != QDialog::Accepted)
            return;
        const int decimals = formats.indexOf(dialog.textValue());
        if (decimals == current)
            return;
        if (!setDimensionDecimalPlaces(decimals)) {
            QMessageBox::warning(this, QStringLiteral("Настройки"),
                                 QStringLiteral("Не удалось сохранить точность размеров."));
            return;
        }
        impl_->viewer->setDimensionDecimals(decimals);
        if (impl_->drawingDialog)
            impl_->drawingDialog->setDimensionDecimals(decimals);
        if (impl_->flatDxfDialog)
            impl_->flatDxfDialog->setDimensionDecimals(decimals);
        impl_->refresh();
    });
    auto *help = menuBar()->addMenu(QStringLiteral("Справка"));
    auto *navigationHelp = help->addAction(QStringLiteral("Управление сценой"));
    navigationHelp->setShortcut(QKeySequence::HelpContents);
    connect(navigationHelp, &QAction::triggered, this, [this] {
        QMessageBox::information(
            this, QStringLiteral("Управление сценой"),
            QStringLiteral("ПКМ — вращение, СКМ — перенос, колесо — масштаб.\n"
                           "ЛКМ — выбор грани; F — вписать, Ctrl+D — размеры.\n"
                           "Куб переключает виды. Якорь Y фиксирует горизонтальный обход пресса.\n"
                           "В ленте 0 — заготовка, номера — результаты гибов. "
                           "Перетаскивание меняет порядок; Ctrl+Z в ленте отменяет перестановку."));
    });
    impl_->updatesAction = help->addAction(QStringLiteral("Проверить обновления…"));
    impl_->updatesAction->setObjectName(QStringLiteral("checkUpdatesAction"));
    impl_->updatesAction->setEnabled(false);
    connect(impl_->updatesAction, &QAction::triggered, this, [this] {
        if (!impl_->updates)
            return;
        if (impl_->updateDialog) {
            impl_->updateDialog->showNormal();
            impl_->updateDialog->raise();
            impl_->updateDialog->activateWindow();
            return;
        }
        impl_->updateDialog = new UpdateDialog(
            *impl_->updates,
            [this] {
                requestUpdateRestart(
                    [this](const QString &path) { return impl_->updates->startInstaller(path); });
            },
            this);
        connect(impl_->updateDialog, &QDialog::finished, this, [this] {
            impl_->updateDialog.clear();
            impl_->updatePending = false;
        });
        impl_->updateDialog->show();
    });
    auto *about = help->addAction(QStringLiteral("О программе"));
    connect(about, &QAction::triggered, this, [this, cadVersion = text(runtime.cadVersion)] {
        QMessageBox::about(
            this, QStringLiteral("3D Bending Simulator"),
            impl_->title +
                QStringLiteral(
                    "\n\nГеометрическая проверка одного сгиба на упрощённом инструменте."
                    "\nПодвод и гибка проверяются по кадрам, отвод поддержанного пуансона — "
                    "непрерывно. Усилие и пружинение не рассчитываются.\nQt %1 · OCCT %2")
                    .arg(QString::fromLatin1(qVersion()), cadVersion));
    });
    impl_->refresh();
    qApp->installEventFilter(this);
}

MainWindow::~MainWindow() {
    qApp->removeEventFilter(this);
    delete impl_->partInputDialog.data();
    delete impl_->profileDialog.data();
    delete impl_->drawingDialog.data();
    delete impl_->flatDxfDialog.data();
    delete impl_->updateDialog.data();
    impl_->controller->shutdown();
}
bool MainWindow::eventFilter(QObject *watched, QEvent *event) {
    const auto type = event->type();
    if (type != QEvent::DragEnter && type != QEvent::DragMove && type != QEvent::Drop)
        return QMainWindow::eventFilter(watched, event);
    const auto *widget = qobject_cast<QWidget *>(watched);
    if (!widget || widget->window() != this)
        return QMainWindow::eventFilter(watched, event);
    auto *drop = static_cast<QDropEvent *>(event);
    if (!drop->mimeData() || !drop->mimeData()->hasUrls())
        return QMainWindow::eventFilter(watched, event);
    const auto path = fileDropPath(drop->mimeData(), type != QEvent::DragMove);
    if (path.isEmpty() || !(drop->possibleActions() & Qt::CopyAction) ||
        QApplication::activeModalWidget() || !isEnabled()) {
        drop->ignore();
        return true;
    }
    drop->setDropAction(Qt::CopyAction);
    drop->accept();
    if (type == QEvent::Drop)
        openStep(path);
    return true;
}
void MainWindow::openStep(const QString &path) {
    if (!path.isEmpty() && impl_->canDiscard()) {
        impl_->controller->open(nativePath(path));
    }
}
ImportController &MainWindow::importController() const {
    return *impl_->controller;
}
void MainWindow::setUpdateClient(update::UpdateClient *client) {
    impl_->updates = client;
    impl_->updatesAction->setEnabled(client != nullptr);
}
void MainWindow::requestUpdateRestart(std::function<QString(const QString &)> installer) {
    impl_->updateInstaller = std::move(installer);
    impl_->updatePending = static_cast<bool>(impl_->updateInstaller);
    impl_->updateSaving = false;
    impl_->updateDiscard = false;
    impl_->advanceUpdate();
}
void MainWindow::closeEvent(QCloseEvent *event) {
    if (!impl_->updateClosing && !impl_->canDiscard()) {
        event->ignore();
        return;
    }
    impl_->controller->closeDocument();
    QMainWindow::closeEvent(event);
}
void MainWindow::setToolCatalogLoader(
    std::function<std::variant<core::ToolCatalog, std::string>(const std::filesystem::path &)>
        loader) {
    impl_->toolSelection->loadCatalog = std::move(loader);
}
void MainWindow::setDrawingBuilder(
    std::shared_ptr<const application::BendingDrawingBuilder> builder) {
    impl_->drawingBuilder = std::move(builder);
    impl_->refresh();
}
void MainWindow::setToolProfileImport(
    std::shared_ptr<const application::ToolProfileImporter> importer,
    application::ToolLibraryStorage writer, core::ToolCatalog starter) {
    impl_->toolSelection->setToolProfileImport(*impl_->controller, std::move(importer),
                                               std::move(writer), std::move(starter));
    impl_->refresh();
}
void MainWindow::setFlatPatternBuilder(
    std::shared_ptr<const application::FlatPatternBuilder> builder) {
    impl_->flatBuilder = std::move(builder);
    impl_->refresh();
}
void MainWindow::setBendRadiusBuilder(
    std::shared_ptr<const application::BendRadiusBuilder> builder) {
    impl_->controller->setBendRadiusBuilder(builder);
    impl_->radiusPanel->setBuilder(std::move(builder));
    impl_->refreshFlat();
}
void MainWindow::setSheetProfileBuilder(
    std::shared_ptr<const application::SheetProfileBuilder> builder) {
    impl_->profileBuilder = std::move(builder);
    impl_->refresh();
}
} // namespace bending::ui

namespace bending::ui {
void MainWindow::setAutomaticPartInputPrompt(bool enabled) {
    impl_->automaticInputPrompt = enabled;
    ++impl_->inputPromptSerial;
    if (!enabled && impl_->partInputDialog)
        impl_->partInputDialog->reject();
}
} // namespace bending::ui
