#include "DrawingDialog.h"
#include "DrawingLayoutController.h"
#include "DrawingSheetInternal.h"
#include "ExportFileDialog.h"
#include "MaterialPresets.h"
#include "PartQuantityInput.h"
#include "PreviewIcons.h"
#include "bending/ui/DrawingSheet.h"
#include "bending/ui/ImportController.h"
#include "bending/ui/Preferences.h"
#include <QAction>
#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QIcon>
#include <QKeySequence>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMouseEvent>
#include <QPainter>
#include <QPixmap>
#include <QProgressBar>
#include <QPushButton>
#include <QResizeEvent>
#include <QScreen>
#include <QScrollArea>
#include <QScrollBar>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <string_view>
#include <tuple>

namespace bending::ui {
namespace {
DrawingToolRows checkedToolRows(const application::DocumentSession &session,
                                const application::BendRoute &route) {
    if (!route.withTools || route.steps.empty())
        return {};
    using ProfilePair = std::tuple<std::string_view, std::string_view, std::size_t, double,
                                   std::string_view, std::string_view>;
    std::map<ProfilePair, std::size_t> groups;
    std::vector<DrawingToolRow> rows;
    const auto bendLabel = [](std::size_t index) {
        return QStringLiteral("B%1").arg(index + 1, 2, 10, QLatin1Char('0'));
    };
    for (std::size_t i = 0; i < route.steps.size(); ++i) {
        const auto &step = route.steps[i];
        const auto *bend = session.bend(step.bendIndex);
        // The controller publishes the route after applying its exact per-bend assignments.
        if (!bend || !bend->catalogTools)
            return {};
        const auto &a = *bend->catalogTools;
        if (a.groove >= a.die.openingsMm.size())
            return {};
        const double opening = a.die.openingsMm[a.groove];
        const ProfilePair key{a.punch.id, a.die.id, a.groove, opening, a.punch.code, a.die.code};
        const auto [group, added] = groups.try_emplace(key, rows.size());
        if (added) {
            auto punch = QString::fromStdString(a.punch.code).simplified();
            auto die = QString::fromStdString(a.die.code).simplified();
            if (punch.isEmpty() || die.isEmpty())
                return {};
            rows.push_back({std::move(punch), std::move(die), opening, {}});
        }
        QStringList ids{bendLabel(step.bendIndex)};
        for (const auto &member : step.additionalBends)
            ids << bendLabel(member.bendIndex);
        rows[group->second].strokes << QStringLiteral("%1: %2").arg(i + 1).arg(ids.join("+"));
    }
    return std::make_shared<const std::vector<DrawingToolRow>>(std::move(rows));
}
QString scaleLabel(double scale) {
    return scale >= 1 ? QStringLiteral("%1:1").arg(scale, 0, 'g', 4)
                      : QStringLiteral("1:%1").arg(1 / scale, 0, 'g', 4);
}
QString drawingFailureReason(const application::DrawingError &error) {
    if (const auto limits = error.complexityLimits)
        return QStringLiteral("Модель слишком сложная для автоматического чертежа. "
                              "Предел: %1 граней и %2 рёбер.")
            .arg(limits->faces)
            .arg(limits->edges);
    if (error.baseError == application::DrawingBaseError::RequiresPlanarFace)
        return QStringLiteral("Для главного вида нужна плоская грань. Выберите другую базу.");
    if (error.baseError == application::DrawingBaseError::InvalidFaceIndex)
        return QStringLiteral("Выберите базовую грань заново: прежняя недоступна в этой модели.");
    const auto detail = QString::fromStdString(error.detail);
    if (detail == QLatin1String("Drawing requires a loaded STEP solid"))
        return QStringLiteral("Откройте STEP с объёмной моделью детали.");
    if (detail == QLatin1String("Invalid drawing settings"))
        return QStringLiteral("Параметры вида недопустимы. Попробуйте автоматическую ориентацию.");
    if (detail == QLatin1String("The part does not fit the supported A3 / standard scale range"))
        return QStringLiteral("Деталь не помещается на A3 в поддерживаемом диапазоне масштабов.");
    if (detail == QLatin1String("Drawing projection exceeds 200000 points"))
        return QStringLiteral("Проекция детали слишком сложная для автоматического чертежа.");
    if (std::any_of(detail.begin(), detail.end(),
                    [](QChar c) { return c.unicode() >= 0x0400 && c.unicode() <= 0x04ff; }))
        return detail;
    return QStringLiteral(
        "Не удалось построить чертёж. Подробности ошибки — в подсказке состояния.");
}
class DrawingPreviewArea final : public QScrollArea {
  public:
    explicit DrawingPreviewArea(QWidget *parent) : QScrollArea(parent) {
        setObjectName(QStringLiteral("drawingPreviewScroll"));
        setAlignment(Qt::AlignCenter);
        footer_ = new QFrame(this);
        footer_->setObjectName(QStringLiteral("drawingPreviewControls"));
        navigation_ = new QWidget(footer_);
        navigation_->setObjectName(QStringLiteral("drawingPageNavigation"));
        footer_->setStyleSheet(QStringLiteral(
            "QFrame#drawingPreviewControls{background:#FFFFFF;border:1px solid #D4DCE2;"
            "border-radius:10px;}"
            "QToolButton{background:transparent;color:#334155;border:0;border-radius:6px;}"
            "QToolButton:hover{background:#EEF4F5;}"
            "QToolButton:checked{background:#E5F3F3;}"
            "QToolButton:focus{border:2px solid #087F83;}"
            "QToolButton:disabled{color:#B6BEC7;}"
            "QSpinBox{background:transparent;color:#263542;border:0;padding:2px;}"
            "QSpinBox:focus{background:#E5F3F3;border-radius:4px;}"));
        auto *bar = new QHBoxLayout(footer_);
        bar->setContentsMargins(6, 4, 6, 4);
        bar->setSpacing(8);
        bar->addWidget(navigation_);
        auto *row = new QHBoxLayout(navigation_);
        row->setContentsMargins(0, 0, 0, 0);
        row->setSpacing(4);
        const auto action = [&](const QString &text, const char *name,
                                const QKeySequence &shortcut) {
            auto *a = new QAction(text, this);
            a->setObjectName(QLatin1String(name));
            a->setShortcut(shortcut);
            a->setShortcutContext(Qt::WidgetWithChildrenShortcut);
            a->setToolTip(text + QStringLiteral(" · ") +
                          shortcut.toString(QKeySequence::NativeText));
            parent->addAction(a);
            return a;
        };
        previous_ = action(QStringLiteral("Предыдущий лист"), "previousDrawingPage",
                           QKeySequence(Qt::ALT | Qt::Key_Left));
        next_ = action(QStringLiteral("Следующий лист"), "nextDrawingPage",
                       QKeySequence(Qt::ALT | Qt::Key_Right));
        const auto button = [&](QAction *a, Qt::ArrowType direction, const char *name) {
            auto *b = new QToolButton(navigation_);
            b->setObjectName(QLatin1String(name));
            a->setIconText(direction == Qt::LeftArrow ? QStringLiteral("‹") : QStringLiteral("›"));
            b->setDefaultAction(a);
            b->setToolButtonStyle(Qt::ToolButtonTextOnly);
            auto glyphFont = b->font();
            glyphFont.setPixelSize(24);
            b->setFont(glyphFont);
            b->setAccessibleName(a->text());
            b->setFocusPolicy(Qt::StrongFocus);
            b->setFixedSize(32, 32);
            return b;
        };
        auto *previousButton = button(previous_, Qt::LeftArrow, "previousDrawingPageButton");
        row->addWidget(previousButton);
        page_ = new QSpinBox(navigation_);
        page_->setObjectName(QStringLiteral("drawingPage"));
        page_->setRange(1, 1);
        page_->setButtonSymbols(QAbstractSpinBox::NoButtons);
        page_->setKeyboardTracking(false);
        page_->setAlignment(Qt::AlignCenter);
        page_->setAccessibleName(QStringLiteral("Номер листа предпросмотра"));
        page_->setToolTip(QStringLiteral("Введите номер листа и нажмите Enter"));
        row->addWidget(page_);
        auto *nextButton = button(next_, Qt::RightArrow, "nextDrawingPageButton");
        row->addWidget(nextButton);
        setTabOrder(previousButton, page_);
        setTabOrder(page_, nextButton);
        connect(previous_, &QAction::triggered, page_, &QSpinBox::stepDown);
        connect(next_, &QAction::triggered, page_, &QSpinBox::stepUp);
        zoomLabel_ = new QLabel(footer_);
        zoomLabel_->setObjectName(QStringLiteral("drawingPreviewZoom"));
        zoomLabel_->setAlignment(Qt::AlignCenter);
        zoomLabel_->setMinimumWidth(48);
        zoomLabel_->setToolTip(QStringLiteral("Масштаб предпросмотра. Изменяется колёсиком мыши."));
        bar->addWidget(zoomLabel_);
        fit_ = action(QStringLiteral("Показать лист целиком"), "fitDrawingPage",
                      QKeySequence(Qt::CTRL | Qt::Key_0));
        fit_->setIcon(previewIcons::fit());
        fit_->setCheckable(true);
        auto *fitButton = new QToolButton(footer_);
        fitButton->setObjectName(QStringLiteral("fitDrawingPageButton"));
        fitButton->setDefaultAction(fit_);
        fitButton->setToolButtonStyle(Qt::ToolButtonIconOnly);
        fitButton->setIconSize(QSize(24, 24));
        fitButton->setAccessibleName(fit_->text());
        fitButton->setFocusPolicy(Qt::StrongFocus);
        fitButton->setFixedSize(32, 32);
        bar->addWidget(fitButton);
        connect(fit_, &QAction::triggered, this, [this] {
            fitToWindow_ = true;
            fitPaper();
        });
        auto *zoomIn = action(QStringLiteral("Увеличить"), "zoomInDrawingPage",
                              QKeySequence(Qt::CTRL | Qt::Key_Plus));
        zoomIn->setShortcuts(
            {QKeySequence(Qt::CTRL | Qt::Key_Plus), QKeySequence(Qt::CTRL | Qt::Key_Equal)});
        auto *zoomOut = action(QStringLiteral("Уменьшить"), "zoomOutDrawingPage",
                               QKeySequence(Qt::CTRL | Qt::Key_Minus));
        connect(zoomIn, &QAction::triggered, this,
                [this] { zoomAt(1.2, viewport()->rect().center()); });
        connect(zoomOut, &QAction::triggered, this,
                [this] { zoomAt(1 / 1.2, viewport()->rect().center()); });
        viewport()->setToolTip(QStringLiteral("Колесо — масштаб · перетаскивание — перемещение · "
                                              "Ctrl+0 — показать лист целиком"));
        viewport()->installEventFilter(this);
        state_ = new QWidget(viewport());
        state_->setObjectName(QStringLiteral("drawingPreviewState"));
        state_->setAutoFillBackground(true);
        auto *stateLayout = new QVBoxLayout(state_);
        stateLayout->setContentsMargins(24, 24, 24, 24);
        stateLayout->addStretch();
        progress_ = new QProgressBar(state_);
        progress_->setObjectName(QStringLiteral("drawingPreviewBusy"));
        progress_->setRange(0, 0);
        progress_->setTextVisible(false);
        progress_->setFixedSize(120, 6);
        progress_->setAccessibleName(QStringLiteral("Подготовка чертежа"));
        stateLayout->addWidget(progress_, 0, Qt::AlignHCenter);
        stateTitle_ = new QLabel(state_);
        stateTitle_->setObjectName(QStringLiteral("drawingPreviewStateTitle"));
        stateTitle_->setAlignment(Qt::AlignCenter);
        stateTitle_->setWordWrap(true);
        stateTitle_->setTextFormat(Qt::PlainText);
        auto heading = stateTitle_->font();
        heading.setBold(true);
        stateTitle_->setFont(heading);
        stateLayout->addWidget(stateTitle_, 0, Qt::AlignHCenter);
        stateText_ = new QLabel(state_);
        stateText_->setObjectName(QStringLiteral("drawingPreviewStateText"));
        stateText_->setWordWrap(true);
        stateText_->setAlignment(Qt::AlignCenter);
        stateText_->setTextFormat(Qt::PlainText);
        stateText_->setMaximumWidth(440);
        stateLayout->addWidget(stateText_, 0, Qt::AlignHCenter);
        retry_ = new QPushButton(state_);
        retry_->setObjectName(QStringLiteral("drawingPreviewRetry"));
        stateLayout->addWidget(retry_, 0, Qt::AlignHCenter);
        stateLayout->addStretch();
        connect(retry_, &QPushButton::clicked, this, [this] {
            const auto retry = retryAction_;
            if (retry)
                retry();
        });
        state_->hide();
        setPageCount(0);
        setMinimumWidth(footer_->sizeHint().width() + 32);
    }
    std::function<void()> viewChanged;
    std::function<void(QPointF)> paperClicked;
    void showState(const QString &title, const QString &detail, bool busy = false,
                   const QString &action = {}, std::function<void()> retry = {}) {
        setPageCount(0);
        stateTitle_->setText(title);
        const auto compact = detail.simplified();
        stateText_->setText(compact.size() > 240 ? compact.left(237) + QStringLiteral("…")
                                                 : compact);
        stateText_->setToolTip(detail);
        progress_->setVisible(busy);
        retry_->setText(action);
        retry_->setVisible(!action.isEmpty());
        retryAction_ = std::move(retry);
        state_->show();
        positionState();
        state_->raise();
    }
    void showPaper() {
        state_->hide();
        retryAction_ = {};
    }
    void setPaper(QWidget *paper) {
        setWidget(paper);
        paper->installEventFilter(this);
    }
    QSpinBox *pageControl() const {
        return page_;
    }
    void setPaperFormat(DrawingPaperFormat format) {
        const auto size = DrawingSheet::paperSizeMm(format);
        if (size == paperMm_)
            return;
        paperWidth_ = qRound(paperWidth_ * size.width() / paperMm_.width());
        paperMm_ = size;
        fitPaper();
    }
    QSize paperSize() const {
        if (!fitToWindow_)
            return {paperWidth_,
                    static_cast<int>(paperWidth_ * paperMm_.height() / paperMm_.width())};
        const auto available = viewport()->size() - QSize(24, 24);
        if (available.width() < 2 || available.height() < 2)
            return {};
        const auto width =
            std::min(available.width(),
                     static_cast<int>(available.height() * paperMm_.width() / paperMm_.height()));
        return {width, static_cast<int>(width * paperMm_.height() / paperMm_.width())};
    }
    void fitPaper() {
        if (widget() && !paperSize().isEmpty())
            widget()->resize(paperSize());
        fit_->setChecked(fitToWindow_);
        zoomLabel_->setText(
            QStringLiteral("%1%").arg(qRound(paperSize().width() / referenceWidth() * 100)));
        viewport()->setCursor(fitToWindow_ ? Qt::ArrowCursor : Qt::OpenHandCursor);
        if (viewChanged)
            viewChanged();
    }
    void setPageCount(int count) {
        const QSignalBlocker blocker(page_);
        page_->setRange(1, std::max(1, count));
        page_->setSuffix(QStringLiteral(" из %1").arg(std::max(1, count)));
        page_->setFixedWidth(std::max(72, page_->fontMetrics().horizontalAdvance(
                                              QStringLiteral("%1 из %1").arg(std::max(1, count))) +
                                              16));
        previous_->setEnabled(count > 1 && page_->value() > 1);
        next_->setEnabled(count > 1 && page_->value() < count);
        page_->setEnabled(count > 1);
        navigation_->setVisible(count > 1);
        footer_->setVisible(count > 0);
        fit_->setEnabled(count > 0);
        footer_->adjustSize();
        // Reserve a footer inside the preview frame, outside the paper viewport.
        setViewportMargins(0, 0, 0, count > 0 ? footer_->height() + 16 : 0);
        positionNavigation();
        fitPaper();
    }

  protected:
    void resizeEvent(QResizeEvent *event) override {
        QScrollArea::resizeEvent(event);
        positionNavigation();
        fitPaper();
    }
    bool eventFilter(QObject *object, QEvent *event) override {
        if (object == viewport() && event->type() == QEvent::Resize) {
            positionState();
            positionNavigation();
            fitPaper();
        }
        if ((object == viewport() || object == widget()) && footer_->isVisible()) {
            if (event->type() == QEvent::Wheel) {
                auto *wheel = static_cast<QWheelEvent *>(event);
                const auto delta = wheel->angleDelta().y() != 0 ? wheel->angleDelta().y()
                                                                : wheel->pixelDelta().y();
                if (delta != 0) {
                    const auto anchor =
                        viewport()->mapFromGlobal(wheel->globalPosition().toPoint());
                    zoomAt(std::pow(1.2, std::clamp(delta / 120.0, -4.0, 4.0)), anchor);
                }
                wheel->accept();
                return true;
            }
            if (event->type() == QEvent::MouseButtonPress) {
                const auto *mouse = static_cast<QMouseEvent *>(event);
                if (mouse->button() == Qt::LeftButton || mouse->button() == Qt::MiddleButton) {
                    dragging_ = true;
                    dragPosition_ = mouse->globalPosition().toPoint();
                    pressPosition_ = dragPosition_;
                    viewport()->setCursor(Qt::ClosedHandCursor);
                    return true;
                }
            } else if (event->type() == QEvent::MouseMove && dragging_) {
                const auto position = static_cast<QMouseEvent *>(event)->globalPosition().toPoint();
                const auto delta = position - dragPosition_;
                horizontalScrollBar()->setValue(horizontalScrollBar()->value() - delta.x());
                verticalScrollBar()->setValue(verticalScrollBar()->value() - delta.y());
                dragPosition_ = position;
                return true;
            } else if (event->type() == QEvent::MouseButtonRelease && dragging_) {
                dragging_ = false;
                viewport()->setCursor(fitToWindow_ ? Qt::ArrowCursor : Qt::OpenHandCursor);
                const auto *mouse = static_cast<QMouseEvent *>(event);
                if (mouse->button() == Qt::LeftButton && paperClicked && widget() &&
                    (mouse->globalPosition().toPoint() - pressPosition_).manhattanLength() < 5) {
                    const auto point = widget()->mapFromGlobal(mouse->globalPosition().toPoint());
                    if (widget()->rect().contains(point))
                        paperClicked({point.x() * paperMm_.width() / widget()->width(),
                                      point.y() * paperMm_.height() / widget()->height()});
                }
                return true;
            }
        }
        return QScrollArea::eventFilter(object, event);
    }

  private:
    QSizeF paperMm_ = DrawingSheet::paperSizeMm(DrawingPaperFormat::A4);
    double referenceWidth() const {
        return paperMm_.width() * 96 / 25.4;
    }
    QFrame *footer_ = nullptr;
    QWidget *state_ = nullptr;
    QLabel *stateTitle_ = nullptr;
    QLabel *stateText_ = nullptr;
    QProgressBar *progress_ = nullptr;
    QPushButton *retry_ = nullptr;
    std::function<void()> retryAction_;
    void positionState() {
        if (!state_ || !stateText_)
            return;
        state_->setGeometry(viewport()->rect());
        const int width = std::max(1, std::min(440, state_->width() - 48));
        for (auto *label : {stateTitle_, stateText_}) {
            label->setFixedWidth(width);
            // heightForWidth includes minimumHeight: do not accumulate the previous padding.
            label->setMinimumHeight(0);
            label->setFixedHeight(
                std::max(label->fontMetrics().height(), label->heightForWidth(width)) + 4);
        }
        state_->layout()->activate();
    }
    QWidget *navigation_ = nullptr;
    QLabel *zoomLabel_ = nullptr;
    QAction *fit_ = nullptr;
    bool fitToWindow_ = true;
    bool dragging_ = false;
    int paperWidth_ = 0;
    QPoint dragPosition_;
    QPoint pressPosition_;
    QSpinBox *page_ = nullptr;
    QAction *previous_ = nullptr;
    QAction *next_ = nullptr;
    void zoomAt(double factor, const QPoint &anchor) {
        if (!widget() || !footer_->isVisible() || widget()->width() < 1)
            return;
        const auto point = widget()->mapFrom(viewport(), anchor);
        const QPointF fraction(static_cast<double>(point.x()) / widget()->width(),
                               static_cast<double>(point.y()) / widget()->height());
        paperWidth_ = std::clamp(qRound(widget()->width() * factor), qRound(referenceWidth() * .1),
                                 qRound(referenceWidth() * 4));
        fitToWindow_ = false;
        fitPaper();
        const auto offset = widget()->mapTo(viewport(), QPoint{}) +
                            QPoint(qRound(fraction.x() * widget()->width()),
                                   qRound(fraction.y() * widget()->height())) -
                            anchor;
        horizontalScrollBar()->setValue(horizontalScrollBar()->value() + offset.x());
        verticalScrollBar()->setValue(verticalScrollBar()->value() + offset.y());
    }
    void positionNavigation() {
        if (!footer_)
            return;
        const auto area = viewport()->geometry();
        footer_->move(area.left() + (area.width() - footer_->width()) / 2, area.bottom() + 9);
        footer_->raise();
    }
};
} // namespace
class DrawingDialog::Impl {
  public:
    ImportController &controller;
    std::shared_ptr<const application::BendingDrawingBuilder> builder;
    std::uint64_t revision;
    QComboBox *base;
    QComboBox *turn;
    QCheckBox *reverse;
    QCheckBox *breaks;
    QLineEdit *name;
    QLineEdit *designation;
    QLineEdit *material;
    QLineEdit *execution;
    PartQuantityInput *quantity;
    QSpinBox *page;
    DrawingPreviewArea *preview;
    QTimer *refit;
    QTimer *layoutTimer;
    std::unique_ptr<DrawingLayoutController> layouts;
    bool layoutBusy = false;
    QLabel *image;
    QLabel *status;
    QPushButton *prepare;
    QPushButton *exportPdf;
    QListWidget *views;
    QFormLayout *viewForm;
    QComboBox *viewScale;
    QLabel *scaleCaption;
    QWidget *viewRotation;
    QLabel *viewAngle;
    QComboBox *flatSide;
    QCheckBox *shadeIsometric;
    QFormLayout *outputForm;
    QCheckBox *showBendTools;
    QLabel *bendToolsHint;
    application::BendRoutePtr toolNotesRoute;
    DrawingToolRows toolRows;
    QButtonGroup *paperFormats;
    QLabel *sideInfo;
    QWidget *sectionOptions;
    QComboBox *sectionPlace;
    QPushButton *sectionFlip;
    QSlider *sectionSlider;
    QDoubleSpinBox *sectionPercent;
    QPushButton *sectionAuto;
    std::vector<application::DrawingSectionEdit> sectionEdits;
    std::vector<std::size_t> activeCut;
    bool sectionDirty = false, sectionRefresh = false, activeUnit = false;
    std::vector<DrawingViewChoice> choices;
    application::BendingDrawingPtr compositionSource;
    std::shared_ptr<const DrawingSheetPlan> plan;
    // One completed plan per format for the current geometry and view settings.
    std::array<std::shared_ptr<const DrawingSheetPlan>, 2> paperPlans;
    QString layoutError;
    int dimensionDecimals = dimensionDecimalPlaces();
    std::optional<std::size_t> selected;
    bool settingsChanged = false;
    bool geometryEdited = false;
    std::optional<application::DrawingRequest> pendingGeometry;
    bool started = false;
    Impl(ImportController &c, std::shared_ptr<const application::BendingDrawingBuilder> b,
         std::optional<std::size_t> face)
        : controller(c), builder(std::move(b)), revision(c.session().revision()), selected(face) {
        if (const auto &saved = c.session().drawingSettings(); saved && saved->baseFace)
            selected = saved->baseFace;
    }
    DrawingToolRows selectedToolRows() const {
        return showBendTools->isChecked() && controller.bendRoute() == toolNotesRoute ? toolRows
                                                                                      : nullptr;
    }
    void refreshToolRows(const application::BendingDrawingPtr &drawing) {
        const bool show = drawing && !drawing->tubeProfile;
        outputForm->setRowVisible(showBendTools, show);
        const bool enabled = show && showBendTools->isChecked();
        const auto route = enabled ? controller.bendRoute() : nullptr;
        if (toolNotesRoute != route) {
            toolNotesRoute = route;
            toolRows = route ? checkedToolRows(controller.session(), *route) : nullptr;
        }
        outputForm->setRowVisible(bendToolsHint, enabled && !toolRows);
        if (enabled && !toolRows)
            bendToolsHint->setText(
                route && route->withTools
                    ? QStringLiteral("Для части ходов нет названий оснастки из библиотеки.")
                    : QStringLiteral("Сначала проверьте гибку с инструментом."));
    }
    DrawingTitle title() const {
        const auto &session = controller.session();
        const auto partQuantity = session.partQuantity();
        const auto partGrade = session.partMaterialGrade();
        return {name->text(),
                designation->text(),
                partGrade.empty() ? materialName(session.unfoldSettings())
                                  : QString::fromStdString(partGrade),
                execution->text(),
                partQuantity ? std::optional{partQuantity} : std::nullopt,
                DrawingLayout::Classical,
                plan,
                shadeIsometric->isChecked(),
                selectedToolRows()};
    }
    DrawingPaperFormat paperFormat() const {
        return static_cast<DrawingPaperFormat>(paperFormats->checkedId());
    }
    std::shared_ptr<const DrawingSheetPlan> &cachedPaperPlan() {
        return paperPlans[paperFormat() == DrawingPaperFormat::A4 ? 0 : 1];
    }
    static std::vector<std::size_t> cutKey(const application::DrawingSectionLocation &location) {
        auto key = location.bends;
        std::sort(key.begin(), key.end());
        return key;
    }
    static const application::DrawingSection *cutSection(const application::BendingDrawing &d,
                                                         DrawingViewKey key) {
        if (key.kind != DrawingViewKind::Section || key.index >= d.sections.size())
            return nullptr;
        const auto &s = d.sections[key.index];
        if (!s.locations.empty())
            return &s;
        if (s.repeatCount)
            for (const auto &parent : d.sections)
                if (!parent.repeatCount && parent.designation == s.designation &&
                    !parent.locations.empty())
                    return &parent;
        return nullptr;
    }
    static application::DrawingViewIdentity identity(const application::BendingDrawing &drawing,
                                                     DrawingViewKey key) {
        application::DrawingViewIdentity result{key.kind, key.index};
        switch (key.kind) {
        case DrawingViewKind::Section:
            result.variant = drawing.sections[key.index].repeatCount != 0;
            if (const auto *section = cutSection(drawing, key)) {
                for (const auto &location : section->locations)
                    result.groups.push_back(cutKey(location));
            } else if (const auto &bends = drawing.sections[key.index].view.dimensionedBends;
                       !bends.empty()) {
                result.groups.push_back(bends);
                std::sort(result.groups[0].begin(), result.groups[0].end());
                auto &group = result.groups[0];
                group.erase(std::unique(group.begin(), group.end()), group.end());
            }
            if (!result.groups.empty()) {
                result.index = 0;
                std::sort(result.groups.begin(), result.groups.end());
            }
            break;
        case DrawingViewKind::Detail:
            result.index = drawing.details[key.index].bendIndex;
            result.variant = drawing.details[key.index].fullProfile;
            break;
        case DrawingViewKind::Profile:
            if (const auto &bends = drawing.profiles[key.index].bends; !bends.empty()) {
                result.groups.push_back(bends);
                std::sort(result.groups[0].begin(), result.groups[0].end());
                result.index = 0;
            }
            break;
        case DrawingViewKind::Auxiliary: {
            const auto &auxiliary = drawing.auxiliaryViews[key.index];
            // The ordinary auxiliaries use projection indices 0–2. Tube ends
            // are identified by their physical axial side across reorientation.
            if (auxiliary.tubeEnd)
                result.index = auxiliary.supplementalTubeEnd
                                   ? 11 + *auxiliary.tubeEnd
                                   : 3 + *auxiliary.tubeEnd + (auxiliary.tubeNotch ? 2 : 0);
            else
                result.index = auxiliary.tubeWall ? 7 + *auxiliary.tubeWall : auxiliary.projection;
            result.variant = auxiliary.view.reverseProjection;
            break;
        }
        default:
            break;
        }
        return result;
    }
    void persistSettings(const application::DrawingRequest *geometry = nullptr) {
        auto saved =
            controller.session().drawingSettings().value_or(application::ProjectDrawingSettings{});
        saved.name = name->text().toStdString();
        saved.designation = designation->text().toStdString();
        saved.execution = execution->text().toStdString();
        saved.shadeIsometric = shadeIsometric->isChecked();
        saved.showBendTools = showBendTools->isChecked();
        if (geometry) {
            saved.baseFace = geometry->baseFace;
            saved.quarterTurns = geometry->quarterTurns;
            saved.reverseView = geometry->reverseView;
            saved.allowBreaks = geometry->allowBreaks;
            saved.sectionEdits = geometry->sectionEdits;
        }
        if (compositionSource) {
            saved.flatSide = static_cast<DrawingFlatSide>(flatSide->currentIndex());
            saved.views.clear();
            for (const auto &choice : choices)
                saved.views.push_back({identity(*compositionSource, choice.key), choice.visible,
                                       choice.scale, choice.paperQuarterTurns});
        }
        controller.setDrawingSettings(revision, std::move(saved));
    }
    static bool sameView(const application::BendingDrawing &before, DrawingViewKey old,
                         const application::BendingDrawing &after, DrawingViewKey now) {
        if (now.kind != DrawingViewKind::Section)
            return old == now;
        const auto *a = cutSection(before, old), *b = cutSection(after, now);
        if (!a || !b ||
            (before.sections[old.index].repeatCount != 0) !=
                (after.sections[now.index].repeatCount != 0))
            return false;
        return std::any_of(a->locations.begin(), a->locations.end(), [&](const auto &x) {
            return std::any_of(b->locations.begin(), b->locations.end(),
                               [&](const auto &y) { return cutKey(x) == cutKey(y); });
        });
    }
    void sectionControls() {
        const int row = views->currentRow();
        const auto *s =
            compositionSource && row >= 0 && static_cast<std::size_t>(row) < choices.size()
                ? cutSection(*compositionSource, choices[row].key)
                : nullptr;
        sectionOptions->setVisible(s != nullptr);
        if (!s)
            return;
        const QSignalBlocker a(sectionPlace), b(sectionFlip), c(sectionSlider), d(sectionPercent);
        std::size_t selectedPlace = 0;
        for (std::size_t i = 0; i < s->locations.size(); ++i)
            if (cutKey(s->locations[i]) == activeCut)
                selectedPlace = i;
        if (sectionPlace->count() != static_cast<int>(s->locations.size())) {
            sectionPlace->clear();
            for (std::size_t i = 0; i < s->locations.size(); ++i)
                sectionPlace->addItem(
                    QStringLiteral("Место %1 из %2").arg(i + 1).arg(s->locations.size()));
        }
        sectionPlace->setCurrentIndex(static_cast<int>(selectedPlace));
        sectionPlace->setVisible(s->locations.size() > 1);
        const auto &location = s->locations[selectedPlace];
        activeCut = cutKey(location);
        const auto edited = std::find_if(sectionEdits.begin(), sectionEdits.end(),
                                         [&](const auto &e) { return e.bends == activeCut; });
        const double fraction = edited != sectionEdits.end()
                                    ? edited->fraction.value_or(location.fraction)
                                    : location.fraction;
        sectionSlider->setValue(qRound(fraction * 1000));
        // A same-value setValue rewrites intermediate text (e.g. "45.") during typing.
        if (!qFuzzyCompare(sectionPercent->value(), fraction * 100))
            sectionPercent->setValue(fraction * 100);
        sectionFlip->setChecked(edited != sectionEdits.end() ? edited->reversed
                                                             : location.reversed);
        sectionAuto->setEnabled(edited != sectionEdits.end());
        sectionOptions->setEnabled(!settingsChanged && controller.session().revision() == revision);
    }
    void invalidateSection() {
        geometryEdited = true;
        pendingGeometry.reset();
        sectionDirty = true;
        sectionRefresh = true;
        const auto row = views->currentRow();
        activeUnit = compositionSource && row >= 0 &&
                     static_cast<std::size_t>(row) < choices.size() &&
                     choices[row].key.kind == DrawingViewKind::Section &&
                     compositionSource->sections[choices[row].key.index].repeatCount != 0;
        cancelLayout();
        layoutTimer->stop();
        plan.reset();
        paperPlans = {};
        layoutError.clear();
        exportPdf->setEnabled(false);
        image->clear();
        if (started && controller.isPreparingDrawing())
            controller.cancelDrawing();
        refresh();
    }
    void editSection() {
        if (activeCut.empty())
            return;
        application::DrawingSectionEdit edit{activeCut, sectionPercent->value() / 100,
                                             sectionFlip->isChecked()};
        const auto old = std::find_if(sectionEdits.begin(), sectionEdits.end(),
                                      [&](const auto &e) { return e.bends == activeCut; });
        if (old != sectionEdits.end() && *old == edit)
            return;
        if (old != sectionEdits.end())
            *old = std::move(edit);
        else
            sectionEdits.push_back(std::move(edit));
        std::sort(sectionEdits.begin(), sectionEdits.end(),
                  [](const auto &a, const auto &b) { return a.bends < b.bends; });
        invalidateSection();
    }
    bool ensurePlan(const application::BendingDrawingPtr &drawing) {
        if (sectionDirty)
            return false;
        if (compositionSource != drawing) {
            const auto previousSource = compositionSource;
            const auto previousChoices = choices;
            const bool preserve = sectionRefresh && previousSource;
            const auto &saved = controller.session().drawingSettings();
            const bool restore = !preserve && !pendingGeometry && saved.has_value();
            cancelLayout();
            compositionSource = drawing;
            choices = DrawingSheet::defaultViews(*drawing);
            int selectedRow = 0;
            bool selectedExact = false;
            if (preserve)
                for (std::size_t i = 0; i < choices.size(); ++i) {
                    auto &choice = choices[i];
                    bool assigned = false;
                    for (const auto &old : previousChoices)
                        if (sameView(*previousSource, old.key, *drawing, choice.key)) {
                            const auto *prior = cutSection(*previousSource, old.key);
                            const bool active =
                                prior &&
                                std::any_of(prior->locations.begin(), prior->locations.end(),
                                            [&](const auto &l) { return cutKey(l) == activeCut; });
                            if (!assigned || active) {
                                choice.visible = old.visible;
                                choice.scale = old.scale;
                                choice.paperQuarterTurns = old.paperQuarterTurns;
                                assigned = true;
                            }
                            if (active || choice.key.kind != DrawingViewKind::Section)
                                break;
                        }
                    const auto *section = cutSection(*drawing, choice.key);
                    if (section && !selectedExact &&
                        std::any_of(section->locations.begin(), section->locations.end(),
                                    [&](const auto &l) { return cutKey(l) == activeCut; })) {
                        selectedRow = static_cast<int>(i);
                        selectedExact =
                            (drawing->sections[choice.key.index].repeatCount != 0) == activeUnit;
                    }
                }
            if (!preserve && saved)
                for (auto &choice : choices) {
                    const bool tubeDetail = choice.key.kind == DrawingViewKind::Auxiliary &&
                                            (drawing->auxiliaryViews[choice.key.index].tubeEnd ||
                                             drawing->auxiliaryViews[choice.key.index].tubeWall);
                    if (!restore && !tubeDetail &&
                        !application::supportsPaperViewRotation(choice.key.kind))
                        continue;
                    const auto id = identity(*drawing, choice.key);
                    const auto found =
                        std::find_if(saved->views.begin(), saved->views.end(),
                                     [&](const auto &entry) { return entry.identity == id; });
                    if (found == saved->views.end())
                        continue;
                    if (restore || tubeDetail) {
                        choice.visible = found->visible;
                        choice.scale = found->scale;
                    }
                    choice.paperQuarterTurns = found->paperQuarterTurns;
                }
            sectionRefresh = false;
            plan.reset();
            paperPlans = {};
            layoutError.clear();
            const QSignalBlocker block(views), blockSide(flatSide);
            views->clear();
            for (const auto &choice : choices) {
                auto *item =
                    new QListWidgetItem(DrawingSheet::viewName(*drawing, choice.key), views);
                item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
                item->setCheckState(choice.visible ? Qt::Checked : Qt::Unchecked);
            }
            if (!preserve)
                flatSide->setCurrentIndex(restore ? static_cast<int>(saved->flatSide) : 0);
            const bool known =
                drawing->flatPattern && drawing->flatPattern->info.positiveZIsSideA.has_value();
            flatSide->setItemText(1,
                                  known ? QStringLiteral("Сторона A") : QStringLiteral("Исходная"));
            flatSide->setItemText(2,
                                  known ? QStringLiteral("Сторона B") : QStringLiteral("Обратная"));
            views->setCurrentRow(selectedRow);
        }
        if (pendingGeometry) {
            persistSettings(&*pendingGeometry);
            pendingGeometry.reset();
            geometryEdited = false;
        }
        selectionControls();
        if (!plan && cachedPaperPlan())
            displayPlan(cachedPaperPlan());
        if (!plan) {
            if (!layoutBusy) {
                layoutBusy = true;
                showLayoutProgress();
                layouts->request(drawing, choices,
                                 static_cast<DrawingFlatSide>(flatSide->currentIndex()), {},
                                 paperFormat(), dimensionDecimals);
            }
            return false;
        }
        selectionControls();
        return true;
    }
    void displayPlan(std::shared_ptr<const DrawingSheetPlan> ready) {
        plan = std::move(ready);
        layoutError.clear();
        preview->setPaperFormat(plan->paperFormat);
        preview->setPageCount(DrawingSheet::pageCount(*plan->source, title()));
        followSelection();
    }
    void cancelLayout() {
        if (layouts)
            layouts->cancel();
        layoutBusy = false;
    }
    void showLayoutProgress() {
        exportPdf->setEnabled(false);
        image->clear();
        status->setText(QStringLiteral("Компоновка листов…"));
        status->setToolTip({});
        preview->showState(QStringLiteral("Компоновка листов"),
                           QStringLiteral("Размещаем виды и размеры…"), true,
                           QStringLiteral("Отменить"), [this] {
                               cancelLayout();
                               layoutTimer->stop();
                               showLayoutError(QStringLiteral("Компоновка отменена"));
                           });
    }
    void selectionControls() {
        const QSignalBlocker block(viewScale), blockViews(views);
        const int row = views->currentRow();
        const bool valid = row >= 0 && static_cast<std::size_t>(row) < choices.size();
        viewScale->setEnabled(valid && !controller.hasWork() && !settingsChanged);
        const bool projections = valid && choices[row].key.kind == DrawingViewKind::Projection;
        scaleCaption->setText(projections ? QStringLiteral("Общий масштаб")
                                          : QStringLiteral("Масштаб вида"));
        viewScale->setToolTip(
            projections ? QStringLiteral(
                              "Меняется вместе у главного вида и связанных проекций сверху/слева.")
                        : QStringLiteral("Меняется только у выбранного вида. При необходимости "
                                         "виды будут перекомпонованы."));
        viewScale->setCurrentIndex(0);
        if (valid && choices[row].scale)
            for (int i = 1; i < viewScale->count(); ++i)
                if (viewScale->itemData(i).toDouble() == *choices[row].scale)
                    viewScale->setCurrentIndex(i);
        const bool rotatable =
            valid && application::supportsPaperViewRotation(choices[row].key.kind);
        viewForm->setRowVisible(viewRotation, rotatable);
        viewRotation->setEnabled(viewScale->isEnabled());
        if (rotatable)
            viewAngle->setText(QStringLiteral("%1°").arg(90 * choices[row].paperQuarterTurns));
        const bool flat = valid && choices[row].key.kind == DrawingViewKind::Flat;
        shadeIsometric->setVisible(valid && choices[row].key.kind == DrawingViewKind::Isometric &&
                                   compositionSource && compositionSource->isometricFill);
        flatSide->setVisible(flat);
        sideInfo->setVisible(flat);
        if (flat && compositionSource && compositionSource->flatPattern) {
            const auto orientation = DrawingSheet::flatOrientation(
                compositionSource->flatPattern->info,
                static_cast<DrawingFlatSide>(flatSide->currentIndex()));
            sideInfo->setText(
                QStringLiteral("ВВЕРХ: %1 · ВНИЗ: %2").arg(orientation.up).arg(orientation.down));
        }
        if (plan && compositionSource)
            for (std::size_t i = 0; i < choices.size(); ++i) {
                const auto at =
                    std::find_if(plan->views.begin(), plan->views.end(),
                                 [&](const auto &v) { return v.key == choices[i].key; });
                auto label = DrawingSheet::viewName(*compositionSource, choices[i].key);
                if (at != plan->views.end())
                    label += QStringLiteral(" · %1").arg(scaleLabel(at->scale));
                views->item(static_cast<int>(i))->setText(label);
            }
        sectionControls();
    }
    void followSelection() {
        const int row = views->currentRow();
        if (plan && row >= 0 && static_cast<std::size_t>(row) < choices.size()) {
            const auto at = std::find_if(plan->views.begin(), plan->views.end(),
                                         [&](const auto &v) { return v.key == choices[row].key; });
            if (at != plan->views.end()) {
                const QSignalBlocker block(page);
                page->setValue(at->page + 1);
            }
        }
    }
    void selectView(int, bool followPage = true) {
        selectionControls();
        if (followPage)
            followSelection();
        render();
    }
    void rotateView(int delta) {
        const int row = views->currentRow();
        if (!viewRotation->isEnabled() || row < 0 ||
            static_cast<std::size_t>(row) >= choices.size())
            return;
        auto &choice = choices[row];
        if (!application::supportsPaperViewRotation(choice.key.kind))
            return;
        choice.paperQuarterTurns = (choice.paperQuarterTurns + delta + 4) % 4;
        persistSettings();
        scheduleLayout();
    }
    void scheduleLayout() {
        paperPlans = {};
        switchPaperFormat();
    }
    void switchPaperFormat() {
        cancelLayout();
        layoutTimer->stop();
        plan.reset();
        layoutError.clear();
        exportPdf->setEnabled(false);
        image->clear();
        selectionControls();
        if (sectionDirty || settingsChanged ||
            (cachedPaperPlan() && compositionSource == controller.drawing())) {
            refresh();
            return;
        }
        showLayoutProgress();
        layoutTimer->start();
    }
    void resetComposition() {
        if (!compositionSource)
            return;
        const QSignalBlocker block(views), blockSide(flatSide);
        choices = DrawingSheet::defaultViews(*compositionSource);
        for (std::size_t i = 0; i < choices.size(); ++i) {
            views->item(static_cast<int>(i))
                ->setText(DrawingSheet::viewName(*compositionSource, choices[i].key));
            views->item(static_cast<int>(i))
                ->setCheckState(choices[i].visible ? Qt::Checked : Qt::Unchecked);
        }
        flatSide->setCurrentIndex(0);
        persistSettings();
        scheduleLayout();
    }
    void showLayoutError(const QString &detail) {
        layoutBusy = false;
        layoutError = detail;
        exportPdf->setEnabled(false);
        image->clear();
        const bool cancelled = detail == QStringLiteral("Компоновка отменена");
        status->setText(cancelled ? detail : QStringLiteral("Виды не размещены"));
        status->setToolTip(detail);
        auto reason = detail;
        const auto end = reason.indexOf(QStringLiteral("меньший масштаб."));
        if (end >= 0)
            reason = reason.left(end + QStringLiteral("меньший масштаб.").size());
        preview->showState(
            cancelled ? detail : QStringLiteral("Не удалось разместить виды"), reason, false,
            cancelled ? QStringLiteral("Повторить") : QStringLiteral("Автокомпоновка"),
            [this, cancelled] {
                if (!cancelled)
                    resetComposition();
                else
                    scheduleLayout();
            });
    }
    void invalidate() {
        geometryEdited = true;
        pendingGeometry.reset();
        sectionDirty = false;
        sectionRefresh = false;
        sectionEdits.clear();
        cancelLayout();
        plan.reset();
        paperPlans = {};
        settingsChanged = true;
        exportPdf->setEnabled(false);
        status->setText(QStringLiteral("Ориентация изменена. Нажмите «Сформировать виды»."));
        image->clear();
        layoutTimer->stop();
        preview->showState(QStringLiteral("Виды изменены"),
                           QStringLiteral("Сформируйте чертёж с новой ориентацией."), false,
                           QStringLiteral("Сформировать виды"), [this] { build(); });
    }
    bool canRender() const {
        return !settingsChanged && !sectionDirty && !controller.isPreparingDrawing() &&
               !layoutBusy && !layoutTimer->isActive() && layoutError.isEmpty() &&
               controller.session().revision() == revision;
    }
    void renderReady(const application::BendingDrawing &drawing, const DrawingTitle &drawingTitle,
                     const drawing::ToolPaperNotes &tools, bool contentChanged = true) {
        if (!canRender())
            return;
        try {
            if (contentChanged) {
                const auto previousPage = page->value();
                preview->setPageCount(drawingTitle.plan->pages + tools.extraPages());
                if (page->value() != previousPage)
                    preview->verticalScrollBar()->setValue(0);
            }
            const auto fit = preview->paperSize();
            if (fit.isEmpty())
                return;
            const auto ratio = preview->devicePixelRatioF();
            // Bound the full-page raster while allowing a larger logical zoom.
            const int pixels = std::clamp(qRound(fit.width() * ratio), 2, 4096);
            const auto current = image->pixmap();
            if (!contentChanged && !current.isNull() && current.width() == pixels &&
                qFuzzyCompare(current.devicePixelRatioF(), ratio))
                return;
            auto raster = drawing::previewPlannedPage(drawing, drawingTitle, tools,
                                                      page->value() - 1, pixels);
            const int selectedRow = views->currentRow();
            if (plan && selectedRow >= 0 &&
                static_cast<std::size_t>(selectedRow) < choices.size()) {
                QPainter marker(&raster);
                const double pixelsPerMm =
                    pixels / DrawingSheet::paperSizeMm(plan->paperFormat).width();
                marker.scale(pixelsPerMm, pixelsPerMm);
                marker.setPen(QPen(QColor("#38898B"), .3, Qt::DashLine));
                marker.setBrush(Qt::NoBrush);
                for (const auto &at : plan->views)
                    if (at.page == page->value() - 1 && at.key == choices[selectedRow].key)
                        marker.drawRect(at.selectionBounds);
            }
            raster.setDevicePixelRatio(ratio);
            image->setPixmap(QPixmap::fromImage(raster));
            image->resize(fit);
            preview->showPaper();
            exportPdf->setEnabled(!controller.hasWork() && !controller.isBendRadiusEditing());
        } catch (const std::exception &e) {
            showLayoutError(QString::fromUtf8(e.what()));
        }
    }
    void render(bool contentChanged = true) {
        const auto drawing = controller.drawing();
        if (!drawing || !canRender())
            return;
        try {
            if (!ensurePlan(drawing))
                return;
            const auto drawingTitle = title();
            renderReady(*drawing, drawingTitle, drawing::prepareToolPaperNotes(drawingTitle),
                        contentChanged);
        } catch (const std::exception &e) {
            showLayoutError(QString::fromUtf8(e.what()));
        }
    }
    void refresh() {
        const auto drawing = controller.drawing();
        refreshToolRows(drawing);
        const bool same =
            revision == controller.session().revision() && controller.session().document();
        const bool busy = controller.hasWork();
        if (!same || controller.isPreparingDrawing() || settingsChanged)
            cancelLayout();
        for (auto *w : {static_cast<QWidget *>(base), static_cast<QWidget *>(turn),
                        static_cast<QWidget *>(reverse), static_cast<QWidget *>(breaks)})
            w->setEnabled(same && !busy);
        prepare->setEnabled(same && controller.canPrepareDrawing());
        views->setEnabled(same && !busy && drawing && !settingsChanged);
        flatSide->setEnabled(same && !busy && drawing && !settingsChanged);
        shadeIsometric->setEnabled(same && !busy && drawing && !settingsChanged);
        for (auto *button : paperFormats->buttons())
            button->setEnabled(same && !busy);
        exportPdf->setEnabled(same && !busy && !controller.isBendRadiusEditing() && drawing &&
                              !settingsChanged && plan && !layoutBusy && !layoutTimer->isActive() &&
                              layoutError.isEmpty());
        sectionControls();
        if (sectionDirty && same && !settingsChanged) {
            preview->showState(
                QStringLiteral("Сечение изменено"),
                busy ? QStringLiteral("Дождитесь завершения текущей операции.")
                     : QStringLiteral("Перестройте чертёж, чтобы применить настройки."),
                busy, busy ? QString{} : QStringLiteral("Перестроить чертёж"), [this] { build(); });
            status->setText(QStringLiteral("Сечение изменено"));
            status->setToolTip({});
            exportPdf->setEnabled(false);
            return;
        }
        if (!same) {
            image->clear();
            preview->showState(QStringLiteral("Документ изменился"),
                               QStringLiteral("Откройте чертёж для текущей детали."));
            status->setText(
                QStringLiteral("Документ изменился. Откройте лист заново для новой детали."));
        } else if (controller.isPreparingDrawing()) {
            image->clear();
            preview->showState(QStringLiteral("Подготовка чертежа"),
                               QStringLiteral("Строим виды и размеры…"), true);
            status->setText(QStringLiteral("Подготовка видов и размеров…"));
        } else if (const auto error = controller.drawingError()) {
            image->clear();
            preview->showState(QStringLiteral("Чертёж не сформирован"),
                               drawingFailureReason(*error), false, QStringLiteral("Повторить"),
                               [this] { build(); });
            status->setText(QStringLiteral("Чертёж не сформирован"));
            status->setToolTip(QString::fromStdString(error->detail));
        } else if (drawing && !settingsChanged) {
            if (layoutTimer->isActive()) {
                exportPdf->setEnabled(false);
                return;
            }
            if (compositionSource == drawing && !layoutError.isEmpty()) {
                showLayoutError(layoutError);
                return;
            }
            DrawingTitle drawingTitle;
            drawing::ToolPaperNotes tools;
            try {
                if (!ensurePlan(drawing))
                    return;
                drawingTitle = title();
                tools = drawing::prepareToolPaperNotes(drawingTitle);
            } catch (const std::exception &e) {
                showLayoutError(QString::fromUtf8(e.what()));
                return;
            }
            const auto pages = drawingTitle.plan->pages + tools.extraPages();
            if (drawing->tubeProfile) {
                auto summary = QStringLiteral("Чертёж трубы · %1 · %2 лист(а)")
                                   .arg(DrawingSheet::paperName(plan->paperFormat))
                                   .arg(pages);
                if (plan->omittedDimensions)
                    summary +=
                        QStringLiteral("\nНе показано размеров: %1").arg(plan->omittedDimensions);
                status->setText(summary);
                status->setToolTip(QStringLiteral("Размеры справочные."));
                renderReady(*drawing, drawingTitle, tools);
                return;
            }
            const bool cut = drawing->views[0].omittedX.has_value();
            const auto coverage = DrawingSheet::coverage(*drawing, drawingTitle);
            status->setText(
                QStringLiteral("%1 · %2 · %3 лист(а)%4. Размеры полок и углы: %5 из %6 "
                               "распознанных гибов. Все размеры справочные.")
                    .arg(coverage.missing.empty() ? QStringLiteral("Лист сформирован")
                                                  : QStringLiteral("Неполные размеры"))
                    .arg(DrawingSheet::paperName(plan->paperFormat))
                    .arg(pages)
                    .arg(cut ? QStringLiteral(
                                   " · подтверждённый однородный участок показан с разрывом")
                             : QString{})
                    .arg(coverage.dimensioned)
                    .arg(coverage.total));
            if (drawing->drawingOnlyRecognition)
                status->setText(
                    status->text() +
                    QStringLiteral(
                        " Зон на чертеже: %1; это измерения для листа, не проверка гибки.")
                        .arg(drawing->bends.size()));
            if (drawing->bendRecognitionStatus != application::BendRecognitionStatus::Completed)
                status->setText(
                    status->text() +
                    QStringLiteral(" Размеры гибов не построены: распознавание не выполнено."));
            if (drawing->flatPattern)
                status->setText(
                    status->text() +
                    (drawing->flatPattern->info.ignoredCrossBendCutouts
                         ? QStringLiteral(
                               " Развёртка включена. Контуры отверстий на гибах проверены.")
                     : drawing->flatPattern->info.cutoutsIgnored
                         ? QStringLiteral(" Развёртка включена; влияние отверстий не учитывается.")
                         : QStringLiteral(" Теоретическая развёртка включена.")));
            else if (drawing->flatPatternError) {
                status->setText(
                    status->text() +
                    (drawing->flatPatternError->code ==
                             application::FlatPatternErrorCode::MissingMaterial
                         ? QStringLiteral(" Для развёртки выберите материал на этапе «Деталь».")
                         : QStringLiteral(" Развёртка этой формы не подтверждена и не включена.")));
                status->setToolTip(QString::fromStdString(drawing->flatPatternError->detail));
            }
            auto detail = status->text();
            if (drawing->unrecognizedCylindricalFaces)
                detail += QStringLiteral(" Не распознано цилиндрических граней: %1.")
                              .arg(drawing->unrecognizedCylindricalFaces);
            if (drawing->variableProfile == application::DrawingVariableProfile::NotMeasured)
                detail += QStringLiteral(" Размеры переменной стенки не построены.");
            if (std::any_of(drawing->bends.begin(), drawing->bends.end(),
                            [](const auto &b) { return b.diagnostic; }))
                detail += QStringLiteral(" D — кандидат гиба.");
            if (std::any_of(drawing->bends.begin(), drawing->bends.end(),
                            [](const auto &b) { return b.trimmedEnds; }))
                detail += QStringLiteral(" ! — подрезанные торцы.");
            status->setToolTip(detail +
                               QStringLiteral("\nРазмеры развёртки — от края заготовки, не X "
                                              "упора. Калибровка станка не выполнена."));
            status->setText(
                QStringLiteral("%1 · %2 лист(а)\nРазмеры гибов: %3 из %4%5%6")
                    .arg(DrawingSheet::paperName(plan->paperFormat))
                    .arg(pages)
                    .arg(coverage.dimensioned)
                    .arg(coverage.total)
                    .arg(drawing->flatPatternError ? QStringLiteral("\nРазвёртка не включена")
                                                   : QString{})
                    .arg(plan->omittedDimensions ? QStringLiteral("\nНе показано размеров: %1")
                                                       .arg(plan->omittedDimensions)
                                                 : QString{}));
            renderReady(*drawing, drawingTitle, tools);
        } else {
            image->clear();
            preview->showState(
                busy ? QStringLiteral("Ожидание") : QStringLiteral("Сформируйте виды"),
                busy ? QStringLiteral("Дождитесь завершения текущей операции.")
                     : QStringLiteral("Данные детали изменились."),
                busy, busy ? QString{} : QStringLiteral("Сформировать виды"), [this] { build(); });
            status->setText(
                busy ? QStringLiteral("Ожидание завершения текущей операции…")
                     : QStringLiteral("Данные детали изменены. Нажмите «Сформировать виды»."));
        }
    }
    void build() {
        if (controller.session().revision() != revision || !controller.canPrepareDrawing())
            return;
        application::DrawingRequest request;
        if (base->currentIndex() == 1)
            request.baseFace = selected;
        request.quarterTurns = turn->currentIndex() - 1;
        request.reverseView = reverse->isChecked();
        request.allowBreaks = breaks->isChecked();
        request.sectionEdits = sectionEdits;
        sectionDirty = false;
        settingsChanged = false;
        layoutError.clear();
        cancelLayout();
        layoutTimer->stop();
        exportPdf->setEnabled(false);
        image->clear();
        preview->showState(QStringLiteral("Подготовка чертежа"),
                           QStringLiteral("Строим виды и размеры…"), true);
        if (geometryEdited)
            pendingGeometry = request;
        started = controller.prepareDrawing(builder, request);
        if (!started)
            pendingGeometry.reset();
        refresh();
    }
};
DrawingDialog::DrawingDialog(ImportController &c,
                             std::shared_ptr<const application::BendingDrawingBuilder> builder,
                             std::optional<std::size_t> selected, QWidget *parent)
    : QDialog(parent), impl_(std::make_unique<Impl>(c, std::move(builder), selected)) {
    setWindowFlags(Qt::Window | Qt::WindowTitleHint | Qt::WindowSystemMenuHint |
                   Qt::WindowMinMaxButtonsHint | Qt::WindowCloseButtonHint);
    setWindowModality(Qt::NonModal);
    setObjectName(QStringLiteral("bendingDrawingDialog"));
    setWindowTitle(QStringLiteral("Чертёж"));
    resize(1200, 720);
    auto *layout = new QHBoxLayout(this);
    auto *panel = new QWidget(this);
    panel->setMaximumWidth(310);
    auto *left = new QVBoxLayout(panel);
    auto *viewHeader = new QHBoxLayout;
    viewHeader->addWidget(new QLabel(QStringLiteral("Виды на листе"), panel), 1);
    impl_->paperFormats = new QButtonGroup(this);
    for (const auto format : {DrawingPaperFormat::A4, DrawingPaperFormat::A3}) {
        const bool a4 = format == DrawingPaperFormat::A4;
        const auto label = DrawingSheet::paperName(format);
        auto *button = new QToolButton(panel);
        button->setObjectName(QStringLiteral("drawingPaper%1").arg(label));
        button->setToolButtonStyle(Qt::ToolButtonIconOnly);
        button->setIcon(previewIcons::paper(label));
        button->setIconSize(QSize(24, 24));
        button->setFixedSize(34, 32);
        button->setFocusPolicy(Qt::StrongFocus);
        button->setAccessibleName(QStringLiteral("Формат %1").arg(label));
        button->setToolTip(a4 ? QStringLiteral("А4 · 297 × 210 мм")
                              : QStringLiteral("А3 · 420 × 297 мм"));
        button->setCheckable(true);
        button->setChecked(a4);
        button->setStyleSheet(QStringLiteral(
            "QToolButton{background:#F7F9FA;border:1px solid #C5CFD8;border-radius:5px;}"
            "QToolButton:hover:enabled{background:#EEF4F5;}"
            "QToolButton:checked{background:#E5F3F3;border-color:#087F83;}"
            "QToolButton:focus{border:2px solid #087F83;}"
            "QToolButton:disabled{border-color:#DCE3E9;}"));
        impl_->paperFormats->addButton(button, static_cast<int>(format));
        viewHeader->addWidget(button);
    }
    left->addLayout(viewHeader);
    auto *options = new QWidget(panel);
    auto *optionLayout = new QVBoxLayout(options);
    optionLayout->setContentsMargins(0, 0, 0, 0);
    optionLayout->setSizeConstraint(QLayout::SetMinimumSize);
    auto *optionScroll = new QScrollArea(panel);
    optionScroll->setObjectName(QStringLiteral("drawingOptionsScroll"));
    optionScroll->setFrameShape(QFrame::NoFrame);
    optionScroll->setWidgetResizable(true);
    optionScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    optionScroll->setWidget(options);
    left->addWidget(optionScroll, 1);
    impl_->views = new QListWidget(panel);
    impl_->views->setObjectName(QStringLiteral("drawingViews"));
    impl_->views->setAccessibleName(QStringLiteral("Виды на листе"));
    impl_->views->setToolTip(
        QStringLiteral("Отметьте нужные виды. Щелчок по виду на листе выбирает его здесь."));
    impl_->views->setMinimumHeight(150);
    impl_->views->setMaximumHeight(240);
    optionLayout->addWidget(impl_->views);
    auto *viewForm = impl_->viewForm = new QFormLayout;
    viewForm->setRowWrapPolicy(QFormLayout::WrapLongRows);
    impl_->viewScale = new QComboBox(panel);
    impl_->viewScale->setObjectName(QStringLiteral("drawingViewScale"));
    impl_->viewScale->setAccessibleName(QStringLiteral("Масштаб выбранного вида"));
    impl_->viewScale->addItem(QStringLiteral("Авто"));
    for (double scale : {10., 5., 4., 2.5, 2., 1., .5, .4, .25, .2, .1, 1. / 15, .05, .04, .025,
                         .02, 1. / 75, .01})
        impl_->viewScale->addItem(scaleLabel(scale), scale);
    impl_->viewScale->setToolTip(
        QStringLiteral("Масштаб на бумаге. Главный вид и связанные проекции имеют общий масштаб."));
    impl_->scaleCaption = new QLabel(QStringLiteral("Масштаб вида"), panel);
    impl_->scaleCaption->setBuddy(impl_->viewScale);
    viewForm->addRow(impl_->scaleCaption, impl_->viewScale);
    auto *rotation = impl_->viewRotation = new QWidget(panel);
    rotation->setObjectName(QStringLiteral("drawingViewRotation"));
    auto *rotationLayout = new QHBoxLayout(rotation);
    rotationLayout->setContentsMargins(0, 0, 0, 0);
    auto *angle = impl_->viewAngle = new QLabel(QStringLiteral("0°"), rotation);
    angle->setObjectName(QStringLiteral("drawingViewAngle"));
    angle->setAlignment(Qt::AlignCenter);
    angle->setMinimumWidth(angle->fontMetrics().horizontalAdvance(QStringLiteral("270°")));
    for (const bool clockwise : {false, true}) {
        auto *button = new QToolButton(rotation);
        const auto label = clockwise ? QStringLiteral("Повернуть на 90° по часовой стрелке")
                                     : QStringLiteral("Повернуть на 90° против часовой стрелки");
        button->setObjectName(clockwise ? QStringLiteral("drawingViewRotateRight")
                                        : QStringLiteral("drawingViewRotateLeft"));
        button->setIcon(previewIcons::rotate90(clockwise));
        button->setIconSize(QSize(18, 18));
        button->setToolTip(label);
        button->setAccessibleName(label);
        rotationLayout->addWidget(button);
        if (!clockwise)
            rotationLayout->addWidget(angle);
        connect(button, &QToolButton::clicked, this,
                [this, clockwise] { impl_->rotateView(clockwise ? 1 : -1); });
    }
    rotationLayout->addStretch(1);
    viewForm->addRow(QStringLiteral("Поворот на листе"), rotation);
    viewForm->setRowVisible(rotation, false);
    optionLayout->addLayout(viewForm);
    impl_->sectionOptions = new QWidget(panel);
    impl_->sectionOptions->setObjectName(QStringLiteral("drawingSectionOptions"));
    auto *sectionLayout = new QVBoxLayout(impl_->sectionOptions);
    sectionLayout->setContentsMargins(0, 0, 0, 0);
    impl_->sectionPlace = new QComboBox(impl_->sectionOptions);
    impl_->sectionPlace->setObjectName(QStringLiteral("drawingSectionPlace"));
    impl_->sectionPlace->setAccessibleName(QStringLiteral("Место сечения"));
    sectionLayout->addWidget(impl_->sectionPlace);
    impl_->sectionFlip =
        new QPushButton(QStringLiteral("Сменить направление"), impl_->sectionOptions);
    impl_->sectionFlip->setObjectName(QStringLiteral("drawingSectionReverse"));
    impl_->sectionFlip->setCheckable(true);
    impl_->sectionFlip->setToolTip(
        QStringLiteral("Сменить направление взгляда на сечение. Положение секущей плоскости "
                       "сохраняется."));
    sectionLayout->addWidget(impl_->sectionFlip);
    sectionLayout->addWidget(
        new QLabel(QStringLiteral("Положение сечения"), impl_->sectionOptions));
    auto *position = new QHBoxLayout;
    impl_->sectionSlider = new QSlider(Qt::Horizontal, impl_->sectionOptions);
    impl_->sectionSlider->setObjectName(QStringLiteral("drawingSectionSlider"));
    impl_->sectionSlider->setAccessibleName(QStringLiteral("Положение сечения, проценты"));
    impl_->sectionSlider->setRange(1, 999);
    impl_->sectionSlider->setPageStep(100);
    impl_->sectionSlider->setToolTip(QStringLiteral(
        "0,1–99,9% общего участка выбранных гибов. Смена стороны взгляда не меняет отсчёт."));
    impl_->sectionPercent = new QDoubleSpinBox(impl_->sectionOptions);
    impl_->sectionPercent->setObjectName(QStringLiteral("drawingSectionPercent"));
    impl_->sectionPercent->setAccessibleName(QStringLiteral("Положение сечения, проценты"));
    impl_->sectionPercent->setRange(.1, 99.9);
    impl_->sectionPercent->setDecimals(1);
    impl_->sectionPercent->setSingleStep(.1);
    impl_->sectionPercent->setSuffix(QStringLiteral(" %"));
    position->addWidget(impl_->sectionSlider, 1);
    position->addWidget(impl_->sectionPercent);
    sectionLayout->addLayout(position);
    impl_->sectionAuto = new QPushButton(QStringLiteral("Авто"), impl_->sectionOptions);
    impl_->sectionAuto->setObjectName(QStringLiteral("drawingSectionAuto"));
    impl_->sectionAuto->setToolTip(
        QStringLiteral("Вернуть автоматические положение и сторону взгляда этого места сечения."));
    sectionLayout->addWidget(impl_->sectionAuto);
    optionLayout->addWidget(impl_->sectionOptions);
    impl_->sectionOptions->hide();
    impl_->flatSide = new QComboBox(panel);
    impl_->flatSide->setObjectName(QStringLiteral("drawingFlatSide"));
    impl_->flatSide->setAccessibleName(QStringLiteral("Показанная сторона развёртки"));
    impl_->flatSide->addItems({QStringLiteral("Авто: больше гибов вверх"),
                               QStringLiteral("Сторона A"), QStringLiteral("Сторона B")});
    impl_->flatSide->setToolTip(
        QStringLiteral("ВВЕРХ/ВНИЗ — от показанной стороны развёртки. Смена стороны отражает "
                       "контур и направления гибов."));
    optionLayout->addWidget(impl_->flatSide);
    impl_->shadeIsometric = new QCheckBox(QStringLiteral("Заливка граней"), panel);
    impl_->shadeIsometric->setObjectName(QStringLiteral("drawingIsometricFill"));
    impl_->shadeIsometric->setChecked(true);
    impl_->shadeIsometric->hide();
    optionLayout->addWidget(impl_->shadeIsometric);
    impl_->sideInfo = new QLabel(panel);
    impl_->sideInfo->setObjectName(QStringLiteral("drawingFlatDirections"));
    optionLayout->addWidget(impl_->sideInfo);
    impl_->flatSide->hide();
    impl_->sideInfo->hide();
    auto *resetViews = new QPushButton(QStringLiteral("Автокомпоновка"), panel);
    resetViews->setObjectName(QStringLiteral("resetDrawingComposition"));
    resetViews->setToolTip(
        QStringLiteral("Вернуть рекомендуемые виды, масштабы, повороты и сторону развёртки."));
    optionLayout->addWidget(resetViews);
    const auto section = [&](const QString &label, const char *objectName) {
        auto *toggle = new QToolButton(panel);
        toggle->setObjectName(QLatin1String(objectName));
        toggle->setText(label);
        toggle->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
        toggle->setArrowType(Qt::RightArrow);
        toggle->setCheckable(true);
        optionLayout->addWidget(toggle);
        auto *body = new QWidget(panel);
        optionLayout->addWidget(body);
        body->hide();
        connect(toggle, &QToolButton::toggled, this, [toggle, body](bool open) {
            body->setVisible(open);
            toggle->setArrowType(open ? Qt::DownArrow : Qt::RightArrow);
        });
        return body;
    };
    auto *requisites = section(QStringLiteral("Основная надпись"), "drawingTitleOptions");
    auto *form = new QFormLayout;
    requisites->setLayout(form);
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    const auto field = [&](const QString &label, const char *name, int length) {
        auto *line = new QLineEdit(panel);
        line->setObjectName(QLatin1String(name));
        line->setMaxLength(length);
        line->setAccessibleName(label);
        form->addRow(label, line);
        return line;
    };
    impl_->name = field(QStringLiteral("Наименование"), "drawingName", 60);
    impl_->designation =
        field(QStringLiteral("Обозначение (если задано)"), "drawingDesignation", 48);
    impl_->execution = field(QStringLiteral("Исполнение / ориентир"), "drawingExecution", 60);
    auto *geometryOptions =
        section(QStringLiteral("Ориентация и разрывы"), "drawingGeometryOptions");
    form = new QFormLayout(geometryOptions);
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    impl_->base = new QComboBox(panel);
    impl_->base->setObjectName(QStringLiteral("drawingBaseFace"));
    impl_->base->addItem(QStringLiteral("Авто: основная плоская грань"));
    if (impl_->selected)
        impl_->base->addItem(QStringLiteral("Выбранная грань №%1").arg(*impl_->selected));
    form->addRow(QStringLiteral("База главного вида"), impl_->base);
    impl_->turn = new QComboBox(panel);
    impl_->turn->setObjectName(QStringLiteral("drawingOrientation"));
    impl_->turn->addItems({QStringLiteral("Авто по геометрии"), QStringLiteral("0°"),
                           QStringLiteral("90°"), QStringLiteral("180°"), QStringLiteral("270°")});
    form->addRow(QStringLiteral("Ориентация видов"), impl_->turn);
    impl_->reverse = new QCheckBox(QStringLiteral("Обратная сторона"), panel);
    impl_->reverse->setObjectName(QStringLiteral("drawingReverseView"));
    form->addRow(impl_->reverse);
    impl_->breaks = new QCheckBox(QStringLiteral("Разрывы однородных участков"), panel);
    impl_->breaks->setObjectName(QStringLiteral("drawingAllowBreaks"));
    impl_->breaks->setChecked(true);
    form->addRow(impl_->breaks);
    impl_->prepare = new QPushButton(QStringLiteral("Сформировать виды"), panel);
    impl_->prepare->setObjectName(QStringLiteral("prepareDrawing"));
    form->addRow(impl_->prepare);
    impl_->status = new QLabel(panel);
    impl_->status->setWordWrap(true);
    impl_->status->setMinimumHeight(impl_->status->fontMetrics().height() * 3);
    impl_->status->setObjectName(QStringLiteral("drawingStatus"));
    optionLayout->addWidget(impl_->status);
    impl_->status->setToolTip(QStringLiteral(
        "Размеры справочные. Развёртка теоретическая, по выбранным материалу и K; калибровка "
        "станка не выполнена. Размеры от края развёртки не являются X упора."));
    optionLayout->addStretch();
    auto *outputForm = impl_->outputForm = new QFormLayout;
    outputForm->setRowWrapPolicy(QFormLayout::WrapLongRows);
    impl_->showBendTools = new QCheckBox(QStringLiteral("Показывать оснастку в PDF"), panel);
    impl_->showBendTools->setObjectName(QStringLiteral("drawingShowBendTools"));
    outputForm->addRow(impl_->showBendTools);
    impl_->bendToolsHint = new QLabel(panel);
    impl_->bendToolsHint->setObjectName(QStringLiteral("drawingBendToolsHint"));
    impl_->bendToolsHint->setWordWrap(true);
    outputForm->addRow(impl_->bendToolsHint);
    outputForm->setRowVisible(impl_->bendToolsHint, false);
    auto *materials = new QComboBox(panel);
    materials->setObjectName(QStringLiteral("drawingMaterialChoices"));
    materials->setAccessibleName(QStringLiteral("Материал"));
    materials->setEditable(true);
    materials->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    materials->setMinimumContentsLength(12);
    materials->setInsertPolicy(QComboBox::NoInsert);
    impl_->material = materials->lineEdit();
    impl_->material->setObjectName(QStringLiteral("drawingMaterial"));
    impl_->material->setMaxLength(60);
    impl_->material->setPlaceholderText(QStringLiteral("Не указан"));
    const auto refreshMaterials = [this, materials] {
        const QSignalBlocker block(impl_->material);
        const auto &session = impl_->controller.session();
        const auto &unfold = session.unfoldSettings();
        const auto category = materialName(unfold);
        materials->clear();
        materials->addItem(category);
        for (const auto &grade : materialGrades(unfold))
            if (!grade.isEmpty() && materials->findText(grade) < 0)
                materials->addItem(grade);
        const auto grade = QString::fromStdString(session.partMaterialGrade());
        if (!grade.isEmpty()) {
            if (materials->findText(grade) < 0)
                materials->addItem(grade);
            materials->setCurrentIndex(materials->findText(grade));
        }
    };
    refreshMaterials();
    outputForm->addRow(QStringLiteral("Материал"), materials);
    impl_->quantity =
        new PartQuantityInput(panel, QStringLiteral("drawingQuantity"), c.session().partQuantity());
    outputForm->addRow(QStringLiteral("Количество, шт."), impl_->quantity);
    left->addLayout(outputForm);
    impl_->exportPdf = new QPushButton(QStringLiteral("Сохранить PDF…"), panel);
    impl_->exportPdf->setEnabled(false);
    impl_->exportPdf->setObjectName(QStringLiteral("exportDrawingPdf"));
    impl_->exportPdf->setMinimumHeight(40);
    left->addWidget(impl_->exportPdf);
    auto *close = new QPushButton(QStringLiteral("Закрыть"), panel);
    left->addWidget(close);
    connect(close, &QPushButton::clicked, this, &QDialog::reject);
    auto *scroll = new DrawingPreviewArea(this);
    impl_->preview = scroll;
    impl_->page = scroll->pageControl();
    impl_->image = new QLabel(scroll);
    impl_->image->setObjectName(QStringLiteral("drawingPreviewImage"));
    impl_->image->setAlignment(Qt::AlignCenter);
    impl_->image->setScaledContents(true);
    scroll->setPaper(impl_->image);
    impl_->refit = new QTimer(this);
    impl_->refit->setSingleShot(true);
    impl_->refit->setInterval(80);
    connect(impl_->refit, &QTimer::timeout, this, [this] { impl_->render(false); });
    impl_->layoutTimer = new QTimer(this);
    impl_->layoutTimer->setSingleShot(true);
    impl_->layoutTimer->setInterval(16);
    connect(impl_->layoutTimer, &QTimer::timeout, this, [this] { impl_->refresh(); });
    impl_->layouts = std::make_unique<DrawingLayoutController>();
    connect(impl_->layouts.get(), &DrawingLayoutController::ready, this,
            [this](std::shared_ptr<const DrawingSheetPlan> plan) {
                if (!impl_->layoutBusy || impl_->settingsChanged ||
                    impl_->controller.session().revision() != impl_->revision ||
                    plan->source != impl_->controller.drawing() ||
                    plan->paperFormat != impl_->paperFormat() ||
                    plan->dimensionDecimals != impl_->dimensionDecimals)
                    return;
                impl_->layoutBusy = false;
                impl_->cachedPaperPlan() = plan;
                impl_->displayPlan(std::move(plan));
                impl_->refresh();
            });
    connect(impl_->layouts.get(), &DrawingLayoutController::failed, this,
            [this](const QString &detail) {
                if (impl_->layoutBusy && !impl_->settingsChanged &&
                    impl_->controller.session().revision() == impl_->revision &&
                    impl_->compositionSource == impl_->controller.drawing())
                    impl_->showLayoutError(detail);
            });
    scroll->viewChanged = [this] { impl_->refit->start(); };
    scroll->paperClicked = [this](QPointF point) {
        if (!impl_->plan)
            return;
        for (const auto &at : impl_->plan->views)
            if (at.page == impl_->page->value() - 1 &&
                (at.selectionBounds.contains(point) ||
                 QRectF(at.area.topLeft(),
                        QSizeF(at.area.width(), at.key.kind == DrawingViewKind::Flat ? 14 : 7))
                     .contains(point))) {
                for (std::size_t i = 0; i < impl_->choices.size(); ++i)
                    if (impl_->choices[i].key == at.key) {
                        impl_->views->setCurrentRow(static_cast<int>(i));
                        return;
                    }
            }
    };
    layout->addWidget(panel);
    layout->addWidget(scroll, 1);
    // No edit signal runs before all controls and the preview exist.
    const auto stemUtf8 = c.session().document()->metadata().sourcePath.stem().u8string();
    impl_->name->setText(QString::fromUtf8(reinterpret_cast<const char *>(stemUtf8.data()),
                                           static_cast<qsizetype>(stemUtf8.size())));
    if (const auto &saved = c.session().drawingSettings()) {
        if (saved->name)
            impl_->name->setText(QString::fromStdString(*saved->name));
        impl_->designation->setText(QString::fromStdString(saved->designation));
        impl_->execution->setText(QString::fromStdString(saved->execution));
        impl_->base->setCurrentIndex(saved->baseFace ? 1 : 0);
        impl_->turn->setCurrentIndex(saved->quarterTurns + 1);
        impl_->reverse->setChecked(saved->reverseView);
        impl_->breaks->setChecked(saved->allowBreaks);
        impl_->flatSide->setCurrentIndex(static_cast<int>(saved->flatSide));
        impl_->shadeIsometric->setChecked(saved->shadeIsometric);
        impl_->showBendTools->setChecked(saved->showBendTools);
        impl_->sectionEdits = saved->sectionEdits;
    }
    setWindowTitle(QStringLiteral("Чертёж — %1").arg(impl_->name->text()));
    const auto titleEdited = [this] {
        impl_->persistSettings();
        impl_->render();
    };
    for (auto *editor : {impl_->name, impl_->designation, impl_->execution})
        connect(editor, &QLineEdit::textChanged, this, titleEdited);
    const auto editedGrade = [this] {
        const auto entered = impl_->material->text().trimmed();
        const auto &session = impl_->controller.session();
        return entered == materialName(session.unfoldSettings()) ? QString{} : entered;
    };
    connect(impl_->material, &QLineEdit::textChanged, this, [this, editedGrade] {
        impl_->controller.setPartMaterialGrade(impl_->revision, editedGrade().toStdString());
    });
    connect(impl_->quantity, &QSpinBox::valueChanged, this, [this](int value) {
        if (!impl_->controller.setPartQuantity(impl_->revision, value))
            impl_->quantity->showQuantity(impl_->controller.session().partQuantity());
    });
    connect(impl_->views, &QListWidget::currentRowChanged, this,
            [this](int row) { impl_->selectView(row); });
    connect(impl_->views, &QListWidget::itemChanged, this, [this](QListWidgetItem *item) {
        const auto row = impl_->views->row(item);
        if (row < 0 || static_cast<std::size_t>(row) >= impl_->choices.size())
            return;
        const bool visible = item->checkState() == Qt::Checked;
        if (impl_->choices[row].visible == visible)
            return;
        impl_->choices[row].visible = visible;
        impl_->persistSettings();
        impl_->scheduleLayout();
    });
    connect(impl_->viewScale, &QComboBox::currentIndexChanged, this, [this](int index) {
        const auto row = impl_->views->currentRow();
        if (row < 0 || static_cast<std::size_t>(row) >= impl_->choices.size())
            return;
        const auto scale = index
                               ? std::optional<double>{impl_->viewScale->itemData(index).toDouble()}
                               : std::nullopt;
        const auto key = impl_->choices[row].key;
        for (auto &choice : impl_->choices)
            if (choice.key == key ||
                (key.kind == DrawingViewKind::Projection && choice.key.kind == key.kind))
                choice.scale = scale;
        impl_->persistSettings();
        impl_->scheduleLayout();
    });
    connect(impl_->sectionPlace, &QComboBox::currentIndexChanged, this, [this](int index) {
        const int row = impl_->views->currentRow();
        const auto *s = impl_->compositionSource && row >= 0 &&
                                static_cast<std::size_t>(row) < impl_->choices.size()
                            ? Impl::cutSection(*impl_->compositionSource, impl_->choices[row].key)
                            : nullptr;
        if (s && index >= 0 && static_cast<std::size_t>(index) < s->locations.size()) {
            impl_->activeCut = Impl::cutKey(s->locations[index]);
            impl_->sectionControls();
        }
    });
    connect(impl_->sectionSlider, &QSlider::valueChanged, this, [this](int value) {
        const QSignalBlocker block(impl_->sectionPercent);
        impl_->sectionPercent->setValue(value / 10.);
        impl_->editSection();
    });
    connect(impl_->sectionPercent, &QDoubleSpinBox::valueChanged, this, [this](double value) {
        const QSignalBlocker block(impl_->sectionSlider);
        impl_->sectionSlider->setValue(qRound(value * 10));
        impl_->editSection();
    });
    connect(impl_->sectionFlip, &QPushButton::toggled, this, [this] { impl_->editSection(); });
    connect(impl_->sectionAuto, &QPushButton::clicked, this, [this] {
        std::erase_if(impl_->sectionEdits,
                      [&](const auto &e) { return e.bends == impl_->activeCut; });
        impl_->invalidateSection();
    });
    connect(impl_->flatSide, &QComboBox::currentIndexChanged, this, [this] {
        impl_->persistSettings();
        impl_->scheduleLayout();
    });
    connect(impl_->shadeIsometric, &QCheckBox::toggled, this, [this] {
        impl_->persistSettings();
        impl_->render();
    });
    connect(impl_->showBendTools, &QCheckBox::toggled, this, [this] {
        impl_->persistSettings();
        impl_->refresh();
    });
    connect(impl_->paperFormats, &QButtonGroup::idToggled, this, [this](int, bool checked) {
        if (checked)
            impl_->switchPaperFormat();
    });
    connect(resetViews, &QPushButton::clicked, this, [this] { impl_->resetComposition(); });
    connect(impl_->page, &QSpinBox::valueChanged, this, [this] {
        impl_->render();
        impl_->preview->verticalScrollBar()->setValue(0);
    });
    for (auto *combo : {impl_->base, impl_->turn})
        connect(combo, &QComboBox::currentIndexChanged, this, [this] { impl_->invalidate(); });
    for (auto *check : {impl_->reverse, impl_->breaks})
        connect(check, &QCheckBox::toggled, this, [this] { impl_->invalidate(); });
    connect(impl_->prepare, &QPushButton::clicked, this, [this] { impl_->build(); });
    const auto saveDialogName = QStringLiteral("drawingPdfFileDialog");
    connect(&c, &ImportController::stateChanged, this,
            [this, materials, refreshMaterials, editedGrade, saveDialogName] {
                if (!impl_->controller.drawing())
                    closeExportFileDialogs(this, saveDialogName);
                if (!impl_->controller.session().document() ||
                    impl_->revision != impl_->controller.session().revision()) {
                    reject();
                    return;
                }
                const auto &session = impl_->controller.session();
                if (materials->itemText(0) != materialName(session.unfoldSettings()) ||
                    editedGrade().toStdString() != session.partMaterialGrade())
                    refreshMaterials();
                impl_->quantity->showQuantity(session.partQuantity());
                const bool canEdit =
                    !session.activeRequest() && !impl_->controller.isPreparingBendRadiusVariant();
                materials->setEnabled(canEdit);
                impl_->quantity->setEnabled(canEdit);
                impl_->refresh();
            });
    connect(impl_->exportPdf, &QPushButton::clicked, this, [this, saveDialogName] {
        impl_->quantity->interpretText();
        if (!impl_->exportPdf->isEnabled())
            return;
        const auto drawing = impl_->controller.drawing();
        const auto plan = impl_->plan;
        const auto tools = impl_->selectedToolRows();
        const auto utf8 = impl_->controller.session().document()->metadata().sourcePath.u8string();
        const auto suggested = suggestedDrawingPdfPath(QString::fromUtf8(
            reinterpret_cast<const char *>(utf8.data()), static_cast<qsizetype>(utf8.size())));
        chooseExportFile(
            this, saveDialogName, QStringLiteral("Сохранить чертёж"), suggested,
            QStringLiteral("PDF (*.pdf)"), QStringLiteral("pdf"),
            [this, drawing, plan, tools](const QString &path) {
                if (!isVisible() || !impl_->exportPdf->isEnabled() ||
                    impl_->controller.isBendRadiusEditing() ||
                    drawing != impl_->controller.drawing() || plan != impl_->plan ||
                    tools != impl_->selectedToolRows()) {
                    impl_->status->setText(
                        QStringLiteral("Чертёж изменился. Повторите сохранение."));
                    return;
                }
                const auto error = DrawingSheet::writePdf(path, *drawing, impl_->title());
                if (!error.isEmpty())
                    impl_->status->setText(error);
                else {
                    rememberDrawingPdfDirectory(path);
                    impl_->status->setText(QStringLiteral("PDF сохранён: %1").arg(path));
                }
            });
    });
    QTimer::singleShot(0, this, [this] { impl_->build(); });
}
void DrawingDialog::setDimensionDecimals(int decimals) {
    if (decimals == impl_->dimensionDecimals)
        return;
    impl_->dimensionDecimals = decimals;
    if (impl_->compositionSource)
        impl_->scheduleLayout();
}
void DrawingDialog::showAtParent() {
    const auto *owner = parentWidget() ? parentWidget()->window() : nullptr;
    auto *targetScreen = owner ? owner->screen() : nullptr;
    const bool maximized = isMaximized();
    if (isMinimized() || (maximized && targetScreen && screen() != targetScreen))
        showNormal();
    if (targetScreen && !isMaximized() &&
        (!isVisible() || screen() != targetScreen ||
         !targetScreen->availableGeometry().contains(frameGeometry()))) {
        ensurePolished();
        if (layout())
            layout()->activate();
        setScreen(targetScreen);
        // Resolve native frame margins before fitting a newly created top-level window.
        (void)winId();
        const auto available = targetScreen->availableGeometry();
        const auto decoration = frameGeometry().size() - size();
        resize(size().boundedTo(available.size() - decoration));
        auto frame = frameGeometry();
        frame.moveCenter(owner->frameGeometry().center());
        move(std::clamp(frame.x(), available.left(),
                        std::max(available.left(), available.right() - frame.width() + 1)),
             std::clamp(frame.y(), available.top(),
                        std::max(available.top(), available.bottom() - frame.height() + 1)));
    }
    if (maximized)
        showMaximized();
    else
        show();
    raise();
    activateWindow();
}
void DrawingDialog::done(int result) {
    impl_->sectionDirty = false;
    impl_->cancelLayout();
    impl_->refit->stop();
    impl_->layoutTimer->stop();
    const bool cancel = impl_->started && impl_->controller.isPreparingDrawing() &&
                        impl_->controller.session().revision() == impl_->revision;
    impl_->started = false;
    if (cancel)
        impl_->controller.cancelDrawing();
    QDialog::done(result);
}
DrawingDialog::~DrawingDialog() {
    impl_->cancelLayout();
}
} // namespace bending::ui
