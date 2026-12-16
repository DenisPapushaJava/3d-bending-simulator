#include "SheetProfileDialog.h"
#include "MaterialPresets.h"
#include "MeasurementText.h"
#include "PreviewIcons.h"
#include "SheetProfileSketch.h"
#include "bending/core/SheetProfileTooling.h"
#include <QAction>
#include <QApplication>
#include <QComboBox>
#include <QCursor>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QKeyEvent>
#include <QKeySequence>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QPointer>
#include <QPushButton>
#include <QRegion>
#include <QRegularExpression>
#include <QSignalBlocker>
#include <QStringList>
#include <QTableWidget>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <numbers>
#include <span>
#include <utility>

namespace bending::ui {
namespace {
constexpr double pi = std::numbers::pi_v<double>;
constexpr double draftFlange = 40.;
constexpr double minimumLength = .001;
constexpr double maximumLength = 100000.;
constexpr std::size_t historyLimit = 64;

using core::SheetProfileElement;
using core::SheetProfileElementKind;
using sheet_sketch::End;
using sheet_sketch::Extension;

QPointF unit(double angle) {
    return {std::cos(angle), std::sin(angle)};
}

double heading(QPointF direction) {
    return std::atan2(direction.y(), direction.x());
}

QPointF at(core::ProfilePoint point) {
    return {point.x, point.y};
}

QIcon profileHistoryIcon(bool redo, const QColor &ink) {
    QPixmap pixmap(40, 40);
    pixmap.setDevicePixelRatio(2.);
    pixmap.fill(Qt::transparent);
    QPainter paint(&pixmap);
    paint.setRenderHint(QPainter::Antialiasing);
    if (redo) {
        paint.translate(20., 0.);
        paint.scale(-1., 1.);
    }
    paint.setPen(QPen(ink, 1.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    QPainterPath arrow(QPointF(4., 7.));
    arrow.lineTo(9., 7.);
    arrow.cubicTo(18., 7., 18., 16., 9., 16.);
    paint.drawPath(arrow);
    paint.drawPolyline(QPolygonF{{7., 4.}, {4., 7.}, {7., 10.}});
    return QIcon(pixmap);
}

class ProfileNumber final : public QDoubleSpinBox {
  public:
    ProfileNumber(double low, double high, double value, QWidget *parent,
                  const QString &emptyValueHint = {})
        : QDoubleSpinBox(parent), zeroIsEmpty_(!emptyValueHint.isEmpty()) {
        setDecimals(6);
        setRange(low, high);
        setValue(value);
        setKeyboardTracking(false);
        setGroupSeparatorShown(false);
        setButtonSymbols(QAbstractSpinBox::NoButtons);
        setAlignment(Qt::AlignRight);
        lineEdit()->setPlaceholderText(emptyValueHint);
    }

    std::function<void(bool, double)> inlineFinish;
    std::function<bool()> confirmDraft;

    [[nodiscard]] std::optional<double> inputNumber() const {
        if (!hasAcceptableInput())
            return {};
        return valueFromText(cleanText());
    }

    QLineEdit *textEditor() const {
        return lineEdit();
    }

    void restoreNumber(double value) {
        const QSignalBlocker blocked(this);
        setValue(value);
        lineEdit()->setText(textFromValue(value));
    }

  protected:
    void focusOutEvent(QFocusEvent *event) override {
        auto finish = std::exchange(inlineFinish, {});
        QDoubleSpinBox::focusOutEvent(event);
        if (finish)
            finish(false, value());
    }

    QValidator::State validate(QString &input, int &position) const override {
        if (zeroIsEmpty_ && input.trimmed().isEmpty())
            return QValidator::Acceptable;
        auto normalized = decimalInput(input);
        return QDoubleSpinBox::validate(normalized, position);
    }

    double valueFromText(const QString &input) const override {
        if (zeroIsEmpty_ && input.trimmed().isEmpty())
            return 0.;
        return QDoubleSpinBox::valueFromText(decimalInput(input));
    }

    QString textFromValue(double value) const override {
        if (zeroIsEmpty_ && value == 0.)
            return {};
        auto result = QDoubleSpinBox::textFromValue(value);
        if (result.contains(locale().decimalPoint())) {
            while (result.endsWith(QLatin1Char('0')))
                result.chop(1);
            if (result.endsWith(locale().decimalPoint()))
                result.chop(locale().decimalPoint().size());
        }
        return result;
    }

    void keyPressEvent(QKeyEvent *event) override {
        const bool enter = event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter;
        if (inlineFinish && (enter || event->key() == Qt::Key_Escape)) {
            if (enter)
                interpretText();
            auto finish = std::exchange(inlineFinish, {});
            event->accept();
            finish(enter, value());
            return;
        }
        if (enter) {
            if (!hasAcceptableInput()) {
                event->accept();
                return;
            }
            interpretText();
            if (confirmDraft && confirmDraft()) {
                event->accept();
                return;
            }
            focusNextChild();
            event->accept();
            return;
        }
        QDoubleSpinBox::keyPressEvent(event);
    }

  private:
    QString decimalInput(QString value) const {
        const auto decimal = locale().decimalPoint();
        if (!value.contains(decimal))
            value.replace(decimal == QStringLiteral(".") ? QLatin1Char(',') : QLatin1Char('.'),
                          decimal);
        return value;
    }

    bool zeroIsEmpty_;
};

std::vector<QPointF> roughProfile(const core::SheetProfile &profile) {
    // When the exact outline is rejected, retain a simple guide to the edited flanges.
    std::vector<QPointF> points{{}};
    double angle = 0;
    for (std::size_t i = 0; i < profile.flangeMm.size(); ++i) {
        points.push_back(points.back() +
                         profile.flangeMm[i] * QPointF(std::cos(angle), std::sin(angle)));
        if (i < profile.bends.size()) {
            const auto &bend = profile.bends[i];
            angle += (bend.turnLeft ? 1 : -1) * (180. - bend.angleDeg) * pi / 180.;
        }
    }
    return points;
}

QPainterPath outlineOf(std::span<const core::ProfileEdge> boundary) {
    QPainterPath outline;
    if (boundary.empty())
        return outline;
    outline.moveTo(at(boundary.front().start));
    for (const auto &edge : boundary) {
        const auto start = at(edge.start), end = at(edge.end);
        if (!edge.arcMiddle) {
            outline.lineTo(end);
            continue;
        }
        const auto u = at(*edge.arcMiddle) - start;
        const auto v = end - start;
        const double determinant = 2. * (u.x() * v.y() - u.y() * v.x());
        const double u2 = QPointF::dotProduct(u, u), v2 = QPointF::dotProduct(v, v);
        if (std::abs(determinant) <= 1.e-14 * std::max(u2, v2)) {
            outline.lineTo(end);
            continue;
        }
        const QPointF centre = start + QPointF((u2 * v.y() - v2 * u.y()) / determinant,
                                               (v2 * u.x() - u2 * v.x()) / determinant);
        const double radius = QLineF(centre, start).length();
        const auto angle = [&](QPointF point) {
            const auto d = point - centre;
            return std::atan2(d.y(), d.x());
        };
        const double first = angle(start);
        const auto positive = [](double delta) { return std::fmod(delta + 2. * pi, 2. * pi); };
        const double middle = positive(angle(at(*edge.arcMiddle)) - first);
        double sweep = positive(angle(end) - first);
        if (middle > sweep)
            sweep -= 2. * pi;
        const QRectF circle(centre.x() - radius, centre.y() - radius, 2 * radius, 2 * radius);
        outline.arcTo(circle, -first * 180. / pi, -sweep * 180. / pi);
    }
    outline.closeSubpath();
    return outline;
}

class ProfileCanvas final : public QWidget {
  public:
    explicit ProfileCanvas(QWidget *parent) : QWidget(parent) {
        setObjectName(QStringLiteral("sheetProfileCanvas"));
        setAccessibleName(
            QStringLiteral("Поперечное сечение детали. Подписи размеров редактируются кликом."));
        setMinimumSize(320, 300);
        setFocusPolicy(Qt::StrongFocus);
        setMouseTracking(true);
    }

    void showProfile(const core::SheetProfile &profile, const core::SheetProfileGeometry *geometry,
                     std::optional<QPointF> anchor, double orientation) {
        thickness_ = profile.thicknessMm;
        lengths_ = profile.flangeMm;
        bends_ = profile.bends;
        anchor_ = anchor;
        alignmentReference_.reset();
        guides_.clear();
        bendCentres_.clear();
        witnesses_.clear();
        if (geometry) {
            for (const auto point : geometry->dimensionPoints)
                guides_.push_back(at(point));
            for (const auto point : geometry->bendCentres)
                bendCentres_.push_back(at(point));
            for (const auto &ends : geometry->outsideDimensions)
                witnesses_.push_back({at(ends[0]), at(ends[1])});
        } else if (!lengths_.empty()) {
            guides_ = roughProfile(profile);
        }

        QTransform placement;
        if (anchor)
            placement.translate(anchor->x(), anchor->y());
        placement.rotateRadians(orientation);
        for (auto &point : guides_)
            point = placement.map(point);
        for (auto &point : bendCentres_)
            point = placement.map(point);
        for (auto &line : witnesses_)
            line = placement.map(line);
        const auto outline = geometry ? outlineOf(geometry->boundary) : QPainterPath{};
        sectionSize_ = outline.boundingRect().size();
        outline_ = placement.map(outline);
        update();
    }

    void setDrawing(bool on) {
        if (drawing_ == on)
            return;
        if (on && ready_ && !frozenView_)
            frozenView_ = view();
        drawing_ = on;
        alignmentReference_.reset();
        closeInlineEditor();
    }

    [[nodiscard]] bool isDrawing() const {
        return drawing_;
    }

    bool finishDrawing(std::optional<QPointF> pointer = std::nullopt) {
        if (!drawing_)
            return false;
        const auto position = pointer ? *pointer : hover_ ? *hover_ : mapFromGlobal(QCursor::pos());
        setDrawing(false);
        if (rect().contains(position.toPoint()))
            updateCursor(position);
        else
            unsetCursor();
        if (drawingFinished)
            drawingFinished();
        return true;
    }

    void setSnap(bool on) {
        if (snap_ == on)
            return;
        snap_ = on;
        update();
    }

    void setReady(bool ready, double radius, std::optional<double> autoRadiusAngle) {
        ready_ = ready;
        radius_ = radius;
        autoRadiusAngle_ = autoRadiusAngle;
        if (!ready_) {
            drawing_ = false;
            alignmentReference_.reset();
            closeInlineEditor();
        }
        update();
    }

    void fit() {
        manualView_ = false;
        frozenView_ = drawing_ ? std::optional<QTransform>{fitView()} : std::nullopt;
        update();
    }

    void keepCurrentView() {
        frozenView_ = view();
        manualView_ = true;
    }

    void setEnd(End end) {
        if (end_ == end)
            return;
        end_ = end;
        alignmentReference_.reset();
        update();
    }

    [[nodiscard]] std::optional<Extension> numericExtension(double length, double angle,
                                                            bool turnLeft) const {
        if (!ready_)
            return {};
        const auto terminal = activeTerminal();
        auto extension = sheet_sketch::fromNumbers(terminal.point, terminal.inward, end_, length,
                                                   angle, turnLeft, thickness_, radius_);
        return fits(extension, terminal) ? extension : std::nullopt;
    }

    [[nodiscard]] std::pair<QPointF, double> startAfterRemovingFirst() const {
        const auto corner = guides_[1];
        const auto angle = heading(guides_[2] - corner);
        const auto sweep = (180. - bends_.front().angleDeg) * pi / 180.;
        const auto end = corner - unit(angle) * (thickness_ * .5 * std::tan(sweep / 2.));
        return {end, angle};
    }

    void showEdit(bool editing, const std::optional<Extension> &extension,
                  std::vector<SheetProfileElement> conflicts, bool invalid) {
        editing_ = editing;
        if (editing_)
            alignmentReference_.reset();
        conflicts_ = std::move(conflicts);
        editOutline_ = {};
        editLine_ = {};
        if (extension) {
            editOutline_ = extensionOutline(*extension).path;
            editLine_ = {extension->guideStart, extension->guideEnd};
        }
        invalidEdit_ = invalid;
        update();
    }

    void selectFlange(int row) {
        active_ = row;
        update();
    }

    void closeInlineEditor() {
        if (inlineEditor_)
            inlineEditor_->hide();
        hover_.reset();
        update();
    }

    [[nodiscard]] QSizeF sectionSize() const {
        return sectionSize_;
    }

    std::function<void(QPointF)> placeAnchor;
    std::function<void(End)> chooseEnd;
    std::function<void(const Extension &)> applyExtension;
    std::function<bool(const Extension &)> validAlignment;
    std::function<void()> drawingFinished;
    std::function<void(int)> select;
    std::function<void(int, int, double)> applyDimension;

  protected:
    void paintEvent(QPaintEvent *) override {
        QPainter paint(this);
        paint.setRenderHint(QPainter::Antialiasing);
        const auto base = palette().color(QPalette::Base);
        const auto canvas = base.lightness() < 128 ? base : QColor(237, 240, 242);
        auto muted = palette().color(QPalette::Text);
        muted.setAlpha(110);
        const auto accent = palette().color(QPalette::Highlight);
        paint.setPen(palette().color(QPalette::Midlight));
        paint.setBrush(canvas);
        paint.drawRoundedRect(rect().adjusted(0, 0, -1, -1), 8, 8);
        labels_.clear();

        const auto transform = view();
        if (!outline_.isEmpty()) {
            auto fill = accent;
            fill.setAlpha(56);
            paint.setPen(QPen(palette().color(QPalette::Text), 1.4));
            paint.setBrush(fill);
            paint.drawPath(transform.map(outline_));
        }
        if (active_ >= 0 && static_cast<std::size_t>(active_) < bendCentres_.size())
            paintSelectedBend(paint, transform, static_cast<std::size_t>(active_), accent);
        const QColor warning(184, 83, 27);
        for (const auto &element : conflicts_) {
            if (element.kind == SheetProfileElementKind::Bend &&
                element.index < bendCentres_.size()) {
                paintSelectedBend(paint, transform, element.index, warning);
            } else if (element.kind == SheetProfileElementKind::Flange &&
                       element.index + 1 < guides_.size()) {
                paint.setPen(QPen(warning, 2.6, Qt::DashLine, Qt::RoundCap));
                paint.drawLine(transform.map(guides_[element.index]),
                               transform.map(guides_[element.index + 1]));
            }
        }
        if (!editLine_.isNull()) {
            const auto ink = invalidEdit_ ? warning : accent;
            if (editOutline_.isEmpty()) {
                paint.setPen(QPen(ink, 1.6, Qt::DashLine));
                paint.drawLine(transform.map(editLine_));
            } else {
                auto fill = ink;
                fill.setAlpha(48);
                paint.setPen(QPen(ink, 1.4, Qt::DashLine));
                paint.setBrush(fill);
                paint.drawPath(transform.map(editOutline_));
            }
        }
        for (std::size_t i = 0; i < lengths_.size(); ++i)
            paintFlange(paint, transform, i, base, muted, accent);
        for (std::size_t i = 0; i < bends_.size(); ++i)
            paintBend(paint, transform, i, base, muted, accent);

        if (ready_ && (anchor_ || !guides_.empty())) {
            const bool replacedTerminal = !editing_ && drawing_ && hover_ && !endpointAt(*hover_) &&
                                          !labelAt(*hover_) && !panStart_ &&
                                          (!inlineEditor_ || !inlineEditor_->isVisible()) &&
                                          paintExtension(paint, transform, canvas, base, accent);
            const auto marker = [&](QPointF point, bool active) {
                paint.setPen(QPen(active ? base : accent, 1.5));
                paint.setBrush(active ? accent : base);
                paint.drawEllipse(transform.map(point), 5, 5);
            };
            if (!guides_.empty()) {
                if (!replacedTerminal || end_ != End::First)
                    marker(guides_.front(), end_ == End::First);
                if (!replacedTerminal || end_ != End::Last)
                    marker(guides_.back(), end_ == End::Last);
            } else {
                marker(*anchor_, drawing_);
            }
        }
        if (alignmentReference_ && !panStart_) {
            const auto reference = transform.map(*alignmentReference_);
            const QPointF halfSize(3, 3);
            paint.setPen(QPen(accent, 1.5));
            paint.setBrush(base);
            paint.drawRect(QRectF(reference - halfSize, reference + halfSize));
        }
        if (guides_.empty() && !anchor_) {
            paint.setPen(muted);
            paint.drawText(rect().adjusted(36, 20, -36, -20), Qt::AlignCenter | Qt::TextWordWrap,
                           ready_ ? QStringLiteral("Укажите первую точку профиля")
                                  : QStringLiteral("Укажите толщину листа"));
        }
    }

    void mousePressEvent(QMouseEvent *event) override {
        if (event->button() == Qt::RightButton && finishDrawing(event->position())) {
            event->accept();
            return;
        }
        if (event->button() == Qt::MiddleButton) {
            panStart_ = event->position();
            setCursor(Qt::ClosedHandCursor);
            update();
            return;
        }
        if (event->button() != Qt::LeftButton)
            return;
        if (editing_)
            return;
        if (ready_) {
            if (const auto end = endpointAt(event->position())) {
                closeInlineEditor();
                if (chooseEnd)
                    chooseEnd(*end);
                setFocus(Qt::MouseFocusReason);
                return;
            }
        }
        if (const auto *label = labelAt(event->position())) {
            beginEdit(*label);
            return;
        }
        closeInlineEditor();
        setFocus(Qt::MouseFocusReason);
        const auto transform = view();
        if (ready_ && guides_.empty() && (!anchor_ || !drawing_)) {
            if (placeAnchor)
                placeAnchor(transform.inverted().map(event->position()));
            return;
        }
        if (drawing_) {
            snap_ = event->modifiers().testFlag(Qt::ShiftModifier);
            if (const auto candidate = pointerExtension(event->position(), transform, snap_);
                candidate && applyExtension)
                applyExtension(candidate->extension);
            return;
        }
        double nearest = 20.;
        for (std::size_t i = 0; i + 1 < guides_.size(); ++i) {
            const auto a = transform.map(guides_[i]);
            const auto segment = transform.map(guides_[i + 1]) - a;
            const double lengthSquared = QPointF::dotProduct(segment, segment);
            if (lengthSquared > 0) {
                const auto t = std::clamp(
                    QPointF::dotProduct(event->position() - a, segment) / lengthSquared, 0., 1.);
                const auto distance = QLineF(event->position(), a + segment * t).length();
                if (distance < nearest) {
                    nearest = distance;
                    active_ = static_cast<int>(i);
                }
            }
        }
        if (nearest < 20. && select)
            select(active_);
    }

    void mouseReleaseEvent(QMouseEvent *event) override {
        if (event->button() == Qt::MiddleButton) {
            panStart_.reset();
            if (rect().contains(event->position().toPoint()))
                hover_ = event->position();
            else
                hover_.reset();
            snap_ = event->modifiers().testFlag(Qt::ShiftModifier);
            updateCursor(event->position());
            update();
        }
    }

    void mouseMoveEvent(QMouseEvent *event) override {
        snap_ = event->modifiers().testFlag(Qt::ShiftModifier);
        if (panStart_) {
            const auto delta = event->position() - *panStart_;
            panStart_ = event->position();
            frozenView_ = view() * QTransform::fromTranslate(delta.x(), delta.y());
            manualView_ = true;
        } else {
            updateCursor(event->position());
            trackAlignmentReference(event->position());
        }
        hover_ = event->position();
        update();
    }

    void wheelEvent(QWheelEvent *event) override {
        const auto delta = event->angleDelta().y();
        if (!delta)
            return;
        const auto current = view();
        const auto origin = event->position();
        const auto scale = std::max(.0001, std::abs(current.m11()));
        const auto ratio = std::clamp(std::pow(1.2, delta / 120.), .0001 / scale, 500. / scale);
        frozenView_ =
            current * QTransform::fromScale(ratio, ratio) *
            QTransform::fromTranslate(origin.x() * (1. - ratio), origin.y() * (1. - ratio));
        manualView_ = true;
        update();
        event->accept();
    }

    void leaveEvent(QEvent *) override {
        hover_.reset();
        alignmentReference_.reset();
        update();
    }

    void resizeEvent(QResizeEvent *event) override {
        if (drawing_ && !manualView_)
            frozenView_ = fitView();
        QWidget::resizeEvent(event);
    }

  private:
    struct Label {
        QRectF target;
        int row;
        int column;
        double value;
    };

    struct Terminal {
        QPointF point;
        std::optional<QPointF> inward;
    };

    struct PointerExtension {
        Extension extension;
        bool aligned;
        bool hasEnoughStraight;
        std::optional<QPointF> reference = {}; // Screen point when the end is aligned to a vertex.
    };

    struct ExtensionOutline {
        QPainterPath path;
        QLineF incomingTangent;
    };

    [[nodiscard]] Terminal activeTerminal() const {
        if (guides_.empty())
            return {anchor_.value_or(QPointF{}), std::nullopt};
        if (end_ == End::First)
            return {guides_.front(), guides_[1]};
        return {guides_.back(), guides_[guides_.size() - 2]};
    }

    static constexpr double referenceCapturePx = 8.;
    static constexpr double alignmentTolerancePx = 5.;

    void trackAlignmentReference(QPointF pointer) {
        if (!drawing_ || !ready_ || editing_ || guides_.size() < 2 || outline_.isEmpty() ||
            (inlineEditor_ && inlineEditor_->isVisible()) || labelAt(pointer))
            return;
        const auto transform = view();
        const auto active = end_ == End::First ? std::size_t{0} : guides_.size() - 1;
        double nearest = referenceCapturePx;
        for (std::size_t i = 0; i < guides_.size(); ++i) {
            if (i == active)
                continue;
            const auto distance = QLineF(pointer, transform.map(guides_[i])).length();
            if (distance < nearest) {
                nearest = distance;
                alignmentReference_ = guides_[i];
            }
        }
    }

    [[nodiscard]] std::optional<End> endpointAt(QPointF point) const {
        constexpr double hitRadius = 9.;
        const auto transform = view();
        if (guides_.empty()) {
            if (anchor_ && QLineF(point, transform.map(*anchor_)).length() <= hitRadius)
                return End::Last;
            return {};
        }
        const double first = QLineF(point, transform.map(guides_.front())).length();
        const double last = QLineF(point, transform.map(guides_.back())).length();
        if (std::min(first, last) > hitRadius)
            return {};
        return first == last ? end_ : first < last ? End::First : End::Last;
    }

    [[nodiscard]] bool fits(const std::optional<Extension> &extension,
                            const Terminal &terminal) const {
        if (!extension)
            return false;
        if (extension->bend)
            return bends_.size() < core::maximumSheetProfileBends;
        if (!terminal.inward)
            return true;
        const double length = end_ == End::First ? lengths_.front() : lengths_.back();
        return extension->flangeMm <= maximumLength - length;
    }

    [[nodiscard]] bool hasEnoughStraight(const Extension &extension) const {
        if (!extension.bend)
            return true;
        const bool atFirst = end_ == End::First;
        const double existingLength = atFirst ? lengths_.front() : lengths_.back();
        const double existingSetback =
            bends_.empty() ? 0.
                           : core::sheetProfileOutsideSetbackMm(
                                 thickness_, atFirst ? bends_.front() : bends_.back());
        const double newSetback = core::sheetProfileOutsideSetbackMm(thickness_, *extension.bend);
        const double before = atFirst ? newSetback : existingSetback;
        const double after = atFirst ? existingSetback : newSetback;
        return existingLength - before - after > core::sheetProfileMinimumStraightMm &&
               extension.flangeMm - newSetback > core::sheetProfileMinimumStraightMm;
    }

    [[nodiscard]] std::optional<PointerExtension> alignAlongDirection(const Extension &extension,
                                                                      const Terminal &terminal,
                                                                      const QTransform &transform,
                                                                      QPointF vertex) const {
        const auto tip = transform.map(extension.guideEnd);
        const auto direction = tip - transform.map(extension.guideStart);
        const double screenLength = std::hypot(direction.x(), direction.y());
        if (screenLength <= 0.)
            return {};
        const auto axis = direction / screenLength;
        const auto reference = transform.map(vertex);
        const auto delta = reference - tip;
        const double mmPerPixel =
            QLineF(extension.guideStart, extension.guideEnd).length() / screenLength;
        const auto &bend = extension.bend;
        const double angle = bend ? bend->angleDeg : 180.;
        const bool turnLeft = bend && (bend->turnLeft != (end_ == End::First));
        double closest = alignmentTolerancePx;
        std::optional<PointerExtension> best;
        const auto tryCoordinate = [&](double offset, double along, double across, double cross) {
            if (std::abs(along) <= 1.e-9)
                return;
            // Move the real tip along the polar ray. A nearby coordinate alone is insufficient
            // when the ray is almost parallel to its guide.
            const double travel = offset / along;
            if (std::abs(travel) > closest ||
                std::abs(across - travel * cross) < referenceCapturePx)
                return;
            const auto aligned = sheet_sketch::fromNumbers(terminal.point, terminal.inward, end_,
                                                           extension.flangeMm + travel * mmPerPixel,
                                                           angle, turnLeft, thickness_, radius_);
            if (fits(aligned, terminal) && hasEnoughStraight(*aligned) && validAlignment &&
                validAlignment(*aligned)) {
                closest = std::abs(travel);
                best = PointerExtension{*aligned, true, true, reference};
            }
        };
        tryCoordinate(delta.x(), axis.x(), delta.y(), axis.y());
        tryCoordinate(delta.y(), axis.y(), delta.x(), axis.x());
        return best;
    }

    [[nodiscard]] std::optional<PointerExtension>
    pointerExtension(QPointF viewportPoint, const QTransform &transform, bool forceSnap) const {
        const auto terminal = activeTerminal();
        const auto toModel = transform.inverted();
        const auto point = toModel.map(viewportPoint);
        const auto candidate = [&](bool aligned) -> std::optional<PointerExtension> {
            auto extension = sheet_sketch::fromPointer(terminal.point, terminal.inward, point, end_,
                                                       aligned, thickness_, radius_);
            if (!fits(extension, terminal))
                return {};
            return PointerExtension{*extension, aligned, hasEnoughStraight(*extension)};
        };
        if (forceSnap ||
            sheet_sketch::nearSnapDirection(viewportPoint - transform.map(terminal.point))) {
            auto polar = candidate(true);
            if (polar && terminal.inward && !outline_.isEmpty()) {
                if (alignmentReference_)
                    if (auto aligned = alignAlongDirection(polar->extension, terminal, transform,
                                                           *alignmentReference_))
                        return aligned;
                const auto opposite = end_ == End::First ? guides_.back() : guides_.front();
                if (opposite != alignmentReference_)
                    if (auto aligned =
                            alignAlongDirection(polar->extension, terminal, transform, opposite))
                        return aligned;
            }
            if (polar || forceSnap)
                return polar;
        }
        if (alignmentReference_ && terminal.inward) {
            const auto reference = transform.map(*alignmentReference_);
            const auto delta = viewportPoint - reference;
            const double dx = std::abs(delta.x()), dy = std::abs(delta.y());
            if (std::min(dx, dy) <= alignmentTolerancePx &&
                std::max(dx, dy) >= referenceCapturePx) {
                auto target = viewportPoint;
                if (dy <= dx)
                    target.setY(reference.y());
                else
                    target.setX(reference.x());
                const auto aligned =
                    sheet_sketch::fromAlignedTip(terminal.point, *terminal.inward,
                                                 toModel.map(target), end_, thickness_, radius_);
                if (fits(aligned, terminal) && hasEnoughStraight(*aligned))
                    return PointerExtension{*aligned, false, true, reference};
            }
        }
        return candidate(false);
    }

    [[nodiscard]] ExtensionOutline extensionOutline(const Extension &extension) const {
        if (!extension.bend) {
            const auto delta = extension.guideEnd - extension.guideStart;
            const auto length = std::hypot(delta.x(), delta.y());
            if (length <= 0.)
                return {};
            const auto offset = QPointF(-delta.y(), delta.x()) * (thickness_ / (2. * length));
            QPainterPath band;
            band.addPolygon(QPolygonF{extension.guideStart + offset, extension.guideEnd + offset,
                                      extension.guideEnd - offset, extension.guideStart - offset});
            band.closeSubpath();
            return {band, {}};
        }

        const auto terminal = activeTerminal();
        auto bend = *extension.bend;
        if (end_ == End::First)
            bend.turnLeft = !bend.turnLeft;
        core::SheetProfile local;
        local.thicknessMm = thickness_;
        local.flangeMm = {end_ == End::First ? lengths_.front() : lengths_.back(),
                          extension.flangeMm};
        local.bends = {bend};
        const auto result = core::buildSheetProfile(local);
        const auto *geometry = std::get_if<core::SheetProfileGeometry>(&result);
        if (!geometry)
            return {};
        const std::span boundary(geometry->boundary);
        const auto isArc = [](const core::ProfileEdge &edge) { return edge.arcMiddle.has_value(); };
        // Between the two bend arcs the contour runs around the new flange and its free end.
        const auto firstArc = std::ranges::find_if(boundary, isArc);
        const auto afterLastArc = std::find_if(boundary.rbegin(), boundary.rend(), isArc).base();
        if (firstArc == boundary.end())
            return {};
        const auto &corner = geometry->dimensionPoints[1];
        QTransform placement;
        placement.translate(extension.guideStart.x(), extension.guideStart.y());
        placement.rotateRadians(heading(terminal.point - *terminal.inward));
        placement.translate(-corner.x, -corner.y);
        const QLineF incoming(at(firstArc->start), at(std::prev(afterLastArc)->end));
        return {placement.map(outlineOf(std::span(firstArc, afterLastArc))),
                placement.map(incoming)};
    }

    void eraseRetiredTip(QPainter &paint, QLineF tangent, QPointF end, const QColor &base) const {
        const auto across = (tangent.p2() - tangent.p1()) / tangent.length();
        const auto tail = QLineF(tangent.center(), end);
        if (tail.isNull())
            return;
        constexpr double padding = 1.5;
        const auto start = tangent.p1() - padding * across;
        const auto finish = tangent.p2() + padding * across;
        const auto offset = (tail.p2() - tail.p1()) * (1. + padding / tail.length());
        const QPolygonF retired{start, finish, finish + offset, start + offset};
        const auto bounds = retired.boundingRect().toAlignedRect();
        QRegion area(retired.toPolygon());
        for (const auto &label : labels_)
            if (label.target.intersects(bounds))
                area -= label.target.toAlignedRect();
        paint.save();
        paint.setClipRegion(area, Qt::IntersectClip);
        paint.fillRect(bounds, base);
        paint.restore();
    }

    bool paintExtension(QPainter &paint, const QTransform &transform, const QColor &canvas,
                        const QColor &base, const QColor &accent) {
        const auto candidate = pointerExtension(*hover_, transform, snap_);
        if (!candidate)
            return false;

        const auto &extension = candidate->extension;
        const auto start = transform.map(extension.guideStart);
        const auto next = transform.map(extension.guideEnd);
        const auto outline =
            candidate->hasEnoughStraight ? extensionOutline(extension) : ExtensionOutline{};
        const auto tangent = transform.map(outline.incomingTangent);
        const bool replacesTerminal = !tangent.isNull() && !outline_.isEmpty();
        if (replacesTerminal)
            eraseRetiredTip(paint, tangent, transform.map(activeTerminal().point), canvas);
        if (!outline.path.isEmpty()) {
            auto fill = accent;
            fill.setAlpha(40);
            auto border = accent;
            border.setAlpha(175);
            paint.setPen(QPen(border, 1.));
            paint.setBrush(fill);
            paint.drawPath(transform.map(outline.path));
        }
        if (candidate->aligned) {
            const double length = QLineF(start, next).length();
            if (length >= 1.) {
                const auto axis = (next - start) / length;
                auto guide = accent;
                guide.setAlpha(snap_ ? 235 : 165);
                paint.setPen(QPen(guide, snap_ ? 1.8 : 1.4, Qt::DashLine));
                paint.drawLine(start - 12. * axis, next + 32. * axis);
            }
        }
        if (candidate->reference) {
            paint.setPen(QPen(accent, 1.4, Qt::DashLine));
            paint.drawLine(*candidate->reference, next);
        }
        QString text = QStringLiteral("%1 мм").arg(measurementText(extension.flangeMm));
        if (extension.bend)
            text += QStringLiteral(" · %1°").arg(measurementText(extension.bend->angleDeg));
        else if (!guides_.empty())
            text.prepend(QLatin1Char('+'));
        const bool radiusMayChange =
            autoRadiusAngle_ && extension.bend && extension.bend->angleDeg < *autoRadiusAngle_;
        if (radiusMayChange)
            text += QStringLiteral(" · R уточнится");
        else if (!candidate->hasEnoughStraight)
            text = QStringLiteral("Не хватает прямого участка для сгиба");
        const auto metrics = paint.fontMetrics();
        const auto width = metrics.horizontalAdvance(text) + 10;
        const auto height = metrics.height() + 4;
        const auto target = next + QPointF(13, -height - 8);
        const QRectF tooltip(
            std::clamp(target.x(), 2., std::max(2, this->width() - width - 2) * 1.),
            std::clamp(target.y(), 2., std::max(2, this->height() - height - 2) * 1.), width,
            height);
        paint.setPen(Qt::NoPen);
        paint.setBrush(base);
        paint.drawRoundedRect(tooltip, 4, 4);
        paint.setPen(accent);
        paint.drawText(tooltip, Qt::AlignCenter, text);
        return replacesTerminal;
    }

    void paintLabel(QPainter &paint, QPointF centre, int row, int column, double value,
                    const QColor &base, const QColor &ink, QString suffix = {}) {
        const auto text = measurementText(value) + suffix;
        const auto metrics = paint.fontMetrics();
        const QSizeF size(metrics.horizontalAdvance(text) + 10, metrics.height() + 4);
        const QRectF target(centre - QPointF(size.width() / 2., size.height() / 2.), size);
        labels_.push_back({target, row, column, value});
        paint.setPen(Qt::NoPen);
        paint.setBrush(base);
        paint.drawRoundedRect(target, 4, 4);
        paint.setPen(ink);
        paint.drawText(target, Qt::AlignCenter, text);
    }

    void paintFlange(QPainter &paint, const QTransform &transform, std::size_t i,
                     const QColor &base, const QColor &muted, const QColor &accent) {
        const auto a = transform.map(guides_[i]), b = transform.map(guides_[i + 1]);
        const QColor guide = static_cast<int>(i) == active_ ? accent : muted;
        const auto delta = b - a;
        const auto distance = std::hypot(delta.x(), delta.y());
        if (distance < 1)
            return;
        const auto along = delta / distance;
        auto normal = QPointF(-along.y(), along.x());
        const auto witness = i < witnesses_.size() ? transform.map(witnesses_[i]) : QLineF(a, b);
        if (QPointF::dotProduct(witness.p1() + witness.p2() - a - b, normal) < 0.)
            normal = -normal;
        const auto offset = normal * (16. + paint.fontMetrics().height() / 2.);
        const auto first = a + along * QPointF::dotProduct(witness.p1() - a, along) + offset;
        const auto last = a + along * QPointF::dotProduct(witness.p2() - a, along) + offset;
        paint.setPen(QPen(guide, 1, Qt::DashLine));
        paint.drawLine(a, b);
        paint.setPen(QPen(guide, 1));
        paint.drawLine(witness.p1() + normal * 4., first + normal * 4.);
        paint.drawLine(witness.p2() + normal * 4., last + normal * 4.);
        paint.drawLine(first, last);
        paintLabel(paint, (first + last) / 2., static_cast<int>(i), 0, lengths_[i], base,
                   static_cast<int>(i) == active_ ? accent : palette().color(QPalette::Text));
    }

    void paintSelectedBend(QPainter &paint, const QTransform &transform, std::size_t i,
                           const QColor &accent) const {
        const auto centre = transform.map(bendCentres_[i]);
        const auto vertex = transform.map(guides_[i + 1]);
        const auto &bend = bends_[i];
        const double radius = (bend.insideRadiusMm + thickness_ / 2.) * std::abs(transform.m11());
        const double middle = -heading(vertex - centre) * 180. / pi;
        const double sweep = 180. - bend.angleDeg;
        const QRectF bounds(centre - QPointF(radius, radius), QSizeF(radius * 2., radius * 2.));
        paint.setPen(QPen(accent, 2.6, Qt::SolidLine, Qt::RoundCap));
        paint.drawArc(bounds, qRound((middle - sweep / 2.) * 16.), qRound(sweep * 16.));
    }

    void paintBend(QPainter &paint, const QTransform &transform, std::size_t i, const QColor &base,
                   const QColor &muted, const QColor &accent) {
        const auto vertex = transform.map(guides_[i + 1]);
        const auto before = transform.map(guides_[i]) - vertex;
        const auto after = transform.map(guides_[i + 2]) - vertex;
        const double start = heading(before);
        const auto sweep = std::remainder(heading(after) - start, 2. * pi);
        const double radius = std::clamp(
            std::min(std::hypot(before.x(), before.y()), std::hypot(after.x(), after.y())) * .42,
            18., 45.);
        const auto radial = unit(start + sweep / 2.);
        const QRectF bounds(vertex - QPointF(radius, radius), QSizeF(radius * 2., radius * 2.));
        const bool selected = static_cast<int>(i) == active_;
        paint.setBrush(Qt::NoBrush);
        paint.setPen(QPen(selected ? accent : muted, selected ? 1.5 : 1.));
        paint.drawArc(bounds, qRound(-start * 180. * 16. / pi), qRound(-sweep * 180. * 16. / pi));
        auto centre = vertex + radial * (radius + 12.);
        for (int attempt = 0; attempt < 2; ++attempt) {
            const QRectF area(centre - QPointF(22, 10), QSizeF(44, 20));
            if (std::none_of(labels_.begin(), labels_.end(),
                             [&](const auto &label) { return area.intersects(label.target); }))
                break;
            centre += radial * 12.;
        }
        paintLabel(paint, centre, static_cast<int>(i), 1, bends_[i].angleDeg, base,
                   selected ? accent : palette().color(QPalette::Text), QStringLiteral("°"));
    }

    [[nodiscard]] const Label *labelAt(QPointF point) const {
        const auto found = std::find_if(labels_.rbegin(), labels_.rend(), [&](const auto &label) {
            return label.target.contains(point);
        });
        return found == labels_.rend() ? nullptr : &*found;
    }

    void beginEdit(Label label) {
        alignmentReference_.reset();
        closeInlineEditor();
        auto *editor = new ProfileNumber(label.column ? 1. : minimumLength,
                                         label.column ? 179. : maximumLength, label.value, this);
        editor->setObjectName(QStringLiteral("sheetProfileCanvasValue"));
        editor->setAccessibleName(label.column ? QStringLiteral("Внутренний угол")
                                               : QStringLiteral("Наружный размер полки"));
        const int x = std::clamp(qRound(label.target.center().x()) - 45, 2, width() - 92);
        const int y = std::clamp(qRound(label.target.center().y()) - 14, 2, height() - 30);
        editor->setGeometry(x, y, 90, 28);
        inlineEditor_ = editor;
        editor->inlineFinish = [this, editor, label](bool confirmed, double value) {
            inlineEditor_.clear();
            editor->hide();
            editor->deleteLater();
            if (confirmed && applyDimension)
                applyDimension(label.row, label.column, value);
        };
        editor->show();
        editor->setFocus(Qt::MouseFocusReason);
        editor->selectAll();
    }

    void updateCursor(QPointF point) {
        setCursor((ready_ && endpointAt(point)) || labelAt(point) ? Qt::PointingHandCursor
                  : ready_ && (drawing_ || guides_.empty())       ? Qt::CrossCursor
                                                                  : Qt::ArrowCursor);
    }

    [[nodiscard]] QTransform view() const {
        return frozenView_ ? *frozenView_ : fitView();
    }

    [[nodiscard]] QTransform fitView() const {
        QRectF bounds = outline_.boundingRect();
        const auto include = [&](QPointF point) {
            bounds = bounds.united(QRectF(point, QSizeF(.01, .01)));
        };
        for (const auto point : guides_)
            include(point);
        for (const auto &witness : witnesses_) {
            include(witness.p1());
            include(witness.p2());
        }
        const auto minimumWidth = guides_.empty() || drawing_ ? 150. : 3.;
        const auto minimumHeight = guides_.empty() || drawing_ ? 110. : 3.;
        const auto w = std::max(minimumWidth, bounds.width());
        const auto h = std::max(minimumHeight, bounds.height());
        const double scale = std::min((width() - 142.) / w, (height() - 140.) / h);
        QTransform result;
        result.translate(width() / 2., height() / 2.);
        result.scale(scale, -scale);
        const auto origin = guides_.empty() ? anchor_.value_or(QPointF{}) : bounds.center();
        result.translate(-origin.x(), -origin.y());
        return result;
    }

    bool drawing_ = false, manualView_ = false, ready_ = false, snap_ = false;
    bool editing_ = false, invalidEdit_ = false;
    QPainterPath editOutline_;
    QLineF editLine_;
    std::vector<SheetProfileElement> conflicts_;
    int active_ = 0;
    End end_ = End::Last;
    double thickness_ = 0., radius_ = 0.;
    std::optional<double> autoRadiusAngle_;
    std::optional<QPointF> anchor_, hover_, panStart_, alignmentReference_;
    std::optional<QTransform> frozenView_;
    QPainterPath outline_;
    QSizeF sectionSize_;
    std::vector<QPointF> guides_;
    std::vector<QPointF> bendCentres_;
    std::vector<QLineF> witnesses_;
    std::vector<double> lengths_;
    std::vector<core::SheetProfileBend> bends_;
    std::vector<Label> labels_;
    QPointer<ProfileNumber> inlineEditor_;
};

QString validationMessage(core::SheetProfileError error) {
    switch (error.code) {
    case core::SheetProfileErrorCode::InvalidInputs:
        return QStringLiteral("Проверьте толщину и длины профиля.");
    case core::SheetProfileErrorCode::InvalidBend:
        return QStringLiteral("Проверьте угол и радиус гиба %1.").arg(error.index + 1);
    case core::SheetProfileErrorCode::ShortFlange:
        return QStringLiteral("Полка %1 слишком короткая для заданных радиусов.")
            .arg(error.index + 1);
    case core::SheetProfileErrorCode::Intersection:
        if (error.intersectingElements) {
            const auto describe = [](const SheetProfileElement &element) {
                return (element.kind == SheetProfileElementKind::Flange ? QStringLiteral("полка %1")
                                                                        : QStringLiteral("гиб %1"))
                    .arg(element.index + 1);
            };
            const auto &[first, second] = *error.intersectingElements;
            return QStringLiteral("Контур пересекается (%1, %2).")
                .arg(describe(first), describe(second));
        }
        return QStringLiteral("Контур пересекается. Измените длины или направления гибов.");
    }
    return {};
}
} // namespace

struct SheetProfileDialog::Impl {
    SheetProfileDialog *dialog;
    core::SheetProfile profile;
    core::UnfoldSettings unfold;
    QString buildError;
    std::vector<core::UnfoldSettings> materialRules;
    int materialRow = 0;
    std::optional<QPointF> anchor;
    double orientation = 0.;
    End activeEnd = End::Last;
    struct MaterialChange {
        core::UnfoldSettings settings;
        int row;
    };
    struct History {
        core::SheetProfile profile;
        std::optional<QPointF> anchor;
        double orientation;
        End end;
        std::optional<core::PreferredDieGroove> die;
        bool revertedToAuto;
        std::optional<MaterialChange> priorMaterial;
    };
    std::vector<History> undoHistory, redoHistory;
    const QIcon turnLeftIcon = previewIcons::bendDirection(true);
    const QIcon turnRightIcon = previewIcons::bendDirection(false);
    QComboBox *material, *dieChoice;
    QLineEdit *name, *factor;
    ProfileNumber *thickness, *length, *radius;
    QFormLayout *stock;
    QTableWidget *dimensions;
    QAction *undoAction, *redoAction;
    QPushButton *create, *add, *remove, *applyEstimatedRadius;
    QPushButton *applyEdit, *cancelEdit;
    ProfileNumber *newFlange = nullptr, *newAngle = nullptr;
    QToolButton *newDirection = nullptr;
    QLabel *error, *summary, *sketchHint, *suggestion;
    ProfileCanvas *canvas;
    core::ToolCatalog catalog;
    struct SuggestionInput {
        double thickness;
        double length;
        std::optional<double> angle;
        core::SheetMaterial material;
        bool operator==(const SuggestionInput &) const = default;
    };
    std::optional<SuggestionInput> evaluatedSuggestion;
    std::vector<core::SheetProfileToolSuggestion> toolOptions;
    std::optional<core::PreferredDieGroove> manualChoice;
    bool revertedToAuto = false;
    bool restoreDieSelection = false;

    struct Edit {
        core::SheetProfile profile;
        std::optional<core::PreferredDieGroove> die;
        bool revertedToAuto;
        std::optional<QPointF> anchor;
        double orientation;
        std::optional<MaterialChange> material{};
        bool removing = false;
        bool applyRadiusEstimate = false;
    };
    struct PreparedEdit {
        Edit edit;
        std::optional<core::SheetProfileGeometry> geometry;
        SuggestionInput inputs;
        std::optional<std::vector<core::SheetProfileToolSuggestion>> options;
    };
    std::optional<Edit> draft;
    std::optional<PreparedEdit> preparedDraft;
    std::optional<core::SheetProfileError> draftError;
    std::optional<Extension> numericPreview;
    struct NumericInput {
        double flange;
        double angle;
        bool turnLeft;
        bool operator==(const NumericInput &) const = default;
    };
    std::optional<NumericInput> evaluatedNumericInput;

    Impl(SheetProfileDialog *owner, std::optional<core::SheetProfile> initial,
         core::UnfoldSettings savedUnfold, const QString &initialName, double savedOrientation,
         std::optional<core::PreferredDieGroove> preferredDieGroove)
        : dialog(owner), profile(initial.value_or(core::SheetProfile{0., 300., {}, {}})),
          unfold(std::move(savedUnfold)),
          orientation(initial && std::isfinite(savedOrientation) ? savedOrientation : 0.),
          manualChoice(initial ? std::move(preferredDieGroove) : std::nullopt) {
        if (!profile.radiusPolicy) {
            profile.radiusPolicy = core::SheetProfileRadiusPolicy{
                profile.bends.empty() ? 2. : profile.bends.front().insideRadiusMm, !initial,
                std::vector<bool>(profile.bends.size(), false)};
        }
        dialog->setObjectName(QStringLiteral("sheetProfileDialog"));
        dialog->setWindowTitle(initial ? QStringLiteral("Редактирование профиля")
                                       : QStringLiteral("Новый профиль"));
        dialog->setWindowModality(Qt::WindowModal);
        dialog->resize(1010, 650);

        auto *layout = new QVBoxLayout(dialog);
        layout->setSpacing(10);
        auto *top = new QHBoxLayout;
        name =
            new QLineEdit(initialName.isEmpty() ? QStringLiteral("Профиль") : initialName, dialog);
        name->setObjectName(QStringLiteral("sheetProfileName"));
        name->setMaxLength(100);
        material = new QComboBox(dialog);
        material->setObjectName(QStringLiteral("sheetProfileMaterial"));
        factor = new QLineEdit(dialog);
        factor->setObjectName(QStringLiteral("sheetProfileK"));
        factor->setMaximumWidth(110);
        fillMaterials();
        addField(top, QStringLiteral("Имя детали"), name, 1);
        addField(top, QStringLiteral("Материал"), material, 1);
        addField(top, QStringLiteral("Коэффициент K"), factor);
        layout->addLayout(top);

        auto *body = new QHBoxLayout;
        auto *drawing = new QVBoxLayout;
        canvas = new ProfileCanvas(dialog);
        auto *toolbox = new QWidget(canvas);
        auto *toolbar = new QHBoxLayout(toolbox);
        toolbar->setContentsMargins(0, 0, 0, 0);
        toolbar->setSpacing(6);
        auto *fit = new QToolButton(toolbox);
        fit->setObjectName(QStringLiteral("sheetProfileFit"));
        fit->setIcon(previewIcons::fit());
        fit->setIconSize(QSize(20, 20));
        fit->setToolButtonStyle(Qt::ToolButtonIconOnly);
        fit->setFocusPolicy(Qt::StrongFocus);
        fit->setAccessibleName(QStringLiteral("Вписать сечение"));
        fit->setToolTip(QStringLiteral(
            "Вписать сечение. Колесо меняет масштаб, средняя кнопка перемещает вид."));
        toolbar->addWidget(fit);
        undoAction = historyAction(toolbox, toolbar, false, "sheetProfileUndo",
                                   QStringLiteral("Отменить действие"));
        redoAction = historyAction(toolbox, toolbar, true, "sheetProfileRedo",
                                   QStringLiteral("Повторить действие"));
        toolbox->adjustSize();
        toolbox->move(12, 12);
        QObject::connect(fit, &QToolButton::clicked, canvas, &ProfileCanvas::fit);
        drawing->addWidget(canvas, 1);
        sketchHint = new QLabel(dialog);
        sketchHint->setObjectName(QStringLiteral("sheetProfileSketchHint"));
        sketchHint->setWordWrap(true);
        sketchHint->setAlignment(Qt::AlignTop | Qt::AlignLeft);
        sketchHint->setFixedHeight(sketchHint->fontMetrics().lineSpacing() * 2 + 3);
        drawing->addWidget(sketchHint);
        summary = new QLabel(dialog);
        summary->setMinimumHeight(summary->fontMetrics().lineSpacing());
        drawing->addWidget(summary);
        body->addLayout(drawing, 3);

        auto *controls = new QVBoxLayout;
        stock = new QFormLayout;
        thickness = new ProfileNumber(0., maximumLength, profile.thicknessMm, dialog,
                                      QStringLiteral("Толщина"));
        thickness->setObjectName(QStringLiteral("sheetProfileThickness"));
        length = new ProfileNumber(minimumLength, maximumLength, profile.lengthMm, dialog);
        length->setObjectName(QStringLiteral("sheetProfileLength"));
        length->setToolTip(QStringLiteral("Размер детали вдоль линий гиба."));
        radius = new ProfileNumber(minimumLength, maximumLength, commonRadius(), dialog);
        radius->setObjectName(QStringLiteral("sheetProfileDefaultRadius"));
        radius->setToolTip(QStringLiteral("Внутренний радиус по умолчанию. Радиус отдельного гиба "
                                          "можно задать в таблице."));
        stock->addRow(QStringLiteral("Толщина, мм"), thickness);
        stock->addRow(QStringLiteral("Длина гиба, мм"), length);
        stock->addRow(QStringLiteral("Радиус R, мм"), radius);
        dieChoice = new QComboBox(dialog);
        dieChoice->setObjectName(QStringLiteral("sheetProfileDieChoice"));
        dieChoice->setAccessibleName(QStringLiteral("Матрица и ручей"));
        dieChoice->setToolTip(QStringLiteral("Ручей для оценки радиуса и первой пробы при подборе "
                                             "оснастки."));
        dieChoice->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
        stock->addRow(QStringLiteral("Матрица"), dieChoice);
        controls->addLayout(stock);
        auto *toolHint = new QHBoxLayout;
        suggestion = new QLabel(dialog);
        suggestion->setObjectName(QStringLiteral("sheetProfileToolSuggestion"));
        suggestion->setTextFormat(Qt::PlainText);
        suggestion->setWordWrap(true);
        suggestion->setToolTip(
            QStringLiteral("Пригодность оснастки проверяется при расчёте гибки."));
        toolHint->addWidget(suggestion, 1);
        applyEstimatedRadius = button(QStringLiteral("R по матрице"), toolHint);
        applyEstimatedRadius->setObjectName(QStringLiteral("sheetProfileApplyEstimatedRadius"));
        applyEstimatedRadius->setToolTip(
            QStringLiteral("Рассчитывать общий R по выбранному ручью матрицы."));
        controls->addLayout(toolHint);
        dimensions = new QTableWidget(dialog);
        dimensions->setObjectName(QStringLiteral("sheetProfileDimensions"));
        dimensions->setAccessibleName(QStringLiteral("Наружные размеры полок и свойства гибов"));
        dimensions->setColumnCount(4);
        dimensions->setHorizontalHeaderLabels(
            {QStringLiteral("Полка, мм"), QStringLiteral("Внутр. угол, °"),
             QStringLiteral("Направление"), QStringLiteral("R, мм")});
        dimensions->horizontalHeaderItem(1)->setToolTip(
            QStringLiteral("Поворот от плоского состояния равен 180° минус внутренний угол."));
        dimensions->horizontalHeaderItem(2)->setToolTip(
            QStringLiteral("Клик по иконке меняет сторону сгиба."));
        dimensions->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        dimensions->verticalHeader()->setDefaultSectionSize(34);
        dimensions->setEditTriggers(QAbstractItemView::NoEditTriggers);
        dimensions->setSelectionBehavior(QAbstractItemView::SelectRows);
        dimensions->setSelectionMode(QAbstractItemView::SingleSelection);
        dimensions->setMinimumWidth(365);
        controls->addWidget(dimensions, 1);
        auto *rows = new QHBoxLayout;
        add = button(QStringLiteral("Добавить полку"), rows);
        add->setObjectName(QStringLiteral("sheetProfileAddFlange"));
        remove = button(QStringLiteral("Удалить крайнюю полку"), rows);
        remove->setObjectName(QStringLiteral("sheetProfileRemoveFlange"));
        remove->setToolTip(QStringLiteral("Удалить полку у подсвеченного конца."));
        cancelEdit = button(QStringLiteral("Отменить правку"), rows);
        cancelEdit->setObjectName(QStringLiteral("sheetProfileCancelEdit"));
        applyEdit = button(QStringLiteral("Применить правку"), rows);
        applyEdit->setObjectName(QStringLiteral("sheetProfileApplyEdit"));
        controls->addLayout(rows);
        body->addLayout(controls, 2);
        layout->addLayout(body, 1);

        error = new QLabel(dialog);
        error->setObjectName(QStringLiteral("sheetProfileError"));
        error->setTextFormat(Qt::PlainText);
        error->setWordWrap(true);
        error->setStyleSheet(QStringLiteral("color: #9d2828;"));
        layout->addWidget(error);
        auto *footer = new QHBoxLayout;
        footer->addStretch();
        auto *cancel = button(QStringLiteral("Отмена"), footer);
        create = button(initial ? QStringLiteral("Применить") : QStringLiteral("Создать деталь"),
                        footer);
        create->setObjectName(QStringLiteral("sheetProfileCreate"));
        layout->addLayout(footer);

        QObject::connect(cancel, &QPushButton::clicked, dialog, &QDialog::reject);
        QObject::connect(create, &QPushButton::clicked, dialog, &SheetProfileDialog::accept);
        connectInputs();
        rebuildRows(0);
        refresh();
        if (!initial)
            thickness->setFocus(Qt::OtherFocusReason);
    }

    ~Impl() {
        QObject::disconnect(focusConnection);
    }

    static void addField(QHBoxLayout *layout, const QString &caption, QWidget *field,
                         int stretch = 0) {
        auto *column = new QVBoxLayout;
        column->setSpacing(4);
        auto *label = new QLabel(caption);
        label->setBuddy(field);
        column->addWidget(label);
        column->addWidget(field);
        layout->addLayout(column, stretch);
    }

    QPushButton *button(const QString &label, QHBoxLayout *layout) const {
        auto *control = new QPushButton(label, dialog);
        control->setAutoDefault(false);
        layout->addWidget(control);
        return control;
    }

    QAction *historyAction(QWidget *parent, QHBoxLayout *toolbar, bool redo, const char *objectName,
                           const QString &label) const {
        auto *action = new QAction(label, dialog);
        auto *control = new QToolButton(parent);
        auto keys = QKeySequence::keyBindings(redo ? QKeySequence::Redo : QKeySequence::Undo);
        if (redo) {
            for (const auto &alternate : {QKeySequence(Qt::CTRL | Qt::Key_Y),
                                          QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_Z)}) {
                if (!keys.contains(alternate))
                    keys.append(alternate);
            }
        }
        QStringList keyLabels;
        for (const auto &key : keys)
            keyLabels.append(key.toString(QKeySequence::NativeText));
        action->setIcon(profileHistoryIcon(redo, control->palette().color(QPalette::ButtonText)));
        action->setToolTip(
            QStringLiteral("%1 (%2)").arg(label, keyLabels.join(QStringLiteral(" / "))));
        action->setShortcuts(keys);
        action->setEnabled(false);
        dialog->addAction(action);
        control->setObjectName(QString::fromLatin1(objectName));
        control->setDefaultAction(action);
        control->setAccessibleName(label);
        control->setToolButtonStyle(Qt::ToolButtonIconOnly);
        control->setIconSize(QSize(20, 20));
        toolbar->addWidget(control);
        return action;
    }

    void fillMaterials() {
        material->addItem(QStringLiteral("Выберите материал…"));
        materialRules.push_back({});
        int selected = 0;
        for (const auto &preset : materialPresets()) {
            const auto custom = preset.material == core::SheetMaterial::Unknown
                                    ? preset.name.toStdString()
                                    : std::string{};
            material->addItem(preset.name);
            materialRules.push_back({preset.material, preset.k, 1, custom});
            if (preset.material == unfold.material && custom == unfold.customMaterialName)
                selected = material->count() - 1;
        }
        if (!selected && !unfold.customMaterialName.empty()) {
            material->addItem(materialName(unfold));
            materialRules.push_back(unfold);
            selected = material->count() - 1;
        }
        material->setCurrentIndex(selected);
        materialRow = selected;
        updateFactorText();
        factor->setToolTip(QStringLiteral("Пустое поле использует справочную таблицу материала."));
    }

    void updateFactorText() {
        const QSignalBlocker blocker(factor);
        factor->setText(unfold.manualK ? QLocale().toString(*unfold.manualK, 'g',
                                                            QLocale::FloatingPointShortest)
                                       : QString{});
        factor->setPlaceholderText(QStringLiteral("По таблице"));
    }

    void connectInputs() {
        const auto changed = [this] {
            buildError.clear();
            refresh();
        };
        QObject::connect(name, &QLineEdit::textChanged, dialog, changed);
        QObject::connect(factor, &QLineEdit::textChanged, dialog, changed);
        const auto goNext = [this] { dialog->focusNextChild(); };
        QObject::connect(name, &QLineEdit::returnPressed, dialog, goNext);
        QObject::connect(factor, &QLineEdit::returnPressed, dialog, goNext);
        QObject::connect(material, &QComboBox::currentIndexChanged, dialog, [this](int row) {
            if (row < 0 || newFlange)
                return;
            auto edit = currentEdit();
            edit.material = MaterialChange{materialRules.at(static_cast<std::size_t>(row)), row};
            propose(std::move(edit));
        });
        QObject::connect(thickness, &QDoubleSpinBox::valueChanged, dialog, [this](double value) {
            if (newFlange)
                return;
            auto edit = currentEdit();
            auto &policy = *edit.profile.radiusPolicy;
            if (value >= minimumLength && policy.followsDie && edit.profile.thicknessMm == 0. &&
                edit.profile.flangeMm.empty())
                setCommonRadius(edit.profile, value);
            edit.profile.thicknessMm = value;
            propose(std::move(edit));
        });
        QObject::connect(length, &QDoubleSpinBox::valueChanged, dialog, [this](double value) {
            if (newFlange)
                return;
            auto edit = currentEdit();
            edit.profile.lengthMm = value;
            propose(std::move(edit));
        });
        QObject::connect(radius, &QDoubleSpinBox::valueChanged, dialog, [this](double value) {
            if (newFlange)
                return;
            auto edit = currentEdit();
            edit.profile.radiusPolicy->followsDie = false;
            setCommonRadius(edit.profile, value);
            propose(std::move(edit));
        });
        QObject::connect(dieChoice, &QComboBox::currentIndexChanged, dialog, [this](int row) {
            if (newFlange)
                return;
            auto edit = currentEdit();
            const auto *selected = activeToolOption();
            edit.die = row > 0 && selected ? std::optional{dieKey(*selected)} : std::nullopt;
            edit.revertedToAuto = false;
            propose(std::move(edit));
        });
        QObject::connect(applyEstimatedRadius, &QPushButton::clicked, dialog, [this] {
            auto edit = currentEdit();
            edit.profile.radiusPolicy->followsDie = true;
            edit.applyRadiusEstimate = true;
            propose(std::move(edit));
        });
        QObject::connect(add, &QPushButton::clicked, dialog, [this] { beginNumericExtension(); });
        QObject::connect(remove, &QPushButton::clicked, dialog, [this] { removeFlange(); });
        QObject::connect(applyEdit, &QPushButton::clicked, dialog, [this] { confirmPending(); });
        QObject::connect(cancelEdit, &QPushButton::clicked, dialog, [this] { cancelPending(); });
        for (auto *field : {thickness, length, radius})
            field->confirmDraft = [this] { return confirmPending(); };
        QObject::connect(dimensions, &QTableWidget::currentCellChanged, dialog,
                         [this](int row) { canvas->selectFlange(row); });
        focusConnection = QObject::connect(
            qApp, &QApplication::focusChanged, dialog, [this](QWidget *, QWidget *next) {
                auto *viewport = dimensions->viewport();
                if (next && viewport->isAncestorOf(next)) {
                    const auto point = next->mapTo(viewport, next->rect().center());
                    const auto index = dimensions->indexAt(point);
                    if (index.isValid())
                        dimensions->setCurrentCell(index.row(), index.column());
                }
            });
        QObject::connect(undoAction, &QAction::triggered, dialog,
                         [this] { restoreEdit(undoHistory, redoHistory); });
        QObject::connect(redoAction, &QAction::triggered, dialog,
                         [this] { restoreEdit(redoHistory, undoHistory); });
        canvas->select = [this](int row) {
            dimensions->setCurrentCell(row, 0);
            dimensions->cellWidget(row, 0)->setFocus(Qt::MouseFocusReason);
        };
        canvas->placeAnchor = [this](QPointF point) {
            canvas->setDrawing(true);
            checkpoint();
            anchor = point;
            refresh();
        };
        canvas->chooseEnd = [this](End end) {
            activeEnd = end;
            canvas->setEnd(end);
            canvas->setDrawing(true);
            refreshSketchHint();
        };
        canvas->applyExtension = [this](const Extension &extension) { extendProfile(extension); };
        canvas->validAlignment = [this](const Extension &extension) {
            return std::holds_alternative<core::SheetProfileGeometry>(
                core::buildSheetProfile(extendedProfile(extension).profile));
        };
        canvas->drawingFinished = [this] { refreshSketchHint(); };
        canvas->applyDimension = [this](int row, int column, double value) {
            if (auto *field = qobject_cast<QDoubleSpinBox *>(dimensions->cellWidget(row, column)))
                field->setValue(value);
        };
    }

    [[nodiscard]] double normalizedRadius(double value) const {
        return QString::number(std::clamp(value, radius->minimum(), radius->maximum()), 'f',
                               radius->decimals())
            .toDouble();
    }

    [[nodiscard]] double commonRadius() const {
        return profile.radiusPolicy->commonRadiusMm;
    }

    static void setCommonRadius(core::SheetProfile &target, double value) {
        auto &policy = *target.radiusPolicy;
        policy.commonRadiusMm = value;
        for (std::size_t i = 0; i < target.bends.size(); ++i)
            if (policy.followsCommon[i])
                target.bends[i].insideRadiusMm = value;
    }

    [[nodiscard]] History snapshot(std::optional<MaterialChange> priorMaterial) const {
        return {profile,
                anchor,
                orientation,
                activeEnd,
                manualChoice,
                revertedToAuto,
                std::move(priorMaterial)};
    }

    void updateHistoryActions() const {
        undoAction->setEnabled(hasDraft() || !undoHistory.empty());
        redoAction->setEnabled(!hasDraft() && !redoHistory.empty());
    }

    void checkpoint(std::optional<MaterialChange> priorMaterial = {}) {
        redoHistory.clear();
        if (undoHistory.size() >= historyLimit)
            undoHistory.erase(undoHistory.begin());
        undoHistory.push_back(snapshot(std::move(priorMaterial)));
        updateHistoryActions();
        buildError.clear();
    }

    void restoreEdit(std::vector<History> &from, std::vector<History> &to) {
        if (cancelPending())
            return;
        if (from.empty())
            return;
        canvas->closeInlineEditor();
        auto previous = std::move(from.back());
        from.pop_back();
        const bool structureChanged = previous.profile.flangeMm.size() != profile.flangeMm.size();
        std::optional<MaterialChange> materialState;
        if (previous.priorMaterial)
            materialState = MaterialChange{unfold, materialRow};
        to.push_back(snapshot(std::move(materialState)));
        if (previous.profile.bends.size() == profile.bends.size() &&
            !std::ranges::equal(previous.profile.bends, profile.bends, {},
                                &core::SheetProfileBend::turnLeft,
                                &core::SheetProfileBend::turnLeft))
            canvas->keepCurrentView();
        profile = std::move(previous.profile);
        anchor = previous.anchor;
        orientation = previous.orientation;
        activeEnd = previous.end;
        manualChoice = std::move(previous.die);
        revertedToAuto = previous.revertedToAuto;
        restoreDieSelection = true;
        if (previous.priorMaterial) {
            unfold = std::move(previous.priorMaterial->settings);
            materialRow = previous.priorMaterial->row;
            const QSignalBlocker blocked(material);
            material->setCurrentIndex(materialRow);
            updateFactorText();
        }
        syncStock(true);
        if (structureChanged)
            rebuildRows(std::clamp(dimensions->currentRow(), -1,
                                   static_cast<int>(profile.flangeMm.size()) - 1));
        else
            syncRows(profile, true);
        updateHistoryActions();
        buildError.clear();
        refresh();
    }

    void setDirection(QToolButton *button, bool turnLeft) const {
        button->setIcon(turnLeft ? turnLeftIcon : turnRightIcon);
        button->setAccessibleDescription(turnLeft ? QStringLiteral("Поворот против часовой стрелки")
                                                  : QStringLiteral("Поворот по часовой стрелке"));
    }

    QToolButton *directionButton(QWidget *parent, const QString &objectName) const {
        auto *control = new QToolButton(parent);
        control->setObjectName(objectName);
        control->setAccessibleName(QStringLiteral("Сменить сторону гиба"));
        control->setToolTip(QStringLiteral("Сменить сторону гиба"));
        control->setToolButtonStyle(Qt::ToolButtonIconOnly);
        control->setIconSize(QSize(24, 24));
        control->setFocusPolicy(Qt::StrongFocus);
        return control;
    }

    void rebuildRows(int selected) {
        markedRows.clear();
        dimensions->setRowCount(0);
        dimensions->setRowCount(static_cast<int>(profile.flangeMm.size()));
        for (std::size_t i = 0; i < profile.flangeMm.size(); ++i) {
            dimensions->setVerticalHeaderItem(static_cast<int>(i),
                                              new QTableWidgetItem(QString::number(i + 1)));
            auto *wall = rowNumber(i, 0, profile.flangeMm[i], "sheetProfileFlange", minimumLength,
                                   maximumLength);
            QObject::connect(wall, &QDoubleSpinBox::valueChanged, dialog, [this, i](double value) {
                if (newFlange)
                    return;
                auto edit = currentEdit();
                edit.profile.flangeMm[i] = value;
                propose(std::move(edit));
            });
            if (i >= profile.bends.size())
                continue;
            const auto &bend = profile.bends[i];
            auto *angle = rowNumber(i, 1, bend.angleDeg, "sheetProfileAngle", 1., 179.);
            QObject::connect(angle, &QDoubleSpinBox::valueChanged, dialog, [this, i](double value) {
                if (newFlange)
                    return;
                auto edit = currentEdit();
                edit.profile.bends[i].angleDeg = value;
                propose(std::move(edit));
            });
            auto *direction =
                directionButton(dimensions, QStringLiteral("sheetProfileDirection%1").arg(i + 1));
            dimensions->setCellWidget(static_cast<int>(i), 2, direction);
            QObject::connect(direction, &QToolButton::clicked, dialog, [this, i] {
                auto edit = currentEdit();
                auto &turnLeft = edit.profile.bends[i].turnLeft;
                turnLeft = !turnLeft;
                canvas->keepCurrentView();
                dimensions->setCurrentCell(static_cast<int>(i), 2);
                propose(std::move(edit));
            });
            auto *radiusCell = new QWidget(dimensions);
            auto *radiusLayout = new QHBoxLayout(radiusCell);
            radiusLayout->setContentsMargins(0, 0, 0, 0);
            radiusLayout->setSpacing(1);
            auto *local = makeRowNumber(i, 3, bend.insideRadiusMm, "sheetProfileRadius",
                                        minimumLength, maximumLength, radiusCell);
            local->setMinimumWidth(28);
            auto *mode = new QToolButton(radiusCell);
            mode->setObjectName(QStringLiteral("sheetProfileRadiusMode%1").arg(i + 1));
            mode->setFocusPolicy(Qt::StrongFocus);
            radiusLayout->addWidget(local, 1);
            radiusLayout->addWidget(mode);
            dimensions->setCellWidget(static_cast<int>(i), 3, radiusCell);
            QObject::connect(local, &QDoubleSpinBox::valueChanged, dialog, [this, i](double value) {
                if (newFlange)
                    return;
                auto edit = currentEdit();
                edit.profile.radiusPolicy->followsCommon[i] = false;
                edit.profile.bends[i].insideRadiusMm = value;
                propose(std::move(edit));
            });
            QObject::connect(mode, &QToolButton::clicked, dialog, [this, i] {
                auto edit = currentEdit();
                auto &policy = *edit.profile.radiusPolicy;
                const bool linked = !policy.followsCommon[i];
                policy.followsCommon[i] = linked;
                if (linked)
                    edit.profile.bends[i].insideRadiusMm = policy.commonRadiusMm;
                propose(std::move(edit));
            });
        }
        syncRows(profile);
        dimensions->setCurrentCell(selected, 0);
        canvas->selectFlange(selected);
    }

    static void setNumber(ProfileNumber *field, double value, bool restoreText = false) {
        if (restoreText) {
            field->restoreNumber(value);
        } else if (field->value() != value) {
            const QSignalBlocker blocked(field);
            field->setValue(value);
        }
    }

    void syncRows(const core::SheetProfile &shown, bool restoreText = false) {
        for (std::size_t i = 0; i < shown.flangeMm.size(); ++i) {
            const auto row = static_cast<int>(i);
            auto *wall = static_cast<ProfileNumber *>(dimensions->cellWidget(row, 0));
            setNumber(wall, shown.flangeMm[i], restoreText);
            if (i >= shown.bends.size())
                continue;
            const auto &bend = shown.bends[i];
            setNumber(static_cast<ProfileNumber *>(dimensions->cellWidget(row, 1)), bend.angleDeg,
                      restoreText);
            setDirection(static_cast<QToolButton *>(dimensions->cellWidget(row, 2)), bend.turnLeft);
            auto *cell = dimensions->cellWidget(row, 3);
            auto *field = static_cast<ProfileNumber *>(cell->findChild<QDoubleSpinBox *>());
            auto *mode = cell->findChild<QToolButton *>();
            setNumber(field, bend.insideRadiusMm, restoreText);
            const bool linked = shown.radiusPolicy->followsCommon[i];
            mode->setText(linked ? QStringLiteral("Общий") : QStringLiteral("Свой"));
            mode->setToolTip(linked ? QStringLiteral("Задать свой радиус для гиба")
                                    : QStringLiteral("Использовать общий радиус"));
            mode->setAccessibleName(mode->toolTip());
        }
    }

    ProfileNumber *makeRowNumber(std::size_t i, int column, double value, const char *objectName,
                                 double low, double high, QWidget *parent) {
        auto *field = new ProfileNumber(low, high, value, parent);
        field->setObjectName(QString::fromLatin1(objectName) + QString::number(i + 1));
        field->setAccessibleName(QStringLiteral("%1, %2")
                                     .arg(dimensions->horizontalHeaderItem(column)->text())
                                     .arg(i + 1));
        field->confirmDraft = [this] { return confirmPending(); };
        return field;
    }

    ProfileNumber *rowNumber(std::size_t i, int column, double value, const char *objectName,
                             double low, double high) {
        auto *field = makeRowNumber(i, column, value, objectName, low, high, dimensions);
        dimensions->setCellWidget(static_cast<int>(i), column, field);
        return field;
    }

    [[nodiscard]] bool hasDraft() const {
        return draft.has_value() || newFlange;
    }

    [[nodiscard]] Edit currentEdit() const {
        if (draft)
            return *draft;
        return {profile, manualChoice, revertedToAuto, anchor, orientation};
    }

    using EditCheck = std::variant<PreparedEdit, core::SheetProfileError>;

    [[nodiscard]] EditCheck checkEdit(Edit edit) const {
        auto &candidate = edit.profile;
        auto &policy = *candidate.radiusPolicy;
        const auto inputs = suggestionInput(
            candidate, edit.material ? edit.material->settings.material : unfold.material);
        std::optional<std::vector<core::SheetProfileToolSuggestion>> options;
        if (evaluatedSuggestion != inputs) {
            options = optionsFor(inputs);
            // Keeping the existing V on removal also keeps the accepted section intact.
            if (edit.removing && !edit.die && !toolOptions.empty()) {
                const auto previous = dieKey(toolOptions.front());
                const auto kept = preferredToolRow(*options, previous);
                if (kept > 1)
                    std::rotate(options->begin(), options->begin() + kept - 1,
                                options->begin() + kept);
            }
        }
        const auto &available = options ? *options : toolOptions;
        const auto row = preferredToolRow(available, edit.die);
        if (edit.die && row == 0 && !catalog.empty()) {
            edit.die.reset();
            edit.revertedToAuto = true;
        }
        const auto *selected = toolOptionAt(available, row);
        if (!edit.removing && policy.followsDie && selected && selected->estimatedRadiusMm &&
            (options || edit.die != manualChoice || edit.applyRadiusEstimate))
            setCommonRadius(candidate, normalizedRadius(*selected->estimatedRadiusMm));

        std::optional<core::SheetProfileGeometry> checked;
        if (!candidate.flangeMm.empty()) {
            auto result = core::buildSheetProfile(candidate);
            if (auto *failure = std::get_if<core::SheetProfileError>(&result))
                return *failure;
            checked = std::move(std::get<core::SheetProfileGeometry>(result));
        }
        return PreparedEdit{std::move(edit), std::move(checked), inputs, std::move(options)};
    }

    void propose(Edit edit) {
        if (newFlange)
            return;
        auto checked = checkEdit(edit);
        if (!draft) {
            if (auto *success = std::get_if<PreparedEdit>(&checked)) {
                commit(std::move(*success));
                return;
            }
            canvas->keepCurrentView();
        }
        draft = std::move(edit);
        setDraftResult(std::move(checked));
        syncRows(draft->profile);
        refresh();
    }

    void setDraftResult(EditCheck checked) {
        if (auto *success = std::get_if<PreparedEdit>(&checked)) {
            preparedDraft = std::move(*success);
            draftError.reset();
        } else {
            preparedDraft.reset();
            draftError = std::get<core::SheetProfileError>(checked);
        }
    }

    void syncStock(bool restoreText = false) {
        setNumber(thickness, profile.thicknessMm, restoreText);
        setNumber(length, profile.lengthMm, restoreText);
        setNumber(radius, commonRadius(), restoreText);
        const QSignalBlocker blocked(material);
        material->setCurrentIndex(materialRow);
    }

    void commit(PreparedEdit checked) {
        auto &edit = checked.edit;
        const auto previousRows = profile.flangeMm.size();
        if (profile != edit.profile || manualChoice != edit.die || anchor != edit.anchor ||
            orientation != edit.orientation || edit.material) {
            checkpoint(edit.material ? std::optional{MaterialChange{unfold, materialRow}}
                                     : std::nullopt);
        }
        profile = std::move(edit.profile);
        anchor = edit.anchor;
        orientation = edit.orientation;
        manualChoice = std::move(edit.die);
        revertedToAuto = edit.revertedToAuto;
        if (profile.flangeMm.empty() && !anchor)
            activeEnd = End::Last;
        if (edit.material) {
            unfold = std::move(edit.material->settings);
            materialRow = edit.material->row;
            updateFactorText();
        }
        if (checked.options) {
            toolOptions = std::move(*checked.options);
            restoreDieSelection = true;
        }
        evaluatedSuggestion = checked.inputs;
        if (preferredToolRow(toolOptions, manualChoice) != dieChoice->currentIndex())
            restoreDieSelection = true;
        syncStock();
        if (profile.flangeMm.size() != previousRows) {
            const auto selected =
                activeEnd == End::First ? 0 : static_cast<int>(profile.flangeMm.size()) - 1;
            rebuildRows(selected);
        } else {
            syncRows(profile);
        }
        buildError.clear();
        refresh(std::move(checked.geometry));
    }

    [[nodiscard]] Edit extendedProfile(const Extension &extension) const {
        auto edit = currentEdit();
        auto &candidate = edit.profile;
        auto &linked = candidate.radiusPolicy->followsCommon;
        if (candidate.flangeMm.empty()) {
            candidate.flangeMm.push_back(extension.flangeMm);
        } else if (extension.bend && activeEnd == End::First) {
            candidate.flangeMm.insert(candidate.flangeMm.begin(), extension.flangeMm);
            candidate.bends.insert(candidate.bends.begin(), *extension.bend);
            linked.insert(linked.begin(), true);
        } else if (extension.bend) {
            candidate.flangeMm.push_back(extension.flangeMm);
            candidate.bends.push_back(*extension.bend);
            linked.push_back(true);
        } else {
            auto &flangeLength =
                activeEnd == End::First ? candidate.flangeMm.front() : candidate.flangeMm.back();
            flangeLength += extension.flangeMm;
        }
        if (extension.newAnchor) {
            edit.anchor = extension.newAnchor;
            edit.orientation = extension.orientation;
        }
        return edit;
    }

    void extendProfile(const Extension &extension) {
        if (hasDraft())
            return;
        auto checked = checkEdit(extendedProfile(extension));
        if (const auto *failure = std::get_if<core::SheetProfileError>(&checked)) {
            buildError = validationMessage(*failure);
            refresh();
            return;
        }
        commit(std::move(std::get<PreparedEdit>(checked)));
    }

    void beginNumericExtension() {
        if (hasDraft())
            return;
        canvas->keepCurrentView();
        canvas->finishDrawing();
        const auto row = dimensions->rowCount();
        dimensions->insertRow(row);
        dimensions->setVerticalHeaderItem(row, new QTableWidgetItem(QStringLiteral("+")));
        newFlange = rowNumber(row, 0, draftFlange, "sheetProfilePendingLength", minimumLength,
                              maximumLength);
        newFlange->setObjectName(QStringLiteral("sheetProfilePendingLength"));
        if (!profile.flangeMm.empty()) {
            newAngle = rowNumber(row, 1, 90., "sheetProfilePendingAngle", 1., 180.);
            newAngle->setObjectName(QStringLiteral("sheetProfilePendingAngle"));
            newDirection =
                directionButton(dimensions, QStringLiteral("sheetProfilePendingDirection"));
            newDirection->setCheckable(true);
            newDirection->setChecked(true);
            setDirection(newDirection, true);
            dimensions->setCellWidget(row, 2, newDirection);
            QObject::connect(newDirection, &QToolButton::toggled, dialog, [this](bool left) {
                setDirection(newDirection, left);
                updateNumericDraft();
            });
        }
        for (int i = 0; i < row; ++i)
            for (int col = 0; col < dimensions->columnCount(); ++col)
                if (auto *cell = dimensions->cellWidget(i, col))
                    cell->setEnabled(false);
        for (auto *field : {newFlange, newAngle}) {
            if (!field)
                continue;
            QObject::connect(field->textEditor(), &QLineEdit::textChanged, dialog,
                             [this] { updateNumericDraft(); });
            QObject::connect(field, &QDoubleSpinBox::valueChanged, dialog,
                             [this] { updateNumericDraft(); });
        }
        dimensions->setCurrentCell(row, 0);
        newFlange->setFocus(Qt::OtherFocusReason);
        newFlange->selectAll();
        updateNumericDraft();
    }

    void updateNumericDraft() {
        if (!newFlange)
            return;
        const auto flange = newFlange->inputNumber();
        const auto angle = newAngle ? newAngle->inputNumber() : std::optional{180.};
        const auto input = flange && angle
                               ? std::optional{NumericInput{
                                     *flange, *angle, !newDirection || newDirection->isChecked()}}
                               : std::nullopt;
        if (input == evaluatedNumericInput)
            return;
        evaluatedNumericInput = input;
        numericPreview.reset();
        if (!input) {
            preparedDraft.reset();
            draftError.reset();
        } else if ((numericPreview =
                        canvas->numericExtension(input->flange, input->angle, input->turnLeft))) {
            setDraftResult(checkEdit(extendedProfile(*numericPreview)));
            if (preparedDraft && numericPreview->bend) {
                const auto &bends = preparedDraft->edit.profile.bends;
                numericPreview->bend->insideRadiusMm =
                    (activeEnd == End::First ? bends.front() : bends.back()).insideRadiusMm;
            }
        } else {
            preparedDraft.reset();
            draftError = core::SheetProfileError{core::SheetProfileErrorCode::InvalidInputs};
        }
        refresh();
    }

    void clearDraft() {
        if (newFlange) {
            clearConflictMarks();
            newFlange = nullptr;
            newAngle = nullptr;
            newDirection = nullptr;
            dimensions->removeRow(dimensions->rowCount() - 1);
            for (int row = 0; row < dimensions->rowCount(); ++row)
                for (int col = 0; col < dimensions->columnCount(); ++col)
                    if (auto *cell = dimensions->cellWidget(row, col))
                        cell->setEnabled(true);
            dimensions->setCurrentCell(activeEnd == End::First ? 0 : dimensions->rowCount() - 1, 0);
        }
        draft.reset();
        preparedDraft.reset();
        draftError.reset();
        numericPreview.reset();
        evaluatedNumericInput.reset();
    }

    bool confirmPending() {
        if (!hasDraft())
            return false;
        if (preparedDraft) {
            auto checked = std::move(*preparedDraft);
            clearDraft();
            commit(std::move(checked));
        }
        return true;
    }

    bool cancelPending() {
        if (!hasDraft())
            return false;
        clearDraft();
        syncRows(profile, true);
        syncStock(true);
        restoreDieSelection = true;
        buildError.clear();
        refresh();
        return true;
    }

    void removeFlange() {
        if (profile.flangeMm.empty() || hasDraft())
            return;
        auto edit = currentEdit();
        edit.removing = true;
        auto &candidate = edit.profile;
        auto &linked = candidate.radiusPolicy->followsCommon;
        if (candidate.flangeMm.size() == 1) {
            candidate.flangeMm.clear();
            edit.anchor.reset();
            edit.orientation = 0.;
        } else if (activeEnd == End::First) {
            const auto [newAnchor, newOrientation] = canvas->startAfterRemovingFirst();
            edit.anchor = newAnchor;
            edit.orientation = newOrientation;
            candidate.flangeMm.erase(candidate.flangeMm.begin());
            candidate.bends.erase(candidate.bends.begin());
            linked.erase(linked.begin());
        } else {
            candidate.flangeMm.pop_back();
            candidate.bends.pop_back();
            linked.pop_back();
        }
        auto checked = checkEdit(std::move(edit));
        if (const auto *failure = std::get_if<core::SheetProfileError>(&checked)) {
            buildError = validationMessage(*failure);
            refresh();
            return;
        }
        canvas->keepCurrentView();
        commit(std::move(std::get<PreparedEdit>(checked)));
    }

    void refreshSketchHint() {
        if (hasDraft()) {
            sketchHint->setText(newFlange
                                    ? QStringLiteral("Enter — добавить полку. Esc — отменить.")
                                    : QStringLiteral("Показан предыдущий контур. Enter — применить "
                                                     "правку. Esc — отменить."));
            return;
        }
        sketchHint->setText(
            profile.thicknessMm < minimumLength
                ? QStringLiteral("Укажите толщину, чтобы начать эскиз.")
            : profile.flangeMm.empty() && !anchor
                ? QStringLiteral(
                      "Укажите две точки первой полки. Shift фиксирует направление с шагом 45°.")
            : canvas->isDrawing()
                ? (profile.flangeMm.empty()
                       ? QStringLiteral("Клик добавляет полку. ")
                       : QStringLiteral("Для привязки к углу наведите на него. ")) +
                      QStringLiteral("Shift — шаг 45°. ПКМ или Esc — закончить рисование.")
            : profile.flangeMm.empty()
                ? QStringLiteral("Кликните по точке, чтобы продолжить, или задайте новое начало.")
                : QStringLiteral("Кликните по свободному концу, чтобы продолжить. Размеры можно "
                                 "менять кликом."));
    }

    [[nodiscard]] const core::SheetProfileToolSuggestion *activeToolOption() const {
        return toolOptionAt(toolOptions, dieChoice->currentIndex());
    }

    [[nodiscard]] static const core::SheetProfileToolSuggestion *
    toolOptionAt(std::span<const core::SheetProfileToolSuggestion> options, int row) {
        const auto index = static_cast<std::size_t>(std::max(0, row - 1));
        return row >= 0 && index < options.size() ? &options[index] : nullptr;
    }

    [[nodiscard]] int
    preferredToolRow(std::span<const core::SheetProfileToolSuggestion> options,
                     const std::optional<core::PreferredDieGroove> &choice) const {
        if (!choice)
            return 0;
        const auto die = std::ranges::find(catalog, choice->dieId, &core::ToolPreset::id);
        if (die == catalog.end())
            return 0;
        const auto groove = core::preferredDieGrooveIndex(*die, *choice);
        if (!groove)
            return 0;
        const auto option = std::ranges::find_if(options, [&](const auto &candidate) {
            return candidate.dieId == die->id && candidate.grooveIndex == *groove;
        });
        return option == options.end() ? 0 : static_cast<int>(option - options.begin()) + 1;
    }

    [[nodiscard]] static core::PreferredDieGroove
    dieKey(const core::SheetProfileToolSuggestion &option) {
        return {option.dieId, option.openingMm};
    }

    void updateDieChoices() {
        const auto label = [](const auto &tool) {
            return QStringLiteral("V %1 мм · %2")
                .arg(measurementText(tool.openingMm), QString::fromStdString(tool.dieName));
        };
        const QSignalBlocker blocked(dieChoice);
        dieChoice->clear();
        dieChoice->addItem(toolOptions.empty()
                               ? QStringLiteral("Авто")
                               : QStringLiteral("Авто · %1").arg(label(toolOptions.front())));
        const auto selected = preferredToolRow(toolOptions, manualChoice);
        for (const auto &tool : toolOptions) {
            dieChoice->addItem(label(tool), QString::fromStdString(tool.dieId));
            const auto row = dieChoice->count() - 1;
            dieChoice->setItemData(row, static_cast<qulonglong>(tool.grooveIndex),
                                   Qt::UserRole + 1);
        }
        if (manualChoice && selected == 0 && !catalog.empty()) {
            manualChoice.reset();
            revertedToAuto = true;
        }
        dieChoice->setCurrentIndex(selected);
        stock->setRowVisible(dieChoice, !catalog.empty() && profile.thicknessMm >= minimumLength);
        dieChoice->setEnabled(!toolOptions.empty());
    }

    void updateToolHint() {
        const auto *selected = activeToolOption();
        const auto estimatedRadius = selected ? selected->estimatedRadiusMm : std::nullopt;
        const bool radiusMatches =
            estimatedRadius && commonRadius() == normalizedRadius(*estimatedRadius);
        const bool usingEstimate = profile.radiusPolicy->followsDie && radiusMatches;
        QString label;
        if (revertedToAuto && profile.thicknessMm >= minimumLength)
            label = QStringLiteral("Ручей недоступен. Включено авто.");
        if (estimatedRadius) {
            if (!label.isEmpty())
                label += QLatin1Char(' ');
            label += (usingEstimate ? QStringLiteral("Внутренний R ≈ %1 мм")
                                    : QStringLiteral("Оценка R ≈ %1 мм"))
                         .arg(measurementText(*estimatedRadius));
        } else if (label.isEmpty() && !catalog.empty() && profile.thicknessMm >= minimumLength) {
            label = selected ? QStringLiteral("Для этого материала используется заданный R.")
                             : QStringLiteral("В библиотеке нет подходящего ручья.");
        }
        suggestion->setText(label);
        suggestion->setVisible(!label.isEmpty());
        applyEstimatedRadius->setVisible(estimatedRadius.has_value());
        applyEstimatedRadius->setEnabled(estimatedRadius && !usingEstimate && !newFlange);
    }

    [[nodiscard]] static SuggestionInput suggestionInput(const core::SheetProfile &candidate,
                                                         core::SheetMaterial material) {
        std::optional<double> minimumAngle;
        for (const auto &bend : candidate.bends)
            minimumAngle = minimumAngle ? std::min(*minimumAngle, bend.angleDeg) : bend.angleDeg;
        return {candidate.thicknessMm, candidate.lengthMm, minimumAngle, material};
    }

    [[nodiscard]] std::vector<core::SheetProfileToolSuggestion>
    optionsFor(const SuggestionInput &inputs) const {
        return core::sheetProfileToolOptions(catalog, inputs.thickness, inputs.length, inputs.angle,
                                             inputs.material);
    }

    void refreshSuggestion() {
        const auto inputs = suggestionInput(profile, unfold.material);
        if (evaluatedSuggestion != inputs) {
            evaluatedSuggestion = inputs;
            toolOptions = optionsFor(inputs);
            if (!manualChoice && profile.radiusPolicy->followsDie && !profile.bends.empty()) {
                const auto matching = std::ranges::find_if(toolOptions, [this](const auto &option) {
                    return option.estimatedRadiusMm &&
                           normalizedRadius(*option.estimatedRadiusMm) == commonRadius();
                });
                if (matching != toolOptions.end())
                    std::rotate(toolOptions.begin(), matching, std::next(matching));
            }
            restoreDieSelection = true;
        }
        if (std::exchange(restoreDieSelection, false))
            updateDieChoices();
        updateToolHint();
    }

    void refresh(std::optional<core::SheetProfileGeometry> prepared = std::nullopt) {
        refreshSuggestion();
        const bool changed = evaluated != profile;
        if (changed) {
            evaluated = profile;
            if (profile.flangeMm.empty()) {
                geometry.reset();
                geometryError.clear();
            } else if (prepared) {
                geometry = std::move(prepared);
                geometryError.clear();
            } else {
                auto result = core::buildSheetProfile(profile);
                if (const auto *failure = std::get_if<core::SheetProfileError>(&result)) {
                    geometry.reset();
                    geometryError = validationMessage(*failure);
                } else {
                    geometry = std::get<core::SheetProfileGeometry>(std::move(result));
                    geometryError.clear();
                }
            }
        }
        if (changed || evaluatedAnchor != anchor || evaluatedOrientation != orientation) {
            evaluatedAnchor = anchor;
            evaluatedOrientation = orientation;
            canvas->showProfile(profile, geometry ? &*geometry : nullptr, anchor, orientation);
            const auto size = canvas->sectionSize();
            summary->setText(
                geometry ? QStringLiteral("Габарит сечения %1 × %2 мм · гибов %3")
                               .arg(measurementText(size.width()), measurementText(size.height()))
                               .arg(profile.bends.size())
                         : QString{});
        }
        add->setText(profile.flangeMm.empty() ? QStringLiteral("Добавить первую полку")
                                              : QStringLiteral("Добавить полку"));
        add->setEnabled(!hasDraft() && profile.thicknessMm >= minimumLength &&
                        profile.bends.size() < core::maximumSheetProfileBends);
        remove->setEnabled(!hasDraft() && !profile.flangeMm.empty());
        add->setVisible(!hasDraft());
        remove->setVisible(!hasDraft());
        cancelEdit->setVisible(hasDraft());
        applyEdit->setVisible(hasDraft());
        applyEdit->setEnabled(preparedDraft.has_value());
        applyEdit->setText(newFlange ? QStringLiteral("Добавить")
                                     : QStringLiteral("Применить правку"));
        thickness->setEnabled(!newFlange);
        length->setEnabled(!newFlange);
        radius->setEnabled(!newFlange);
        material->setEnabled(!newFlange);
        factor->setEnabled(!hasDraft());
        dieChoice->setEnabled(!newFlange && !toolOptions.empty());
        const bool autoRadius = profile.radiusPolicy->followsDie && !catalog.empty() &&
                                unfold.material == core::SheetMaterial::MildSteel;
        canvas->setReady(profile.thicknessMm >= minimumLength, commonRadius(),
                         autoRadius ? std::optional{evaluatedSuggestion->angle.value_or(180.)}
                                    : std::nullopt);
        canvas->setEnd(activeEnd);
        refreshSketchHint();
        refreshDraftFeedback();
        auto coefficient = factor->text().trimmed();
        coefficient.replace(QLocale().decimalPoint(), QStringLiteral("."));
        coefficient.replace(QLatin1Char(','), QLatin1Char('.'));
        bool parsed = false;
        const double value = coefficient.toDouble(&parsed);
        const bool validFactor =
            coefficient.isEmpty() || (parsed && std::isfinite(value) && value >= 0. && value <= 1.);
        if (validFactor)
            unfold.manualK = coefficient.isEmpty() ? std::nullopt : std::optional<double>{value};
        static const QRegularExpression badName(QStringLiteral(R"([<>:"/\\|?*])"));
        QString inputError = geometryError;
        if (inputError.isEmpty()) {
            if (name->text().trimmed().isEmpty() || name->text().contains(badName))
                inputError = QStringLiteral("Введите имя детали без символов \\ / : * ? \" < > |.");
            else if (!validFactor)
                inputError = QStringLiteral("Введите коэффициент K от 0 до 1.");
            else if (unfold.material == core::SheetMaterial::Unknown && !unfold.manualK)
                inputError = QStringLiteral("Выберите материал или задайте коэффициент K.");
            else if (!core::validUnfoldSettings(unfold))
                inputError = QStringLiteral("Проверьте материал и коэффициент K.");
        }
        create->setEnabled(!hasDraft() && inputError.isEmpty() && geometry.has_value());
        if (profile.flangeMm.empty() && profile.thicknessMm == 0. && validFactor)
            inputError.clear();
        if (hasDraft()) {
            inputError = draftError ? validationMessage(*draftError) : QString{};
            error->setText(inputError);
        } else {
            error->setText(buildError.isEmpty() ? inputError : buildError);
        }
        error->setVisible(!error->text().isEmpty());
    }

    void refreshDraftFeedback() {
        std::vector<SheetProfileElement> conflicts;
        if (draftError) {
            switch (draftError->code) {
            case core::SheetProfileErrorCode::ShortFlange:
                conflicts.push_back({SheetProfileElementKind::Flange, draftError->index});
                break;
            case core::SheetProfileErrorCode::InvalidBend:
                conflicts.push_back({SheetProfileElementKind::Bend, draftError->index});
                break;
            case core::SheetProfileErrorCode::Intersection:
                if (draftError->intersectingElements)
                    conflicts.assign(draftError->intersectingElements->begin(),
                                     draftError->intersectingElements->end());
                break;
            case core::SheetProfileErrorCode::InvalidInputs:
                break;
            }
        }
        // The extra flange appears at the start of a candidate drawn from the first end.
        if (newFlange && activeEnd == End::First && numericPreview && numericPreview->bend) {
            std::erase_if(conflicts, [](const auto &element) { return element.index == 0; });
            for (auto &element : conflicts)
                --element.index;
        }
        clearConflictMarks();
        for (const auto &element : conflicts) {
            if (auto *header = dimensions->verticalHeaderItem(static_cast<int>(element.index))) {
                header->setForeground(QColor(160, 62, 18));
                markedRows.push_back(header);
            }
        }
        canvas->showEdit(hasDraft(), numericPreview, std::move(conflicts), draftError.has_value());
        updateHistoryActions();
    }

    void clearConflictMarks() {
        for (auto *header : markedRows)
            header->setData(Qt::ForegroundRole, QVariant{});
        markedRows.clear();
    }

    std::vector<QTableWidgetItem *> markedRows;
    std::optional<QPointF> evaluatedAnchor;
    double evaluatedOrientation = 0.;
    QMetaObject::Connection focusConnection;
    std::optional<core::SheetProfile> evaluated;
    std::optional<core::SheetProfileGeometry> geometry;
    QString geometryError;
};

SheetProfileDialog::SheetProfileDialog(std::optional<core::SheetProfile> initial,
                                       core::UnfoldSettings initialUnfold, const QString &name,
                                       QWidget *parent, double orientationRadians,
                                       std::optional<core::PreferredDieGroove> preferredDieGroove)
    : QDialog(parent),
      d_(std::make_unique<Impl>(this, std::move(initial), std::move(initialUnfold), name,
                                orientationRadians, std::move(preferredDieGroove))) {
    qApp->installEventFilter(this);
}

SheetProfileDialog::~SheetProfileDialog() {
    qApp->removeEventFilter(this);
}

core::SheetProfile SheetProfileDialog::profile() const {
    return d_->profile;
}

core::UnfoldSettings SheetProfileDialog::unfoldSettings() const {
    return d_->unfold;
}

QString SheetProfileDialog::profileName() const {
    return d_->name->text().trimmed();
}

double SheetProfileDialog::orientationRadians() const {
    return d_->orientation;
}

std::optional<core::PreferredDieGroove> SheetProfileDialog::preferredDieGroove() const {
    return d_->manualChoice;
}

void SheetProfileDialog::setToolCatalog(core::ToolCatalog catalog) {
    d_->catalog = std::move(catalog);
    d_->evaluatedSuggestion.reset();
    d_->refresh();
}

void SheetProfileDialog::setBuildError(const QString &message) {
    d_->buildError = message;
    d_->refresh();
}

void SheetProfileDialog::accept() {
    if (!d_->hasDraft() && d_->create->isEnabled())
        QDialog::accept();
}

bool SheetProfileDialog::eventFilter(QObject *watched, QEvent *event) {
    if (d_->hasDraft() && event->type() == QEvent::KeyPress &&
        static_cast<QKeyEvent *>(event)->key() == Qt::Key_Escape && isVisible()) {
        const auto *widget = qobject_cast<QWidget *>(watched);
        if (widget && (widget == this || isAncestorOf(widget))) {
            d_->cancelPending();
            return true;
        }
    }
    if (watched == this && event->type() == QEvent::WindowDeactivate)
        d_->canvas->setSnap(false);
    if (isVisible() && (event->type() == QEvent::KeyPress || event->type() == QEvent::KeyRelease) &&
        static_cast<QKeyEvent *>(event)->key() == Qt::Key_Shift) {
        const auto *widget = qobject_cast<QWidget *>(watched);
        if (widget && (widget == this || isAncestorOf(widget)))
            d_->canvas->setSnap(event->type() == QEvent::KeyPress);
    }
    return QDialog::eventFilter(watched, event);
}

void SheetProfileDialog::keyPressEvent(QKeyEvent *event) {
    if (event->key() == Qt::Key_Escape && d_->canvas->finishDrawing()) {
        event->accept();
        return;
    }
    QDialog::keyPressEvent(event);
}
} // namespace bending::ui
