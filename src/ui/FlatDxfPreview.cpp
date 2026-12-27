#include "FlatDxfPreview.h"

#include <QFontMetricsF>
#include <QGraphicsPathItem>
#include <QGraphicsScene>
#include <QKeyEvent>
#include <QPainter>
#include <QScrollBar>
#include <QWheelEvent>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>

namespace bending::ui {
namespace {
QPointF scenePoint(const application::PointMm &point) {
    return {point.x, -point.y};
}

double dot(QPointF a, QPointF b) {
    return QPointF::dotProduct(a, b);
}

double angle(QPointF p) {
    return std::atan2(-p.y(), p.x()) * 180 / std::numbers::pi;
}

bool onSweep(double at, double start, double sweep) {
    const double direction = sweep > 0 ? 1 : -1;
    const double relative = std::fmod((at - start) * direction + 360, 360);
    return relative <= std::abs(sweep);
}

QPointF project(QPointF point, QLineF line) {
    const auto direction = line.p2() - line.p1();
    const double lengthSquared = dot(direction, direction);
    return lengthSquared > 0
               ? line.pointAt(std::clamp(dot(point - line.p1(), direction) / lengthSquared, 0., 1.))
               : line.p1();
}

QPen cosmeticPen(const QColor &color, double width) {
    QPen pen(color, width);
    pen.setCosmetic(true);
    return pen;
}

QRectF circleAt(QPointF centre, double radius) {
    return {centre.x() - radius, centre.y() - radius, 2 * radius, 2 * radius};
}

struct AxisColors {
    QColor x;
    QColor y;
};

AxisColors axisColors(const QColor &background) {
    const bool dark = background.lightness() < 128;
    return {QColor(dark ? "#f87171" : "#b91c1c"), QColor(dark ? "#4ade80" : "#047857")};
}

class AxesIndicator final : public QWidget {
  public:
    explicit AxesIndicator(QWidget *parent) : QWidget(parent) {
        setAttribute(Qt::WA_TransparentForMouseEvents);
        setAccessibleName(QStringLiteral("Ось X вправо, ось Y вверх"));
        setFixedSize(60, 60);
    }

  protected:
    void paintEvent(QPaintEvent *) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        auto background = palette().base().color();
        const auto colors = axisColors(background);
        background.setAlpha(232);
        painter.setPen(palette().midlight().color());
        painter.setBrush(background);
        painter.drawRoundedRect(QRectF(rect()).adjusted(.5, .5, -.5, -.5), 6, 6);

        auto labelFont = font();
        labelFont.setBold(true);
        labelFont.setPixelSize(12);
        painter.setFont(labelFont);
        const QPointF origin(16, 44);
        const auto drawAxis = [&](QPointF direction, const QColor &color, const QRectF &label,
                                  const QString &text) {
            const auto tip = origin + direction * 25;
            const QPointF wing(-direction.y() * 3.5, direction.x() * 3.5);
            painter.setPen(QPen(color, 1.8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            painter.drawLine(origin, tip);
            painter.drawPolyline(
                QPolygonF{tip - direction * 5 + wing, tip, tip - direction * 5 - wing});
            painter.drawText(label, Qt::AlignCenter, text);
        };
        drawAxis({1, 0}, colors.x, {43, 35, 14, 18}, QStringLiteral("X"));
        drawAxis({0, -1}, colors.y, {9, 2, 14, 16}, QStringLiteral("Y"));
    }
};
} // namespace

FlatDxfPreview::FlatDxfPreview(QWidget *parent) : QGraphicsView(parent) {
    setObjectName(QStringLiteral("flatDxfPreview"));
    setAccessibleName(QStringLiteral("Предпросмотр DXF"));
    setScene(new QGraphicsScene(this));
    setRenderHint(QPainter::Antialiasing);
    const auto base = palette().base().color();
    setBackgroundBrush(base.lightness() < 128 ? base : QColor("#edf0f2"));
    setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    setTransformationAnchor(NoAnchor);
    setResizeAnchor(AnchorViewCenter);
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    axesIndicator_ = new AxesIndicator(this);
    axesIndicator_->hide();
}

FlatDxfPreview::Curve FlatDxfPreview::curve(const application::FlatCutVertex &start,
                                            const application::PointMm &end) {
    Curve result{QLineF(scenePoint(start.point), scenePoint(end)), {}, 0, 0};
    if (start.bulge != 0) {
        const auto arc = cutArc(start.point, end, start.bulge);
        const auto centre = scenePoint(arc.centre);
        result.circle = circleAt(centre, arc.radius);
        result.start = angle(result.chord.p1() - centre);
        result.sweep = arc.sweep * 180 / std::numbers::pi;
    }
    return result;
}

const application::FlatPatternInfo &FlatDxfPreview::patternInfo() const {
    return nominalPattern_ ? *nominalPattern_ : pattern_->info();
}

void FlatDxfPreview::setPattern(application::FlatPatternPtr pattern, bool nominalCircleHoles) {
    const bool samePattern = pattern_ == pattern;
    if (samePattern && nominalCircleHoles_ == nominalCircleHoles)
        return;
    pattern_ = std::move(pattern);
    nominalCircleHoles_ = nominalCircleHoles;
    nominalPattern_ = pattern_ && nominalCircleHoles_ ? flatDxfNominalHolePattern(pattern_->info())
                                                      : std::nullopt;
    scene()->clear();
    cut_ = bends_ = nullptr;
    outline_.clear();
    circles_.clear();
    fullBendLines_.clear();
    shortBendLines_.clear();
    bendLines_.clear();
    markLayout_.reset();
    notchDiameterMm_.reset();
    notchLayout_ = {};
    notchFit_.reset();
    bendMarkCount_ = 0;
    drawingBounds_ = {};
    axesIndicator_->hide();
    clearMeasurement();
    if (!pattern_ || !patternInfo().cutProfile)
        return;

    baseFrame_ = flatDxfFrame(patternInfo());
    cut_ = scene()->addPath(QPainterPath{}, cosmeticPen(palette().text().color(), 1.4));
    updateCutGeometry(nullptr);
    bends_ = scene()->addPath(QPainterPath{});
    fullBendLines_ = dxfBendLines(patternInfo());
    updateBendLines();
    if (!samePattern)
        fitDrawing();
}

void FlatDxfPreview::setOrientation(int clockwiseQuarterTurns, bool mirrorX, bool mirrorY) {
    const bool rotated = clockwiseQuarterTurns_ != clockwiseQuarterTurns;
    if (!rotated && mirrorX_ == mirrorX && mirrorY_ == mirrorY)
        return;
    const auto previousFrame = frame_;
    const auto previousView =
        cut_ && !fitted_ ? mapToScene(viewport()->rect()).boundingRect() : QRectF{};
    clockwiseQuarterTurns_ = clockwiseQuarterTurns;
    mirrorX_ = mirrorX;
    mirrorY_ = mirrorY;
    if (!cut_)
        return;
    updateCutGeometry(notchLayout_.exterior ? &*notchLayout_.exterior : nullptr);
    updateBendLines();
    if (rotated && fitted_) {
        fitDrawing();
    } else if (!previousView.isEmpty() && !drawingBounds_.isEmpty()) {
        const auto previousCentre = previousView.center();
        const auto anchor = previousFrame.unmap({previousCentre.x(), -previousCentre.y(), 0});
        auto centre = scenePoint(frame_.map(anchor));
        if (!previousView.translated(centre - previousCentre).intersects(drawingBounds_))
            centre = {std::clamp(centre.x(), drawingBounds_.left(), drawingBounds_.right()),
                      std::clamp(centre.y(), drawingBounds_.top(), drawingBounds_.bottom())};
        centerOn(centre);
    }
    clearMeasurement();
}

const DxfBendNotchLayout *FlatDxfPreview::setBendNotches(std::optional<double> diameterMm) {
    if (!cut_)
        return nullptr;
    if (notchDiameterMm_ != diameterMm) {
        const bool hadNotches = notchLayout_.exterior.has_value();
        notchDiameterMm_ = diameterMm;
        notchLayout_ =
            diameterMm ? prepareDxfBendNotches(patternInfo(), *diameterMm) : DxfBendNotchLayout{};
        const auto *exterior = notchLayout_.exterior ? &*notchLayout_.exterior : nullptr;
        if (exterior || hadNotches) {
            updateCutGeometry(exterior);
            if (clockwiseQuarterTurns_ != 0 || mirrorX_ || mirrorY_)
                updateBendLines();
            clearMeasurement();
        }
    }
    return diameterMm ? &notchLayout_ : nullptr;
}

bool FlatDxfPreview::canFitBendNotches(double diameterMm) {
    if (!pattern_)
        return false;
    if (notchDiameterMm_ == diameterMm)
        return notchLayout_.exterior.has_value();
    if (!notchFit_ || notchFit_->first != diameterMm) {
        const auto fits = prepareDxfBendNotches(patternInfo(), diameterMm).exterior.has_value();
        notchFit_ = std::pair{diameterMm, fits};
    }
    return notchFit_->second;
}

void FlatDxfPreview::updateCutGeometry(const application::FlatCutLoop *exterior) {
    outline_.clear();
    circles_.clear();
    QPainterPath cutPath;
    std::optional<QRectF> bounds;
    const auto include = [&](QPointF p) {
        if (!bounds)
            bounds = QRectF(p, p);
        else
            bounds->setCoords(std::min(bounds->left(), p.x()), std::min(bounds->top(), p.y()),
                              std::max(bounds->right(), p.x()), std::max(bounds->bottom(), p.y()));
    };
    const auto &loops = patternInfo().cutProfile->loops;
    frame_ = baseFrame_;
    if (!loops.empty())
        frame_ = orientedDxfFrame(baseFrame_, exterior ? *exterior : loops.front(),
                                  clockwiseQuarterTurns_, mirrorX_, mirrorY_)
                     .value_or(baseFrame_);
    for (std::size_t loopIndex = 0; loopIndex < loops.size(); ++loopIndex) {
        const auto &loop = loopIndex == 0 && exterior ? *exterior : loops[loopIndex];
        if (loop.radiusMm > 0) {
            const auto circle = circleAt(scenePoint(frame_.map(loop.centre)), loop.radiusMm);
            circles_.push_back(circle);
            cutPath.addEllipse(circle);
            include(circle.topLeft());
            include(circle.bottomRight());
            continue;
        }
        if (loop.vertices.empty())
            continue;
        cutPath.moveTo(scenePoint(frame_.map(loop.vertices.front().point)));
        for (std::size_t i = 0; i < loop.vertices.size(); ++i) {
            const auto &vertex = loop.vertices[i];
            const auto &next = loop.vertices[(i + 1) % loop.vertices.size()].point;
            const auto edge = curve(frame_.mapVertex(vertex), frame_.map(next));
            include(edge.chord.p1());
            if (edge.sweep != 0) {
                cutPath.arcTo(edge.circle, edge.start, edge.sweep);
                const auto centre = edge.circle.center();
                for (const QPointF extremum : {QPointF(edge.circle.right(), centre.y()),
                                               QPointF(centre.x(), edge.circle.top()),
                                               QPointF(edge.circle.left(), centre.y()),
                                               QPointF(centre.x(), edge.circle.bottom())})
                    if (onSweep(angle(extremum - centre), edge.start, edge.sweep))
                        include(extremum);
            } else
                cutPath.lineTo(edge.chord.p2());
            outline_.push_back(edge);
        }
        cutPath.closeSubpath();
    }
    cut_->setPath(cutPath);
    drawingBounds_ = bounds.value_or(QRectF{});
    axesIndicator_->setVisible(!drawingBounds_.isEmpty());
}

const DxfBendMarkLayout &FlatDxfPreview::bendMarkLayout() {
    if (!markLayout_)
        markLayout_ = pattern_ ? prepareDxfBendMarks(patternInfo()) : DxfBendMarkLayout{};
    return *markLayout_;
}

void FlatDxfPreview::updateBendLines() {
    const auto &segments = bendMarkCount_ ? shortBendLines_ : fullBendLines_;
    QPainterPath path;
    bendLines_.clear();
    bendLines_.reserve(segments.size());
    for (const auto &segment : segments) {
        const QLineF line(scenePoint(frame_.map({segment.x1(), segment.y1(), 0})),
                          scenePoint(frame_.map({segment.x2(), segment.y2(), 0})));
        bendLines_.push_back(line);
        path.moveTo(line.p1());
        path.lineTo(line.p2());
    }
    bends_->setPath(path);
}

void FlatDxfPreview::setBends(bool visible, const QColor &color, int markCount) {
    if (!bends_)
        return;
    const bool changed = visible && bendMarkCount_ != markCount;
    if (changed) {
        bendMarkCount_ = markCount;
        if (markCount)
            shortBendLines_ = bendMarkLayout().lines(markCount);
        else
            shortBendLines_.clear();
        updateBendLines();
    }
    if (changed || bends_->isVisible() != visible) {
        bends_->setVisible(visible);
        clearMeasurement();
    }
    bends_->setPen(cosmeticPen(color, 1.4));
}

void FlatDxfPreview::setMeasuring(bool enabled) {
    measuring_ = enabled;
    viewport()->setCursor(enabled ? Qt::CrossCursor : Qt::ArrowCursor);
    clearMeasurement();
    if (enabled)
        setFocus();
}

void FlatDxfPreview::fitDrawing() {
    if (drawingBounds_.isEmpty())
        return;
    auto bounds = drawingBounds_;
    if (bends_ && bends_->isVisible())
        for (const auto &line : bendLines_)
            for (const auto &point : {line.p1(), line.p2()})
                bounds.setCoords(
                    std::min(bounds.left(), point.x()), std::min(bounds.top(), point.y()),
                    std::max(bounds.right(), point.x()), std::max(bounds.bottom(), point.y()));
    const double margin = std::max(bounds.width(), bounds.height()) * 2;
    setSceneRect(bounds.adjusted(-margin, -margin, margin, margin));
    resetTransform();
    const auto canvas = viewport()->rect().adjusted(32, 32, -32, -32);
    if (canvas.isEmpty())
        return;
    fitScale_ = std::min(canvas.width() / bounds.width(), canvas.height() / bounds.height());
    scale(fitScale_, fitScale_);
    centerOn(bounds.center());
    fitted_ = true;
    quickDimensions_ = {};
}

std::optional<FlatDxfPreview::Pick> FlatDxfPreview::pickAt(const QPoint &position,
                                                           Qt::KeyboardModifiers modifiers) const {
    const bool pointOnly = modifiers.testFlag(Qt::ShiftModifier);
    // Some window managers reserve Alt+click for moving windows.
    const bool allowFreePoint =
        modifiers.testFlag(Qt::AltModifier) || modifiers.testFlag(Qt::ControlModifier);
    const auto point = mapToScene(position);
    const double threshold = 9 / transform().m11();
    const bool measuringBetweenPoints = first_ || pointOnly;
    double snapDistance = threshold, entityDistance = threshold;
    Pick snap{PickKind::FreePoint, point, {}, {}, 0};
    Pick entity = snap;
    const auto considerPoint = [&](QPointF candidate, PickKind kind) {
        const double distance = QLineF(candidate, point).length();
        if (distance < snapDistance) {
            snapDistance = distance;
            snap = {kind, candidate, {}, {}, 0};
        }
    };
    const auto considerEntity = [&](Pick candidate) {
        const double distance = QLineF(candidate.point, point).length();
        if (distance < entityDistance) {
            entityDistance = distance;
            entity = candidate;
        }
    };
    const auto considerLine = [&](QLineF line) {
        considerPoint(line.p1(), PickKind::EndPoint);
        considerPoint(line.p2(), PickKind::EndPoint);
        considerEntity({pointOnly ? PickKind::ContourPoint : PickKind::Edge,
                        project(point, line),
                        line,
                        {},
                        0});
    };
    const auto considerQuadrants = [&](QPointF centre, double radius, double start, double sweep) {
        constexpr std::array<QPointF, 4> directions{{{1, 0}, {0, -1}, {-1, 0}, {0, 1}}};
        constexpr std::array<double, 4> angles{0, 90, 180, -90};
        for (std::size_t i = 0; i < directions.size(); ++i) {
            const auto quadrant = centre + directions[i] * radius;
            if (QLineF(quadrant, point).length() <= threshold * (2. / 3) &&
                onSweep(angles[i], start, sweep))
                considerPoint(quadrant, PickKind::Quadrant);
        }
    };
    for (const auto &edge : outline_) {
        if (edge.sweep == 0) {
            const auto box = QRectF(edge.chord.p1(), edge.chord.p2()).normalized();
            if (box.adjusted(-threshold, -threshold, threshold, threshold).contains(point))
                considerLine(edge.chord);
            continue;
        }
        if (!edge.circle.adjusted(-threshold, -threshold, threshold, threshold).contains(point))
            continue;
        considerPoint(edge.chord.p1(), PickKind::EndPoint);
        considerPoint(edge.chord.p2(), PickKind::EndPoint);
        const auto centre = edge.circle.center();
        const double radius = edge.circle.width() / 2;
        const double distance = QLineF(centre, point).length();
        considerPoint(centre, PickKind::Centre);
        if (measuringBetweenPoints)
            considerQuadrants(centre, radius, edge.start, edge.sweep);
        if (distance > 0 && onSweep(angle(point - centre), edge.start, edge.sweep)) {
            const auto projected = centre + (point - centre) * (radius / distance);
            if (measuringBetweenPoints)
                considerEntity({PickKind::ContourPoint, projected, {}, {}, 0});
            else
                considerEntity({PickKind::Arc, projected, {}, centre, radius, edge});
        }
    }
    for (const auto &circle : circles_) {
        const auto centre = circle.center();
        const double radius = circle.width() / 2;
        const double distance = QLineF(centre, point).length();
        considerPoint(centre, PickKind::Centre);
        if (measuringBetweenPoints && std::abs(distance - radius) < threshold)
            considerQuadrants(centre, radius, 0, 360);
        if (distance > 0)
            considerEntity({measuringBetweenPoints ? PickKind::ContourPoint : PickKind::Circle,
                            centre + (point - centre) * (radius / distance),
                            {},
                            centre,
                            radius});
    }
    if (bends_ && bends_->isVisible())
        for (const auto &line : bendLines_)
            considerLine(line);

    // Prefer the actual arc or circle when its rim is closer than a point snap.
    if (snap.kind != PickKind::Quadrant && entity.radius > 0 && entityDistance < snapDistance)
        return entity;
    if (snap.kind != PickKind::FreePoint)
        return snap;
    if (entity.kind != PickKind::FreePoint || allowFreePoint)
        return entity;
    return std::nullopt;
}

std::array<std::optional<FlatDxfPreview::Dimension>, 2>
FlatDxfPreview::quickDimensionsAt(QPointF point) const {
    std::array<std::optional<Dimension>, 2> result;
    double radialDistance = 6 / transform().m11();
    if (!drawingBounds_.adjusted(-radialDistance, -radialDistance, radialDistance, radialDistance)
             .contains(point))
        return result;

    constexpr double infinity = std::numeric_limits<double>::infinity();
    constexpr double tolerance = 1e-8;
    const std::array origin{point.x(), point.y()};
    std::array low{-infinity, -infinity}, high{infinity, infinity};
    const auto hit = [&](std::size_t axis, double value) {
        const double offset = value - origin[axis];
        if (offset < -tolerance)
            low[axis] = std::max(low[axis], value);
        else if (offset > tolerance)
            high[axis] = std::min(high[axis], value);
    };
    std::optional<Dimension> radial;
    const auto roundContour = [&](const Curve &edge, bool circle) {
        const auto centre = edge.circle.center();
        const double radius = edge.circle.width() / 2;
        const auto delta = point - centre;
        const double distance = std::hypot(delta.x(), delta.y());
        const double rimDistance = std::abs(distance - radius);
        if (rimDistance < std::min(radialDistance, radius / 2) &&
            (circle || onSweep(angle(delta), edge.start, edge.sweep))) {
            const auto ray = delta * (radius / distance);
            radialDistance = rimDistance;
            radial = Dimension{.line = QLineF(circle ? centre - ray : centre, centre + ray),
                               .prefix = circle ? QStringLiteral("Ø") : QStringLiteral("R"),
                               .arc = edge,
                               .valueMm = circle ? 2 * radius : radius};
        }
        const std::array center{centre.x(), centre.y()};
        for (std::size_t axis = 0; axis < 2; ++axis) {
            const double across = std::abs(origin[1 - axis] - center[1 - axis]);
            if (across >= radius)
                continue; // A tangency does not bound a span across the contour.
            const double halfSpan = std::sqrt((radius - across) * (radius + across));
            for (double along : {-halfSpan, halfSpan}) {
                const auto candidate =
                    axis == 0 ? QPointF(along, delta.y()) : QPointF(delta.x(), along);
                if (circle || onSweep(angle(candidate), edge.start, edge.sweep))
                    hit(axis, center[axis] + along);
            }
        }
    };
    const auto intersectLine = [&](const QLineF &line) {
        const std::array start{line.x1(), line.y1()};
        const std::array end{line.x2(), line.y2()};
        for (std::size_t axis = 0; axis < 2; ++axis) {
            const double across = end[1 - axis] - start[1 - axis];
            if (std::abs(across) <= tolerance)
                continue;
            const double t = (origin[1 - axis] - start[1 - axis]) / across;
            if (t >= 0 && t <= 1)
                hit(axis, std::lerp(start[axis], end[axis], t));
        }
    };
    for (const auto &edge : outline_) {
        if (edge.sweep != 0)
            roundContour(edge, false);
        else
            intersectLine(edge.chord);
    }
    for (const auto &circle : circles_)
        roundContour(Curve{{}, circle, 0, 360}, true);
    if (radial) {
        result[0] = std::move(radial);
        return result;
    }
    if (bends_ && bends_->isVisible())
        for (const auto &line : bendLines_)
            intersectLine(line);
    if (std::isfinite(low[0]) && std::isfinite(high[0]))
        result[0] = Dimension{QLineF(low[0], point.y(), high[0], point.y()), QStringLiteral("X ")};
    if (std::isfinite(low[1]) && std::isfinite(high[1]))
        result[1] = Dimension{QLineF(point.x(), low[1], point.x(), high[1]), QStringLiteral("Y ")};
    return result;
}

void FlatDxfPreview::updateHover(const QPoint &position, Qt::KeyboardModifiers modifiers) {
    if (first_ || dimension_ ||
        modifiers.testAnyFlags(Qt::ShiftModifier | Qt::AltModifier | Qt::ControlModifier)) {
        quickDimensions_ = {};
        hover_ = pickAt(position, modifiers);
    } else {
        hover_.reset();
        quickDimensions_ = quickDimensionsAt(mapToScene(position));
    }
}

FlatDxfPreview::Dimension FlatDxfPreview::between(const Pick &a, const Pick &b) const {
    const bool edgeA = a.kind == PickKind::Edge, edgeB = b.kind == PickKind::Edge;
    if (edgeA != edgeB) {
        const auto &point = edgeA ? b : a;
        const auto &edge = edgeA ? a : b;
        const QLineF line(point.point, project(point.point, edge.edge));
        const auto prefix = point.kind == PickKind::FreePoint ? QStringLiteral("До линии ≈ ")
                                                              : QStringLiteral("До линии ");
        return {line, prefix, false, {}, {point.kind, PickKind::ContourPoint}};
    }
    if (edgeA && edgeB) {
        const auto directionA = a.edge.unitVector(), directionB = b.edge.unitVector();
        const auto u = directionA.p2() - directionA.p1();
        const auto v = directionB.p2() - directionB.p1();
        if (std::abs(u.x() * v.y() - u.y() * v.x()) < 1.e-9) {
            const double start = dot(b.edge.p1() - a.edge.p1(), u);
            const double end = dot(b.edge.p2() - a.edge.p1(), u);
            const double low = std::max(0., std::min(start, end));
            const double high = std::min(a.edge.length(), std::max(start, end));
            if (low <= high) {
                const auto point =
                    a.edge.p1() + u * std::clamp(dot(a.point - a.edge.p1(), u), low, high);
                const QLineF line(point, project(point, b.edge));
                return {line, QStringLiteral("Между линиями ")};
            }
        }
    }
    const QLineF line(a.point, b.point);
    const auto prefix = a.kind == PickKind::FreePoint || b.kind == PickKind::FreePoint
                            ? QStringLiteral("≈ ")
                            : QString{};
    return {line, prefix, true, {}, {a.kind, b.kind}};
}

void FlatDxfPreview::clearMeasurement() {
    first_.reset();
    hover_.reset();
    dimension_.reset();
    quickDimensions_ = {};
    emit measurementChanged(measuring_ ? QStringLiteral("Наведите для быстрого размера · "
                                                        "Щёлкните для точного замера")
                                       : QString{});
    viewport()->update();
}

void FlatDxfPreview::selectAt(const QPoint &position, Qt::KeyboardModifiers modifiers) {
    hover_ = pickAt(position, modifiers);
    if (!hover_) {
        viewport()->update();
        return;
    }
    quickDimensions_ = {};
    const auto &pick = *hover_;
    if (first_) {
        dimension_ = between(*first_, pick);
        first_.reset();
    } else if (pick.kind == PickKind::Circle) {
        const auto radial = pick.point - pick.centre;
        dimension_ = Dimension{.line = QLineF(pick.centre - radial, pick.centre + radial),
                               .prefix = QStringLiteral("Ø"),
                               .valueMm = 2 * pick.radius};
    } else if (pick.kind == PickKind::Arc) {
        dimension_ = Dimension{.line = QLineF(pick.centre, pick.point),
                               .prefix = QStringLiteral("R"),
                               .arc = pick.arc,
                               .valueMm = pick.radius};
    } else {
        dimension_.reset();
        first_ = pick;
    }
    if (!dimension_)
        emit measurementChanged(QStringLiteral("Выберите вторую точку или линию"));
    else
        publishMeasurement();
    viewport()->update();
}
std::array<QString, 3> FlatDxfPreview::dimensionText(const Dimension &dimension) const {
    const auto mm = [this](double value) {
        return QString::fromStdString(application::formatMeasurement(value, dimensionDecimals_)) +
               QStringLiteral(" мм");
    };
    std::array<QString, 3> parts{dimension.prefix +
                                 mm(dimension.valueMm.value_or(dimension.line.length()))};
    if (dimension.showComponents) {
        parts[1] = QStringLiteral("ΔX ") + mm(std::abs(dimension.line.dx()));
        parts[2] = QStringLiteral("ΔY ") + mm(std::abs(dimension.line.dy()));
    }
    return parts;
}
void FlatDxfPreview::publishMeasurement() {
    const auto parts = dimensionText(*dimension_);
    if (!dimension_->showComponents) {
        emit measurementChanged(parts[0]);
        return;
    }
    const auto colors = axisColors(palette().base().color());
    emit measurementChanged(
        QStringLiteral("<nobr>%1 · <span style=\"color:%2\">%3</span> · "
                       "<span style=\"color:%4\">%5</span></nobr>")
            .arg(parts[0], colors.x.name(), parts[1], colors.y.name(), parts[2]));
}
void FlatDxfPreview::setDimensionDecimals(int decimals) {
    if (dimensionDecimals_ == decimals)
        return;
    dimensionDecimals_ = decimals;
    if (dimension_)
        publishMeasurement();
    viewport()->update();
}
void FlatDxfPreview::drawDimensionLabel(QPainter &painter, const Dimension &dimension,
                                        QPointF anchor, const QRectF &arcBounds) const {
    painter.setFont(font());
    const QFontMetricsF metrics(painter.font(), painter.device());
    const auto ink = painter.pen().color();
    const auto colors = axisColors(palette().base().color());
    const auto separator = QStringLiteral(" · ");
    const auto labels = dimensionText(dimension);
    const std::array parts{labels[0], separator, labels[1], separator, labels[2]};
    const std::array<QColor, 5> inks{ink, ink, colors.x, ink, colors.y};
    const std::size_t count = dimension.showComponents ? parts.size() : 1;
    std::array<qreal, parts.size()> widths{};
    qreal width = 14;
    for (std::size_t i = 0; i < count; ++i) {
        widths[i] = metrics.horizontalAdvance(parts[i]);
        width += widths[i];
    }
    QRectF label(0, 0, width, metrics.height() + 8);
    label.moveCenter(anchor);
    if (dimension.arc) {
        constexpr qreal gap = 8;
        if (arcBounds.right() + gap + width <= viewport()->width() - 4)
            label.moveLeft(arcBounds.right() + gap);
        else if (arcBounds.left() - gap - width >= 4)
            label.moveRight(arcBounds.left() - gap);
    }
    label.moveLeft(std::clamp(label.left(), 4., std::max(4., viewport()->width() - width - 4)));
    label.moveTop(
        std::clamp(label.top(), 4., std::max(4., viewport()->height() - label.height() - 4)));
    painter.setBrush(palette().base());
    painter.drawRoundedRect(label, 4, 4);

    QPointF baseline = label.topLeft() + QPointF(7, 4 + metrics.ascent());
    for (std::size_t i = 0; i < count; ++i) {
        painter.setPen(inks[i]);
        painter.drawText(baseline, parts[i]);
        baseline.rx() += widths[i];
    }
}

void FlatDxfPreview::drawQuickDimensions(QPainter &painter) const {
    const auto background = palette().base().color();
    const auto colors = axisColors(background);
    const QColor radialColor(background.lightness() < 128 ? "#e8aa72" : "#9a531e");
    const auto labelOffset = QFontMetricsF(font()).height() / 2 + 10;
    std::optional<double> sharedLabelY;
    if (quickDimensions_[0] && quickDimensions_[1] && viewport()->height() >= 4 * labelOffset)
        sharedLabelY = std::clamp(viewportTransform().map(quickDimensions_[0]->line.p1()).y(),
                                  2 * labelOffset, viewport()->height() - 2 * labelOffset);
    for (std::size_t axis = 0; axis < quickDimensions_.size(); ++axis) {
        if (!quickDimensions_[axis])
            continue;
        const auto &dimension = *quickDimensions_[axis];
        const auto &color = dimension.arc ? radialColor : (axis == 0 ? colors.x : colors.y);
        const QPointF a = viewportTransform().map(dimension.line.p1());
        const QPointF b = viewportTransform().map(dimension.line.p2());
        painter.setPen(QPen(color, 1.3, Qt::DashLine));
        painter.setBrush(Qt::NoBrush);
        painter.drawLine(a, b);
        painter.setPen(QPen(color, 1.3));
        QRectF arcBounds;
        if (const auto &arc = dimension.arc) {
            const auto circle = viewportTransform().mapRect(arc->circle);
            QPainterPath highlight;
            highlight.arcMoveTo(circle, arc->start);
            highlight.arcTo(circle, arc->start, arc->sweep);
            painter.drawPath(highlight);
            arcBounds = highlight.boundingRect();
        }
        painter.setBrush(color);
        painter.drawEllipse(a, 2, 2);
        painter.drawEllipse(b, 2, 2);
        auto anchor = (a + b) / 2;
        anchor.setY(sharedLabelY.value_or(anchor.y()) + (axis == 0 ? -labelOffset : labelOffset));
        drawDimensionLabel(painter, dimension, anchor, arcBounds);
    }
}

void FlatDxfPreview::drawForeground(QPainter *painter, const QRectF &) {
    if (!measuring_)
        return;
    painter->save();
    painter->resetTransform();
    if (quickDimensions_[0] || quickDimensions_[1]) {
        drawQuickDimensions(*painter);
        painter->restore();
        return;
    }
    const QColor color(0, 116, 169);
    painter->setPen(QPen(color, 1.6));
    painter->setBrush(Qt::NoBrush);
    const auto mark = [&](QPointF point, PickKind kind) {
        const auto p = mapFromScene(point);
        if (kind == PickKind::Centre) {
            painter->drawLine(p + QPoint(-6, 0), p + QPoint(6, 0));
            painter->drawLine(p + QPoint(0, -6), p + QPoint(0, 6));
        } else if (kind == PickKind::Quadrant) {
            painter->save();
            const bool dark = palette().base().color().lightness() < 128;
            painter->setPen(QPen(QColor(dark ? "#fb923c" : "#b45309"), 1.6));
            painter->setBrush(palette().base());
            painter->drawPolygon(QPolygonF{p + QPoint(0, -5), p + QPoint(5, 0), p + QPoint(0, 5),
                                           p + QPoint(-5, 0)});
            painter->restore();
        } else {
            painter->save();
            if (kind == PickKind::EndPoint)
                painter->setBrush(color);
            painter->drawEllipse(p, 4, 4);
            painter->restore();
        }
    };
    if (hover_) {
        if (hover_->kind == PickKind::Edge)
            painter->drawLine(mapFromScene(hover_->edge.p1()), mapFromScene(hover_->edge.p2()));
        else if (hover_->kind == PickKind::Circle) {
            const double radius = hover_->radius * transform().m11();
            painter->drawEllipse(QPointF(mapFromScene(hover_->centre)), radius, radius);
        }
        mark(hover_->point, hover_->kind);
        if (hover_->kind == PickKind::Arc && (!dimension_ || !dimension_->arc))
            mark(hover_->centre, PickKind::Centre);
    }
    if (first_) {
        mark(first_->point, first_->kind);
        if (first_->kind == PickKind::Edge)
            painter->drawLine(mapFromScene(first_->edge.p1()), mapFromScene(first_->edge.p2()));
    }
    if (dimension_) {
        const auto a = mapFromScene(dimension_->line.p1()), b = mapFromScene(dimension_->line.p2());
        painter->drawLine(a, b);
        QRectF arcBounds;
        if (const auto &arc = dimension_->arc) {
            const auto circle = viewportTransform().mapRect(arc->circle);
            QPainterPath highlight;
            highlight.arcMoveTo(circle, arc->start);
            highlight.arcTo(circle, arc->start, arc->sweep);
            painter->drawPath(highlight);
            arcBounds = highlight.boundingRect() | QRectF(a, b).normalized();
            mark(dimension_->line.p1(), PickKind::Centre);
        } else {
            mark(dimension_->line.p1(), dimension_->pointKinds[0]);
        }
        mark(dimension_->line.p2(), dimension_->pointKinds[1]);
        const auto midpoint = (QPointF(a) + QPointF(b)) / 2;
        const auto anchor = dimension_->arc ? midpoint : midpoint - QPointF(0, 18);
        drawDimensionLabel(*painter, *dimension_, anchor, arcBounds);
    }
    painter->restore();
}

void FlatDxfPreview::keyPressEvent(QKeyEvent *event) {
    if (event->key() == Qt::Key_Escape && measuring_) {
        clearMeasurement();
        event->accept();
        return;
    }
    QGraphicsView::keyPressEvent(event);
}

void FlatDxfPreview::leaveEvent(QEvent *event) {
    hover_.reset();
    quickDimensions_ = {};
    viewport()->update();
    QGraphicsView::leaveEvent(event);
}

void FlatDxfPreview::mousePressEvent(QMouseEvent *event) {
    if (event->button() == Qt::MiddleButton) {
        panPosition_ = event->position().toPoint();
        quickDimensions_ = {};
        hover_.reset();
        viewport()->update();
        viewport()->setCursor(Qt::ClosedHandCursor);
        event->accept();
    } else if (event->button() == Qt::LeftButton && measuring_ && !drawingBounds_.isEmpty()) {
        selectAt(event->position().toPoint(), event->modifiers());
        event->accept();
    } else
        QGraphicsView::mousePressEvent(event);
}

void FlatDxfPreview::mouseMoveEvent(QMouseEvent *event) {
    if (panPosition_) {
        const auto delta = event->position().toPoint() - *panPosition_;
        horizontalScrollBar()->setValue(horizontalScrollBar()->value() - delta.x());
        verticalScrollBar()->setValue(verticalScrollBar()->value() - delta.y());
        panPosition_ = event->position().toPoint();
        fitted_ = false;
        hover_.reset();
    } else if (measuring_ && !drawingBounds_.isEmpty()) {
        updateHover(event->position().toPoint(), event->modifiers());
    } else {
        QGraphicsView::mouseMoveEvent(event);
        return;
    }
    viewport()->update();
    event->accept();
}

void FlatDxfPreview::mouseReleaseEvent(QMouseEvent *event) {
    if (event->button() == Qt::MiddleButton && panPosition_) {
        panPosition_.reset();
        viewport()->setCursor(measuring_ ? Qt::CrossCursor : Qt::ArrowCursor);
        event->accept();
    } else
        QGraphicsView::mouseReleaseEvent(event);
}

void FlatDxfPreview::resizeEvent(QResizeEvent *event) {
    QGraphicsView::resizeEvent(event);
    if (axesIndicator_) {
        const auto area = viewport()->geometry();
        axesIndicator_->move(area.left() + 10,
                             area.top() +
                                 std::max(0, area.height() - axesIndicator_->height() - 10));
    }
    if (fitted_)
        fitDrawing();
}

void FlatDxfPreview::wheelEvent(QWheelEvent *event) {
    if (drawingBounds_.isEmpty() || event->angleDelta().y() == 0)
        return;
    const auto cursor = event->position().toPoint();
    const auto anchor = mapToScene(cursor);
    const double old = transform().m11();
    const double next = std::clamp(old * std::pow(1.2, event->angleDelta().y() / 120.),
                                   fitScale_ * .5, fitScale_ * 100);
    scale(next / old, next / old);
    centerOn(mapToScene(viewport()->rect().center()) + anchor - mapToScene(cursor));
    fitted_ = false;
    if (measuring_ && !panPosition_)
        updateHover(cursor, event->modifiers());
    viewport()->update();
    event->accept();
}
} // namespace bending::ui
