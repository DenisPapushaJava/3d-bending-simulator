#pragma once

#include "FlatDxfExport.h"
#include "FlatDxfGeometry.h"
#include "bending/application/MeasurementDisplay.h"
#include <QGraphicsView>
#include <array>
#include <optional>
#include <utility>
#include <vector>

class QGraphicsPathItem;

namespace bending::ui {
class FlatDxfPreview final : public QGraphicsView {
    Q_OBJECT
  public:
    explicit FlatDxfPreview(QWidget *parent = nullptr);
    void setPattern(application::FlatPatternPtr pattern, bool nominalCircleHoles = false);
    void setOrientation(int clockwiseQuarterTurns, bool mirrorX, bool mirrorY);
    bool usesNominalCircleHoles() const noexcept {
        return nominalPattern_.has_value();
    }
    const DxfBendMarkLayout &bendMarkLayout();
    const DxfBendNotchLayout *setBendNotches(std::optional<double> diameterMm);
    bool canFitBendNotches(double diameterMm);
    void setBends(bool visible, const QColor &color, int markCount = 0);
    void setMeasuring(bool enabled);
    void setDimensionDecimals(int decimals);
    void fitDrawing();
    QSizeF drawingSize() const {
        return drawingBounds_.size();
    }

  signals:
    void measurementChanged(const QString &text);

  protected:
    void drawForeground(QPainter *, const QRectF &) override;
    void keyPressEvent(QKeyEvent *) override;
    void leaveEvent(QEvent *) override;
    void mouseMoveEvent(QMouseEvent *) override;
    void mousePressEvent(QMouseEvent *) override;
    void mouseReleaseEvent(QMouseEvent *) override;
    void resizeEvent(QResizeEvent *) override;
    void wheelEvent(QWheelEvent *) override;

  private:
    enum class PickKind { FreePoint, EndPoint, Centre, Quadrant, ContourPoint, Edge, Circle, Arc };
    struct Curve {
        QLineF chord;
        QRectF circle;
        double start = 0;
        double sweep = 0;
    };
    struct Pick {
        PickKind kind = PickKind::FreePoint;
        QPointF point;
        QLineF edge;
        QPointF centre;
        double radius = 0;
        std::optional<Curve> arc{};
    };
    struct Dimension {
        QLineF line;
        QString prefix;
        bool showComponents = false;
        std::optional<Curve> arc{};
        std::array<PickKind, 2> pointKinds{PickKind::ContourPoint, PickKind::ContourPoint};
        std::optional<double> valueMm = {};
    };

    static Curve curve(const application::FlatCutVertex &start, const application::PointMm &end);
    std::optional<Pick> pickAt(const QPoint &position, Qt::KeyboardModifiers modifiers) const;
    std::array<std::optional<Dimension>, 2> quickDimensionsAt(QPointF point) const;
    void updateHover(const QPoint &position, Qt::KeyboardModifiers modifiers);
    Dimension between(const Pick &first, const Pick &second) const;
    void clearMeasurement();
    void updateBendLines();
    void updateCutGeometry(const application::FlatCutLoop *exterior);
    void selectAt(const QPoint &position, Qt::KeyboardModifiers modifiers);
    [[nodiscard]] std::array<QString, 3> dimensionText(const Dimension &) const;
    void publishMeasurement();
    void drawQuickDimensions(QPainter &painter) const;
    void drawDimensionLabel(QPainter &painter, const Dimension &dimension, QPointF anchor,
                            const QRectF &arcBounds) const;
    const application::FlatPatternInfo &patternInfo() const;

    application::FlatPatternPtr pattern_;
    std::optional<application::FlatPatternInfo> nominalPattern_;
    bool nominalCircleHoles_ = false;
    QGraphicsPathItem *cut_ = nullptr, *bends_ = nullptr;
    QWidget *axesIndicator_ = nullptr;
    std::vector<Curve> outline_;
    std::vector<QRectF> circles_;
    std::vector<QLineF> fullBendLines_, shortBendLines_, bendLines_;
    FlatDxfFrame baseFrame_, frame_;
    std::optional<DxfBendMarkLayout> markLayout_;
    std::optional<double> notchDiameterMm_;
    DxfBendNotchLayout notchLayout_;
    std::optional<std::pair<double, bool>> notchFit_;
    int bendMarkCount_ = 0;
    QRectF drawingBounds_;
    std::optional<QPoint> panPosition_;
    std::optional<Pick> hover_;
    std::optional<Pick> first_;
    std::optional<Dimension> dimension_;
    std::array<std::optional<Dimension>, 2> quickDimensions_;
    double fitScale_ = 1;
    int dimensionDecimals_ = application::defaultDimensionDecimalPlaces;
    bool fitted_ = true;
    bool measuring_ = false;
    int clockwiseQuarterTurns_ = 0;
    bool mirrorX_ = false, mirrorY_ = false;
};
} // namespace bending::ui
