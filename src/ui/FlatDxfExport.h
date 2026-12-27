#pragma once

#include "bending/application/FlatPattern.h"
#include <QLineF>
#include <QString>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace bending::ui {
struct FlatDxfOptions {
    bool includeBends = true;
    QString bendLayer = QStringLiteral("BEND");
    int bendColor = 1;     // AutoCAD Color Index (ACI), red by default.
    int bendMarkCount = 0; // Requested maximum per bend. 0 keeps full bend lines.
    std::optional<double> bendNotchDiameterMm = std::nullopt;
    bool nominalCircleHoles = false;
    bool mirrorX = false; // Reflect across the horizontal axis.
    bool mirrorY = false;
    int clockwiseQuarterTurns = 0;
    bool operator==(const FlatDxfOptions &) const = default;
};

bool validBendLayer(const QString &name);
[[nodiscard]] std::optional<application::FlatPatternInfo>
flatDxfNominalHolePattern(const application::FlatPatternInfo &flat);
// Clipped marking segments in the source flat XY frame, before DXF orientation.
std::vector<QLineF> dxfBendLines(const application::FlatPatternInfo &flat);
struct DxfBendMarkLayout {
    int maximumCount = 0;
    std::vector<std::size_t> unmarkedBends;
    [[nodiscard]] std::vector<QLineF> lines(int count) const;

  private:
    struct Axis {
        QPointF origin, unit;
        std::vector<std::pair<double, double>> starts;
        int capacity;
    };
    std::vector<Axis> axes;
    friend DxfBendMarkLayout prepareDxfBendMarks(const application::FlatPatternInfo &flat);
};
[[nodiscard]] DxfBendMarkLayout prepareDxfBendMarks(const application::FlatPatternInfo &flat);
struct DxfBendNotchLayout {
    enum class Failure { Other, Crossing, Clearance };
    std::optional<application::FlatCutLoop> exterior;
    std::optional<std::size_t> limitingBend;
    Failure failure = Failure::Other;
};
[[nodiscard]] DxfBendNotchLayout prepareDxfBendNotches(const application::FlatPatternInfo &flat,
                                                       double diameterMm);
// Empty message indicates successful atomic publication. The optional digest describes that file.
QString writeFlatDxf(const QString &path, const application::FlatPatternInfo &flat,
                     const FlatDxfOptions &options, std::string *sha256 = nullptr);
} // namespace bending::ui
