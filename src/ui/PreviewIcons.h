#pragma once

#include <QFont>
#include <QIcon>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>

namespace bending::ui::previewIcons {
namespace detail {
template <typename Draw> inline QIcon make(Draw draw) {
    QIcon icon;
    for (int ratio : {1, 2})
        for (auto state : {QIcon::Off, QIcon::On}) {
            QPixmap pixmap(24 * ratio, 24 * ratio);
            pixmap.setDevicePixelRatio(ratio);
            pixmap.fill(Qt::transparent);
            QPainter painter(&pixmap);
            painter.setRenderHint(QPainter::Antialiasing);
            painter.setPen(QPen(QColor(state == QIcon::On ? "#087F83" : "#334155"), 1.6,
                                Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            draw(painter);
            painter.end();
            icon.addPixmap(pixmap, QIcon::Normal, state);
        }
    return icon;
}
} // namespace detail

inline QIcon fit() {
    return detail::make([](QPainter &painter) {
        QPainterPath corners;
        for (const auto corner : {QPointF(3, 3), QPointF(21, 3), QPointF(3, 21), QPointF(21, 21)}) {
            corners.moveTo(corner + QPointF(corner.x() < 12 ? 4 : -4, 0));
            corners.lineTo(corner);
            corners.lineTo(corner + QPointF(0, corner.y() < 12 ? 4 : -4));
        }
        painter.drawPath(corners);
        painter.drawRoundedRect(QRectF(8, 6, 8, 12), .7, .7);
    });
}

inline QIcon bendDirection(bool turnLeft) {
    return detail::make([turnLeft](QPainter &painter) {
        const double y = turnLeft ? 18. : 6.;
        const QPointF corner(17., y);
        auto pen = painter.pen();
        pen.setWidthF(2.2);
        pen.setColor(QColor("#64748B"));
        painter.setPen(pen);
        painter.drawLine(QPointF(4., y), corner);
        pen.setColor(QColor("#087F83"));
        painter.setPen(pen);
        painter.drawLine(corner, QPointF(corner.x(), 24. - y));
    });
}

inline QIcon paper(const QString &label) {
    return detail::make([label](QPainter &painter) {
        const QRectF sheet(2, 4, 20, 16);
        constexpr double fold = 3;
        QPainterPath outline;
        outline.moveTo(sheet.topLeft());
        outline.lineTo(sheet.topRight() - QPointF(fold, 0));
        outline.lineTo(sheet.topRight() + QPointF(0, fold));
        outline.lineTo(sheet.bottomRight());
        outline.lineTo(sheet.bottomLeft());
        outline.closeSubpath();
        outline.moveTo(sheet.topRight() - QPointF(fold, 0));
        outline.lineTo(sheet.topRight() + QPointF(-fold, fold));
        outline.lineTo(sheet.topRight() + QPointF(0, fold));
        painter.drawPath(outline);

        auto font = painter.font();
        font.setPixelSize(10);
        font.setBold(true);
        painter.setFont(font);
        painter.drawText(sheet.adjusted(0, 1, -1, 0), Qt::AlignCenter, label);
    });
}

inline QIcon rotate90(bool clockwise) {
    return detail::make([clockwise](QPainter &painter) {
        if (!clockwise) {
            painter.translate(24, 0);
            painter.scale(-1, 1);
        }
        QPainterPath arrow;
        arrow.moveTo(18, 17);
        arrow.cubicTo(14, 22, 6, 20, 4, 14);
        arrow.cubicTo(1, 6, 11, 1, 17, 6);
        arrow.lineTo(20, 9);
        arrow.moveTo(20, 4);
        arrow.lineTo(20, 9);
        arrow.lineTo(15, 9);
        painter.drawPath(arrow);
    });
}

inline QIcon mirror(bool verticalAxis) {
    return detail::make([verticalAxis](QPainter &painter) {
        painter.translate(12, 12);
        if (verticalAxis)
            painter.rotate(90.);

        QPainterPath silhouette;
        silhouette.moveTo(-7., -8.5);
        silhouette.quadTo(-8.5, -9., -8.1, -7.5);
        silhouette.lineTo(-7.3, -4.5);
        silhouette.quadTo(-7., -3.2, -5.7, -3.2);
        silhouette.lineTo(6.7, -3.2);
        silhouette.quadTo(8.7, -3.2, 7.5, -4.6);
        silhouette.lineTo(-7., -8.5);
        silhouette.closeSubpath();

        const auto color = painter.pen().color();
        auto lighter = color;
        lighter.setAlpha(133);
        painter.fillPath(silhouette, lighter);
        painter.scale(1., -1.);
        painter.fillPath(silhouette, color);
        for (const int x : {-10, -4, 2, 8})
            painter.drawLine(QPointF(x, 0), QPointF(x + 2.5, 0));
    });
}

inline QIcon ruler() {
    return detail::make([](QPainter &painter) {
        painter.translate(12, 12);
        painter.rotate(-35);
        painter.drawRoundedRect(QRectF(-10, -4, 20, 8), 1, 1);
        for (int x : {-6, -3, 0, 3, 6})
            painter.drawLine(QPointF(x, -4), QPointF(x, x % 6 == 0 ? 0 : -1.5));
    });
}
} // namespace bending::ui::previewIcons
