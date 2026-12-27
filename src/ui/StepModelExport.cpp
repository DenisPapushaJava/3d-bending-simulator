#include "StepModelExport.h"
#include "bending/application/Document.h"
#include <QFileInfo>
#include <QSaveFile>

namespace bending::ui {
QString writeStepModel(const QString &path, const application::Document &document) {
    const auto suffix = QFileInfo(path).suffix();
    if (suffix.compare(QStringLiteral("step"), Qt::CaseInsensitive) != 0 &&
        suffix.compare(QStringLiteral("stp"), Qt::CaseInsensitive) != 0)
        return QStringLiteral("Укажите имя файла с расширением .step или .stp.");

    const auto source = document.sourceStep();
    if (source.empty())
        return QStringLiteral("Геометрия STEP недоступна.");

    QSaveFile file(path);
    file.setDirectWriteFallback(false);
    const auto size = static_cast<qint64>(source.size());
    if (!file.open(QIODevice::WriteOnly) || file.write(source.data(), size) != size ||
        !file.commit())
        return QStringLiteral("Не удалось сохранить STEP. %1").arg(file.errorString());
    return {};
}
} // namespace bending::ui
