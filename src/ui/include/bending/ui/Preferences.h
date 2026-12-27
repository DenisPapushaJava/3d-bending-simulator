#pragma once
#include <QSettings>
#include <memory>
#include <optional>
namespace bending::ui {
// Configure once in app composition; tests/development retain native settings.
void setPreferencesFile(const QString &path);
std::unique_ptr<QSettings> preferences();
[[nodiscard]] int dimensionDecimalPlaces();
[[nodiscard]] bool setDimensionDecimalPlaces(int decimals);
// Own library paths are relative to settings, so portable data survives relocation.
QString toolCatalogPath();
QString toolLibraryDirectory();
// Export destinations are local preferences; they do not change the model/project.
QString suggestedDrawingPdfPath(const QString &modelPath);
void rememberDrawingPdfDirectory(const QString &savedPdfPath);
QString suggestedFlatDxfPath(const QString &modelPath,
                             std::optional<double> recognizedThicknessMm = {}, int quantity = 0,
                             const QString &materialGrade = {});
QString flatDxfSubdirectory(std::optional<double> recognizedThicknessMm,
                            const QString &materialGrade = {});
void rememberFlatDxfDirectory(const QString &savedDxfPath, bool groupedByThickness = false);
QString suggestedStepModelPath(const QString &modelPath, const QString &projectPath);
void rememberStepModelDirectory(const QString &savedPath);
} // namespace bending::ui
