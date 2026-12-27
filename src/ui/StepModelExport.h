#pragma once

#include <QString>

namespace bending::application {
class Document;
}

namespace bending::ui {
[[nodiscard]] QString writeStepModel(const QString &path, const application::Document &document);
} // namespace bending::ui
