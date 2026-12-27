#pragma once

#include <QAbstractButton>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QMessageBox>
#include <functional>
#include <utility>

namespace bending::ui {
inline void setSaveDialogLabels(QFileDialog &dialog) {
    dialog.setLabelText(QFileDialog::Accept, QStringLiteral("Сохранить"));
    dialog.setLabelText(QFileDialog::Reject, QStringLiteral("Отмена"));
}

inline void closeExportFileDialogs(QWidget *owner, const QString &name) {
    for (auto *dialog : owner->findChildren<QDialog *>(name, Qt::FindDirectChildrenOnly))
        if (dialog->isVisible())
            dialog->reject();
}

inline void chooseExportFile(QWidget *owner, const QString &name, const QString &title,
                             const QString &suggestedPath, const QString &filter,
                             const QString &suffix, std::function<void(const QString &)> save,
                             bool keepExplicitSuffix = false,
                             const QString &destinationSubdirectory = {}) {
    const auto dialogs = owner->findChildren<QDialog *>(name, Qt::FindDirectChildrenOnly);
    for (auto *dialog : dialogs) {
        if (dialog->isVisible()) {
            dialog->raise();
            dialog->activateWindow();
            return;
        }
    }

    const QFileInfo suggested(suggestedPath);
    auto *picker = new QFileDialog(owner);
    if (!destinationSubdirectory.isEmpty()) {
#ifdef Q_OS_MACOS
        // The macOS native picker ignores DontConfirmOverwrite.
        picker->setOption(QFileDialog::DontUseNativeDialog);
#endif
        picker->setOption(QFileDialog::DontConfirmOverwrite);
    }
    picker->setObjectName(name);
    picker->setAttribute(Qt::WA_DeleteOnClose);
    picker->setWindowModality(Qt::WindowModal);
    picker->setWindowTitle(title);
    picker->setDirectory(suggested.absolutePath());
    picker->setNameFilter(filter);
    picker->setAcceptMode(QFileDialog::AcceptSave);
    picker->setFileMode(QFileDialog::AnyFile);
    setSaveDialogLabels(*picker);
    picker->setDefaultSuffix(suffix);
    picker->selectFile(suggested.fileName());
    QObject::connect(
        picker, &QFileDialog::fileSelected, owner,
        [owner, name, suffix, save = std::move(save), keepExplicitSuffix,
         destinationSubdirectory](const QString &path) {
            if (path.isEmpty())
                return;
            const auto extension = QLatin1Char('.') + suffix;
            const bool hasSuffix = path.endsWith(extension, Qt::CaseInsensitive) ||
                                   (keepExplicitSuffix && !QFileInfo(path).suffix().isEmpty());
            auto destination = hasSuffix ? path : path + extension;
            const bool grouped = !destinationSubdirectory.isEmpty();
            if (grouped) {
                const QFileInfo target(destination);
                const auto folder = target.absoluteDir();
                if (folder.dirName().compare(destinationSubdirectory, Qt::CaseInsensitive) != 0)
                    destination = folder.filePath(destinationSubdirectory + QLatin1Char('/') +
                                                  target.fileName());
            }
            // In grouped mode the application always owns the final overwrite check.
            const QFileInfo target(destination);
            if ((!grouped && destination == path) ||
                (!target.exists() && !(grouped && target.isSymLink())) ||
                (grouped && target.isDir())) {
                save(destination);
                return;
            }
            auto *confirm = new QMessageBox(
                QMessageBox::Question, QStringLiteral("Заменить файл?"),
                QStringLiteral("Файл «%1» уже существует. Заменить его?")
                    .arg(grouped ? QDir::toNativeSeparators(destination) : target.fileName()),
                QMessageBox::Yes | QMessageBox::No, owner);
            confirm->setObjectName(name);
            confirm->setTextFormat(Qt::PlainText);
            confirm->setDefaultButton(QMessageBox::No);
            if (grouped) {
                confirm->button(QMessageBox::Yes)->setText(QStringLiteral("Заменить"));
                confirm->button(QMessageBox::No)->setText(QStringLiteral("Отмена"));
            }
            confirm->setAttribute(Qt::WA_DeleteOnClose);
            QObject::connect(confirm, &QDialog::finished, owner, [save, destination](int result) {
                if (result == QMessageBox::Yes)
                    save(destination);
            });
            confirm->open();
        });
    picker->open();
}
} // namespace bending::ui
