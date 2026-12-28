#include "FlatDxfDialog.h"
#include "FlatDxfExport.h"
#include "FlatDxfGeometry.h"
#include "FlatDxfPreview.h"
#include "MeasurementText.h"
#include "PartInputDialog.h"
#include "ProjectFormatFixtures.h"
#include "SheetProfileDialog.h"
#include "bending/cad/BendRadiusBuilder.h"
#include "bending/cad/BendingDrawingBuilder.h"
#include "bending/cad/FlatPatternBuilder.h"
#include "bending/cad/SheetProfileBuilder.h"
#include "bending/cad/SingleBendPreviewBuilder.h"
#include "bending/cad/occt/DocumentAccess.h"
#include "bending/project/ProjectFiles.h"
#include "bending/project/ToolCatalog.h"
#include "bending/ui/ImportController.h"
#include "bending/ui/MainWindow.h"
#include "bending/ui/Preferences.h"
#include "bending/viewer/ViewerWidget.h"
#include <QAbstractButton>
#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDesktopServices>
#include <QDialog>
#include <QDir>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontMetrics>
#include <QGraphicsPathItem>
#include <QGraphicsScene>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QListView>
#include <QLocale>
#include <QMenu>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPointer>
#include <QPushButton>
#include <QRegularExpression>
#include <QSaveFile>
#include <QSpinBox>
#include <QTabWidget>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTextBrowser>
#include <QTextDocumentFragment>
#include <QThread>
#include <QToolBar>
#include <QToolButton>
#include <QUrl>
#include <QWheelEvent>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <iostream>
#include <mutex>
#include <numbers>
#include <stdexcept>
using namespace bending;
void check(bool ok, const char *why) {
    if (!ok)
        throw std::runtime_error(why);
}
QByteArray unpaddedDxfTags(const QByteArray &bytes) {
    const auto lines = bytes.split('\n');
    QByteArray result;
    for (qsizetype i = 0; i + 1 < lines.size(); i += 2) {
        result += lines[i].trimmed() + '\n';
        result += lines[i + 1].chopped(1) + '\n'; // Drop CR from the value line.
    }
    return result;
}
std::filesystem::path native(const QString &value) {
#ifdef _WIN32
    return std::filesystem::path(value.toStdWString());
#else
    return std::filesystem::path(value.toUtf8().constData());
#endif
}
QString qtPath(const std::filesystem::path &value) {
#ifdef _WIN32
    return QString::fromStdWString(value.native());
#else
    return QString::fromUtf8(value.native());
#endif
}
void wait(const std::function<bool()> &condition, int timeoutMs = 30000) {
    QElapsedTimer timer;
    timer.start();
    while (!condition() && timer.elapsed() < timeoutMs) {
        QApplication::processEvents();
        QThread::msleep(2);
    }
    check(condition(), "Operation timed out");
}
class LateBuilder final : public application::FlatPatternBuilder {
  public:
    mutable std::atomic<bool> entered = false, release = false;
    class Snapshot final : public application::FlatPattern {
      public:
        application::FlatPatternInfo data;
        const application::FlatPatternInfo &info() const noexcept override {
            return data;
        }
    };
    application::FlatPatternResult build(application::DocumentPtr, application::FlatPatternRequest,
                                         std::stop_token) const override {
        entered = true;
        while (!release)
            QThread::msleep(1);
        return application::FlatPatternPtr(std::make_shared<Snapshot>());
    }
};
class SharedFlatBuilder final : public application::FlatPatternBuilder {
  public:
    mutable std::atomic<int> calls = 0;
    std::atomic<bool> release = false;
    bool fail = false;
    application::FlatPatternResult build(application::DocumentPtr document,
                                         application::FlatPatternRequest request,
                                         std::stop_token stop) const override {
        ++calls;
        while (!release && !stop.stop_requested())
            QThread::msleep(1);
        if (stop.stop_requested())
            return application::FlatPatternError{application::FlatPatternErrorCode::Cancelled,
                                                 "Cancelled"};
        if (fail)
            return application::FlatPatternError{
                application::FlatPatternErrorCode::UnsupportedGeometry, "Test unsupported blank"};
        return cad::FlatPatternBuilder{}.build(std::move(document), request, stop);
    }
};
class SharedDrawingBuilder final : public application::BendingDrawingBuilder {
  public:
    mutable std::atomic<int> calls = 0;
    mutable application::FlatPatternPtr prepared;
    application::DrawingResult build(application::DocumentPtr document,
                                     application::DrawingRequest request,
                                     std::stop_token stop) const override {
        ++calls;
        prepared = request.preparedFlatPattern;
        return cad::BendingDrawingBuilder{}.build(std::move(document), std::move(request), stop);
    }
};

class ProfileToolRouteProbe final : public application::SingleBendPreviewBuilder {
  public:
    application::BendPreviewResult build(application::DocumentPtr document, std::size_t bendIndex,
                                         core::BendTarget target, bool fixedSecond,
                                         std::stop_token stop) const override {
        return preview_.build(std::move(document), bendIndex, target, fixedSecond, stop);
    }

    application::BendRouteResult buildRoute(application::DocumentPtr,
                                            application::BendRouteRequest request,
                                            std::stop_token) const override {
        const std::lock_guard lock(mutex_);
        candidates_.clear();
        for (const auto &variant : request.toolVariants) {
            const auto &assignment = variant.assignment;
            candidates_.emplace_back(assignment.die.openingsMm.at(assignment.groove),
                                     variant.preferredFirst);
        }
        return application::BendRouteError{application::BendRouteErrorCode::NoRoute,
                                           "Test captured the request before CAD checks"};
    }

    [[nodiscard]] std::vector<std::pair<double, bool>> candidates() const {
        const std::lock_guard lock(mutex_);
        return candidates_;
    }

  private:
    cad::SingleBendPreviewBuilder preview_;
    mutable std::mutex mutex_;
    mutable std::vector<std::pair<double, bool>> candidates_;
};
void sharedFlatWorkflow(const QString &sample) {
    ui::ImportController c(std::make_shared<cad::StepImporter>(),
                           [](application::DocumentPtr, std::uint64_t) { return QString{}; });
    c.open(native(sample));
    wait([&] { return !c.hasWork(); });
    check(c.setUnfoldSettings({core::SheetMaterial::MildSteel, .45, 1}),
          "Cannot set shared flat inputs");
    auto drawing = std::make_shared<SharedDrawingBuilder>();
    check(c.prepareDrawing(drawing, {}), "Cold drawing did not start");
    wait([&] { return !c.hasWork(); });
    check(c.drawing() && c.flatPattern() && c.flatPattern() == c.drawing()->preparedFlatPattern,
          "Cold drawing did not publish its prepared stock for the viewport");

    for (bool drawingFirst : {true, false}) {
        check(c.setUnfoldSettings({core::SheetMaterial::MildSteel, drawingFirst ? .46 : .47, 1}),
              "Shared flat inputs did not invalidate the cache");
        auto flat = std::make_shared<SharedFlatBuilder>();
        check(c.prefetchFlatPattern(flat) && !c.hasWork() && !c.isPreparingFlatPattern(),
              "Speculative flat blocked the foreground");
        wait([&] { return flat->calls == 1; });
        if (drawingFirst) {
            check(c.prepareDrawing(drawing, {}), "Drawing could not await speculative stock");
            c.cancelDrawing();
            check(!c.hasWork(), "Closing drawing left a speculative flat marked busy");
            check(c.prepareDrawing(drawing, {}) && c.prepareFlatPattern(flat),
                  "Viewport could not adopt flat already awaited by drawing");
            c.cancelDrawing();
            check(c.isPreparingFlatPattern() && !c.isPreparingDrawing(),
                  "Closing drawing cancelled the viewport consumer");
        } else {
            check(c.prepareFlatPattern(flat) && c.prepareDrawing(drawing, {}),
                  "Drawing could not adopt flat already awaited by viewport");
        }
        flat->release = true;
        wait([&] { return !c.hasWork(); });
        check(flat->calls == 1 && c.flatPattern(), "Shared flat restarted or failed to publish");
        if (drawingFirst) {
            check(!c.drawing() && c.prepareDrawing(drawing, {}), "Cancelled drawing was published");
            wait([&] { return !c.hasWork(); });
        }
        check(c.drawing() && drawing->prepared == c.flatPattern(),
              "Drawing did not consume the viewport's exact stock snapshot");
    }

    check(c.setUnfoldSettings({core::SheetMaterial::MildSteel, .48, 1}),
          "Cannot set unsupported flat test inputs");
    auto unsupported = std::make_shared<SharedFlatBuilder>();
    unsupported->fail = true;
    check(c.prefetchFlatPattern(unsupported) && c.prepareDrawing(drawing, {}),
          "Drawing could not attach to a failing flat job");
    unsupported->release = true;
    wait([&] { return !c.hasWork(); });
    check(unsupported->calls == 1 && c.drawing() && !c.drawing()->flatPattern &&
              c.drawing()->flatPatternError &&
              c.drawing()->flatPatternError->detail == "Test unsupported blank" &&
              !c.flatPatternError(),
          "Failed warm-up hid folded views, recalculated stock or exposed a background error");
    auto recovered = std::make_shared<SharedFlatBuilder>();
    recovered->release = true;
    check(c.prepareFlatPattern(recovered), "Explicit flat retry did not start");
    wait([&] { return !c.hasWork(); });
    check(c.flatPattern() && c.prepareDrawing(drawing, {}), "Recovered flat is missing");
    wait([&] { return !c.hasWork(); });
    check(c.drawing() && c.drawing()->flatPattern && drawing->prepared == c.flatPattern(),
          "The old folded-only drawing masked a recovered flat snapshot");

    check(c.setUnfoldSettings({core::SheetMaterial::MildSteel, .49, 1}),
          "Cannot set cancelled flat test inputs");
    auto stale = std::make_shared<SharedFlatBuilder>();
    check(c.prefetchFlatPattern(stale), "Cancellable flat job did not start");
    wait([&] { return stale->calls == 1; });
    c.open(native(sample));
    wait([&] { return !c.hasWork(); });
    check(c.session().document() && !c.flatPattern() && !c.flatPatternError(),
          "Opening another document reused the old flat job");

    struct CrossBendFixture final : application::FlatPatternBuilder {
        bool certified = false;
        std::size_t blindOpenings = 0;
        std::atomic<bool> release = true;
        application::FlatPatternResult build(application::DocumentPtr,
                                             application::FlatPatternRequest request,
                                             std::stop_token stop) const override {
            while (!release && !stop.stop_requested())
                QThread::msleep(1);
            if (stop.stop_requested())
                return application::FlatPatternError{application::FlatPatternErrorCode::Cancelled,
                                                     "Cancelled"};
            if (!certified && !request.allowCrossBendCutouts)
                return application::FlatPatternError{
                    application::FlatPatternErrorCode::UnsupportedGeometry, "Cross-bend openings",
                    2};
            auto snapshot = std::make_shared<LateBuilder::Snapshot>();
            snapshot->data.settings = request.settings;
            snapshot->data.thicknessMm = 6;
            snapshot->data.bounds.maximum = {80, 40, 6};
            snapshot->data.cutoutsIgnored = true;
            snapshot->data.ignoredCrossBendCutouts = 2;
            if (certified) {
                auto profile = std::make_shared<application::FlatCutProfile>();
                profile->blindOpenings = blindOpenings;
                profile->loops.resize(3);
                profile->loops[0].vertices = {
                    {{0, 0, 0}}, {{80, 0, 0}}, {{80, 40, 0}}, {{0, 40, 0}}};
                for (std::size_t hole = 1; hole < profile->loops.size(); ++hole) {
                    profile->loops[hole].centre = {20.0 * hole, 20, 0};
                    profile->loops[hole].radiusMm = 5;
                }
                snapshot->data.cutProfile = std::move(profile);
            }
            return application::FlatPatternPtr(std::move(snapshot));
        }
    };
    const auto crossBend = std::make_shared<CrossBendFixture>();
    check(c.setUnfoldSettings({core::SheetMaterial::MildSteel, .5, 1}) &&
              !c.setAllowCrossBendCutouts(true) && c.prefetchFlatPattern(crossBend),
          "Consent must follow the cross-bend diagnosis");
    wait([&] { return c.crossBendCutouts() == 2; });
    check(!c.flatPattern() && c.crossBendCutouts() == 2 && !c.allowCrossBendCutouts() &&
              c.setAllowCrossBendCutouts(true) && c.prepareFlatPattern(crossBend),
          "Explicit consent did not trigger the approximate preview");
    wait([&] { return !c.hasWork(); });
    check(c.flatPattern() && !c.dxfFlatPattern() && c.prepareDrawing(drawing, {}),
          "Approximate preview must be available independently of export");
    wait([&] { return !c.hasWork(); });
    check(c.drawing() && !drawing->prepared && c.drawing()->flatPatternError &&
              c.drawing()->flatPatternError->detail == "Cross-bend openings" && c.flatPattern() &&
              c.setUnfoldSettings({core::SheetMaterial::MildSteel, .51, 1}) &&
              !c.allowCrossBendCutouts() && c.crossBendCutouts() == 0 && !c.flatPattern(),
          "PDF did not reuse the strict diagnosis, or changed inputs retained consent");

    struct CrossBendDrawingFixture final : application::BendingDrawingBuilder {
        mutable std::atomic<int> calls = 0;
        application::DrawingResult build(application::DocumentPtr,
                                         application::DrawingRequest request,
                                         std::stop_token) const override {
            ++calls;
            auto snapshot = std::make_shared<application::BendingDrawing>();
            for (auto &view : snapshot->views) {
                view.maximum = {80, 40};
                view.paths.push_back({{{0, 0}, {80, 40}}});
            }
            if (request.preparedFlatPattern) {
                snapshot->flatPattern.emplace().info = request.preparedFlatPattern->info();
                snapshot->preparedFlatPattern = std::move(request.preparedFlatPattern);
            }
            return application::BendingDrawingPtr(std::move(snapshot));
        }
    };
    const auto crossDrawing = std::make_shared<CrossBendDrawingFixture>();
    check(c.prepareDrawing(crossDrawing, {}), "Folded-only drawing did not start");
    wait([&] { return !c.hasWork(); });
    const auto foldedOnly = c.drawing();
    check(foldedOnly && !foldedOnly->flatPattern && crossDrawing->calls == 1,
          "Folded-only drawing was unavailable before verification");

    crossBend->certified = true;
    crossBend->release = false;
    check(c.prefetchFlatPattern(crossBend) && c.prepareDrawing(crossDrawing, {}),
          "Drawing could not attach to an automatic cross-bend calculation");
    crossBend->release = true;
    wait([&] { return !c.hasWork(); });
    const auto verified = c.flatPattern();
    check(verified && c.dxfFlatPattern() == verified &&
              verified->info().cutProfile->loops.size() == 3 && !c.allowCrossBendCutouts() &&
              !c.crossBendCutouts() && !c.setAllowCrossBendCutouts(true),
          "A confirmed cross-bend contour failed to publish automatically");
    const auto flatDrawing = c.drawing();
    check(flatDrawing && flatDrawing->flatPattern && flatDrawing != foldedOnly &&
              flatDrawing->preparedFlatPattern == verified && crossDrawing->calls == 2,
          "Drawing did not replace the folded-only result with the verified flat snapshot");
    check(c.prepareDrawing(crossDrawing, {}) && !c.hasWork() && c.drawing() == flatDrawing &&
              crossDrawing->calls == 2,
          "Drawing recalculated an already-shared verified flat snapshot");
    check(c.setUnfoldSettings({core::SheetMaterial::MildSteel, .52, 1}) && !c.dxfFlatPattern(),
          "Changing K left a verified DXF contour from the previous calculation");

    crossBend->blindOpenings = 1;
    check(c.prefetchFlatPattern(crossBend) && c.prepareDrawing(crossDrawing, {}),
          "Drawing could not run alongside a contour with blind openings");
    wait([&] { return !c.hasWork(); });
    check(c.flatPattern() && c.dxfFlatPattern() == c.flatPattern() && c.drawing() &&
              !c.drawing()->flatPattern && !c.drawing()->preparedFlatPattern &&
              crossDrawing->calls == 3,
          "Drawing shared a cut profile that omits a blind opening");
}
QByteArray readDxfTestFile(const QString &path) {
    QFile file(path);
    check(file.open(QIODevice::ReadOnly), "Cannot read the DXF marking fixture");
    return file.readAll();
}
QByteArray saveUiExport(QDialog &dialog, const char *buttonName, const char *pickerName,
                        const QString &path) {
    auto *button = dialog.findChild<QPushButton *>(buttonName);
    check(button, "The export did not expose a Save button");
    wait([&] { return button->isEnabled(); });
    check(!QFile::exists(path), "An export with the test output path already exists");
    button->click();
    auto *picker = dialog.findChild<QFileDialog *>(pickerName);
    check(picker && picker->isVisible(), "The export did not open its save dialog");
    picker->selectFile(path);
    wait([&] { return picker->selectedFiles().value(0) == path; });
    QMetaObject::invokeMethod(picker, "accept", Qt::DirectConnection);
    QFile result(path);
    check(result.open(QIODevice::ReadOnly), "The export was not saved");
    return result.readAll();
}
QStringList dxfGeometryEntities(const QByteArray &bytes, const QString &layer) {
    const auto dxf = QString::fromLatin1(unpaddedDxfTags(bytes));
    const QRegularExpression pattern(
        QStringLiteral("\\n0\\n(LINE|ARC|CIRCLE)\\n5\\n[^\\n]+\\n330\\n[^\\n]+\\n100\\n"
                       "AcDbEntity\\n8\\n%1\\n(.*?)(?=\\n0\\n(?:LINE|ARC|CIRCLE|ENDSEC)\\n)")
            .arg(layer),
        QRegularExpression::DotMatchesEverythingOption);
    QStringList result;
    auto matches = pattern.globalMatch(dxf);
    while (matches.hasNext()) {
        const auto entity = matches.next();
        result.push_back(entity.captured(1) + '\n' + entity.captured(2));
    }
    return result;
}

void checkExportedLines(const QStringList &geometry, const std::vector<QLineF> &lines) {
    const QRegularExpression lineCoordinates(
        QStringLiteral("^LINE\\n100\\nAcDbLine\\n10\\n([^\\n]+)\\n20\\n([^\\n]+)\\n30\\n0\\n"
                       "11\\n([^\\n]+)\\n21\\n([^\\n]+)\\n31\\n0$"));
    const auto closeEnough = [](double actual, double expected) {
        return std::abs(actual - expected) < 1.e-6;
    };
    check(static_cast<std::size_t>(geometry.size()) == lines.size(),
          "The DXF marking entity count does not match the prepared engraving");
    for (std::size_t i = 0; i < lines.size(); ++i) {
        const auto coords = lineCoordinates.match(geometry[static_cast<qsizetype>(i)]);
        const auto &mark = lines[i];
        check(coords.hasMatch() && closeEnough(coords.captured(1).toDouble(), mark.x1()) &&
                  closeEnough(coords.captured(2).toDouble(), mark.y1()) &&
                  closeEnough(coords.captured(3).toDouble(), mark.x2()) &&
                  closeEnough(coords.captured(4).toDouble(), mark.y2()),
              "The DXF marking does not match the prepared engraving geometry");
    }
}

void checkShortDxfMarks() {
    constexpr double tolerance = 1.e-6;
    const auto near = [](double a, double b) { return std::abs(a - b) < tolerance; };
    auto profile = std::make_shared<application::FlatCutProfile>();
    const application::FlatCutLoop outer{
        {{{0, 0, 0}}, {{102, 0, 0}}, {{102, 30, 0}}, {{0, 30, 0}}}};
    profile->loops = {outer};
    application::FlatPatternInfo flat;
    flat.cutProfile = profile;
    flat.bends = {{0, {-10, 15, 0}, {112, 15, 0}, {}, 1, 1, 2, .5, 5}};

    const auto checkMarks = [&](const ui::DxfBendMarkLayout &layout, int count) {
        auto marks = layout.lines(count);
        check(marks.size() == static_cast<std::size_t>(count), "Incorrect short DXF mark count");
        std::sort(marks.begin(), marks.end(),
                  [](const QLineF &a, const QLineF &b) { return a.x1() < b.x1(); });
        for (std::size_t i = 0; i < marks.size(); ++i) {
            const auto &mark = marks[i];
            check(near(mark.y1(), flat.bends.front().start.y) && near(mark.y1(), mark.y2()) &&
                      near(mark.length(), 15),
                  "A DXF mark moved off the bend axis or changed length");
            check(i == 0 || mark.x1() - marks[i - 1].x2() >= 5 - tolerance,
                  "Adjacent DXF marks were less than 5 mm apart");
        }
        return marks;
    };
    const auto straight = ui::prepareDxfBendMarks(flat);
    check(straight.maximumCount == 5 && straight.lines(6).empty() && straight.lines(1).empty(),
          "Incorrect short DXF mark capacity for 100 mm of usable material");
    for (const int count : {2, 3, 4, 5}) {
        const auto marks = checkMarks(straight, count);
        check(near(marks.front().x1(), 1) && near(marks.back().x2(), 101),
              "Changing the mark count moved one of the end marks");
        const auto pitch = (marks.back().x1() - marks.front().x1()) / (count - 1);
        for (std::size_t i = 1; i < marks.size(); ++i)
            check(near(marks[i].x1() - marks[i - 1].x1(), pitch),
                  "Interior DXF marks are not equally spaced on a clear bend");
    }

    // At 45 degrees the shortest distance is the axial retreat divided by sqrt(2).
    profile->loops = {{{{{0, 0, 0}}, {{120, 0, 0}}, {{140, 20, 0}}, {{20, 20, 0}}}}};
    flat.bends.front().start = {-10, 10, 0};
    flat.bends.front().end = {150, 10, 0};
    const auto angled = checkMarks(ui::prepareDxfBendMarks(flat), 2);
    check(near(angled.front().x1(), 10 + std::sqrt(2.)) &&
              near(angled.back().x2(), 130 - std::sqrt(2.)),
          "The angled cut edge was given an axial rather than true 1 mm clearance");

    // This slot does not cross the axis, but the original central mark is too close to it.
    profile->loops = {outer, {{{{46, 15.5, 0}}, {{56, 15.5, 0}}, {{56, 17, 0}}, {{46, 17, 0}}}}};
    flat.bends.front().start = {-10, 15, 0};
    flat.bends.front().end = {112, 15, 0};
    const auto slot = checkMarks(ui::prepareDxfBendMarks(flat), 3);
    const auto &middle = slot[1];
    const auto dx = std::max({0., 46 - middle.x2(), middle.x1() - 56});
    check(near(std::hypot(dx, .5), 1), "A DXF mark missed the clearance of a nearby parallel slot");
    profile->loops[1] = {
        {{{46, 15.5, 0}, -1}, {{46, 19.5, 0}}, {{56, 19.5, 0}, -1}, {{56, 15.5, 0}}}};
    const auto roundedSlot = checkMarks(ui::prepareDxfBendMarks(flat), 3);
    const auto arcLimit = std::sqrt(3 * 3 - 2.5 * 2.5);
    check(near(roundedSlot[1].x2(), 46 - arcLimit) || near(roundedSlot[1].x1(), 56 + arcLimit),
          "The nearest valid DXF mark did not respect the circular ends of the slot");

    // A circular hole splits material into two intervals, not into two separate bends.
    profile->loops = {outer, {{}, {51, 15, 0}, 5}};
    const auto circle = ui::prepareDxfBendMarks(flat);
    check(circle.maximumCount == 4 && circle.lines(5).empty(),
          "Capacity did not account for a split engraving axis");
    const auto markedLines = checkMarks(circle, 3);
    for (const auto &mark : markedLines)
        check(mark.x2() <= 45 + tolerance || mark.x1() >= 57 - tolerance,
              "A DXF engraving mark crossed or came within 1 mm of a circular cut");
    check(near(markedLines.front().x1(), 1) && near(markedLines.back().x2(), 101) &&
              (near(markedLines[1].x1(), 30) || near(markedLines[1].x1(), 57)),
          "A hole displaced an end mark or the interior mark moved too far");

    QTemporaryDir output;
    check(output.isValid(), "Cannot create short DXF marks test folder");
    const auto fullPath = output.filePath("full.dxf");
    const auto shortPath = output.filePath("marks.dxf");
    const auto cutOnlyPath = output.filePath("cuts.dxf");
    check(ui::writeFlatDxf(fullPath, flat, {}).isEmpty() &&
              ui::writeFlatDxf(shortPath, flat, {true, "BEND", 1, 3}).isEmpty() &&
              ui::writeFlatDxf(cutOnlyPath, flat, {false, {}, 0}).isEmpty(),
          "Cannot compare the three DXF engraving modes");
    const auto bytes = readDxfTestFile(shortPath);
    const auto cutGeometry = dxfGeometryEntities(bytes, QStringLiteral("0"));
    check(cutGeometry.size() == 5 &&
              cutGeometry == dxfGeometryEntities(readDxfTestFile(fullPath), QStringLiteral("0")) &&
              cutGeometry == dxfGeometryEntities(readDxfTestFile(cutOnlyPath), QStringLiteral("0")),
          "Changing DXF engraving changed a cut contour or primitive");
    const auto shortGeometry = dxfGeometryEntities(bytes, QStringLiteral("BEND"));
    check(shortGeometry.size() == 3 &&
              dxfGeometryEntities(readDxfTestFile(cutOnlyPath), QStringLiteral("BEND")).isEmpty(),
          "Short DXF marks were not exported separately on the bend layer");
    checkExportedLines(shortGeometry, markedLines);

    auto boundary = flat;
    auto boundaryProfile = std::make_shared<application::FlatCutProfile>();
    boundaryProfile->loops = {{{{{.05, 0, 0}}, {{77.05, 0, 0}}, {{77.05, 40, 0}}, {{.05, 40, 0}}}}};
    boundary.cutProfile = boundaryProfile;
    boundary.bends = {{0, {0, 6, 0}, {80, 6, 0}, {}, 1, 1, 2, .5, 5},
                      {1, {3, 26, 0}, {76, 26, 0}, {}, 1, 1, 2, .5, 5}};
    const auto exact = ui::prepareDxfBendMarks(boundary);
    const auto exactLines = exact.lines(4);
    check(exact.maximumCount == 4 && exactLines.size() == 7,
          "Roundoff on a 77 mm plate lost an exact-spacing bend or discarded other bends");
    for (std::size_t i = 0; i < 4; ++i)
        check(near(exactLines[i].x1(), 1.05 + 20 * i) && near(exactLines[i].length(), 15) &&
                  near(exactLines[i].y1(), 6),
              "The 77 mm plate did not retain both 1 mm end gaps and every 5 mm mark gap");
    const auto boundaryPath = output.filePath("exact-spacing.dxf");
    check(ui::writeFlatDxf(boundaryPath, boundary, {true, "BEND", 1, 4}).isEmpty(),
          "The exact-spacing bend still blocked DXF export");
    checkExportedLines(dxfGeometryEntities(readDxfTestFile(boundaryPath), QStringLiteral("BEND")),
                       exactLines);
    boundaryProfile->loops.front().vertices[1].point.x -= .001;
    boundaryProfile->loops.front().vertices[2].point.x -= .001;
    check(ui::prepareDxfBendMarks(boundary).maximumCount == 3,
          "A truly undersized bend fit four marks after the numerical boundary adjustment");

    const auto checkBoundaryPair = [&](bool fits, const char *description, bool compareDxf) {
        const auto marks = ui::prepareDxfBendMarks(boundary).lines(2);
        check(marks.size() == (fits ? 2u : 0u), description);
        for (const auto &mark : marks)
            check(near(mark.length(), 15), "A boundary mark was shortened to make it fit");
        if (compareDxf) {
            check(ui::writeFlatDxf(boundaryPath, boundary, {true, "BEND", 1, 2}).isEmpty(),
                  "The accepted boundary marks were rejected by DXF export");
            checkExportedLines(
                dxfGeometryEntities(readDxfTestFile(boundaryPath), QStringLiteral("BEND")), marks);
        }
        return marks;
    };
    for (const double offset : {0., .001}) {
        boundaryProfile->loops = {
            {{{{offset, 0, 0}}, {{42 + offset, 0, 0}}, {{42 + offset, 40, 0}}, {{offset, 40, 0}}}},
            {{}, {21 + offset, 20, 0}, 4}};
        boundary.bends = {{0, {0, 20, 0}, {50, 20, 0}, {}, 1, 1, 2, .5, 5}};
        for (int direction = 0; direction < 2; ++direction) {
            for (const double radius : {3.999, 4., 4.001}) {
                boundaryProfile->loops[1].radiusMm = radius;
                const auto marks = checkBoundaryPair(
                    radius <= 4, "Incorrect acceptance at the 15 mm limit", radius == 4);
                for (const auto &mark : marks) {
                    const auto low = std::min(mark.x1(), mark.x2());
                    const auto high = std::max(mark.x1(), mark.x2());
                    check(low >= offset + 1 - tolerance && high <= offset + 41 + tolerance &&
                              (high <= offset + 20 - radius + tolerance ||
                               low >= offset + 22 + radius - tolerance),
                          "A 15 mm boundary mark lost its clearance to a cut edge");
                }
            }
            std::swap(boundary.bends.front().start, boundary.bends.front().end);
        }
    }

    for (const double offset : {0., .4}) {
        boundaryProfile->loops = {
            {{{{0, offset, 0}}, {{80, offset, 0}}, {{80, 40 + offset, 0}}, {{0, 40 + offset, 0}}}}};
        for (const double gap : {.999, 1., 1.001}) {
            const auto y = offset + gap;
            boundary.bends = {{0, {0, y, 0}, {80, y, 0}, {}, 1, 1, 2, .5, 5}};
            for (int direction = 0; direction < 2; ++direction) {
                const auto marks = checkBoundaryPair(
                    gap >= 1, "Incorrect acceptance at the 1 mm parallel clearance limit",
                    gap == 1);
                for (const auto &mark : marks)
                    check(near(mark.y1(), y) && near(mark.y2(), y),
                          "A boundary mark moved off the original bend axis");
                std::swap(boundary.bends.front().start, boundary.bends.front().end);
            }
        }
    }

    const application::FlatBend tooShort{7, {37, 25, 0}, {69, 25, 0}, {}, 1, 1, 2, .5, 5};
    flat.bends.insert(flat.bends.begin(), tooShort);
    flat.bends.push_back({3, {26, 5, 0}, {76, 5, 0}, {}, 1, 1, 2, .5, 5});
    const auto mixed = ui::prepareDxfBendMarks(flat);
    check(mixed.maximumCount == 4 && mixed.unmarkedBends.size() == 1 &&
              mixed.unmarkedBends.front() == 7,
          "The shortest bend limited all DXF marking or was not reported");
    const auto partialLines = mixed.lines(4);
    check(partialLines.size() == 6 &&
              std::count_if(partialLines.begin(), partialLines.end(),
                            [&](const QLineF &mark) { return near(mark.y1(), 15); }) == 4 &&
              std::count_if(partialLines.begin(), partialLines.end(),
                            [&](const QLineF &mark) { return near(mark.y1(), 5); }) == 2 &&
              std::all_of(partialLines.begin(), partialLines.end(),
                          [&](const QLineF &mark) {
                              return near(mark.length(), 15) && near(mark.y1(), mark.y2());
                          }),
          "Partial marking did not put four marks on the long bend, two on the medium bend, "
          "and none on the short bend");

    auto snapshot = std::make_shared<LateBuilder::Snapshot>();
    snapshot->data = flat;
    ui::FlatDxfPreview preview;
    preview.setPattern(snapshot);
    preview.setBends(true, Qt::red, 4);
    const auto items = preview.scene()->items();
    check(std::any_of(
              items.begin(), items.end(),
              [&](const QGraphicsItem *item) {
                  const auto *engraving = qgraphicsitem_cast<const QGraphicsPathItem *>(item);
                  if (!engraving || !engraving->isVisible() || engraving->pen().color() != Qt::red)
                      return false;
                  const auto path = engraving->path();
                  if (static_cast<std::size_t>(path.elementCount()) != 2 * partialLines.size())
                      return false;
                  for (std::size_t i = 0; i < partialLines.size(); ++i) {
                      const auto &line = partialLines[i];
                      const auto a = path.elementAt(static_cast<int>(2 * i));
                      const auto b = path.elementAt(static_cast<int>(2 * i + 1));
                      if (!near(a.x, line.x1()) || !near(a.y, -line.y1()) ||
                          !near(b.x, line.x2()) || !near(b.y, -line.y2()))
                          return false;
                  }
                  return true;
              }),
          "The partial DXF marking preview did not match the engraving geometry");

    check(ui::writeFlatDxf(shortPath, flat, {true, "BEND", 1, 4}).isEmpty(),
          "One short bend blocked export of all short marks");
    const auto partialBytes = readDxfTestFile(shortPath);
    check(dxfGeometryEntities(partialBytes, QStringLiteral("0")) == cutGeometry,
          "Partial marking changed the cut geometry");
    checkExportedLines(dxfGeometryEntities(partialBytes, QStringLiteral("BEND")), partialLines);

    flat.bends = {tooShort};
    const auto empty = ui::prepareDxfBendMarks(flat);
    check(empty.maximumCount < 2 && empty.lines(2).empty(),
          "A short bend received a single engraving mark");
    check(!ui::writeFlatDxf(shortPath, flat, {true, "BEND", 1, 2}).isEmpty() &&
              readDxfTestFile(shortPath) == partialBytes,
          "An all-empty engraving request replaced a valid DXF or exported without marking");

    struct FixtureBuilder final : application::FlatPatternBuilder {
        application::FlatPatternInfo data;
        application::FlatPatternResult build(application::DocumentPtr,
                                             application::FlatPatternRequest request,
                                             std::stop_token) const override {
            auto fixture = std::make_shared<LateBuilder::Snapshot>();
            fixture->data = data;
            fixture->data.settings = request.settings;
            fixture->data.thicknessMm = 1;
            fixture->data.bounds.maximum = {102, 30, 1};
            return application::FlatPatternPtr(std::move(fixture));
        }
    };
    ui::ImportController controller(
        std::make_shared<cad::StepImporter>(),
        [](application::DocumentPtr, std::uint64_t) { return QString{}; });
    const auto model = QString::fromUtf8(BENDING_EXAMPLE_DIR) + "/bend-90-6mm.step";
    controller.open(native(model));
    wait([&] { return !controller.hasWork(); });
    const auto openDialog = [&](const application::FlatPatternInfo &data, double k,
                                bool hasSavedExport = false) {
        auto builder = std::make_shared<FixtureBuilder>();
        builder->data = data;
        check(controller.setUnfoldSettings({core::SheetMaterial::MildSteel, k, 1}) &&
                  controller.prepareFlatPattern(builder),
              "Cannot prepare the dialog marking fixture");
        wait([&] { return !controller.hasWork(); });
        if (hasSavedExport)
            controller.recordDxfExport({native(shortPath), true, "BEND", 1, 4});
        auto dialog = std::make_unique<ui::FlatDxfDialog>(controller, builder, model, nullptr);
        dialog->show();
        return dialog;
    };
    const auto checkDialog = [&](const application::FlatPatternInfo &data, double k, bool canSave,
                                 const QString &report, bool checkOpenFolder = false) {
        const auto dialog = openDialog(data, k, checkOpenFolder);
        auto *mode = dialog->findChild<QComboBox *>("flatDxfBendMode");
        auto *save = dialog->findChild<QPushButton *>("flatDxfSave");
        const auto *status = dialog->findChild<QLabel *>("flatDxfStatus");
        check(mode && save && status, "The DXF marking dialog controls are missing");
        mode->setCurrentIndex(2);
        check(save->isEnabled() == canSave && status->text().contains(report) &&
                  !status->text().contains(QStringLiteral("B65")),
              "Partial or unavailable marking has the wrong save state or status");
        if (checkOpenFolder) {
            auto *folder = dialog->findChild<QPushButton *>("flatDxfOpenFolder");
            check(folder && folder->isVisible(), "A saved partial DXF has no folder action");
            struct FileUrlReceiver final : QTextBrowser {
                QUrl opened;
                void doSetSource(const QUrl &url, QTextDocument::ResourceType) override {
                    opened = url;
                }
            } receiver;
            QDesktopServices::setUrlHandler(QStringLiteral("file"), &receiver, "setSource");
            folder->click();
            QDesktopServices::unsetUrlHandler(QStringLiteral("file"));
            check(receiver.opened == QUrl::fromLocalFile(output.path()) &&
                      status->text().contains(report),
                  "Opening the export folder lost the list of bends without marks");
        }
        for (const int index : {1, 0}) {
            mode->setCurrentIndex(index);
            check(save->isEnabled() && !status->text().contains(report),
                  "Switching away from short marks did not restore the other export modes");
        }
    };
    checkDialog(snapshot->data, .45, true, QStringLiteral("Без меток — B08"), true);
    checkDialog(flat, .46, false,
                QStringLiteral("Выберите сплошные линии или экспорт без разметки."));
    auto legacy = snapshot->data;
    legacy.bends.front().bendIndex = application::maximumFlatBendSegments;
    checkDialog(legacy, .47, true, QStringLiteral("Без меток"));

    auto notch = flat;
    auto notchProfile = std::make_shared<application::FlatCutProfile>();
    notchProfile->loops = {{{{{0, 0, 0}}, {{102, 0, 0}}, {{102, 40, 0}}, {{0, 40, 0}}}}};
    notch.cutProfile = notchProfile;
    const auto checkNotchHint = [&](double k, bool smallerDiameterHelps, const QString &hint) {
        check(ui::prepareDxfBendNotches(notch, .01).exterior.has_value() == smallerDiameterHelps,
              "The notch hint fixture has the wrong minimum-diameter feasibility");
        const auto dialog = openDialog(notch, k);
        auto *mode = dialog->findChild<QComboBox *>("flatDxfBendMode");
        auto *save = dialog->findChild<QPushButton *>("flatDxfSave");
        const auto *status = dialog->findChild<QLabel *>("flatDxfStatus");
        check(mode && save && status, "The DXF notch dialog controls are missing");
        mode->setCurrentIndex(3);
        const auto text = status->text();
        check(!save->isEnabled() && text.contains(QStringLiteral("B04")) &&
                  text.contains(QStringLiteral("Уменьшите диаметр")) == smallerDiameterHelps &&
                  text.contains(hint),
              "The notch hint suggested an unavailable solution or lost its explanation");
    };
    notch.bends = {{3, {0, .8, 0}, {102, .8, 0}, {}, 1, 1, 2, .5, 5}};
    checkNotchHint(.48, true, QStringLiteral("Уменьшите диаметр"));
    notch.bends.front().end.x = 70;
    checkNotchHint(.49, false, QStringLiteral("прямые кромки"));
    notch.bends.front().start = {0, .03, 0};
    notch.bends.front().end = {102, .03, 0};
    checkNotchHint(.50, false, QStringLiteral("Выберите другой режим"));
    notch.bends.insert(notch.bends.begin(),
                       application::FlatBend{3, {0, .8, 0}, {102, .8, 0}, {}, 1, 1, 2, .5, 5});
    notch.bends.back().bendIndex = 4;
    checkNotchHint(.51, false, QStringLiteral("Выберите другой режим"));
}

void checkDxfNotches() {
    constexpr double tolerance = 1.e-6;
    const auto near = [](double a, double b) { return std::abs(a - b) < tolerance; };
    const auto profile = std::make_shared<application::FlatCutProfile>();
    const application::FlatCutLoop outer{
        {{{0, 0, 0}}, {{100, 0, 0}}, {{100, 40, 0}}, {{0, 40, 0}}}};
    const application::FlatCutLoop hole{{}, {50, 9, 0}, 2};
    profile->loops = {outer, hole};
    application::FlatPatternInfo flat;
    flat.cutProfile = profile;
    flat.bends = {{3, {0, 20, 0}, {100, 20, 0}, {}, 1, 1, 2, .5, 5}};

    const auto checkExterior = [&](const ui::DxfBendNotchLayout &layout, double winding,
                                   QPointF left, QPointF right) {
        check(layout.exterior && layout.exterior->vertices.size() == 12 &&
                  layout.exterior->radiusMm == 0,
              "Two notches were not spliced into one closed exterior cut outline");
        const auto &vertices = layout.exterior->vertices;
        int mainArcs = 0, shoulders = 0, wideMouthPoints = 0;
        std::array<int, 2> centreHits{};
        const auto tangent = [&](std::size_t edge, bool atEnd) {
            const auto &start = vertices[edge];
            const auto &end = vertices[(edge + 1) % vertices.size()].point;
            QPointF direction(end.x - start.point.x, end.y - start.point.y);
            if (start.bulge != 0) {
                const auto arc = ui::cutArc(start.point, end, start.bulge);
                const auto p = atEnd ? end : start.point;
                direction =
                    std::copysign(1., arc.sweep) * QPointF(arc.centre.y - p.y, p.x - arc.centre.x);
            }
            const auto length = std::hypot(direction.x(), direction.y());
            check(length > 0, "A DXF notch collapsed a segment of the cut contour");
            return direction / length;
        };
        const bool horizontal = near(left.y(), right.y()) && near(left.x(), 0);
        for (std::size_t i = 0; i < vertices.size(); ++i) {
            const auto next = (i + 1) % vertices.size();
            const auto &vertex = vertices[i];
            const auto &end = vertices[next];
            if (vertex.bulge != 0 || end.bulge != 0) {
                check(near(QPointF::dotProduct(tangent(i, true), tangent(next, false)), 1),
                      "A DXF notch join is not tangent to its neighbouring arc or edge");
                if (horizontal && (vertex.bulge == 0 || end.bulge == 0)) {
                    constexpr double mouthSquared = 1.4;
                    check((near(end.point.x, left.x()) || near(end.point.x, right.x())) &&
                              near(std::pow(end.point.y - left.y(), 2), mouthSquared),
                          "A DXF notch is not opening beyond its diameter on the cut edge");
                    ++wideMouthPoints;
                }
            }
            if (vertex.bulge == 0)
                continue;
            const auto arc = ui::cutArc(vertex.point, end.point, vertex.bulge);
            if (near(arc.radius, 1)) {
                const QPointF centre(arc.centre.x, arc.centre.y);
                const bool atLeft = near(QLineF(left, centre).length(), 0);
                const bool atRight = near(QLineF(right, centre).length(), 0);
                check(arc.sweep * winding < 0 && (atLeft || atRight),
                      "The main notch is not recessed or centred at its bend-axis crossing");
                ++centreHits[atLeft ? 0u : 1u];
                ++mainArcs;
            } else {
                check(near(arc.radius, .2) && arc.sweep * winding > 0,
                      "A DXF notch shoulder lost its R0.2 blend or was inverted");
                ++shoulders;
            }
        }
        check(mainArcs == 2 && shoulders == 4 && centreHits == std::array{1, 1} &&
                  (!horizontal || wideMouthPoints == 4),
              "A DXF notch does not have one main arc and two shoulders at each end");
    };
    checkExterior(ui::prepareDxfBendNotches(flat, 2), 1, {0, 20}, {100, 20});
    auto reversed = flat;
    auto reversedProfile = std::make_shared<application::FlatCutProfile>(*profile);
    reversed.cutProfile = reversedProfile;
    auto &reversedVertices = reversedProfile->loops.front().vertices;
    std::reverse(reversedVertices.begin(), reversedVertices.end());
    std::swap(reversed.bends.front().start, reversed.bends.front().end);
    checkExterior(ui::prepareDxfBendNotches(reversed, 2), -1, {0, 20}, {100, 20});

    auto oblique = flat;
    auto obliqueProfile = std::make_shared<application::FlatCutProfile>(*profile);
    oblique.cutProfile = obliqueProfile;
    obliqueProfile->loops.front().vertices[2].point.x += 20;
    obliqueProfile->loops.front().vertices[3].point.x += 20;
    oblique.bends.front().start.x = 10;
    oblique.bends.front().end.x = 110;
    checkExterior(ui::prepareDxfBendNotches(oblique, 2), 1, {10, 20}, {110, 20});

    QTemporaryDir output;
    check(output.isValid(), "Cannot create a DXF notch test folder");
    const auto originalPath = output.filePath("outline.dxf");
    const auto notchPath = output.filePath("notches.dxf");
    const ui::FlatDxfOptions options{false, {}, 0, 0, 2.};
    check(ui::writeFlatDxf(originalPath, flat, {false, {}, 0}).isEmpty() &&
              ui::writeFlatDxf(notchPath, flat, options).isEmpty(),
          "Cannot export the original and the notched DXF cut contours");
    const auto notched = readDxfTestFile(notchPath);
    const auto outline = dxfGeometryEntities(notched, QStringLiteral("0"));
    const auto original = dxfGeometryEntities(readDxfTestFile(originalPath), QStringLiteral("0"));
    const auto entityCount = [&](const char *name) {
        return std::count_if(outline.begin(), outline.end(), [&](const QString &entity) {
            return entity.startsWith(QLatin1String(name));
        });
    };
    check(outline.size() == 13 && entityCount("ARC\n") == 6 && entityCount("LINE\n") == 6 &&
              outline.back() == original.back() && outline.back().startsWith("CIRCLE\n") &&
              !notched.contains("\nBEND\r\n"),
          "DXF notches added disconnected cuts, an engraving layer, or changed the original hole");

    const auto rejected = [&](const application::FlatPatternInfo &invalid, const char *description,
                              bool requiresBendId = true) {
        const auto layout = ui::prepareDxfBendNotches(invalid, 2);
        check(!layout.exterior && (!requiresBendId || layout.limitingBend.has_value()),
              description);
        check(!ui::writeFlatDxf(notchPath, invalid, options).isEmpty() &&
                  readDxfTestFile(notchPath) == notched,
              "A rejected notch case partially overwrote the last good export");
    };
    auto nearCorner = flat;
    nearCorner.bends.front().start.y = nearCorner.bends.front().end.y = .8;
    rejected(nearCorner, "A notch may not cross a vertex of the plate");
    auto interiorEnd = flat;
    interiorEnd.bends.front().end.x = 70;
    rejected(interiorEnd, "A bend ending within the plate cannot receive two exterior notches");
    auto overlapping = flat;
    overlapping.bends.push_back({4, {0, 21, 0}, {100, 21, 0}, {}, 1, 1, 2, .5, 5});
    rejected(overlapping, "Overlapping end notches should be rejected");
    auto obstructed = flat;
    auto obstructedProfile = std::make_shared<application::FlatCutProfile>(*profile);
    obstructedProfile->loops.push_back({{}, {1.1, 20, 0}, .3});
    obstructed.cutProfile = obstructedProfile;
    rejected(obstructed, "A notch reaching a through hole should be rejected");
    auto curved = flat;
    auto curvedProfile = std::make_shared<application::FlatCutProfile>();
    curvedProfile->loops = {{{}, {50, 20, 0}, 20}};
    curved.cutProfile = curvedProfile;
    rejected(curved, "A notch on a curved receiving edge should be rejected", false);
    check(!ui::prepareDxfBendNotches(flat, 0).exterior &&
              !ui::writeFlatDxf(notchPath, flat, {false, {}, 0, 0, 0.}).isEmpty() &&
              readDxfTestFile(notchPath) == notched,
          "An invalid notch diameter was applied or overwrote the last good export");
}

void checkDxfMeasurements() {
    auto pattern = std::make_shared<LateBuilder::Snapshot>();
    auto profile = std::make_shared<application::FlatCutProfile>();
    profile->loops = {
        {{{{0, 0, 0}}, {{120, 0, 0}}, {{120, 80, 0}}, {{0, 80, 0}}}, {}, 0},
        {{}, {30, 20, 0}, 6},
        {{}, {70, 20, 0}, 7},
        {{{{110, 54, 0}, -1}, {{90, 54, 0}}, {{90, 66, 0}, -1}, {{110, 66, 0}}}, {}, 0}};
    pattern->data.cutProfile = profile;
    pattern->data.bends = {{0, {0, 40, 0}, {120, 40, 0}, {}, 1, 1, 2, .5, 5}};
    ui::FlatDxfPreview view;
    auto palette = view.palette();
    palette.setColor(QPalette::Base, Qt::white);
    view.setPalette(palette);
    view.resize(720, 480);
    view.show();
    view.setPattern(pattern);
    view.setBends(true, Qt::red);
    QString result;
    QObject::connect(&view, &ui::FlatDxfPreview::measurementChanged, &view,
                     [&](const QString &value) {
                         result = QTextDocumentFragment::fromHtml(value).toPlainText();
                     });
    view.setMeasuring(true);
    const auto click = [&](double x, double y, Qt::KeyboardModifiers modifiers = Qt::NoModifier) {
        const auto position = view.mapFromScene(QPointF(x, -y));
        QMouseEvent press(QEvent::MouseButtonPress, QPointF(position),
                          QPointF(view.viewport()->mapToGlobal(position)), Qt::LeftButton,
                          Qt::LeftButton, modifiers);
        QApplication::sendEvent(view.viewport(), &press);
    };
    const auto formatted = [](double value) {
        return QString::fromStdString(application::formatMeasurement(value));
    };
    const auto move = [&](double x, double y) {
        const auto position = view.mapFromScene(QPointF(x, -y));
        QMouseEvent event(QEvent::MouseMove, QPointF(position),
                          QPointF(view.viewport()->mapToGlobal(position)), Qt::NoButton,
                          Qt::NoButton, Qt::NoModifier);
        QApplication::sendEvent(view.viewport(), &event);
    };
    const auto hasInk = [&](QColor ink, std::optional<QPoint> near = {}) {
        const auto frame = view.viewport()->grab().toImage();
        const auto area = near ? QRect(*near - QPoint(2, 2), QSize(5, 5)).intersected(frame.rect())
                               : frame.rect();
        for (int y = area.top(); y <= area.bottom(); ++y)
            for (int x = area.left(); x <= area.right(); ++x) {
                const auto color = frame.pixelColor(x, y);
                if (std::abs(color.red() - ink.red()) < 15 &&
                    std::abs(color.green() - ink.green()) < 15 &&
                    std::abs(color.blue() - ink.blue()) < 15)
                    return true;
            }
        return false;
    };
    const QColor xInk("#b91c1c"), yInk("#047857"), radialInk("#9a531e");
    move(50, 33);
    const auto bendHit = view.mapFromScene(QPointF(50, -40));
    const auto farEdge = view.mapFromScene(QPointF(50, -80));
    check(hasInk(xInk, view.mapFromScene(QPointF(0, -33))) && hasInk(yInk, bendHit) &&
              !hasInk(yInk, farEdge),
          "DXF quick spans did not follow the axis colours or stop at the visible bend");
    view.setBends(false, Qt::red);
    move(50, 33);
    check(hasInk(yInk, view.mapFromScene(QPointF(50, -80))),
          "DXF quick span did not reach the cut edge after hiding bends");
    view.setBends(true, Qt::red, 2);
    move(50, 33);
    check(!hasInk(yInk, bendHit) && hasInk(yInk, farEdge),
          "DXF ruler snapped to the omitted middle of the bend axis");
    move(8, 33);
    check(hasInk(yInk, view.mapFromScene(QPointF(8, -40))) &&
              !hasInk(yInk, view.mapFromScene(QPointF(8, -80))),
          "DXF ruler ignored an actual short bend mark");
    view.setBends(true, Qt::red);
    click(50, 0);
    move(50, 33);
    check(!hasInk(yInk, view.mapFromScene(QPointF(50, -40))),
          "DXF quick spans obscured an unfinished click measurement");
    QKeyEvent resetQuick(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QApplication::sendEvent(&view, &resetQuick);
    move(36, 20);
    check(hasInk(radialInk), "DXF quick diameter did not appear after resetting the ruler");
    QEvent leave(QEvent::Leave);
    QApplication::sendEvent(&view, &leave);
    check(!hasInk(radialInk), "DXF quick diameter remained after leaving the preview");
    click(100, 44);
    check(result == QStringLiteral("R%1 мм").arg(formatted(10)), "Incorrect DXF arc radius");
    click(100.5, 54.5);
    click(99.5, 66.5);
    check(result.startsWith(formatted(12)) &&
              result.contains(QStringLiteral("ΔX %1").arg(formatted(0))),
          "DXF arc centres did not snap");
    click(100.7, 75.6, Qt::ShiftModifier);
    click(99.4, 44.4);
    check(result.startsWith(formatted(32)) &&
              result.contains(QStringLiteral("ΔX %1").arg(formatted(0))),
          "DXF quadrants did not snap to the two extremes of the slot");
    const auto slotLength = result;
    click(100, 56, Qt::ShiftModifier);
    check(result == slotLength, "A quadrant outside the actual arc became selectable");
    click(36, 20);
    check(result == QStringLiteral("Ø%1 мм").arg(formatted(12)), "Incorrect DXF bore diameter");
    view.setDimensionDecimals(3);
    check(result == QStringLiteral("Ø12 мм"),
          "Higher precision added trailing zeros to an integer bore diameter");
    view.setDimensionDecimals(application::defaultDimensionDecimalPlaces);
    check(result == QStringLiteral("Ø12 мм"), "Bore pick was lost on precision change");
    click(30, 20);
    click(70, 20);
    check(result.startsWith(formatted(40)) && result.contains(QStringLiteral("ΔX")),
          "DXF hole centres did not snap");
    click(50, 0);
    click(85, 40);
    check(result == QStringLiteral("Между линиями %1 мм").arg(formatted(40)),
          "DXF bend clearance is not perpendicular");
    click(50, 0, Qt::ShiftModifier);
    click(85, 40, Qt::ShiftModifier);
    check(result.contains(QStringLiteral("ΔX")) && !result.startsWith(QStringLiteral("≈")),
          "Shift did not select exact points on DXF lines");
    click(30, 20);
    click(50, 0);
    check(result == QStringLiteral("До линии %1 мм").arg(formatted(20)),
          "DXF point-to-edge measurement is incorrect");
    QKeyEvent escape(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QApplication::sendEvent(&view, &escape);
    check(!result.contains(formatted(20)), "Escape did not clear the measurement");
    view.setBends(false, Qt::red);
    click(50, 0);
    const auto waitingForSecond = result;
    click(85, 40);
    check(result == waitingForSecond, "A blank click changed the active measurement");
    click(85, 40, Qt::AltModifier);
    check(result.startsWith(QStringLiteral("До линии ≈")), "Alt did not select a free point");
    const auto approximate = result;
    click(85, 40, Qt::ShiftModifier);
    check(result == approximate, "Shift alone selected a free point");
    click(85, 40, Qt::ControlModifier);
    click(50, 0);
    check(result == approximate, "Ctrl did not select a free point");

    auto marking = pattern->info();
    auto &bend = marking.bends.front();
    bend.start = {-10, 20, 0};
    bend.end = {130, 20, 0};
    const auto checkMarking = [&](std::initializer_list<std::array<double, 2>> expected) {
        const auto segments = ui::dxfBendLines(marking);
        check(segments.size() == expected.size(), "Incorrect clipped DXF segment count");
        std::size_t i = 0;
        for (const auto &ends : expected) {
            const auto &line = segments[i++];
            check(std::abs(line.x1() - ends[0]) < 1.e-8 && std::abs(line.x2() - ends[1]) < 1.e-8 &&
                      line.y1() == bend.start.y && line.y2() == bend.end.y,
                  "Clipped DXF marking shifted or has the wrong edge clearance");
        }
    };
    checkMarking({{.3, 23.7}, {36.3, 62.7}, {77.3, 119.7}}); // Round holes.
    bend.start.y = bend.end.y = 60;
    checkMarking({{.3, 89.7}, {110.3, 119.7}}); // Slot with circular ends.
    bend.start.y = bend.end.y = 50;
    checkMarking({{.3, 99.7 - std::sqrt(84.)}, {100.3 + std::sqrt(84.), 119.7}});
    bend.start.y = bend.end.y = 44;
    checkMarking({{.3, 99.7}, {100.3, 119.7}}); // Tangent to the slot.
    bend.start.y = bend.end.y = 0;
    checkMarking({}); // Coincides with the cut edge.
    auto notched = std::make_shared<application::FlatCutProfile>();
    notched->loops = {{{{{0, 0, 0}},
                        {{120, 0, 0}},
                        {{120, 80, 0}},
                        {{110, 80, 0}},
                        {{60, 30, 0}},
                        {{10, 80, 0}},
                        {{0, 80, 0}}},
                       {},
                       0}};
    marking.cutProfile = notched;
    bend.start = {20, 40, 0};
    bend.end = {100, 40, 0};
    checkMarking({{20, 49.7}, {70.3, 100}}); // Oblique notch and endpoints inside the material.

    // The slot has clockwise semicircles. Add a counterclockwise arc crossing 0°.
    auto exportProfile = std::make_shared<application::FlatCutProfile>(*profile);
    exportProfile->loops.push_back(
        {{{{130, 0, 0}, std::sqrt(2.) - 1}, {{140, 10, 0}}, {{130, 10, 0}}}, {}, 0});
    auto exportInfo = pattern->info();
    exportInfo.cutProfile = std::move(exportProfile);
    QTemporaryDir output;
    check(output.isValid(), "Cannot create a primitive DXF test folder");
    QFile exported(output.filePath("primitives.dxf"));
    check(ui::writeFlatDxf(exported.fileName(), exportInfo, {false, {}, 0}).isEmpty() &&
              exported.open(QIODevice::ReadOnly),
          "Cannot export the mixed cut profile");
    const auto primitives = unpaddedDxfTags(exported.readAll());
    check(primitives.count("\n0\nARC\n") == 3 && primitives.count("\n0\nCIRCLE\n") == 2 &&
              primitives.count("\n0\nLINE\n") == 8 &&
              primitives.count("\nAcDbArc\n50\n0\n51\n180\n") == 1 &&
              primitives.count("\nAcDbArc\n50\n180\n51\n0\n") == 1 &&
              primitives.contains("\nAcDbArc\n50\n270\n51\n") && !primitives.contains("LWPOLYLINE"),
          "DXF primitives lost the contour geometry or arc direction");

    auto rotated = std::make_shared<LateBuilder::Snapshot>();
    auto cut = std::make_shared<application::FlatCutProfile>(*profile);
    // Make the segmented datum oblique; the stock still contains holes and arcs.
    const auto turn = [](application::PointMm p) {
        return application::PointMm{100 + .6 * p.x - .8 * p.y, 20 + .8 * p.x + .6 * p.y, 0};
    };
    for (auto &loop : cut->loops) {
        loop.centre = turn(loop.centre);
        for (auto &v : loop.vertices)
            v.point = turn(v.point);
    }
    rotated->data.cutProfile = cut;
    for (std::size_t i = 0; i < 3; ++i) {
        const double x = 30. * i;
        rotated->data.bends.push_back(
            {i, turn({x, 5, 0}), turn({x + 20, 5, 0}), {}, 1, 1, 2, .5, 5});
    }
    const auto frame = ui::flatDxfFrame(rotated->info());
    const auto hole = frame.map(cut->loops[1].centre);
    check(std::abs(hole.x - 30) < 1.e-8 && std::abs(hole.y - 20) < 1.e-8,
          "Aligning the DXF datum shifted or mirrored the holes");
    auto dense = rotated->data;
    dense.bends.clear();
    for (std::size_t i = 0; i < 33; ++i) {
        const double x = 3. * i;
        dense.bends.push_back({i, turn({x, 5, 0}), turn({x + 2, 5, 0}), {}, 1, 1, 2, .5, 5});
    }
    const auto denseHole = ui::flatDxfFrame(dense).map(cut->loops[1].centre);
    check(std::abs(denseHole.x - hole.x) < 1.e-8 && std::abs(denseHole.y - hole.y) < 1.e-8,
          "The route limit disabled DXF orientation for a segmented datum");
    view.setPattern(rotated);
    const auto size = view.drawingSize();
    check(std::abs(size.width() - 120) < 1.e-8 && std::abs(size.height() - 80) < 1.e-8,
          "The preview did not use the DXF datum");
    auto unrelated = rotated->data;
    unrelated.bends.back().start.x += 1;
    unrelated.bends.back().end.x += 1;
    const auto unrotatedHole = ui::flatDxfFrame(unrelated).map(cut->loops[1].centre);
    check(unrotatedHole.x == cut->loops[1].centre.x && unrotatedHole.y == cut->loops[1].centre.y,
          "Offset parallel bends changed the DXF orientation");
    auto portrait = rotated->data;
    for (auto &b : portrait.bends) {
        b.start = {20, b.start.y, 0};
        b.end = {20, b.end.y, 0};
    }
    check(ui::flatDxfFrame(portrait).map({10, 20, 0}).x == 10,
          "A vertical datum unnecessarily rotated the drawing");
}

void checkNominalDxfCircles(const std::shared_ptr<project::ProjectFiles> &files) {
    application::FlatPatternInfo flat;
    flat.bounds.maximum = {80, 40, 0};
    flat.bends.push_back({0, {0, 24, 0}, {80, 24, 0}, {}, 1, 1, 2, .5, 5});
    const auto rectangle = [](double x0, double y0, double x1, double y1) {
        return application::FlatCutLoop{
            {{{x0, y0, 0}, 0}, {{x1, y0, 0}, 0}, {{x1, y1, 0}, 0}, {{x0, y1, 0}, 0}}};
    };
    auto profile = std::make_shared<application::FlatCutProfile>();
    profile->midThickness = true;
    profile->loops = {rectangle(0, 0, 80, 40), rectangle(35, 18, 45, 22), {{}, {60, 10, 0}, 2}};
    profile->nominalCircles = {{1, {40, 20, 0}, 5}};
    flat.cutProfile = profile;
    QTemporaryDir output;
    check(output.isValid(), "Cannot create a DXF circle test folder");
    const auto reconstructed = output.filePath("reconstructed.dxf");
    const auto circles = output.filePath("circles.dxf");
    ui::FlatDxfOptions options;
    check(ui::writeFlatDxf(reconstructed, flat, options).isEmpty(),
          "Default reconstructed DXF could not be written");
    options.nominalCircleHoles = true;
    check(ui::writeFlatDxf(circles, flat, options).isEmpty(),
          "Optional nominal circle DXF could not be written");
    const auto reconstructedBytes = readDxfTestFile(reconstructed);
    const auto circleBytes = readDxfTestFile(circles);
    const auto actualLoops = dxfGeometryEntities(reconstructedBytes, QStringLiteral("0"));
    const auto circularLoops = dxfGeometryEntities(circleBytes, QStringLiteral("0"));
    check(actualLoops.size() == 9 && circularLoops.size() == 6 &&
              actualLoops.mid(0, 4) == circularLoops.mid(0, 4) &&
              actualLoops.back() == circularLoops.back() &&
              circularLoops[4].startsWith("CIRCLE\n") &&
              unpaddedDxfTags(circleBytes).contains("\n10\n40\n20\n20\n30\n0\n40\n5\n") &&
              profile->loops[1].radiusMm == 0,
          "Nominal DXF must replace only the chosen hole with its actual centre and radius");
    check(dxfGeometryEntities(reconstructedBytes, QStringLiteral("BEND")).size() == 1 &&
              dxfGeometryEntities(circleBytes, QStringLiteral("BEND")).size() == 2,
          "Bend lines were not trimmed against the chosen cutting geometry");

    auto ordinary = std::make_shared<application::FlatCutProfile>(*profile);
    ordinary->nominalCircles.clear();
    flat.cutProfile = ordinary;
    check(!ui::writeFlatDxf(circles, flat, options).isEmpty() &&
              readDxfTestFile(circles) == circleBytes,
          "An unavailable nominal export modified the previously saved file");

    const auto sample = QString::fromUtf8(BENDING_EXAMPLE_DIR) + "/bend-90-6mm.step";
    const auto document = application::resultDocument(files->load(native(sample), {}, {}));
    check(bool(document), "Cannot open the nominal DXF project source");
    auto snapshot = std::make_shared<LateBuilder::Snapshot>();
    snapshot->data = flat;
    snapshot->data.cutProfile = profile;
    const auto bundle = output.filePath("nominal.bend");
    const application::ProjectDxf cached{
        snapshot, application::DxfExportReference{native(circles), true, "BEND", 1, 0, {}, true}};
    check(!files->save(native(bundle), *document, {}, {}, {},
                       {core::SheetMaterial::MildSteel, .5, 1}, {}, cached),
          "Cannot save the nominal DXF project cache");
    ui::ImportController controller(files, [](auto, auto) { return QString{}; });
    controller.open(native(bundle));
    wait([&] { return !controller.hasWork(); });
    check(controller.dxfFlatPattern() && controller.dxfExport(),
          "The nominal DXF project did not reopen with an export reference");
    ui::FlatDxfDialog dialog(controller, nullptr, bundle, nullptr);
    dialog.show();
    auto *nominal = dialog.findChild<QCheckBox *>("flatDxfNominalCircleHoles");
    auto *folder = dialog.findChild<QPushButton *>("flatDxfOpenFolder");
    auto *status = dialog.findChild<QLabel *>("flatDxfStatus");
    const auto *preview = dialog.findChild<ui::FlatDxfPreview *>("flatDxfPreview");
    check(nominal && !nominal->isChecked() && preview && !preview->usesNominalCircleHoles() &&
              folder && folder->isVisible() &&
              folder->text() == QStringLiteral("Папка последнего DXF") && status &&
              !status->text().contains(QStringLiteral("DXF сохранён")),
          "Reopening the project must show the calculated contour and offer the last DXF folder");
    auto *saveDxf = dialog.findChild<QPushButton *>("flatDxfSave");
    check(controller.dxfFlatPattern()->info().thicknessMm == 0 && saveDxf && saveDxf->isEnabled(),
          "The reopened DXF fixture must have only the recognized source thickness");
    saveDxf->click();
    auto *picker = dialog.findChild<QFileDialog *>("flatDxfFileDialog");
    check(picker && picker->isVisible() &&
              QFileInfo(picker->selectedFiles().value(0)).fileName() ==
                  QStringLiteral("nominal — развёртка 6 мм.dxf"),
          "Reopened DXF did not suggest a filename with the recognized thickness");
    picker->reject();
    nominal->setChecked(true);
    wait([&] {
        return status->text() == QStringLiteral("Содержимое сохранённого DXF не подтверждено.");
    });
    check(preview->usesNominalCircleHoles() && folder->isVisible() &&
              folder->text() == QStringLiteral("Папка последнего DXF"),
          "The legacy DXF reference was lost or incorrectly verified");
    nominal->setChecked(false);
    check(QFile::remove(circles), "Cannot remove the export to exercise the missing-file warning");
    folder->click();
    const auto *missing = dialog.findChild<QMessageBox *>("flatDxfMissingFile");
    check(missing && missing->isVisible(), "The last DXF action did not report a missing file");
}

void checkRememberedDxfMarking(const std::shared_ptr<project::ProjectFiles> &files) {
    constexpr auto modeKey = "flatDxf/bendMode";
    const auto settingsPath = ui::preferences()->fileName();
    const auto example = QString::fromUtf8(BENDING_EXAMPLE_DIR);
    ui::ImportController controller(files, [](auto, auto) { return QString{}; });
    const auto open = [&](const QString &path) {
        controller.open(native(path));
        wait([&] { return !controller.hasWork(); });
        check(bool(controller.session().document()), "Cannot open the DXF marking fixture");
    };
    const auto marking = [](const QDialog &dialog) {
        auto *mode = dialog.findChild<QComboBox *>("flatDxfBendMode");
        check(mode, "Missing DXF marking selector");
        return mode;
    };
    const auto bend = example + "/profiled-bend-6mm.step";
    open(bend);
    auto previousMode = 1;
    for (const int chosen : {0, 1, 2, 3}) {
        ui::FlatDxfDialog dialog(controller, nullptr, bend, nullptr);
        auto *mode = marking(dialog);
        check(mode->isEnabled() && mode->currentData().toInt() == previousMode,
              "Reopening DXF did not restore the last selected marking");
        const auto stored = ui::preferences()->value(modeKey);
        mode->setCurrentIndex(chosen == 0 ? 1 : chosen - 1);
        check(ui::preferences()->value(modeKey) == stored,
              "Programmatic selection replaced the user's preferred marking");
        QKeyEvent key(QEvent::KeyPress, chosen == 0 ? Qt::Key_Up : Qt::Key_Down, Qt::NoModifier);
        QApplication::sendEvent(mode, &key);
        QFile persisted(settingsPath);
        check(mode->currentData().toInt() == chosen &&
                  persisted.open(QIODevice::ReadOnly | QIODevice::Text) &&
                  persisted.readAll().contains("bendMode=" + QByteArray::number(chosen) + '\n') &&
                  !controller.dxfExport(),
              "User selection did not persist the marking on disk without exporting");
        previousMode = chosen;
    }

    const auto plate = example + "/plate-mm.step";
    open(plate);
    {
        ui::FlatDxfDialog dialog(controller, nullptr, plate, nullptr);
        check(!marking(dialog)->isEnabled() && marking(dialog)->currentData().toInt() == 0 &&
                  ui::preferences()->value(modeKey, -1).toInt() == previousMode,
              "The planar part did not suppress marking or overwrote the preference");
    }

    QTemporaryDir output;
    check(output.isValid(), "Cannot create a DXF marking test folder");
    const auto document =
        application::resultDocument(files->load(native(example + "/bend-90-6mm.step"), {}, {}));
    auto snapshot = std::make_shared<LateBuilder::Snapshot>();
    auto profile = std::make_shared<application::FlatCutProfile>();
    profile->loops = {{{{{0, 0, 0}}, {{100, 0, 0}}, {{100, 40, 0}}, {{0, 40, 0}}}}};
    snapshot->data.cutProfile = profile;
    snapshot->data.bends = {{0, {0, 20, 0}, {100, 20, 0}, {}, 1, 1, 2, .5, 5}};
    const auto saved = output.filePath("solid-lines.dxf");
    const auto bundle = output.filePath("solid-lines.bend");
    check(document && ui::writeFlatDxf(saved, snapshot->info(), {}).isEmpty() &&
              !files->save(
                  native(bundle), *document, {}, {}, {}, {core::SheetMaterial::MildSteel, .5, 1},
                  {},
                  application::ProjectDxf{
                      snapshot, application::DxfExportReference{native(saved), true, "BEND"}}),
          "Cannot save the previous DXF marking fixture");
    open(bundle);
    {
        ui::FlatDxfDialog dialog(controller, nullptr, bundle, nullptr);
        dialog.show();
        const auto *folder = dialog.findChild<QPushButton *>("flatDxfOpenFolder");
        const auto *status = dialog.findChild<QLabel *>("flatDxfStatus");
        check(marking(dialog)->currentData().toInt() == previousMode && folder &&
                  folder->isVisible() && folder->text() == QStringLiteral("Папка последнего DXF") &&
                  status && status->text() != QStringLiteral("DXF сохранён."),
              "Opening a different part lost the preference or misreported its old DXF");
    }
    ui::preferences()->remove(modeKey);
}

void checkPlanarDxf(ui::MainWindow &window) {
    window.setFlatPatternBuilder(std::make_shared<cad::FlatPatternBuilder>());
    window.openStep(QString::fromUtf8(BENDING_EXAMPLE_DIR) + "/plate-mm.step");
    auto &controller = window.importController();
    wait([&] { return !controller.hasWork(); });
    auto *action = window.findChild<QToolButton *>("flatDxfStageButton");
    const auto *editRadius = window.findChild<QAbstractButton *>("editModelBendRadius");
    const auto *flatView = window.findChild<QAbstractButton *>("showFlatPattern");
    check(action && action->isEnabled() &&
              action->accessibleName().contains(QStringLiteral("Деталь без гибов")) &&
              !controller.session().hasPartInputs() &&
              !window.findChild<QDialog *>("partInputDialog") && editRadius &&
              !editRadius->isVisible() && flatView && !flatView->isVisible(),
          "Planar DXF was unavailable without material or not labelled");
    action->click();
    wait([&] { return !controller.hasWork(); });
    auto *dialog = window.findChild<QDialog *>("flatDxfDialog");
    check(dialog && controller.flatPattern() && controller.flatPattern()->info().cutProfile,
          "Opening planar DXF did not prepare a cutting profile");
    auto *preview = dialog->findChild<ui::FlatDxfPreview *>("flatDxfPreview");
    auto *bendMode = dialog->findChild<QComboBox *>("flatDxfBendMode");
    auto *markCount = dialog->findChild<QSpinBox *>("flatDxfBendMarkCount");
    auto *diameter = dialog->findChild<QDoubleSpinBox *>("flatDxfBendNotchDiameter");
    auto *layer = dialog->findChild<QLineEdit *>("flatDxfBendLayer");
    auto *nominalHoles = dialog->findChild<QCheckBox *>("flatDxfNominalCircleHoles");
    check(preview && !preview->drawingSize().isEmpty() && bendMode && !bendMode->isEnabled() &&
              bendMode->currentIndex() == 0 && markCount && !markCount->isVisible() && diameter &&
              !diameter->isVisible() && layer && !layer->isEnabled() && nominalHoles &&
              !nominalHoles->isVisible() &&
              !dialog->findChild<QToolButton *>("flatDxfColor")->isEnabled() &&
              dialog->findChild<QPushButton *>("flatDxfMeasure")->isEnabled() &&
              dialog->findChild<QPushButton *>("flatDxfFit")->isEnabled() &&
              dialog->findChild<QPushButton *>("flatDxfSave")->isEnabled(),
          "Planar DXF preview or bending controls are in the wrong state");
    dialog->findChild<QPushButton *>("flatDxfSave")->click();
    auto *picker = dialog->findChild<QFileDialog *>("flatDxfFileDialog");
    check(picker && picker->isVisible() &&
              QFileInfo(picker->selectedFiles().value(0)).fileName() ==
                  QStringLiteral("plate-mm — развёртка 2 мм.dxf"),
          "Planar DXF did not suggest a filename with the recognized thickness");
    picker->reject();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    auto *quantity = dialog->findChild<QSpinBox *>("flatDxfQuantity");
    check(quantity && quantity->value() == 0 && quantity->isEnabled(),
          "Direct planar DXF does not offer an optional batch quantity");
    quantity->setValue(5);
    dialog->findChild<QPushButton *>("flatDxfSave")->click();
    picker = dialog->findChild<QFileDialog *>("flatDxfFileDialog");
    check(picker && controller.session().partQuantity() == 5 &&
              QFileInfo(picker->selectedFiles().value(0)).fileName() ==
                  QStringLiteral("plate-mm — развёртка 2 мм — 5 шт.dxf"),
          "Direct planar DXF did not use the project quantity");
    picker->reject();
    quantity->setValue(0);
    QTemporaryDir output;
    check(output.isValid(), "Cannot create planar DXF output folder");
    QFile dxf(output.filePath("plate.dxf"));
    check(ui::writeFlatDxf(dxf.fileName(), controller.flatPattern()->info(), {}).isEmpty() &&
              dxf.open(QIODevice::ReadOnly),
          "Cannot write planar DXF");
    const auto bytes = unpaddedDxfTags(dxf.readAll());
    check(bytes.contains("\n8\n0\n100\nAcDbLine\n") && !bytes.contains("\nBEND\n"),
          "Planar DXF contains a bend layer");

    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    auto settings = ui::preferences();
    const auto previousFolder = settings->value("flatDxf/lastDirectory");
    auto *group = dialog->findChild<QCheckBox *>("flatDxfGroupByThickness");
    check(group && group->isEnabled() && !group->isChecked() &&
              group->toolTip().contains(QStringLiteral("«2 мм (Ст-3)»")) &&
              group->toolTip().contains(QStringLiteral("«2 мм»")),
          "DXF grouping must be off by default and explain both folder names");
    group->click();
    {
        QFile persisted(settings->fileName());
        check(ui::preferences()->value("flatDxf/groupByThickness").toBool() &&
                  persisted.open(QIODevice::ReadOnly | QIODevice::Text) &&
                  persisted.readAll().contains("groupByThickness=true\n"),
              "DXF grouping preference was not saved on selection");
    }

    const auto selectedPath = output.filePath("operator-name.dxf");
    const auto groupedPath = output.filePath(QStringLiteral("2 мм/operator-name.dxf"));
    {
        QFile rootFile(selectedPath);
        check(rootFile.open(QIODevice::WriteOnly) && rootFile.write("root file") == 9,
              "Cannot create the existing file in the selected root");
    }
    const auto selectGroupedPath = [&](const QString &path) {
        dialog->findChild<QPushButton *>("flatDxfSave")->click();
        auto *groupedPicker = dialog->findChild<QFileDialog *>("flatDxfFileDialog");
        check(groupedPicker && groupedPicker->isVisible() &&
                  groupedPicker->testOption(QFileDialog::DontConfirmOverwrite),
              "Grouped DXF must check the final file instead of the selected root");
#ifndef Q_OS_MACOS
        check(!groupedPicker->testOption(QFileDialog::DontUseNativeDialog),
              "Grouping DXF should keep the standard save dialog");
#endif
        groupedPicker->selectFile(path);
        wait([&] { return groupedPicker->selectedFiles().value(0) == path; });
        QMetaObject::invokeMethod(groupedPicker, "accept", Qt::DirectConnection);
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    };
    selectGroupedPath(selectedPath);
    const auto exported = readDxfTestFile(groupedPath);
    check(!exported.isEmpty() && readDxfTestFile(selectedPath) == "root file" &&
              controller.dxfExport() && controller.dxfExport()->path == native(groupedPath) &&
              QFileInfo(ui::suggestedFlatDxfPath("plate-mm.step")).absolutePath() ==
                  QFileInfo(selectedPath).absolutePath(),
          "Grouped DXF lost the entered name, touched the root file, or remembered the wrong path");

    {
        QFile existing(groupedPath);
        check(existing.open(QIODevice::WriteOnly | QIODevice::Truncate) &&
                  existing.write("previous export") == 15,
              "Cannot replace the controlled DXF overwrite fixture");
    }
    selectGroupedPath(selectedPath);
    auto *confirm = dialog->findChild<QMessageBox *>("flatDxfFileDialog");
    check(confirm && confirm->isVisible() && readDxfTestFile(groupedPath) == "previous export",
          "A grouped export overwrote the DXF before confirmation");
    confirm->button(QMessageBox::No)->click();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    check(readDxfTestFile(groupedPath) == "previous export",
          "Declining replacement modified the grouped DXF");
    selectGroupedPath(selectedPath);
    confirm = dialog->findChild<QMessageBox *>("flatDxfFileDialog");
    check(confirm && confirm->isVisible(), "The grouped overwrite dialog did not reopen");
    confirm->button(QMessageBox::Yes)->click();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    check(readDxfTestFile(groupedPath) == exported && readDxfTestFile(selectedPath) == "root file",
          "Confirmed replacement did not update only the final grouped DXF");

    check(QDir(output.path()).mkdir("blocked"), "Cannot create the blocked DXF root");
    const auto blockingPath = output.filePath(QStringLiteral("blocked/2 мм"));
    {
        QFile blockingFile(blockingPath);
        check(blockingFile.open(QIODevice::WriteOnly) && blockingFile.write("block") == 5,
              "Cannot create a file blocking the thickness folder");
    }
    const auto blockedPath = output.filePath("blocked/operator-name.dxf");
    const auto previousExport = controller.dxfExport();
    selectGroupedPath(blockedPath);
    const auto *status = dialog->findChild<QLabel *>("flatDxfStatus");
    check(status && status->text().contains(QDir::toNativeSeparators(blockingPath)) &&
              !QFileInfo::exists(blockedPath) && readDxfTestFile(blockingPath) == "block" &&
              controller.dxfExport() && controller.dxfExport()->path == previousExport->path &&
              controller.dxfExport()->sha256 == previousExport->sha256,
          "Folder creation failure modified the DXF or discarded the previous export");

    const auto directoryTarget = output.filePath(QStringLiteral("2 мм/folder.dxf"));
    check(QDir(QFileInfo(directoryTarget).absolutePath()).mkdir("folder.dxf"),
          "Cannot create a directory occupying a DXF destination");
    selectGroupedPath(output.filePath("folder.dxf"));
    check(QFileInfo(directoryTarget).isDir() &&
              status->text().contains(QDir::toNativeSeparators(directoryTarget)) &&
              !dialog->findChild<QMessageBox *>("flatDxfFileDialog"),
          "A directory at the grouped destination prompted to replace it");

    {
        QFile existing(groupedPath);
        check(existing.open(QIODevice::WriteOnly | QIODevice::Truncate) &&
                  existing.write("unchanged") == 9,
              "Cannot write the fixture for closing during overwrite confirmation");
    }
    selectGroupedPath(selectedPath);
    QPointer<QMessageBox> closing = dialog->findChild<QMessageBox *>("flatDxfFileDialog");
    check(closing && closing->isVisible(), "There is no grouped overwrite confirmation to close");
    dialog->reject();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    check(closing.isNull() && readDxfTestFile(groupedPath) == "unchanged",
          "Closing the DXF preview left a confirmation or wrote the pending export");
    action->click();
    dialog = window.findChild<QDialog *>("flatDxfDialog");
    group = dialog ? dialog->findChild<QCheckBox *>("flatDxfGroupByThickness") : nullptr;
    check(group && group->isChecked(), "Reopening DXF lost the grouping preference");
    const auto inGroup = output.filePath(QStringLiteral("2 мм/already-sorted.dxf"));
    check(!saveUiExport(*dialog, "flatDxfSave", "flatDxfFileDialog", inGroup).isEmpty() &&
              !QFileInfo::exists(output.filePath(QStringLiteral("2 мм/2 мм"))),
          "Saving directly in a thickness folder nested another thickness folder");
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);

    check(controller.setPartMaterialGrade(controller.session().revision(), "Ст-3"),
          "Cannot set the grade for grouped DXF export");
    selectGroupedPath(selectedPath);
    const auto gradePath = output.filePath(QStringLiteral("2 мм (Ст-3)/operator-name.dxf"));
    check(readDxfTestFile(gradePath) == exported && readDxfTestFile(groupedPath) == "unchanged" &&
              controller.dxfExport() && controller.dxfExport()->path == native(gradePath) &&
              QFileInfo(ui::suggestedFlatDxfPath("plate-mm.step")).absolutePath() == output.path(),
          "Grade grouping did not use a separate folder or remember the common root");
    check(controller.setPartMaterialGrade(controller.session().revision(), {}),
          "Cannot clear the current grade");
    const auto clearedGradePath = output.filePath(QStringLiteral("2 мм/no-grade.dxf"));
    selectGroupedPath(output.filePath("no-grade.dxf"));
    check(readDxfTestFile(clearedGradePath) == exported,
          "Clearing the grade did not restore thickness-only grouping");

    group->click();
    const auto directPath = output.filePath("direct.dxf");
    check(!saveUiExport(*dialog, "flatDxfSave", "flatDxfFileDialog", directPath).isEmpty() &&
              !QFileInfo::exists(output.filePath(QStringLiteral("2 мм/direct.dxf"))),
          "Disabling thickness grouping still routed the DXF into a subfolder");
    dialog->reject();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    settings->remove("flatDxf/groupByThickness");
    if (previousFolder.isValid())
        settings->setValue("flatDxf/lastDirectory", previousFolder);
    else
        settings->remove("flatDxf/lastDirectory");
    settings->sync();
}

void clickSketch(QWidget *canvas, double x, double y, Qt::KeyboardModifiers modifiers = {},
                 Qt::MouseButton button = Qt::LeftButton) {
    const QPointF point(canvas->width() / 2. + x, canvas->height() / 2. + y);
    const QPointF global = canvas->mapToGlobal(point.toPoint());
    QMouseEvent down(QEvent::MouseButtonPress, point, global, button, button, modifiers);
    QMouseEvent up(QEvent::MouseButtonRelease, point, global, button, Qt::NoButton, modifiers);
    QApplication::sendEvent(canvas, &down);
    QApplication::sendEvent(canvas, &up);
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
}

void moveSketch(QWidget *canvas, QPointF offset, Qt::KeyboardModifiers modifiers = {}) {
    const auto point = QPointF(canvas->width() / 2., canvas->height() / 2.) + offset;
    QMouseEvent motion(QEvent::MouseMove, point, canvas->mapToGlobal(point.toPoint()), Qt::NoButton,
                       Qt::NoButton, modifiers);
    QApplication::sendEvent(canvas, &motion);
}

bool sketchPreviewChanged(const QImage &before, const QImage &after, const QRectF &region) {
    const auto pixelRegion = QRectF(region.topLeft() * after.devicePixelRatio(),
                                    region.size() * after.devicePixelRatio())
                                 .toAlignedRect()
                                 .intersected(after.rect());
    for (int y = pixelRegion.top(); y <= pixelRegion.bottom(); ++y)
        for (int x = pixelRegion.left(); x <= pixelRegion.right(); ++x)
            if (before.pixelColor(x, y) != after.pixelColor(x, y))
                return true;
    return false;
}

QWidget *showAlignmentSketch(ui::SheetProfileDialog &editor, double thicknessMm) {
    auto *canvas = editor.findChild<QWidget *>("sheetProfileCanvas");
    auto *thickness = editor.findChild<QDoubleSpinBox *>("sheetProfileThickness");
    auto *radius = editor.findChild<QDoubleSpinBox *>("sheetProfileDefaultRadius");
    check(canvas && thickness && radius, "Cannot access the sketch alignment fixture");
    // Keep the drawing transform steady while the panel adds profile rows and the summary wraps.
    canvas->setFixedSize(520, 350);
    auto palette = canvas->palette();
    palette.setColor(QPalette::Base, Qt::white);
    palette.setColor(QPalette::Highlight, QColor(0, 40, 100));
    canvas->setPalette(palette);
    editor.resize(920, 560);
    editor.show();
    thickness->setValue(thicknessMm);
    radius->setValue(2.);
    QApplication::processEvents();
    return canvas;
}

QTransform sketchProjection(const ui::SheetProfileDialog &editor, QPointF start, QPointF firstTip) {
    const double scale = QLineF(start, firstTip).length() / editor.profile().flangeMm.front();
    QTransform placement;
    placement.translate(start.x(), start.y());
    placement.scale(scale, -scale);
    placement.rotateRadians(editor.orientationRadians());
    return placement;
}

void pressSketchKey(QWidget *widget, int key, Qt::KeyboardModifiers modifiers = {}) {
    QPointer<QWidget> receiver(widget);
    QKeyEvent down(QEvent::KeyPress, key, modifiers);
    QApplication::sendEvent(widget, &down);
    if (receiver) {
        QKeyEvent up(QEvent::KeyRelease, key, modifiers);
        QApplication::sendEvent(receiver, &up);
    }
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
}

void checkSketchReferenceAlignment() {
    enum class Mode { Height, Column, ForcedAngle };
    const QColor sketchBackground(0xed, 0xf0, 0xf2);
    for (auto mode : {Mode::Height, Mode::Column, Mode::ForcedAngle}) {
        ui::SheetProfileDialog editor(std::nullopt, {}, QStringLiteral("Привязка профиля"));
        auto *canvas = showAlignmentSketch(editor, 4.);

        const auto sample = [](const QImage &image, QPointF point) {
            return image.pixelColor((point * image.devicePixelRatio()).toPoint());
        };
        check(sample(canvas->grab().toImage(), {18., canvas->height() - 18.}) == sketchBackground,
              "The sketch did not show the neutral background in the light palette");

        const QPointF reference(-100., 35.);
        clickSketch(canvas, reference.x(), reference.y());
        clickSketch(canvas, 0., 35.);
        clickSketch(canvas, 0., -50.);
        const auto before = editor.profile();
        check(before.flangeMm.size() == 2 && before.bends.front().angleDeg == 90.,
              "Cannot draw the L-shaped reference fixture");

        const bool alignColumn = mode == Mode::Column;
        const QPointF target = alignColumn ? QPointF(-96., -114.) : QPointF(105., 31.);
        const auto modifiers = mode == Mode::ForcedAngle ? Qt::ShiftModifier : Qt::NoModifier;
        const QPointF centre(canvas->width() / 2., canvas->height() / 2.);
        moveSketch(canvas, target, modifiers);
        const auto freePreview = canvas->grab().toImage();
        moveSketch(canvas, reference);
        moveSketch(canvas, target, modifiers);
        const auto referencePreview = canvas->grab().toImage();
        check(editor.profile() == before, "Hovering the reference changed the accepted sketch");

        if (mode == Mode::ForcedAngle) {
            check(!sketchPreviewChanged(freePreview, referencePreview,
                                        QRectF(centre + QPointF(0., -80.), QSizeF(180., 190.))),
                  "A remembered vertex interfered with the explicit Shift preview");
        } else {
            bool guideVisible = false;
            for (int along = 25; along <= 75; ++along)
                for (int offset = -1; offset <= 1; ++offset) {
                    const QPointF point = alignColumn ? QPointF(reference.x() + offset, -along)
                                                      : QPointF(along, reference.y() + offset);
                    guideVisible |= sample(referencePreview, centre + point) !=
                                    sample(freePreview, centre + point);
                }
            check(guideVisible, "The activated reference displayed no guide at the snapped axis");
        }

        if (mode == Mode::Height) {
            QEvent leave(QEvent::Leave);
            QApplication::sendEvent(canvas, &leave);
            moveSketch(canvas, target);
            check(freePreview == canvas->grab().toImage(),
                  "A temporary reference remained active after leaving the sketch");
            moveSketch(canvas, reference);
            moveSketch(canvas, target);
        }
        clickSketch(canvas, target.x(), target.y(), modifiers);
        const auto accepted = editor.profile();
        check(accepted.flangeMm.size() == 3 && accepted.bends.size() == 2,
              "The reference preview did not commit a valid flange");
        const auto rebuilt = core::buildSheetProfile(accepted);
        const auto *geometry = std::get_if<core::SheetProfileGeometry>(&rebuilt);
        check(geometry != nullptr, "Cannot rebuild the aligned profile");
        const auto &start = geometry->dimensionPoints.front();
        const auto &end = geometry->dimensionPoints.back();
        if (mode == Mode::ForcedAngle)
            check(std::abs(accepted.bends.back().angleDeg - 45.) < 1.e-6,
                  "A vertex reference defeated explicit 45 degree stepping");
        else
            check(std::abs(alignColumn ? end.x - start.x : end.y - start.y) < 1.e-6,
                  "The committed flange tip did not align with the referenced vertex");
    }
}

void checkSketchPolarEndAlignment() {
    enum class Mode { EqualHeight, EqualColumn, OutsideSnapRange };
    for (const auto mode : {Mode::EqualHeight, Mode::EqualColumn, Mode::OutsideSnapRange}) {
        ui::SheetProfileDialog editor(std::nullopt, {}, QStringLiteral("Равные торцы"));
        auto *canvas = showAlignmentSketch(editor, 4.);

        const bool alignColumn = mode == Mode::EqualColumn;
        const bool nearReference = mode != Mode::OutsideSnapRange;
        const auto orient = [=](QPointF p) { return alignColumn ? QPointF(p.y(), p.x()) : p; };
        const auto first = orient(alignColumn ? QPointF(85., 70.) : QPointF(-95., -60.));
        const auto corner = orient(QPointF(-95., 70.));
        const auto last = orient(alignColumn ? QPointF(-95., -60.) : QPointF(85., 70.));
        clickSketch(canvas, first.x(), first.y());
        clickSketch(canvas, corner.x(), corner.y());
        clickSketch(canvas, last.x(), last.y());
        if (alignColumn)
            clickSketch(canvas, first.x(), first.y());
        const auto before = editor.profile();
        const auto initial = core::buildSheetProfile(before);
        const auto *initialGeometry = std::get_if<core::SheetProfileGeometry>(&initial);
        check(before.flangeMm.size() == 2 && before.bends.front().angleDeg == 90. &&
                  initialGeometry,
              "Cannot draw the polar alignment fixture");
        const auto view = sketchProjection(editor, first, corner);
        const auto &points = initialGeometry->dimensionPoints;
        const auto opposite = alignColumn ? points.back() : points.front();
        const auto active = alignColumn ? points.front() : points.back();
        const auto reference = view.map(QPointF(opposite.x, opposite.y));
        const auto terminal = view.map(QPointF(active.x, active.y));
        const auto direction = orient(QPointF(0., -1.));
        const auto levelTip =
            terminal + direction * QPointF::dotProduct(reference - terminal, direction);
        const auto target = levelTip - direction * (nearReference ? 2. : 17.);
        const QPointF centre(canvas->width() / 2., canvas->height() / 2.);
        const auto modifiers = alignColumn ? Qt::ShiftModifier : Qt::NoModifier;
        QEvent leave(QEvent::Leave);
        QApplication::sendEvent(canvas, &leave);
        const auto baseline = canvas->grab().toImage();
        moveSketch(canvas, target, modifiers);
        const auto preview = canvas->grab().toImage();
        const auto guideHalfSize = orient(QPointF(28., 2.));
        const auto guideCentre = centre + (reference + levelTip) / 2.;
        const bool referenceVisible = sketchPreviewChanged(
            baseline, preview, QRectF(guideCentre - guideHalfSize, guideCentre + guideHalfSize));
        check(referenceVisible == nearReference, alignColumn ? "The far end column guide is missing"
                                                 : nearReference
                                                     ? "The far end height guide is missing"
                                                     : "A guide appeared outside snap range");
        if (nearReference) {
            const auto ahead = centre + levelTip + direction * 20.;
            check(sketchPreviewChanged(baseline, preview,
                                       QRectF(ahead - QPointF(8., 5.), QSizeF(16., 10.))),
                  "The end alignment hid the polar direction guide");
        }
        check(editor.profile() == before, "The combined guide committed an unclicked extension");

        clickSketch(canvas, target.x(), target.y(), modifiers);
        const auto accepted = editor.profile();
        check(accepted.flangeMm.size() == 3 && accepted.bends.size() == 2,
              "The polar preview did not commit a valid flange");
        const auto &bend = alignColumn ? accepted.bends.front() : accepted.bends.back();
        check(std::abs(bend.angleDeg - 90.) < 1.e-6,
              "The opposite end alignment changed the fixed polar direction");
        const auto rebuilt = core::buildSheetProfile(accepted);
        const auto *geometry = std::get_if<core::SheetProfileGeometry>(&rebuilt);
        check(geometry != nullptr, "Cannot rebuild the polar-aligned profile");
        const auto &start = geometry->dimensionPoints.front();
        const auto &end = geometry->dimensionPoints.back();
        const QPointF delta(end.x - start.x, end.y - start.y);
        const double angle = editor.orientationRadians();
        const double coordinate = alignColumn
                                      ? delta.x() * std::cos(angle) - delta.y() * std::sin(angle)
                                      : delta.x() * std::sin(angle) + delta.y() * std::cos(angle);
        check(nearReference ? std::abs(coordinate) < 1.e-6 : std::abs(coordinate) > 1.,
              "The committed flange did not match the end alignment preview");
    }
}

void checkSketchAlignmentFallback() {
    ui::SheetProfileDialog editor(std::nullopt, {}, QStringLiteral("Незамкнутый профиль"));
    auto *canvas = showAlignmentSketch(editor, 1.);

    const QPointF reference(-115., -55.), firstCorner(110., -55.);
    clickSketch(canvas, reference.x(), reference.y());
    clickSketch(canvas, firstCorner.x(), firstCorner.y());
    clickSketch(canvas, 110., 75.);
    clickSketch(canvas, -32., 75.);
    const auto before = editor.profile();
    const auto rebuilt = core::buildSheetProfile(before);
    const auto *geometry = std::get_if<core::SheetProfileGeometry>(&rebuilt);
    check(before.flangeMm.size() == 3 && geometry, "Cannot draw the blocked alignment fixture");
    const double scale = QLineF(reference, firstCorner).length() / before.flangeMm.front();
    const double alignedLength = -geometry->dimensionPoints.back().y + before.thicknessMm / 2.;
    auto blocked = before;
    blocked.flangeMm.push_back(alignedLength);
    blocked.bends.push_back({90., false, 2.});
    blocked.radiusPolicy->followsCommon.push_back(true);
    const auto blockedResult = core::buildSheetProfile(blocked);
    const auto *failure = std::get_if<core::SheetProfileError>(&blockedResult);
    check(failure && failure->code == core::SheetProfileErrorCode::Intersection,
          "The automatically aligned end did not intersect the existing flange");

    QEvent leave(QEvent::Leave);
    QApplication::sendEvent(canvas, &leave);
    const auto baseline = canvas->grab().toImage();
    const auto &terminal = geometry->dimensionPoints.back();
    const auto view = sketchProjection(editor, reference, firstCorner);
    const QPointF target(view.map(QPointF(terminal.x, terminal.y)).x(), reference.y() + 4.);
    moveSketch(canvas, target);
    const auto preview = canvas->grab().toImage();
    const QPointF centre(canvas->width() / 2., canvas->height() / 2.);
    check(
        !sketchPreviewChanged(baseline, preview,
                              QRectF(centre + QPointF(-92., reference.y() - 2.), QSizeF(42., 5.))),
        "The preview showed a guide for the intersecting alignment");
    clickSketch(canvas, target.x(), target.y());
    const auto accepted = editor.profile();
    const double ordinaryLength = alignedLength - (target.y() - reference.y()) / scale;
    check(accepted.flangeMm.size() == 4 && accepted.bends.back().angleDeg == 90. &&
              std::abs(accepted.flangeMm.back() - ordinaryLength) < .11,
          "The blocked automatic alignment prevented the original polar extension");
}

void checkSketchExplicitPolarReference() {
    ui::SheetProfileDialog editor(std::nullopt, {}, QStringLiteral("Ориентир на диагонали"));
    auto *canvas = showAlignmentSketch(editor, 1.);

    const QPointF opposite(-140., -55.), firstCorner(-105., 10.);
    clickSketch(canvas, opposite.x(), opposite.y());
    clickSketch(canvas, firstCorner.x(), firstCorner.y());
    clickSketch(canvas, -40., -59.);
    clickSketch(canvas, -40., 50.);
    clickSketch(canvas, 68., 50.);
    const auto before = editor.profile();
    const auto rebuilt = core::buildSheetProfile(before);
    const auto *geometry = std::get_if<core::SheetProfileGeometry>(&rebuilt);
    check(before.flangeMm.size() == 4 && geometry, "Cannot draw the explicit reference fixture");
    const auto view = sketchProjection(editor, opposite, firstCorner);
    const auto offset = [&](core::ProfilePoint point) {
        return view.map(QPointF(point.x, point.y));
    };
    const auto vertex = offset(geometry->dimensionPoints[2]);
    const auto active = offset(geometry->dimensionPoints.back());
    check(std::abs(vertex.y() - opposite.y()) > 1., "The two reference heights coincide");
    const double y = (vertex.y() + opposite.y()) / 2.;
    const QPointF target(active.x() + active.y() - y, y);
    const QPointF centre(canvas->width() / 2., canvas->height() / 2.);
    QEvent leave(QEvent::Leave);
    QApplication::sendEvent(canvas, &leave);
    const auto baseline = canvas->grab().toImage();
    moveSketch(canvas, target, Qt::ShiftModifier);
    const auto automaticPreview = canvas->grab().toImage();
    check(sketchPreviewChanged(baseline, automaticPreview,
                               QRectF(centre + QPointF(3., opposite.y() - 1.), QSizeF(35., 3.))),
          "The competing automatic guide was not available");
    moveSketch(canvas, vertex, Qt::ShiftModifier);
    moveSketch(canvas, target, Qt::ShiftModifier);
    const auto explicitPreview = canvas->grab().toImage();
    check(sketchPreviewChanged(automaticPreview, explicitPreview,
                               QRectF(centre + vertex - QPointF(5., 5.), QSizeF(5., 4.))),
          "The explicit reference was not marked while Shift was held");

    clickSketch(canvas, target.x(), target.y(), Qt::ShiftModifier);
    const auto accepted = editor.profile();
    const auto result = core::buildSheetProfile(accepted);
    const auto *aligned = std::get_if<core::SheetProfileGeometry>(&result);
    check(accepted.flangeMm.size() == 5 && aligned &&
              std::abs(accepted.bends.back().angleDeg - 135.) < 1.e-6,
          "The explicit reference changed the diagonal direction");
    check(std::abs(offset(aligned->dimensionPoints.back()).y() - vertex.y()) < 1.e-6,
          "The opposite end took priority over the explicitly highlighted corner");
}

void checkSketchExtensionPreview() {
    ui::SheetProfileDialog editor(std::nullopt, {}, QStringLiteral("Эскиз"));
    editor.show();
    QApplication::processEvents();
    auto *canvas = editor.findChild<QWidget *>("sheetProfileCanvas");
    auto *thickness = editor.findChild<QDoubleSpinBox *>("sheetProfileThickness");
    auto *radius = editor.findChild<QDoubleSpinBox *>("sheetProfileDefaultRadius");
    check(canvas && thickness && radius, "Cannot access the sketch preview fixture");
    auto palette = canvas->palette();
    palette.setColor(QPalette::Base, Qt::white);
    palette.setColor(QPalette::Highlight, QColor(0, 40, 100));
    canvas->setPalette(palette);
    thickness->setValue(8.);
    radius->setValue(6.);
    clickSketch(canvas, -80., 25.);
    const QPointF start(canvas->width() / 2. - 80., canvas->height() / 2. + 25.);
    const auto background = canvas->grab().toImage();
    const auto sample = [](const QImage &image, QPointF point) {
        return image.pixelColor((point * image.devicePixelRatio()).toPoint());
    };
    const auto showExtension = [&](QPointF delta, Qt::KeyboardModifiers modifiers = {}) {
        const auto tip = start + delta;
        QMouseEvent move(QEvent::MouseMove, tip, canvas->mapToGlobal(tip.toPoint()), Qt::NoButton,
                         Qt::NoButton, modifiers);
        QApplication::sendEvent(canvas, &move);
        return canvas->grab().toImage();
    };
    const auto guideContrast = [&](const QImage &image, QPointF delta) {
        const auto axis = delta / std::hypot(delta.x(), delta.y());
        const QPointF normal(-axis.y(), axis.x());
        int contrast = 0;
        for (int along = 6; along <= 21; ++along)
            for (int offset = -1; offset <= 1; ++offset) {
                const auto point = start + delta + along * axis + offset * normal;
                contrast = std::max(contrast, sample(background, point).lightness() -
                                                  sample(image, point).lightness());
            }
        return contrast;
    };
    const QPointF horizontal(120., 0.), vertical(0., -90.), diagonal(75., 75.), free(120., 45.);
    const auto ghost = showExtension(horizontal);
    const auto autoContrast = guideContrast(ghost, horizontal);
    check(autoContrast > 0 && guideContrast(showExtension(vertical), vertical) > 0 &&
              guideContrast(showExtension(diagonal), diagonal) > 0,
          "A polar direction has no guide beyond the new flange");
    check(guideContrast(showExtension(horizontal, Qt::ShiftModifier), horizontal) > autoContrast &&
              guideContrast(showExtension(free), free) == 0,
          "The polar guide did not distinguish forced alignment and free drawing");

    editor.activateWindow();
    wait([&] { return editor.isActiveWindow(); });
    thickness->setFocus();
    const auto *focus = QApplication::focusWidget();
    check(focus && (focus == thickness || thickness->isAncestorOf(focus)),
          "Cannot focus the thickness field during sketching");
    const auto freeGhost = showExtension(free);
    const auto sendShift = [](QEvent::Type type) {
        QKeyEvent event(type, Qt::Key_Shift,
                        type == QEvent::KeyPress ? Qt::ShiftModifier : Qt::NoModifier);
        QApplication::sendEvent(QApplication::focusWidget(), &event);
    };
    const QPointF snappedFree(std::hypot(free.x(), free.y()), 0.);
    sendShift(QEvent::KeyPress);
    check(guideContrast(canvas->grab().toImage(), snappedFree) > autoContrast,
          "Pressing Shift with focus in the panel did not update a stationary sketch preview");
    sendShift(QEvent::KeyRelease);
    check(canvas->grab().toImage() == freeGhost,
          "Releasing Shift with focus in the panel did not restore the free preview");
    check(editor.profile().flangeMm.empty(), "Moving the cursor committed a flange");

    sendShift(QEvent::KeyPress);
    clickSketch(canvas, -80. + free.x(), 25. + free.y(), Qt::ShiftModifier);
    sendShift(QEvent::KeyRelease);
    check(editor.profile().flangeMm.size() == 1 && std::abs(editor.orientationRadians()) < 1.e-9,
          "The committed flange did not follow the Shift preview");
    const auto sectionHeight = [&](const QImage &image) {
        const auto middle = start + horizontal / 2.;
        const auto painted = [&](int offset) {
            const auto point = middle + QPointF(0., offset);
            return sample(image, point) != sample(background, point);
        };
        if (!painted(0))
            return 0;
        int top = 0, bottom = 0;
        while (top > -35 && painted(top - 1))
            --top;
        while (bottom < 35 && painted(bottom + 1))
            ++bottom;
        return bottom - top + 1;
    };
    const auto ghostHeight = sectionHeight(ghost);
    const auto flangeHeight = sectionHeight(canvas->grab().toImage());
    check(ghostHeight >= 8 && std::abs(ghostHeight - flangeHeight) <= 3,
          "The drawing preview does not match the real flange thickness");

    const auto scale = snappedFree.x() / editor.profile().flangeMm.front();
    auto *first = editor.findChild<QDoubleSpinBox *>("sheetProfileFlange1");
    check(first, "Cannot set the first flange length for the short-flange fixture");
    first->setValue(40.);
    clickSketch(canvas, -80. + 40. * scale, 25. - 19. * scale, Qt::ShiftModifier);
    auto *second = editor.findChild<QDoubleSpinBox *>("sheetProfileFlange2");
    check(second, "Cannot add the first bend for the short-flange fixture");
    const auto previousLength = second->value();
    check(previousLength != 20., "The short-flange fixture must contain an accepted length edit");
    second->setValue(20.);
    const auto original = editor.profile();
    const auto section = core::buildSheetProfile(original);
    const auto *geometry = std::get_if<core::SheetProfileGeometry>(&section);
    check(geometry && original.flangeMm == std::vector<double>{40., 20.} &&
              original.bends == std::vector<core::SheetProfileBend>{{90., true, 6.}},
          "The short-flange fixture must start valid");
    const auto end = geometry->dimensionPoints.back();
    const QPointF shortBendTip(-80. + (end.x + 36.) * scale, 25. - end.y * scale);
    clickSketch(canvas, shortBendTip.x(), shortBendTip.y(), Qt::ShiftModifier);
    check(editor.profile() == original,
          "A bend that cannot fit on the remaining straight flange changed the sketch");
    auto *add = editor.findChild<QPushButton *>("sheetProfileAddFlange");
    auto *undo = editor.findChild<QToolButton *>("sheetProfileUndo");
    auto *redo = editor.findChild<QToolButton *>("sheetProfileRedo");
    check(add && add->isEnabled() && undo && redo, "Cannot exercise the table's add command");
    add->click();
    auto *pendingLength = editor.findChild<QDoubleSpinBox *>("sheetProfilePendingLength");
    auto *applyEdit = editor.findChild<QPushButton *>("sheetProfileApplyEdit");
    check(pendingLength && pendingLength->isVisible() && applyEdit && !applyEdit->isEnabled() &&
              editor.profile() == original,
          "The numerical editor accepted a bend on an overly short flange");
    pressSketchKey(pendingLength, Qt::Key_Escape);
    undo->click();
    check(editor.profile().flangeMm == std::vector<double>{40., previousLength},
          "A rejected extension created an undo step");
    redo->click();
    check(editor.profile() == original, "Redo did not restore the accepted flange edit");

    class PaintCounter final : public QObject {
      public:
        int paints = 0;
        bool eventFilter(QObject *, QEvent *event) override {
            if (event->type() == QEvent::Paint)
                ++paints;
            return false;
        }
    } eventCounter;
    canvas->installEventFilter(&eventCounter);
    const auto middleMouse = [&](QEvent::Type type, QPointF point, Qt::MouseButton button,
                                 Qt::MouseButtons buttons) {
        QMouseEvent event(type, point, canvas->mapToGlobal(point.toPoint()), button, buttons,
                          Qt::NoModifier);
        QApplication::sendEvent(canvas, &event);
    };
    const auto from = QPointF(canvas->rect().center()) + QPointF(36., -52.);
    const auto to = from + QPointF(12., -8.);
    middleMouse(QEvent::MouseButtonPress, from, Qt::MiddleButton, Qt::MiddleButton);
    middleMouse(QEvent::MouseMove, to, Qt::NoButton, Qt::MiddleButton);
    wait([&] { return eventCounter.paints > 0; });
    const auto duringPan = eventCounter.paints;
    middleMouse(QEvent::MouseButtonRelease, to, Qt::MiddleButton, Qt::NoButton);
    QApplication::sendPostedEvents(nullptr, QEvent::UpdateRequest);
    QApplication::processEvents();
    check(eventCounter.paints > duringPan,
          "Releasing the middle button did not repaint the preview");
}

void checkSketchExtensionTransactions() {
    auto starter = project::readStarterToolCatalog();
    check(std::holds_alternative<core::ToolCatalog>(starter), "Cannot read starter tools");
    {
        core::UnfoldSettings steel;
        steel.material = core::SheetMaterial::MildSteel;
        ui::SheetProfileDialog editor(std::nullopt, steel, QStringLiteral("Автоматический радиус"));
        editor.setToolCatalog(std::get<core::ToolCatalog>(std::move(starter)));
        editor.show();
        auto *canvas = editor.findChild<QWidget *>("sheetProfileCanvas");
        auto *thickness = editor.findChild<QDoubleSpinBox *>("sheetProfileThickness");
        auto *radius = editor.findChild<QDoubleSpinBox *>("sheetProfileDefaultRadius");
        check(canvas && thickness && radius, "Cannot access the automatic radius fixture");
        thickness->setValue(2.);
        QApplication::processEvents();
        check(std::abs(radius->value() - 2.56) < 1.e-6,
              "The initial automatic radius did not come from V16");
        const QPointF start(-105., 37.);
        clickSketch(canvas, start.x(), start.y());
        clickSketch(canvas, start.x() + 120., start.y());
        auto *first = editor.findChild<QDoubleSpinBox *>("sheetProfileFlange1");
        check(first, "Cannot set the short first flange");
        const auto scale = 120. / first->value();
        first->setValue(7.3);
        constexpr auto turn = 118. * std::numbers::pi / 180.;
        const auto end = start + QPointF(7.3 * scale, 0.);
        const auto tip = end + 40. * scale * QPointF(std::cos(turn), -std::sin(turn));
        clickSketch(canvas, tip.x(), tip.y());
        const auto profile = editor.profile();
        check(profile.flangeMm.size() == 2 && profile.bends.size() == 1 &&
                  std::abs(profile.bends.front().angleDeg - 62.) < .1 &&
                  std::abs(profile.bends.front().insideRadiusMm - 1.92) < 1.e-6 &&
                  std::abs(radius->value() - 1.92) < 1.e-6,
              "The bend was not accepted using the automatic radius for its own angle");
    }

    const core::SheetProfile profile{2., 300., {60., 40., 45.}, {{90., true, 2.}, {90., true, 2.}}};
    ui::SheetProfileDialog editor(profile, {}, QStringLiteral("Профиль с пересечением"));
    editor.show();
    QApplication::processEvents();
    const auto original = editor.profile();
    auto *canvas = editor.findChild<QWidget *>("sheetProfileCanvas");
    auto *undo = editor.findChild<QToolButton *>("sheetProfileUndo");
    auto *add = editor.findChild<QPushButton *>("sheetProfileAddFlange");
    auto *error = editor.findChild<QLabel *>("sheetProfileError");
    check(canvas && undo && add && error, "Cannot access the crossing fixture");
    const QPointF centre(canvas->width() / 2., canvas->height() / 2.);
    QWheelEvent zoom(centre, canvas->mapToGlobal(centre.toPoint()), {}, {0, -360}, Qt::NoButton,
                     Qt::NoModifier, Qt::NoScrollPhase, false);
    QApplication::sendEvent(canvas, &zoom);
    const auto scale = std::min((canvas->width() - 142.) / 60., (canvas->height() - 140.) / 40.) *
                       std::pow(1.2, -3.);
    const auto click = [&](double x, double y) {
        clickSketch(canvas, (x - 30.) * scale, (19. - y) * scale);
    };
    click(15., 38.);
    click(15., -16.);
    const auto intersection = QStringLiteral("Контур пересекается");
    check(editor.profile() == original && !undo->isEnabled() &&
              error->text().startsWith(intersection),
          "A crossing bend from the canvas changed the accepted sketch or did not report an error");
    add->click();
    auto *pendingLength = editor.findChild<QDoubleSpinBox *>("sheetProfilePendingLength");
    const auto *pendingAngle = editor.findChild<QDoubleSpinBox *>("sheetProfilePendingAngle");
    const auto *applyEdit = editor.findChild<QPushButton *>("sheetProfileApplyEdit");
    check(pendingLength && pendingLength->isVisible() && pendingLength->value() == 40. &&
              pendingAngle && pendingAngle->value() == 90. && applyEdit &&
              !applyEdit->isEnabled() && editor.profile() == original,
          "The default numerical extension should stay editable after a crossing");
    auto *pendingText = pendingLength->findChild<QLineEdit *>();
    pendingText->setText(QStringLiteral("25"));
    check(applyEdit->isEnabled(), "A valid numerical draft did not enable Add");
    pendingText->clear();
    check(!applyEdit->isEnabled(), "An incomplete length left the previously checked draft ready");
    pendingText->setText(QStringLiteral("25"));
    pressSketchKey(pendingLength, Qt::Key_Return);
    const auto added = editor.profile();
    check(added.flangeMm == std::vector<double>{60., 40., 45., 25.} && added.bends.size() == 3 &&
              added.bends.back().angleDeg == 90. && undo->isEnabled(),
          "Enter did not accept the shorter numerical extension");
    undo->click();
    check(editor.profile() == original && !undo->isEnabled(),
          "A corrected numerical extension should require one undo step");
}

void checkSketchDimensionTransactions() {
    const core::SheetProfile profile{2., 300., {40., 6.}, {{90., true, 2.}}};
    const core::UnfoldSettings steel{core::SheetMaterial::MildSteel, .4};
    ui::SheetProfileDialog editor(profile, steel, QStringLiteral("Короткая полка"));
    editor.show();
    QApplication::processEvents();
    const auto original = editor.profile();
    const auto *create = editor.findChild<QPushButton *>("sheetProfileCreate");
    auto *undo = editor.findChild<QToolButton *>("sheetProfileUndo");
    auto *flange = editor.findChild<QDoubleSpinBox *>("sheetProfileFlange2");
    auto *angle = editor.findChild<QDoubleSpinBox *>("sheetProfileAngle1");
    check(create && create->isEnabled() && undo && !undo->isEnabled() && flange && angle,
          "Cannot access the dimension edit fixture");
    flange->setValue(3.);
    auto *applyEdit = editor.findChild<QPushButton *>("sheetProfileApplyEdit");
    auto *cancelEdit = editor.findChild<QPushButton *>("sheetProfileCancelEdit");
    check(editor.profile() == original && flange->value() == 3. && !create->isEnabled() &&
              applyEdit && applyEdit->isVisible() && !applyEdit->isEnabled() && cancelEdit &&
              cancelEdit->isEnabled(),
          "A short flange should remain editable without replacing the accepted profile");
    angle->setValue(120.);
    check(editor.profile() == original && !create->isEnabled() && applyEdit->isEnabled(),
          "Fixing the angle did not make the staged dimensions ready to apply");
    applyEdit->click();
    const auto updated = editor.profile();
    check(updated.flangeMm == std::vector<double>{40., 3.} &&
              updated.bends.front().angleDeg == 120. && create->isEnabled() && undo->isEnabled(),
          "Applying the staged edit did not commit length and angle together");
    undo->click();
    check(editor.profile() == original && !undo->isEnabled(),
          "Undo did not restore both dimensions in one step");

    flange = editor.findChild<QDoubleSpinBox *>("sheetProfileFlange2");
    flange->setValue(3.);
    auto *angleText = angle->findChild<QLineEdit *>();
    angleText->setText(QStringLiteral("75"));
    pressSketchKey(angle, Qt::Key_Escape);
    flange = editor.findChild<QDoubleSpinBox *>("sheetProfileFlange2");
    check(editor.isVisible(), "Esc closed the editor with a staged edit");
    check(editor.profile() == original, "Esc changed the accepted sketch");
    check(flange->value() == 6., "Esc did not restore the accepted flange length");
    check(angleText->text() == QStringLiteral("90"),
          "Esc kept unconfirmed text in the angle field");
    check(create->isEnabled() && !undo->isEnabled(),
          "Esc left the actions in the staged-edit state");
}

void checkSketchRadiusModes() {
    const core::SheetProfile initial{2.,
                                     300.,
                                     {60., 40., 45.},
                                     {{90., true, 2.}, {90., true, 2.}},
                                     core::SheetProfileRadiusPolicy{2., false, {true, true}}};
    ui::SheetProfileDialog editor(initial, {}, QStringLiteral("Радиусы гибов"));
    editor.show();
    QApplication::processEvents();
    auto *common = editor.findChild<QDoubleSpinBox *>("sheetProfileDefaultRadius");
    auto *mode = editor.findChild<QToolButton *>("sheetProfileRadiusMode1");
    check(common && common->value() == 2. && mode, "Cannot access the bend radius modes");
    mode->click();
    common->setValue(3.);
    const auto fixed = editor.profile();
    check(fixed.radiusPolicy && fixed.radiusPolicy->commonRadiusMm == 3. &&
              fixed.radiusPolicy->followsCommon == std::vector<bool>{false, true} &&
              fixed.bends[0].insideRadiusMm == 2. && fixed.bends[1].insideRadiusMm == 3.,
          "A fixed radius equal to the old common value was overwritten");
    mode = editor.findChild<QToolButton *>("sheetProfileRadiusMode1");
    check(mode, "Cannot restore the shared bend radius");
    mode->click();
    const auto linked = editor.profile();
    check(linked.radiusPolicy &&
              linked.radiusPolicy->followsCommon == std::vector<bool>{true, true} &&
              linked.bends[0].insideRadiusMm == 3. && linked.bends[1].insideRadiusMm == 3.,
          "Linking the local radius did not apply the current common value");
}

void checkSketchRemovalKeepsAutomaticRadius() {
    auto starter = project::readStarterToolCatalog();
    check(std::holds_alternative<core::ToolCatalog>(starter), "Cannot read starter dies");
    const core::SheetProfile initial{2.,
                                     300.,
                                     {70., 60., 55.},
                                     {{90., true, 1.92}, {62., false, 1.92}},
                                     core::SheetProfileRadiusPolicy{1.92, true, {true, true}}};
    const core::UnfoldSettings steel{core::SheetMaterial::MildSteel, .4};
    ui::SheetProfileDialog editor(initial, steel, QStringLiteral("Полка с острым гибом"));
    editor.setToolCatalog(std::get<core::ToolCatalog>(std::move(starter)));
    editor.show();
    const auto *die = editor.findChild<QComboBox *>("sheetProfileDieChoice");
    auto *remove = editor.findChild<QPushButton *>("sheetProfileRemoveFlange");
    auto *undo = editor.findChild<QToolButton *>("sheetProfileUndo");
    auto *redo = editor.findChild<QToolButton *>("sheetProfileRedo");
    check(die && remove && undo && redo && die->currentIndex() == 0 &&
              die->currentText().contains(QRegularExpression(QStringLiteral("V\\s*12\\b"))),
          "The automatic radius fixture did not start on V12");
    const auto initialV = die->currentText();
    remove->click();
    const auto reduced = editor.profile();
    check(reduced.flangeMm.size() == 2 && reduced.bends.front().insideRadiusMm == 1.92 &&
              die->currentText() == initialV,
          "Removing an acute bend changed the retained radius or its automatic die");
    undo->click();
    redo->click();
    check(editor.profile() == reduced && die->currentText() == initialV,
          "Redo changed the retained radius or its automatic die");
}

void checkSketchDirectionCamera() {
    const core::SheetProfile angle{4., 300., {140., 70.}, {{90., true, 6.}}};
    ui::SheetProfileDialog editor(angle, {}, QStringLiteral("Уголок"));
    editor.show();
    QApplication::processEvents();
    auto *canvas = editor.findChild<QWidget *>("sheetProfileCanvas");
    auto *fit = editor.findChild<QToolButton *>("sheetProfileFit");
    auto *undo = editor.findChild<QToolButton *>("sheetProfileUndo");
    auto *redo = editor.findChild<QToolButton *>("sheetProfileRedo");
    check(canvas && fit && undo && redo, "Cannot access the direction camera fixture");

    const auto mouse = [canvas](QEvent::Type type, QPoint point, Qt::MouseButton button,
                                Qt::MouseButtons buttons) {
        QMouseEvent event(type, point, canvas->mapToGlobal(point), button, buttons, Qt::NoModifier);
        QApplication::sendEvent(canvas, &event);
    };
    const auto hits = [&](QPoint point) {
        mouse(QEvent::MouseMove, point, Qt::NoButton, Qt::NoButton);
        return canvas->cursor().shape() == Qt::PointingHandCursor;
    };
    const auto freeEnd = [&](int left, int right) {
        for (int x = left; x < right; x += 6)
            for (int y = 48; y < canvas->height() - 6; y += 6) {
                const QPoint sample(x, y);
                if (!hits(sample))
                    continue;
                const auto edge = [&](QPoint step) {
                    auto point = sample;
                    while (canvas->rect().contains(point + step) && hits(point + step))
                        point += step;
                    return point;
                };
                return QPoint((edge({-1, 0}).x() + edge({1, 0}).x()) / 2,
                              (edge({0, -1}).y() + edge({0, 1}).y()) / 2);
            }
        throw std::runtime_error("The free end is outside the viewport");
    };
    const auto firstEnd = [&] { return freeEnd(6, canvas->width() / 3); };
    const auto lastEnd = [&] { return freeEnd(canvas->width() / 2, canvas->width() - 6); };
    const auto flangeImage = [canvas](QPoint end) {
        return canvas->grab(QRect(end + QPoint(12, -9), QSize(24, 19))).toImage();
    };
    const auto flip = [&] {
        auto *direction = editor.findChild<QToolButton *>("sheetProfileDirection1");
        check(direction, "Cannot find the direction button");
        direction->click();
    };
    const auto checkStationary = [&](auto edit, const char *why) {
        const auto end = firstEnd();
        const auto image = flangeImage(end);
        edit();
        check(firstEnd() == end && flangeImage(end) == image, why);
    };

    const auto fittedEnd = firstEnd();
    checkStationary(flip, "Reversing the bend shifted or rescaled the first flange");
    fit->click();
    check(firstEnd() != fittedEnd, "Fit did not frame the reversed profile");
    checkStationary([&] { undo->click(); }, "Undo moved the camera after Fit");
    fit->click();
    check(firstEnd() == fittedEnd, "Fit did not restore the original framing");
    checkStationary([&] { redo->click(); }, "Redo moved the camera after Fit");

    const auto pivot = firstEnd();
    const auto beforeZoom = flangeImage(pivot);
    QWheelEvent zoom(pivot, canvas->mapToGlobal(pivot), {}, {0, 120}, Qt::NoButton, Qt::NoModifier,
                     Qt::NoScrollPhase, false);
    QApplication::sendEvent(canvas, &zoom);
    check(flangeImage(firstEnd()) != beforeZoom, "Wheel zoom did not change the flange scale");
    const auto beforeDrag = firstEnd();
    const auto origin = canvas->rect().center();
    const auto destination = origin + QPoint(18, -14);
    mouse(QEvent::MouseButtonPress, origin, Qt::MiddleButton, Qt::MiddleButton);
    mouse(QEvent::MouseMove, destination, Qt::NoButton, Qt::MiddleButton);
    mouse(QEvent::MouseButtonRelease, destination, Qt::MiddleButton, Qt::NoButton);
    check((firstEnd() - beforeDrag - destination + origin).manhattanLength() <= 2,
          "Middle-button drag did not pan");
    checkStationary(flip, "Reversing the bend discarded the manual zoom or pan");

    fit->click();
    auto *remove = editor.findChild<QPushButton *>("sheetProfileRemoveFlange");
    check(remove && remove->isEnabled(), "Cannot remove an extreme flange");
    const auto retainedEnd = lastEnd();
    const auto removedEnd = firstEnd();
    const auto beforeRemove = editor.profile();
    const auto orientation = (beforeRemove.bends.front().turnLeft ? .5 : -.5) * std::numbers::pi;
    mouse(QEvent::MouseButtonPress, removedEnd, Qt::LeftButton, Qt::LeftButton);
    mouse(QEvent::MouseButtonRelease, removedEnd, Qt::LeftButton, Qt::NoButton);
    remove->click();
    check(editor.profile().flangeMm == std::vector<double>{70.} && editor.profile().bends.empty() &&
              std::abs(editor.orientationRadians() - orientation) < 1.e-9 &&
              (lastEnd() - retainedEnd).manhattanLength() <= 2,
          "Deleting the first extreme flange changed the retained flange placement");
    undo->click();
    check(editor.profile() == beforeRemove && (lastEnd() - retainedEnd).manhattanLength() <= 2,
          "Undo did not restore the deleted flange in place");

    auto *add = editor.findChild<QPushButton *>("sheetProfileAddFlange");
    check(add && add->isEnabled(), "Cannot start numerical extension at the selected first end");
    add->click();
    auto *pendingLength = editor.findChild<QDoubleSpinBox *>("sheetProfilePendingLength");
    check(pendingLength && pendingLength->isVisible(), "No numerical draft at the first end");
    pendingLength->setValue(25.);
    pressSketchKey(pendingLength, Qt::Key_Return);
    check(editor.profile().flangeMm == std::vector<double>{25., 140., 70.},
          "Numerical extension did not use the selected first end");
}

void checkDrawnProfile(ui::MainWindow &window, const std::shared_ptr<project::ProjectFiles> &files,
                       const ProfileToolRouteProbe &routeProbe) {
    auto &controller = window.importController();
    const auto flatBuilder = std::make_shared<cad::FlatPatternBuilder>();
    window.setSheetProfileBuilder(std::make_shared<cad::SheetProfileBuilder>());
    window.setFlatPatternBuilder(flatBuilder);
    auto *stepExport = window.findChild<QAction *>("exportStepModelAction");
    auto *stepExportButton = window.findChild<QToolButton *>("exportStepModelButton");
    auto *toolbar = window.findChild<QToolBar *>("workflowToolbar");
    check(stepExport && stepExportButton && toolbar && toolbar->isAncestorOf(stepExportButton) &&
              window.toolBarArea(toolbar) == Qt::TopToolBarArea &&
              stepExportButton->defaultAction() == stepExport && !stepExport->isEnabled() &&
              !stepExportButton->isVisible(),
          "STEP export must share the top-bar action and be unavailable before building a model");
    const auto exportSurfaces = stepExport->associatedObjects();
    check(std::any_of(exportSurfaces.cbegin(), exportSurfaces.cend(),
                      [](QObject *surface) {
                          const auto *menu = qobject_cast<QMenu *>(surface);
                          return menu && menu->title() == QStringLiteral("Файл");
                      }),
          "STEP export is missing from the File menu");
    auto *entry = window.findChild<QPushButton *>("sheetProfileAction");
    check(entry && entry->isVisible(), "The empty part stage has no profile entry point");
    entry->click();
    auto *dialog = window.findChild<QDialog *>("sheetProfileDialog");
    check(dialog && dialog->isVisible(), "Cannot open the profile editor");
    auto *canvas = dialog->findChild<QWidget *>("sheetProfileCanvas");
    auto *thickness = dialog->findChild<QDoubleSpinBox *>("sheetProfileThickness");
    auto *create = dialog->findChild<QPushButton *>("sheetProfileCreate");
    auto *undo = dialog->findChild<QToolButton *>("sheetProfileUndo");
    const auto *redo = dialog->findChild<QToolButton *>("sheetProfileRedo");
    check(canvas && thickness && thickness->value() == 0. && create && !create->isEnabled() &&
              !dialog->findChild<QToolButton *>("sheetProfileSketch") &&
              !dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange1"),
          "A new sketch must start blank and request thickness without a drawing toggle");
    check(undo && redo && !undo->icon().isNull() && !redo->icon().isNull() && !undo->isEnabled() &&
              !redo->isEnabled(),
          "A new sketch must show both history controls disabled");
    const auto click = [canvas](double x, double y) {
        clickSketch(canvas, x, y, Qt::ShiftModifier);
    };
    click(-60, 40);
    click(20, 40);
    check(!dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange1"),
          "Drawing canvas accepted a segment before thickness");
    auto *name = dialog->findChild<QLineEdit *>("sheetProfileName");
    name->setText(QStringLiteral("Пробный уголок"));
    dialog->findChild<QComboBox *>("sheetProfileMaterial")->setCurrentIndex(1);
    dialog->findChild<QLineEdit *>("sheetProfileK")->setText(QStringLiteral("0,5"));
    auto *depth = dialog->findChild<QDoubleSpinBox *>("sheetProfileLength");
    depth->setValue(300);
    auto *thicknessText = thickness->findChild<QLineEdit *>();
    check(thicknessText && thicknessText->text().isEmpty() &&
              thicknessText->placeholderText() == QStringLiteral("Толщина"),
          "Unset thickness must be an empty field with a placeholder");
    dialog->activateWindow();
    wait([&] { return dialog->isActiveWindow(); });
    name->setFocus();
    thickness->setFocus(Qt::MouseFocusReason);
    thicknessText->deselect();
    const auto type = [thicknessText](int key, const QString &text = {}) {
        QKeyEvent press(QEvent::KeyPress, key, Qt::NoModifier, text);
        QApplication::sendEvent(thicknessText, &press);
    };
    type(Qt::Key_1, QStringLiteral("1"));
    type(Qt::Key_Comma, QStringLiteral(","));
    type(Qt::Key_5, QStringLiteral("5"));
    type(Qt::Key_Return);
    check(thickness->value() == 1.5 && !controller.hasWork(),
          "Thickness was not accepted after returning to the field without a selection");
    thickness->setFocus(Qt::MouseFocusReason);
    thicknessText->selectAll();
    type(Qt::Key_Backspace);
    name->setFocus();
    check(thickness->value() == 0. && thicknessText->text().isEmpty(),
          "Clearing thickness did not restore the blank state when leaving the field");
    thickness->setFocus(Qt::MouseFocusReason);
    type(Qt::Key_2, QStringLiteral("2"));
    type(Qt::Key_Period, QStringLiteral("."));
    type(Qt::Key_0, QStringLiteral("0"));
    depth->setFocus();
    check(thickness->value() == 2.,
          "Thickness with a decimal point was not accepted when leaving the field");
    QApplication::processEvents();
    click(-60, 40);
    click(20, 40);
    click(20, -45);
    auto *flange1 = dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange1");
    auto *flange2 = dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange2");
    check(flange1 && flange2 && !dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange3"),
          "Three clicks failed to sketch a free angle");
    auto *angle = dialog->findChild<QDoubleSpinBox *>("sheetProfileAngle1");
    check(angle && std::abs(angle->value() - 90.) < 1.e-6,
          "A right-angle sketch did not preserve the snapped angle");
    const auto editOnSketch = [&](double x, double y, const QString &value, int key) {
        canvas->grab();
        click(x, y);
        auto *editor = canvas->findChild<QDoubleSpinBox *>("sheetProfileCanvasValue");
        check(editor && editor->isVisible(), "No inline editor on the selected dimension");
        editor->findChild<QLineEdit *>()->setText(value);
        QKeyEvent finish(QEvent::KeyPress, key, Qt::NoModifier);
        QApplication::sendEvent(editor, &finish);
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        check(!canvas->findChild<QDoubleSpinBox *>("sheetProfileCanvasValue") &&
                  !controller.hasWork(),
              "Inline dimension entry started a build or stayed open");
    };
    editOnSketch(-12, 8, QStringLiteral("100"), Qt::Key_Return);
    check(std::abs(angle->value() - 100.) < 1.e-6, "Inline angle was not applied to the sketch");
    angle->setValue(90);
    const auto lengthLabelY = 56. + QFontMetrics(canvas->font()).height() / 2.;
    const auto initialLength = flange1->value();
    editOnSketch(-20, lengthLabelY, QStringLiteral("35"), Qt::Key_Escape);
    check(flange1->value() == initialLength, "Esc did not leave the original flange length");
    click(90, -45);
    check(dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange3"),
          "Esc from a dimension field also stopped drawing");
    undo->click();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    check(!dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange3"),
          "Undo did not remove the last drawn flange");
    flange1 = dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange1");
    flange2 = dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange2");
    check(flange1 && flange2, "Undo lost the existing profile dimensions");
    editOnSketch(-20, lengthLabelY, QStringLiteral("40"), Qt::Key_Return);
    check(std::abs(flange1->value() - 40.) < 1.e-6, "Inline outside dimension was not applied");
    auto *dieChoice = dialog->findChild<QComboBox *>("sheetProfileDieChoice");
    const auto *suggestion = dialog->findChild<QLabel *>("sheetProfileToolSuggestion");
    auto *applyRadius = dialog->findChild<QPushButton *>("sheetProfileApplyEstimatedRadius");
    auto *radius = dialog->findChild<QDoubleSpinBox *>("sheetProfileDefaultRadius");
    auto *bendRadius = dialog->findChild<QDoubleSpinBox *>("sheetProfileRadius1");
    const auto radiusMatches = [&](double mm) {
        return std::abs(radius->value() - mm) < 1.e-6 && std::abs(bendRadius->value() - mm) < 1.e-6;
    };
    check(dieChoice && radius && suggestion && suggestion->isVisible() &&
              dieChoice->currentIndex() == 0 &&
              dieChoice->currentText().contains(QRegularExpression(QStringLiteral("V\\s*16"))) &&
              applyRadius && bendRadius && radiusMatches(2.56),
          "The sketch did not apply the automatic V16 radius");
    const auto v22 = QRegularExpression(QStringLiteral("V\\s*22\\b"));
    int wider = 0;
    for (int i = 1; i < dieChoice->count(); ++i) {
        const auto text = dieChoice->itemText(i);
        if (text.contains(QStringLiteral("2067-1")) && v22.match(text).hasMatch()) {
            wider = i;
            break;
        }
    }
    check(wider > 0, "The sketch did not offer V22 from the multi-groove workshop die");
    const auto automaticEstimate = suggestion->text();
    dieChoice->setCurrentIndex(wider);
    check(suggestion->isVisible() && suggestion->text() != automaticEstimate &&
              radiusMatches(3.52) && !controller.hasWork(),
          "The V22 estimate did not update the sketch immediately");
    depth->setValue(320);
    check(dieChoice->currentIndex() > 0 && v22.match(dieChoice->currentText()).hasMatch(),
          "Changing the depth incorrectly lost a still eligible explicit groove");
    radius->setValue(2.9);
    dieChoice->setCurrentIndex(0);
    check(radiusMatches(2.9) && applyRadius->isEnabled(),
          "Switching the groove incorrectly overwrote the custom radius");
    dieChoice->setCurrentIndex(wider);
    applyRadius->click();
    check(radiusMatches(3.52), "Returning to automatic radius did not apply the V22 estimate");
    thickness->setValue(6);
    check(dieChoice->currentIndex() == 0 && !v22.match(dieChoice->currentText()).hasMatch() &&
              radiusMatches(8.),
          "An ineligible groove was retained or the new automatic radius was not applied");
    thickness->setValue(11);
    check(!dieChoice->isEnabled() && radiusMatches(8.),
          "Losing the estimate discarded the last usable radius");
    thickness->setValue(2);
    depth->setValue(300);
    check(radiusMatches(2.56),
          "Returning to automatic selection did not restore the recommended estimate");
    radius->setValue(2);
    dieChoice->setCurrentIndex(wider);
    flange2->setValue(30);
    depth->setFocus();
    QKeyEvent confirmNumber(QEvent::KeyPress, Qt::Key_Return, Qt::NoModifier);
    QApplication::sendEvent(depth, &confirmNumber);
    check(dialog->isVisible() && !controller.session().document(),
          "Enter in a dimension opened or built the document");
    check(create && create->isEnabled(), "Valid profile cannot be created");
    create->click();
    wait([&] { return !controller.hasWork(); });
    if (const auto &error = controller.session().error())
        throw std::runtime_error(error->detail);
    auto document = controller.session().document();
    const auto &session = controller.session();
    const auto preferredDie = session.preferredDieGroove();
    check(document && document->metadata().sheetProfile && session.modified() &&
              session.hasPartInputs() && !session.manualThicknessMm() &&
              document->metadata().bendAnalysis.bends.size() == 1 && preferredDie &&
              std::abs(preferredDie->openingMm - 22.) < 1.e-6,
          "The sketch did not publish a complete unsaved part");
    check(stepExport->isEnabled(), "STEP export did not become available on the unsaved model");
    wait([&] { return stepExportButton->isVisible(); });
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    check(!window.findChild<QDialog *>("partInputDialog"),
          "The generated part requested input a second time");
    check(controller.prepareFlatPattern(flatBuilder), "Drawn part cannot prepare its flat pattern");
    wait([&] { return !controller.hasWork(); });
    const auto firstFlat = controller.dxfFlatPattern();
    check(firstFlat && firstFlat->info().bends.size() == 1 &&
              std::abs(
                  std::min(firstFlat->info().bounds.maximum.x, firstFlat->info().bounds.maximum.y) -
                  66.712389) < 1.e-4,
          "Drawn angle flat pattern differs from the outside dimensions");
    check(controller.prepareDrawing(std::make_shared<cad::BendingDrawingBuilder>(), {}),
          "Drawn part cannot prepare a drawing");
    wait([&] { return !controller.hasWork(); });
    const auto drawing = controller.drawing();
    check(drawing && drawing->flatPattern && drawing->bends.size() == 1,
          "Drawn part did not reach the existing drawing pipeline");
    QTemporaryDir output;
    check(output.isValid(), "Cannot create a folder for the drawn profile project");
    check(ui::writeFlatDxf(output.filePath("angle.dxf"), firstFlat->info(), {}).isEmpty(),
          "Drawn part did not reach the existing DXF writer");
    const auto path = native(output.filePath("profile.bend"));
    controller.saveProject(path, files);
    wait([&] { return !controller.hasWork(); });
    check(!session.modified() && session.projectPath() == path, "Drawn part could not be saved");
    controller.closeDocument();
    controller.open(path);
    wait([&] { return !controller.hasWork(); });
    document = session.document();
    check(document && document->metadata().sheetProfile &&
              document->metadata().sheetProfile->flangeMm == std::vector<double>{40., 30.} &&
              session.preferredDieGroove() == preferredDie,
          "Reopened project lost the editable outside dimensions or selected groove");

    const auto stepPicker = [&] {
        auto *picker = window.findChild<QFileDialog *>("stepModelFileDialog");
        check(picker && picker->isVisible() && picker->parentWidget() == &window &&
                  picker->windowModality() == Qt::WindowModal &&
                  picker->defaultSuffix() == "step" &&
                  picker->nameFilters().join(" ").contains("*.stp") &&
                  !picker->testOption(QFileDialog::DontUseNativeDialog),
              "STEP export did not open its native save dialog");
        return picker;
    };
    check(stepExport->isEnabled(), "Reopening a drawn project did not restore STEP export");
    wait([&] { return stepExportButton->isVisible(); });
    stepExport->trigger();
    auto *picker = stepPicker();
    wait([&] {
        return QFileInfo(picker->selectedFiles().value(0)).fileName() ==
               QStringLiteral("Пробный уголок.step");
    });
    const auto selectStepPath = [](QFileDialog *chooser, const QString &destination) {
        chooser->selectFile(destination);
        wait([&] { return chooser->selectedFiles().value(0) == destination; });
    };
    const auto stepFolder = output.filePath(QStringLiteral("Экспорт STEP"));
    check(QDir().mkpath(stepFolder), "Cannot create a STEP output folder");
    const auto stepPath = QDir(stepFolder).filePath(QStringLiteral("Уголок.step"));
    const auto exportRevision = session.revision();
    selectStepPath(picker, stepPath);
    QMetaObject::invokeMethod(picker, "accept", Qt::DirectConnection);
    QFile exported(stepPath);
    check(exported.open(QIODevice::ReadOnly) &&
              exported.readAll().toStdString() == document->sourceStep() &&
              session.document() == document && session.revision() == exportRevision &&
              !session.modified() && session.projectPath() == path,
          "STEP export changed the project or did not save its exact published geometry");
    exported.close();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    stepExportButton->click();
    picker = stepPicker();
    wait([&] { return picker->directory() == QDir(stepFolder); });
    picker->reject();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);

    window.findChild<QToolButton *>("processStage1")->click();
    wait([&] { return !controller.hasWork(); });
    const auto *recommendation = window.findChild<QLabel *>("toolRecommendation");
    check(recommendation && v22.match(recommendation->text()).hasMatch(),
          "The tool stage did not initially propose the selected V22");
    const auto search = [&] {
        auto *recommend = window.findChild<QPushButton *>("recommendTools");
        check(recommend && recommend->isEnabled(), "Cannot start catalog search for a sketch");
        recommend->click();
        wait([&] { return !controller.hasWork(); });
        auto *progress = window.findChild<QDialog *>("checkedToolProgress");
        check(progress && progress->isVisible(), "The tool search did not start");
        progress->reject();
        return routeProbe.candidates();
    };
    const auto preferredCandidates = search();
    check(preferredCandidates.size() > 2 && preferredCandidates.front().second &&
              std::abs(preferredCandidates.front().first - 22.) < 1.e-6 &&
              !preferredCandidates[2].second,
          "The preserved V22 did not reach the first CAD candidate alongside alternatives");
    check(controller.setPreferredDieGroove(core::PreferredDieGroove{preferredDie->dieId, 99.}),
          "Cannot exercise an unavailable preferred groove");
    const auto fallbackCandidates = search();
    check(!fallbackCandidates.empty() &&
              std::none_of(fallbackCandidates.begin(), fallbackCandidates.end(),
                           [](auto candidate) { return candidate.second; }),
          "A missing groove blocked or incorrectly took priority in catalog search");
    controller.closeDocument();
    controller.open(path);
    wait([&] { return !controller.hasWork(); });
    document = session.document();
    check(document && session.bend(0) && !session.bend(0)->catalogTools,
          "The project already has a tool assignment");
    window.findChild<QToolButton *>("processStage2")->click();
    wait([&] { return !controller.hasWork(); });
    const auto chosen = session.bend(0)->catalogTools;
    check(chosen && core::preferredDieGrooveIndex(chosen->die, *preferredDie) == chosen->groove,
          "Entering simulation directly did not use the saved preferred groove");
    window.findChild<QToolButton *>("processStage0")->click();

    auto invalidProfile = *document->metadata().sheetProfile;
    invalidProfile.flangeMm.front() = 1.;
    const auto revision = session.revision();
    const auto savedContour = controller.dxfFlatPattern();
    check(savedContour &&
              controller.prepareSheetProfile(std::make_shared<cad::SheetProfileBuilder>(),
                                             document->metadata().sourcePath, invalidProfile,
                                             {session.unfoldSettings(), true}),
          "Could not exercise rejection of a too-short flange");
    check(!stepExport->isEnabled() && !stepExportButton->isEnabled(),
          "STEP export remained enabled while rebuilding the model");
    wait([&] { return !controller.hasWork(); });
    check(session.error() && session.document() == document && session.revision() == revision &&
              controller.dxfFlatPattern() == savedContour,
          "Rejected sketch changed the previous document or its DXF contour");
    check(entry->isVisible() && entry->text().contains(QStringLiteral("Редактировать")),
          "Reopened profile has no editor action");
    entry->click();
    auto *editor = window.findChild<QDialog *>("sheetProfileDialog");
    check(editor && editor->isVisible(), "Cannot edit a reopened profile");
    auto *reopenedDie = editor->findChild<QComboBox *>("sheetProfileDieChoice");
    auto *reopenedRadius = editor->findChild<QDoubleSpinBox *>("sheetProfileDefaultRadius");
    check(reopenedDie && reopenedDie->currentIndex() > 0 &&
              v22.match(reopenedDie->currentText()).hasMatch() && reopenedRadius &&
              reopenedRadius->value() == 2.,
          "Opening the editor lost the saved groove or overwrote the radius");
    reopenedDie->setCurrentIndex(0);
    check(reopenedRadius->value() == 2., "Changing the groove overwrote a saved radius");
    editor->findChild<QPushButton *>("sheetProfileCreate")->click();
    check(!controller.hasWork() && session.document() == document &&
              !session.preferredDieGroove() && controller.dxfFlatPattern() == savedContour &&
              session.bend(0)->catalogTools == chosen,
          "Changing only the preference rebuilt the profile, flat pattern or assignment");
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    entry->click();
    editor = window.findChild<QDialog *>("sheetProfileDialog");
    check(editor && editor->isVisible(), "Cannot reopen the editor after clearing the preference");
    editor->findChild<QComboBox *>("sheetProfileDieChoice")->setCurrentIndex(wider);
    editor->findChild<QDoubleSpinBox *>("sheetProfileLength")->setValue(500);
    editor->findChild<QPushButton *>("sheetProfileCreate")->click();
    wait([&] { return !controller.hasWork(); });
    if (const auto &error = session.error())
        throw std::runtime_error(error->detail);
    check(session.document() != document && session.document()->metadata().sheetProfile &&
              session.document()->metadata().sheetProfile->lengthMm == 500 &&
              session.document()->metadata().sheetProfile->bends.front().insideRadiusMm == 2. &&
              session.preferredDieGroove() == preferredDie && session.modified() &&
              session.projectPath() == path && controller.dxfFlatPattern() != savedContour,
          "Applying the profile changed its identity or kept an obsolete result");

    stepExport->trigger();
    const auto editedStepPath = output.filePath("edited.stp");
    picker = stepPicker();
    selectStepPath(picker, editedStepPath);
    QMetaObject::invokeMethod(picker, "accept", Qt::DirectConnection);
    QFile editedStep(editedStepPath);
    check(editedStep.open(QIODevice::ReadOnly) &&
              editedStep.readAll().toStdString() == session.document()->sourceStep() &&
              session.document()->sourceStep() != document->sourceStep(),
          "STEP export did not use the updated profile snapshot");
    editedStep.close();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);

    stepExport->trigger();
    const QPointer<QFileDialog> obsolete = stepPicker();
    const auto staleStepPath = output.filePath("stale.step");
    selectStepPath(obsolete, staleStepPath);
    controller.open(native(stepPath));
    wait([&] { return !controller.hasWork(); });
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    const auto imported = session.document();
    check(imported && !imported->metadata().sheetProfile &&
              imported->metadata().bendAnalysis.bends.size() == 1,
          "The exported body did not reopen as an ordinary 2 mm STEP model with one bend");
    const auto importedThickness = application::suggestThickness(imported->metadata().thickness);
    const auto &importedBend = imported->metadata().bendAnalysis.bends.front();
    const auto &originalBend = document->metadata().bendAnalysis.bends.front();
    check(importedThickness && std::abs(*importedThickness - 2.) < 1.e-6 &&
              std::abs(importedBend.lengthMm - originalBend.lengthMm) < 1.e-6 &&
              std::abs(importedBend.angleRadians - originalBend.angleRadians) < 1.e-6 &&
              std::abs(importedBend.innerRadiusMm - originalBend.innerRadiusMm) < 1.e-6 &&
              std::abs(imported->metadata().volumeMm3 - document->metadata().volumeMm3) < 1.e-5,
          "Importing the exported STEP changed the model dimensions");
    check((!obsolete || !obsolete->isVisible()) && !QFile::exists(staleStepPath),
          "Replacing a drawn model left a stale STEP save dialog or file");
    check(!stepExport->isEnabled(), "STEP export remained enabled for an ordinary import");
    wait([&] { return !stepExportButton->isVisible(); });
    controller.closeDocument();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    window.setSheetProfileBuilder({});
}

void checkTwoEndedProfileSketch(ui::MainWindow &window,
                                const std::shared_ptr<project::ProjectFiles> &files) {
    window.setSheetProfileBuilder(std::make_shared<cad::SheetProfileBuilder>());
    auto *entry = window.findChild<QPushButton *>("sheetProfileAction");
    const auto openSketch = [&] {
        entry->click();
        auto *dialog = window.findChild<QDialog *>("sheetProfileDialog");
        check(dialog && dialog->isVisible(), "Cannot open the profile sketch");
        dialog->findChild<QDoubleSpinBox *>("sheetProfileThickness")->setValue(2.);
        dialog->findChild<QComboBox *>("sheetProfileMaterial")->setCurrentIndex(1);
        dialog->findChild<QDoubleSpinBox *>("sheetProfileDefaultRadius")->setValue(2.);
        QApplication::processEvents();
        return dialog;
    };
    auto *dialog = openSketch();
    check(!dialog->findChild<QToolButton *>("sheetProfileNumbers") &&
              !dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange1"),
          "The empty sketch still has a separate numeric mode or starts with a flange");
    auto *add = dialog->findChild<QPushButton *>("sheetProfileAddFlange");
    check(add && add->isEnabled(), "Cannot start a sketch from the dimensions table");
    add->click();
    auto *pendingLength = dialog->findChild<QDoubleSpinBox *>("sheetProfilePendingLength");
    check(pendingLength && pendingLength->isVisible() &&
              !dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange1"),
          "Adding a flange from the table should open a draft row first");
    pendingLength->findChild<QLineEdit *>()->setText(QStringLiteral("60,25"));
    pressSketchKey(pendingLength, Qt::Key_Return);
    const auto *first = dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange1");
    check(first && first->value() == 60.25 &&
              !dialog->findChild<QDoubleSpinBox *>("sheetProfileAngle1"),
          "Enter did not set the exact first flange length");
    dialog->reject();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);

    dialog = openSketch();
    auto *canvas = dialog->findChild<QWidget *>("sheetProfileCanvas");
    auto *undo = dialog->findChild<QToolButton *>("sheetProfileUndo");
    auto *redo = dialog->findChild<QToolButton *>("sheetProfileRedo");
    check(canvas && undo && redo, "Cannot draw a profile or access undo and redo");
    const auto click = [canvas](double x, double y, Qt::KeyboardModifiers modifiers = {}) {
        clickSketch(canvas, x, y, modifiers);
    };
    const auto value = [&](const char *name) {
        const auto *field = dialog->findChild<QDoubleSpinBox *>(name);
        check(field, "The expected sketch dimension is missing");
        return field->value();
    };

    click(-60., 30.);
    pressSketchKey(canvas, Qt::Key_Escape);
    check(dialog->isVisible() && !dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange1"),
          "Esc from the first point closed the sketch or committed a flange");
    click(-56., 30.);
    click(50., 34.);
    const double middleLength = value("sheetProfileFlange1");
    pressSketchKey(canvas, Qt::Key_Escape);
    check(dialog->isVisible(), "Esc closed the sketch instead of ending the extension");
    click(-60., 30.);
    check(!dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange2"),
          "Picking the beginning of the chain added a flange");
    click(-58., -55.);
    check(value("sheetProfileFlange2") == middleLength && value("sheetProfileAngle1") == 90.,
          "Soft horizontal or vertical alignment failed when extending from the beginning");
    const double firstLength = value("sheetProfileFlange1");
    const auto *profileEditor = qobject_cast<ui::SheetProfileDialog *>(dialog);
    check(profileEditor, "Cannot read the sketch placement");
    const double editedOrientation = profileEditor->orientationRadians();
    undo->click();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    check(!dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange2") &&
              std::abs(profileEditor->orientationRadians()) < 1.e-8 && redo->isEnabled(),
          "Undo did not restore the original placement after prepending a flange");
    redo->click();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    check(value("sheetProfileFlange1") == firstLength &&
              profileEditor->orientationRadians() == editedOrientation && !redo->isEnabled(),
          "Redo did not recover the prepended flange and its placement");

    const auto beforeFinish = profileEditor->profile();
    const QPointF blank(canvas->width() / 2. + 125., canvas->height() / 2. + 70.);
    QMouseEvent moveBeforeFinish(QEvent::MouseMove, blank, canvas->mapToGlobal(blank.toPoint()),
                                 Qt::NoButton, Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(canvas, &moveBeforeFinish);
    check(canvas->cursor().shape() == Qt::CrossCursor, "Cannot exercise the drawing cursor");
    clickSketch(canvas, 125., 70., {}, Qt::RightButton);
    check(dialog->isVisible() && profileEditor->profile() == beforeFinish &&
              canvas->cursor().shape() == Qt::ArrowCursor,
          "Right-click closed the sketch, changed existing flanges or kept the drawing cursor");
    click(125., 70.);
    check(profileEditor->profile() == beforeFinish,
          "Clicking the empty canvas extended the sketch after right-click");
    click(50., 30.);
    check(!dialog->findChild<QWidget *>("sheetProfileNumericInput") &&
              !dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange3"),
          "Picking a free end added a flange or opened a form");
    click(110., -25.);
    auto *angle = dialog->findChild<QDoubleSpinBox *>("sheetProfileAngle2");
    auto *number = dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange3");
    check(angle && number, "The next click did not extend the selected end");
    check(std::abs(angle->value() - 135.) < 1.e-6,
          "Soft diagonal alignment did not snap to 45 degrees");
    angle->setValue(142.37);
    number->setValue(34.25);
    check(value("sheetProfileFlange1") == firstLength &&
              value("sheetProfileFlange2") == middleLength &&
              value("sheetProfileFlange3") == 34.25 && value("sheetProfileAngle2") == 142.37,
          "The opposite end did not accept exact dimensions or changed an existing flange");

    const double scale = 110. / middleLength;
    const double heading = 37.63 * std::numbers::pi / 180.;
    click(50. + 34.25 * scale * std::cos(heading), 30. - 34.25 * scale * std::sin(heading) - 60.,
          Qt::ShiftModifier);
    check(std::abs(value("sheetProfileAngle3") - 127.63) < 1.e-6,
          "Shift missed the absolute vertical after a flange with a fractional angle");
    dialog->activateWindow();
    wait([&] { return dialog->isActiveWindow(); });
    const auto historyKey = [&](int key, Qt::KeyboardModifiers modifiers = Qt::ControlModifier) {
        canvas->setFocus();
        check(canvas->hasFocus(), "Cannot focus the active sketch for keyboard history");
        pressSketchKey(canvas, key, modifiers);
    };
    const auto lastLength = value("sheetProfileFlange4");
    historyKey(Qt::Key_Z);
    check(!dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange4") &&
              value("sheetProfileFlange3") == 34.25 && redo->isEnabled(),
          "Undo did not remove exactly one accepted flange");
    historyKey(Qt::Key_Y);
    check(value("sheetProfileFlange4") == lastLength && !redo->isEnabled(),
          "Ctrl+Y did not restore the accepted flange");
    historyKey(Qt::Key_Z);
    historyKey(Qt::Key_Z, Qt::ControlModifier | Qt::ShiftModifier);
    check(value("sheetProfileFlange4") == lastLength && !redo->isEnabled(),
          "Ctrl+Shift+Z did not restore the accepted flange");
    historyKey(Qt::Key_Z);
    dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange3")->setValue(35.);
    check(!redo->isEnabled(), "Editing after undo did not discard the old redo history");
    undo->click();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    check(!dialog->findChild<QDoubleSpinBox *>("sheetProfileFlange4") &&
              value("sheetProfileFlange3") == 34.25 && redo->isEnabled(),
          "Undo did not restore the previous exact dimension");

    auto *dimensions = dialog->findChild<QTableWidget *>("sheetProfileDimensions");
    auto *direction = dialog->findChild<QToolButton *>("sheetProfileDirection1");
    check(dimensions && dimensions->horizontalHeaderItem(2) &&
              dimensions->horizontalHeaderItem(2)->text() == QStringLiteral("Направление") &&
              direction && !direction->isCheckable() && !direction->icon().isNull() &&
              !direction->accessibleName().isEmpty() && !direction->toolTip().isEmpty(),
          "A profile bend needs a labelled direction button with a current-direction icon");
    dimensions->setCurrentCell(1, 0);
    const auto originalProfile = profileEditor->profile();
    auto reversedProfile = originalProfile;
    reversedProfile.bends.front().turnLeft = !reversedProfile.bends.front().turnLeft;
    const auto originalIcon = direction->icon().cacheKey();
    direction->click();
    direction = dialog->findChild<QToolButton *>("sheetProfileDirection1");
    check(direction && !direction->icon().isNull() &&
              direction->icon().cacheKey() != originalIcon && dimensions->currentRow() == 0 &&
              profileEditor->profile() == reversedProfile,
          "One click must reverse only the selected bend and update its icon");
    historyKey(Qt::Key_Z);
    check(profileEditor->profile() == originalProfile, "Undo did not restore the bend direction");
    historyKey(Qt::Key_Y);
    check(profileEditor->profile() == reversedProfile, "Redo did not reapply the bend direction");
    historyKey(Qt::Key_Z);

    auto *create = dialog->findChild<QPushButton *>("sheetProfileCreate");
    check(create && create->isEnabled(), "The sketch edited from both ends is invalid");
    create->click();
    auto &controller = window.importController();
    wait([&] { return !controller.hasWork(); });
    if (const auto &error = controller.session().error())
        throw std::runtime_error(error->detail);
    const auto document = controller.session().document();
    check(document && document->metadata().sheetProfile &&
              document->metadata().sheetProfile->flangeMm ==
                  std::vector<double>{firstLength, middleLength, 34.25} &&
              document->metadata().bendAnalysis.bends.size() == 2,
          "CAD did not publish the exact profile extended from both ends");
    const auto *editRadius = window.findChild<QAbstractButton *>("editModelBendRadius");
    check(editRadius && !editRadius->isVisible() && entry->isVisible() && entry->isEnabled(),
          "A drawn part should use its existing profile editor for radius changes");
    const double orientation = controller.session().sheetProfileOrientationRadians();
    check(std::abs(orientation + std::numbers::pi / 2.) < 1.e-8,
          "The new first flange did not keep its original screen direction");

    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    entry->click();
    auto *policyEditor = window.findChild<ui::SheetProfileDialog *>("sheetProfileDialog");
    check(policyEditor && policyEditor->isVisible(),
          "Cannot edit the radius of the published profile");
    auto *mode = policyEditor->findChild<QToolButton *>("sheetProfileRadiusMode1");
    check(mode, "Cannot access the published profile's radius mode");
    mode->click();
    const auto recipe = policyEditor->profile();
    check(recipe.radiusPolicy && !recipe.radiusPolicy->followsCommon.front() &&
              recipe.bends == document->metadata().sheetProfile->bends,
          "Switching to a fixed radius changed the accepted geometry");
    const auto revision = controller.session().revision();
    const auto editRevision = controller.session().editRevision();
    policyEditor->findChild<QPushButton *>("sheetProfileCreate")->click();
    check(!controller.hasWork() && controller.session().document() == document &&
              controller.session().revision() == revision &&
              controller.session().editRevision() == editRevision &&
              controller.session().sheetProfileRadiusPolicy() == recipe.radiusPolicy,
          "A radius mode change rebuilt the model or did not reach the document session");

    QTemporaryDir output;
    check(output.isValid(), "Cannot create a folder for the oriented sketch project");
    const auto path = native(output.filePath("oriented-profile.bend"));
    controller.saveProject(path, files);
    wait([&] { return !controller.hasWork(); });
    check(!controller.session().modified() && controller.session().projectPath() == path,
          "Cannot save the oriented sketch project");
    controller.closeDocument();
    controller.open(path);
    wait([&] { return !controller.hasWork(); });
    const auto reopened = controller.session().document();
    check(reopened && reopened->metadata().sheetProfile == recipe &&
              controller.session().sheetProfileOrientationRadians() == orientation,
          "Reopening the project changed the sketch or its radius settings");
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    entry->click();
    auto *reopenedEditor = window.findChild<ui::SheetProfileDialog *>("sheetProfileDialog");
    check(reopenedEditor && reopenedEditor->orientationRadians() == orientation,
          "The editor did not restore the direction of the reopened sketch");
    auto *reopenedCanvas = reopenedEditor->findChild<QWidget *>("sheetProfileCanvas");
    check(reopenedCanvas, "Cannot access the reopened sketch canvas");
    clickSketch(reopenedCanvas, -120., -70.);
    check(reopenedEditor->profile() == recipe,
          "An empty canvas click extended a reopened profile before a free end was picked");
    reopenedEditor->reject();
    controller.closeDocument();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
}

void clickBendRow(QListView &list, const QModelIndex &index) {
    list.scrollTo(index);
    const auto point = list.visualRect(index).center();
    const auto global = list.viewport()->mapToGlobal(point);
    QMouseEvent down(QEvent::MouseButtonPress, point, global, Qt::LeftButton, Qt::LeftButton, {});
    QMouseEvent up(QEvent::MouseButtonRelease, point, global, Qt::LeftButton, Qt::NoButton, {});
    QApplication::sendEvent(list.viewport(), &down);
    QApplication::sendEvent(list.viewport(), &up);
}

void checkBendRadiusWorkflow(const std::shared_ptr<project::ProjectFiles> &files,
                             const QString &sample, bool crossingHoles) {
    constexpr double targetRadius = 8.43;
    ui::MainWindow window({"test", "test"}, files, files,
                          std::make_shared<cad::SingleBendPreviewBuilder>());
    window.setAutomaticPartInputPrompt(false);
    window.setFlatPatternBuilder(std::make_shared<cad::FlatPatternBuilder>());
    window.setDrawingBuilder(std::make_shared<cad::BendingDrawingBuilder>());
    window.setBendRadiusBuilder(std::make_shared<cad::BendRadiusBuilder>());
    window.resize(1280, 850);
    window.show();
    window.openStep(sample);
    auto &controller = window.importController();
    wait([&] { return !controller.hasWork(); });
    const auto source = controller.session().document();
    check(source && !source->metadata().bendAnalysis.bends.empty(),
          "Cannot open the radius fixture");
    check(controller.setUnfoldSettings({core::SheetMaterial::MildSteel, .5, 1}),
          "Cannot set a fixed K for the radius comparison");
    const auto revision = controller.session().revision();
    auto *flatButton = window.findChild<QAbstractButton *>("showFlatPattern");
    auto *partButton = window.findChild<QAbstractButton *>("showPartModel");
    auto *partStage = window.findChild<QToolButton *>("processStage0");
    auto *editRadius = window.findChild<QAbstractButton *>("editModelBendRadius");
    auto *editInputs = window.findChild<QPushButton *>("editPartInputs");
    auto *diagnostics = window.findChild<QAbstractButton *>("measurementsToggle");
    auto *evidence = window.findChild<QComboBox *>("thicknessEvidence");
    auto *radiusPanel = window.findChild<QWidget *>("bendRadiusPanel");
    auto *radius = window.findChild<QDoubleSpinBox *>("modelBendRadius");
    auto *scope = window.findChild<QComboBox *>("modelBendRadiusScope");
    auto *radiusText = radius ? radius->findChild<QLineEdit *>() : nullptr;
    const auto *radiusStatus = window.findChild<QLabel *>("modelBendRadiusStatus");
    const auto *flatStatus = window.findChild<QLabel *>("flatPatternStatus");
    const auto *viewer = window.findChild<viewer::ViewerWidget *>();
    auto *pdf = window.findChild<QAction *>("bendingDrawingAction");
    auto *dxf = window.findChild<QAction *>("flatDxfAction");
    auto *step = window.findChild<QAction *>("exportStepModelAction");
    check(flatButton && partButton && partStage && editRadius && editInputs && diagnostics &&
              evidence && radiusPanel && radius && radiusText && radiusStatus && scope &&
              flatStatus && viewer && pdf && dxf && step,
          "The radius editor or its export actions were not found");
    check(!radiusPanel->findChild<QAbstractButton *>("previewModelBendRadius") &&
              !radiusPanel->findChild<QAbstractButton *>("applyModelBendRadius") &&
              !radiusPanel->findChild<QAbstractButton *>("cancelModelBendRadius"),
          "The radius editor should apply directly from its numeric field");
    check(partButton->isChecked() && !flatButton->isChecked() && editRadius->isVisible() &&
              editRadius->isEnabled() && !radius->isVisible() && !controller.flatPattern(),
          "Opening a part should offer a compact radius action in 3D");
    const auto kSummary = [](double k) {
        return QStringLiteral("K %1").arg(
            QLocale().toString(k, 'g', QLocale::FloatingPointShortest));
    };
    const auto thickness = application::suggestThickness(source->metadata().thickness);
    const auto inputLines = editInputs->text().split(QLatin1Char('\n'));
    check(editInputs->isVisible() && editInputs->isEnabled() &&
              !window.findChild<QAbstractButton *>("editPartK") && inputLines.size() == 2 &&
              thickness &&
              inputLines.back().contains(ui::nonzeroMeasurementText(*thickness) +
                                         QStringLiteral(" мм")) &&
              inputLines.back().contains(kSummary(.5)),
          "Thickness and K should share the visible part input action");
    check(diagnostics->isVisible() && !diagnostics->isChecked() && !evidence->isVisible(),
          "Part diagnostics should start collapsed");
    diagnostics->click();
    check(diagnostics->isChecked() && evidence->isVisible(),
          "Expanding diagnostics did not expose the thickness evidence");
    diagnostics->click();
    editRadius->click();
    wait([&] { return radius->isVisible() && radius->isEnabled(); });
    const auto originalFlat = controller.flatPattern();
    check(originalFlat && partButton->isChecked() && !flatButton->isChecked() &&
              scope->currentIndex() == 0 && pdf->isEnabled() && dxf->isEnabled() &&
              !step->isEnabled(),
          "Opening the common radius in 3D did not prepare a flat or changed the visible view");
    const auto checkPreviewStatus = [&](const application::FlatPattern &pattern) {
        const auto &info = pattern.info();
        const auto &bend = info.bends.front();
        check(flatStatus->toolTip().contains(
                  QStringLiteral("Ri %1 ·").arg(ui::measurementText(bend.radiusMm))) &&
                  flatStatus->toolTip().contains(
                      QStringLiteral("BA %1 мм").arg(ui::measurementText(bend.allowanceMm))),
              "The flat tooltip did not follow the displayed pattern");
        if (viewer->isReady()) {
            const auto dimensions =
                QStringLiteral("%1 × %2 мм")
                    .arg(ui::measurementText(info.bounds.maximum.x - info.bounds.minimum.x),
                         ui::measurementText(info.bounds.maximum.y - info.bounds.minimum.y));
            check(flatStatus->text().contains(dimensions),
                  "The flat status dimensions did not follow the displayed pattern");
        }
    };
    const auto originalRadius = radius->value();
    const auto originalText = radiusText->text();
    const auto unchanged = [&] {
        return controller.session().document() == source &&
               controller.session().revision() == revision &&
               controller.flatPattern() == originalFlat;
    };
    const auto typeRadius = [&](double value) {
        window.activateWindow();
        wait([&] { return window.isActiveWindow(); });
        radius->setFocus();
        const auto *focus = QApplication::focusWidget();
        check(focus == radius || focus == radiusText, "Cannot focus the radius input");
        radiusText->selectAll();
        const auto text = radius->locale().toString(value, 'f', 2);
        for (const auto digit : text) {
            const auto key = digit.isDigit()             ? Qt::Key_0 + digit.digitValue()
                             : digit == QLatin1Char(',') ? Qt::Key_Comma
                                                         : Qt::Key_Period;
            QKeyEvent down(QEvent::KeyPress, key, {}, QString(digit));
            QKeyEvent up(QEvent::KeyRelease, key, {}, QString(digit));
            QApplication::sendEvent(radiusText, &down);
            QApplication::sendEvent(radiusText, &up);
            check(!controller.isBendRadiusEditing() && !controller.hasWork(),
                  "Typing a radius prepared an intermediate value");
        }
    };
    const auto passDebounce = [] {
        QElapsedTimer elapsed;
        elapsed.start();
        while (elapsed.elapsed() < 350) {
            QApplication::processEvents();
            QThread::msleep(2);
        }
    };
    typeRadius(targetRadius);
    check(radiusText->text() != originalText && radius->value() == originalRadius && unchanged(),
          "The edited text should be distinct from the committed radius");
    passDebounce();
    check(!controller.isBendRadiusEditing() && !controller.hasWork() && unchanged(),
          "Leaving uncommitted text in the radius field should not start CAD work");
    pressSketchKey(radiusText, Qt::Key_Escape);
    check(radiusText->text() == originalText && unchanged(),
          "Escape did not restore the typed radius without changing the model");

    radius->setValue(targetRadius + 1.);
    radius->setValue(targetRadius + 2.);
    check(controller.isBendRadiusEditing() && unchanged(),
          "Rapid radius steps should keep the applied flat while queued");
    pressSketchKey(radiusText, Qt::Key_Escape);
    passDebounce();
    check(!controller.isBendRadiusEditing() && !controller.hasWork() &&
              radius->value() == originalRadius && unchanged(),
          "A coalesced radius edit was still published after Escape");

    if (!crossingHoles) {
        radius->setValue(.001);
        check(controller.isBendRadiusEditing() && unchanged(),
              "The validation fixture did not queue a check");
        wait([&] { return !controller.isBendRadiusEditing() && !controller.hasWork(); });
        check(radiusStatus->isVisible() &&
                  radiusStatus->text().contains(QStringLiteral("R0,001 не применён.")) &&
                  radiusStatus->text().contains(
                      QStringLiteral("Текущий R%1.").arg(ui::measurementText(originalRadius, 4))) &&
                  radiusStatus->text().contains(QStringLiteral("допустимый положительный")) &&
                  radius->value() == originalRadius && unchanged() && pdf->isEnabled() &&
                  dxf->isEnabled(),
              "A failed radius check should report the error and retain the applied model and "
              "exports");
    }
    if (crossingHoles) {
        auto *bendList = window.findChild<QListView *>("bendList");
        auto *editSelected = window.findChild<QAbstractButton *>("editSelectedModelBendRadius");
        check(bendList && bendList->isVisible() && editSelected && !editSelected->isVisible(),
              "The imported part's automatic selection should leave the radius scope at all bends");
        const QRegularExpression zoneLabel(QStringLiteral("^B\\d+"));
        QModelIndex index;
        QString zone;
        for (int row = 0; row < bendList->model()->rowCount() && zone.isEmpty(); ++row) {
            index = bendList->model()->index(row, 0);
            zone = zoneLabel.match(index.data().toString()).captured();
        }
        check(index.isValid() && !zone.isEmpty(),
              "The visible bend list did not expose a recognized single-zone bend");
        clickBendRow(*bendList, index);
        check(editSelected->isVisible() && editSelected->isEnabled(),
              "Clicking a bend did not offer to edit its radius");
        editSelected->click();
        check(scope->currentText() == zone,
              "Editing a selected bend did not narrow the radius scope");
        radius->setValue(originalRadius + 1.);
        scope->setCurrentIndex(0);
        check(radius->value() == 0. && radius->text() == QStringLiteral("Разные"),
              "Changing a single bend should show mixed values in the all-bends scope");
    }
    check(!radiusPanel->findChild<QCheckBox *>(),
          "The radius editor should preserve verified circular openings automatically");
    const auto &sourceBends = source->metadata().bendAnalysis.bends;
    check(std::all_of(sourceBends.begin(), sourceBends.end(),
                      [originalRadius](const auto &bend) {
                          return std::abs(bend.innerRadiusMm - originalRadius) < .001 &&
                                 std::abs(bend.angleRadians - std::numbers::pi / 2.) < .001;
                      }),
          "Radius fixture did not contain a uniform right-angle section");

    if (crossingHoles) {
        radius->setValue(targetRadius);
    } else {
        typeRadius(targetRadius);
        pressSketchKey(radiusText, Qt::Key_Return);
    }
    check(controller.isBendRadiusEditing() && !pdf->isEnabled() && !dxf->isEnabled() &&
              !step->isEnabled() && unchanged(),
          "Committing the radius should keep the applied geometry while disabling exports");
    flatButton->click();
    check(flatButton->isChecked() && controller.isBendRadiusEditing() &&
              std::abs(radius->value() - targetRadius) < .001,
          "Viewing the flat during a radius edit dropped its draft");
    checkPreviewStatus(*originalFlat);
    if (viewer->isReady() && evidence->count() > 0) {
        auto *showFaces = window.findChild<QPushButton *>("showThicknessFaces");
        diagnostics->click();
        check(showFaces && showFaces->isVisible() && showFaces->isEnabled(),
              "Diagnostics hid the available source thickness faces");
        showFaces->click();
        check(partButton->isChecked() && controller.isBendRadiusEditing() && unchanged(),
              "Showing thickness faces did not return to 3D with the pending radius");
        diagnostics->click();
        flatButton->click();
    }
    partStage->click();
    check(partButton->isChecked() && controller.isBendRadiusEditing() &&
              std::abs(radius->value() - targetRadius) < .001,
          "Returning to 3D through the part stage during a radius edit dropped its draft");
    if (crossingHoles)
        flatButton->click();

    wait([&] {
        return controller.session().document() != source && !controller.hasWork() &&
               !controller.isBendRadiusEditing();
    });
    application::BendRadiusVariant candidate{controller.session().document(),
                                             controller.flatPattern()};
    check(candidate.document && candidate.flat && controller.session().revision() == revision + 1 &&
              controller.dxfFlatPattern() == candidate.flat && pdf->isEnabled() &&
              dxf->isEnabled() && step->isEnabled() &&
              (crossingHoles ? flatButton : partButton)->isChecked(),
          "A confirmed radius should publish the matching model and flat once in the current view");
    if (crossingHoles)
        checkPreviewStatus(*candidate.flat);
    check(scope->count() ==
                  static_cast<int>(candidate.document->metadata().bendAnalysis.bends.size()) + 1 &&
              std::abs(radius->value() - targetRadius) < .001,
          "The applied variant lost its recognized bend labels or current radii");
    const auto &initialRecipe = candidate.document->metadata().appliedBendRadius;
    check(initialRecipe && initialRecipe->source == source &&
              initialRecipe->radii ==
                  std::vector<std::optional<double>>(sourceBends.size(), targetRadius),
          "The common radius should replace every radius and retain the original geometry recipe");
    const auto width = [](const application::FlatPattern &flat) {
        const auto &b = flat.info().bounds;
        return std::min(b.maximum.x - b.minimum.x, b.maximum.y - b.minimum.y);
    };
    const auto delta =
        sourceBends.size() * (targetRadius - originalRadius) * (std::numbers::pi / 2. - 2.);
    const auto hasFourExactCircles = [](const application::FlatCutProfile &profile) {
        return std::count_if(profile.loops.begin(), profile.loops.end(), [](const auto &loop) {
                   return std::abs(loop.radiusMm - 8.5) < 1.e-5 && loop.vertices.empty();
               }) == 4;
    };
    check(std::abs(width(*candidate.flat) - width(*originalFlat) - delta) < 1.e-4 &&
              candidate.flat->info().cutProfile->loops.size() ==
                  originalFlat->info().cutProfile->loops.size(),
          "A radius draft changed the cut topology or gave a wrong developed width");
    check(!crossingHoles || (candidate.flat->info().ignoredCrossBendCutouts == 4 &&
                             hasFourExactCircles(*candidate.flat->info().cutProfile)),
          "The revised blank did not automatically retain its four analytic Ø17 circles");
    if (crossingHoles) {
        const auto initial = candidate;
        dxf->trigger();
        const QPointer<QDialog> previousExport = window.findChild<QDialog *>("flatDxfDialog");
        auto *previousSave =
            previousExport ? previousExport->findChild<QPushButton *>("flatDxfSave") : nullptr;
        check(previousSave && previousSave->isEnabled(), "The original DXF preview did not open");
        check(editInputs->isVisible() && editInputs->isEnabled(),
              "The applied variant must allow editing part inputs");
        editInputs->click();
        auto *inputs = window.findChild<QDialog *>("partInputDialog");
        auto *factor = inputs ? inputs->findChild<QLineEdit *>("partUnfoldK") : nullptr;
        auto *commit = inputs ? inputs->findChild<QPushButton *>("partInputContinue") : nullptr;
        check(factor && !factor->isReadOnly() && commit,
              "The part input dialog did not offer to change the radius variant's K");
        factor->setText(QStringLiteral("0,43"));
        commit->click();
        check(controller.hasWork() && controller.session().document() == initial.document &&
                  controller.session().unfoldSettings().manualK == .5 && !step->isEnabled() &&
                  !previousSave->isEnabled(),
              "Changing K published mismatched inputs and STEP or allowed a stale export");
        wait([&] { return !controller.hasWork(); });
        const auto rebuilt = controller.session().document();
        check(rebuilt && rebuilt != initial.document && controller.flatPattern() &&
                  controller.session().unfoldSettings().manualK == .43 &&
                  rebuilt->metadata().appliedBendRadius &&
                  rebuilt->metadata().appliedBendRadius->source == source,
              "Changing K did not rebuild the radius variant from the source STEP");
        check(editInputs->text().contains(kSummary(.43)),
              "The part input action did not show the applied K");
        candidate = {rebuilt, controller.flatPattern()};
        const auto &profile = *candidate.flat->info().cutProfile;
        check(std::abs(width(*initial.flat) - width(*candidate.flat) -
                       sourceBends.size() * .07 * 6 * std::numbers::pi / 2.) < 1.e-4 &&
                  profile.loops.size() == initial.flat->info().cutProfile->loops.size() &&
                  hasFourExactCircles(profile),
              "The new K lost an exact circle or produced the wrong developed width");
        QDialog *refreshedExport = nullptr;
        wait([&] {
            refreshedExport = window.findChild<QDialog *>("flatDxfDialog");
            return refreshedExport && refreshedExport != previousExport &&
                   refreshedExport->isVisible();
        });
        refreshedExport->reject();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    }

    {
        QTemporaryDir folder;
        check(folder.isValid(), "Cannot allocate a folder for the radius variant STEP");
        step->trigger();
        auto *picker = window.findChild<QFileDialog *>("stepModelFileDialog");
        check(picker && picker->isVisible(), "The radius variant could not open STEP export");
        const auto filename = folder.filePath("radius-8.43.step");
        picker->selectFile(filename);
        wait([&] { return picker->selectedFiles().value(0) == filename; });
        QMetaObject::invokeMethod(picker, "accept", Qt::DirectConnection);
        QFile saved(filename);
        check(saved.open(QIODevice::ReadOnly) &&
                  saved.readAll().toStdString() == candidate.document->sourceStep() &&
                  candidate.document->sourceStep() != source->sourceStep(),
              "STEP export did not use the checked variant snapshot");
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    }

    pdf->trigger();
    wait([&] { return controller.drawing() || controller.drawingError(); });
    if (const auto &error = controller.drawingError())
        throw std::runtime_error(error->detail);
    const auto drawing = controller.drawing();
    check(drawing && drawing->preparedFlatPattern == candidate.flat && drawing->flatPattern &&
              drawing->bends.size() == sourceBends.size() &&
              std::all_of(drawing->bends.begin(), drawing->bends.end(),
                          [](const auto &bend) {
                              return std::abs(bend.innerRadiusMm - targetRadius) < .001;
                          }),
          "The drawing did not use the accepted bend radii and flat pattern");
    auto *drawingDialog = window.findChild<QDialog *>("bendingDrawingDialog");
    check(drawingDialog, "The accepted radius did not open a drawing preview");
    if (crossingHoles) {
        QTemporaryDir folder;
        check(folder.isValid(), "Cannot allocate a folder for the radius PDF and DXF");
        check(saveUiExport(*drawingDialog, "exportDrawingPdf", "drawingPdfFileDialog",
                           folder.filePath("radius.pdf"))
                  .startsWith("%PDF-"),
              "The changed radius did not yield a PDF file");
        drawingDialog->reject();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        dxf->trigger();
        auto *dxfDialog = window.findChild<QDialog *>("flatDxfDialog");
        auto *dxfPreview =
            dxfDialog ? dxfDialog->findChild<ui::FlatDxfPreview *>("flatDxfPreview") : nullptr;
        check(dxfDialog && dxfPreview &&
                  std::abs(std::min(dxfPreview->drawingSize().width(),
                                    dxfPreview->drawingSize().height()) -
                           width(*candidate.flat)) < 1.e-4,
              "DXF preview does not have the confirmed developed width");
        const auto dxfBytes = saveUiExport(*dxfDialog, "flatDxfSave", "flatDxfFileDialog",
                                           folder.filePath("radius.dxf"));
        check(dxfBytes.contains("SECTION") && dxfBytes.contains("BEND") && dxfBytes.contains("EOF"),
              "The changed radius did not yield bend and cutting data in DXF");
        const auto entities = dxfGeometryEntities(dxfBytes, QStringLiteral("0"));
        const QRegularExpression savedRadius(QStringLiteral("\\n40\\n([^\\n]+)"));
        check(std::count_if(entities.begin(), entities.end(),
                            [&](const auto &entity) {
                                const auto match = savedRadius.match(entity);
                                return entity.startsWith("CIRCLE\n") && match.hasMatch() &&
                                       std::abs(match.captured(1).toDouble() - 8.5) < 1.e-5;
                            }) == 4,
              "The laser DXF must contain four analytic Ø17 circles on layer 0");
        dxfDialog->reject();
    } else {
        drawingDialog->reject();
    }
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    if (crossingHoles) {
        QTemporaryDir folder;
        check(folder.isValid(), "Cannot allocate a folder for the radius project");
        const auto projectPath = folder.filePath("radius.bend");
        controller.saveProject(projectPath.toStdString(), files);
        wait([&] { return !controller.hasWork(); });
        check(controller.saveError().isEmpty() && QFile::exists(projectPath),
              "The project did not keep its checked radius and cutting contour");
        controller.open(projectPath.toStdString());
        wait([&] { return !controller.hasWork(); });
        const auto reopened = controller.session().document();
        check(reopened && reopened != candidate.document, "The radius project failed to reopen");
        const auto &recipe = reopened->metadata().appliedBendRadius;
        check(reopened->sourceStep() == candidate.document->sourceStep() && recipe &&
                  recipe->source->sourceStep() == source->sourceStep() &&
                  controller.session().unfoldSettings().manualK == .43 &&
                  controller.dxfFlatPattern() &&
                  controller.dxfFlatPattern()->info().cutProfile->loops.size() ==
                      candidate.flat->info().cutProfile->loops.size() &&
                  hasFourExactCircles(*controller.dxfFlatPattern()->info().cutProfile),
              "Reopening changed the STEP, recipe or cached cutting contour");
        check(controller.setUnfoldSettings({core::SheetMaterial::MildSteel, .5, 1}),
              "The reopened radius variant did not accept a new K");
        wait([&] { return !controller.hasWork(); });
        check(controller.session().document() != reopened &&
                  controller.session().unfoldSettings().manualK == .5 && controller.flatPattern() &&
                  std::abs(width(*controller.flatPattern()) - width(*candidate.flat) -
                           sourceBends.size() * .07 * 6 * std::numbers::pi / 2.) < 1.e-4,
              "The saved recipe could not rebuild the stock with a different K");
    } else {
        constexpr double secondRadius = 8.2;
        typeRadius(secondRadius);
        pressSketchKey(radiusText, Qt::Key_Tab);
        wait([&] {
            return controller.session().document() != candidate.document && !controller.hasWork();
        });
        const auto updated = controller.session().document();
        const auto &recipe = updated->metadata().appliedBendRadius;
        check(recipe && recipe->source == source &&
                  recipe->radii == std::vector<std::optional<double>>{secondRadius} &&
                  controller.session().revision() == revision + 2 && partButton->isChecked(),
              "Tab did not publish the second radius from the original STEP while keeping 3D");
        const auto variantRevision = controller.session().revision();
        radius->setValue(originalRadius);
        wait([&] { return controller.session().document() == source && !controller.hasWork(); });
        check(controller.session().revision() == variantRevision + 1 &&
                  !controller.isBendRadiusEditing() && !controller.bendRadiusProposal() &&
                  controller.flatPattern() == originalFlat &&
                  controller.dxfFlatPattern() == originalFlat && pdf->isEnabled() &&
                  dxf->isEnabled() && !step->isEnabled(),
              "Applying the original radius did not restore its model and export state");
    }
}

void checkExportedCutProfile(const application::FlatPatternInfo &info, const QByteArray &bytes) {
    const auto frame = ui::flatDxfFrame(info);
    const auto entities = dxfGeometryEntities(bytes, QStringLiteral("0"));
    qsizetype entityIndex = 0;
    constexpr double tolerance = 1.e-4;
    const auto closeEnough = [](auto a, auto b) { return std::abs(a - b) <= tolerance; };
    for (const auto &loop : info.cutProfile->loops) {
        const auto count = loop.radiusMm > 0 ? 1 : loop.vertices.size();
        for (std::size_t edge = 0; edge < count; ++edge) {
            check(entityIndex < entities.size(), "The saved DXF omitted part of a cutting contour");
            const auto tags = entities[entityIndex++].split(QLatin1Char('\n'));
            const auto value = [&](int code) {
                for (qsizetype i = 1; i + 1 < tags.size(); i += 2)
                    if (tags[i] == QString::number(code)) {
                        bool valid = false;
                        const auto number = tags[i + 1].toDouble(&valid);
                        if (valid && std::isfinite(number))
                            return number;
                        break;
                    }
                throw std::runtime_error("Missing or invalid DXF geometry coordinate");
            };
            const auto matchesXY = [&](int x, int y, const application::PointMm &expected) {
                return closeEnough(value(x), expected.x) && closeEnough(value(y), expected.y);
            };
            if (loop.radiusMm > 0) {
                check(tags.front() == QStringLiteral("CIRCLE") &&
                          closeEnough(value(40), loop.radiusMm) &&
                          matchesXY(10, 20, frame.map(loop.centre)),
                      "DXF changed a verified circle's size or position");
                continue;
            }
            const auto &vertex = loop.vertices[edge];
            const auto start = frame.map(vertex.point);
            const auto end = frame.map(loop.vertices[(edge + 1) % count].point);
            if (vertex.bulge == 0) {
                check(tags.front() == QStringLiteral("LINE") && matchesXY(10, 20, start) &&
                          matchesXY(11, 21, end),
                      "DXF changed a verified cutting line");
            } else {
                const auto angle = [&](int code) { return value(code) * std::numbers::pi / 180; };
                const auto centreX = value(10), centreY = value(20), radius = value(40);
                const auto startAngle = angle(50), endAngle = angle(51);
                const auto sweep =
                    std::fmod(endAngle - startAngle + 2 * std::numbers::pi, 2 * std::numbers::pi);
                const auto matchesAt = [&](double radians, const application::PointMm &point) {
                    return closeEnough(centreX + radius * std::cos(radians), point.x) &&
                           closeEnough(centreY + radius * std::sin(radians), point.y);
                };
                check(tags.front() == QStringLiteral("ARC") &&
                          matchesAt(startAngle, vertex.bulge > 0 ? start : end) &&
                          matchesAt(endAngle, vertex.bulge > 0 ? end : start) &&
                          closeEnough(sweep, 4 * std::abs(std::atan(vertex.bulge))),
                      "DXF changed a verified cutting arc");
            }
        }
    }
    check(entityIndex == entities.size(), "DXF contains extra cutting entities");
}

void checkDxfMirroring(const std::shared_ptr<project::ProjectFiles> &files) {
    auto snapshot = std::make_shared<LateBuilder::Snapshot>();
    auto profile = std::make_shared<application::FlatCutProfile>();
    const application::FlatCutLoop outer{
        {{{10, 10, 0}, 1}, {{110, 10, 0}}, {{110, 50, 0}}, {{25, 50, 0}}, {{10, 35, 0}}}};
    profile->loops = {outer, {{}, {85, 35, 0}, 3}};
    snapshot->data.cutProfile = profile;
    snapshot->data.bends = {{0, {10, 30, 0}, {110, 30, 0}, {}, 1, 1, 2, .5, 5}};

    QTemporaryDir output;
    check(output.isValid(), "Cannot create a DXF mirror test folder");
    const auto sample = QString::fromUtf8(BENDING_EXAMPLE_DIR) + "/bend-90-6mm.step";
    const auto document = application::resultDocument(files->load(native(sample), {}, {}));
    const auto bundle = output.filePath("mirroring.bend");
    check(document && !files->save(native(bundle), *document, {}, {}, {},
                                   {core::SheetMaterial::MildSteel, .5, 1}, {},
                                   application::ProjectDxf{snapshot, {}}),
          "Cannot save the DXF mirror fixture");

    ui::ImportController controller(files, [](auto, auto) { return QString{}; });
    controller.open(native(bundle));
    wait([&] { return !controller.hasWork(); });
    const auto original = controller.dxfFlatPattern();
    check(bool(original), "The DXF mirror fixture has no cutting profile after opening");

    const auto savedStatus = QStringLiteral("DXF сохранён.");
    const auto changedStatus = QStringLiteral("Сохранённый DXF изменился.");
    const auto initialPath = output.filePath("orientation-0.dxf");
    QByteArray replacementDxf;
    const auto paths = [](const ui::FlatDxfPreview &view) {
        std::vector<QPainterPath> result;
        for (const auto *item : view.scene()->items())
            if (const auto *path = qgraphicsitem_cast<const QGraphicsPathItem *>(item);
                path && path->isVisible())
                result.push_back(path->path());
        return result;
    };
    {
        ui::FlatDxfDialog dialog(controller, nullptr, bundle, nullptr);
        dialog.show();
        auto *rotate = dialog.findChild<QPushButton *>("flatDxfRotate");
        auto *mirrorX = dialog.findChild<QPushButton *>("flatDxfMirrorX");
        auto *mirrorY = dialog.findChild<QPushButton *>("flatDxfMirrorY");
        auto *mode = dialog.findChild<QComboBox *>("flatDxfBendMode");
        auto *folder = dialog.findChild<QPushButton *>("flatDxfOpenFolder");
        auto *status = dialog.findChild<QLabel *>("flatDxfStatus");
        auto *preview = dialog.findChild<ui::FlatDxfPreview *>("flatDxfPreview");
        check(rotate && rotate->isEnabled() && !rotate->icon().isNull() && mirrorX && mirrorY &&
                  preview && mode && status && folder && mirrorX->isEnabled() &&
                  mirrorY->isEnabled() && !mirrorX->isChecked() && !mirrorY->isChecked() &&
                  !mirrorX->icon().isNull() && !mirrorY->icon().isNull(),
              "DXF mirror controls are missing or active by default");

        int index = 0;
        const auto verify = [&](bool flipX, bool flipY, int turns = 0) {
            check(mirrorX->isChecked() == flipX && mirrorY->isChecked() == flipY,
                  "DXF mirror buttons do not reflect the selected axes");
            const bool sideways = turns % 2 != 0;
            const auto mapped = [=](application::PointMm point) {
                // The outer arc reaches -40 in Y although all vertices are above it.
                constexpr double left = 10, bottom = -40, width = 100, height = 90;
                double x = point.x - left, y = point.y - bottom;
                switch (turns) {
                case 1:
                    x = point.y - bottom;
                    y = width - (point.x - left);
                    break;
                case 2:
                    x = width - x;
                    y = height - y;
                    break;
                case 3:
                    x = height - (point.y - bottom);
                    y = point.x - left;
                    break;
                }
                return application::PointMm{left + (flipY ? (sideways ? height : width) - x : x),
                                            bottom + (flipX ? (sideways ? width : height) - y : y),
                                            0};
            };
            auto expected = std::make_shared<LateBuilder::Snapshot>();
            expected->data = snapshot->data;
            auto cut = std::make_shared<application::FlatCutProfile>(*profile);
            const bool notched = mode->currentIndex() == 3;
            const auto marks = mode->currentIndex() == 2
                                   ? dialog.findChild<QSpinBox *>("flatDxfBendMarkCount")->value()
                                   : 0;
            if (notched) {
                const auto diameter =
                    dialog.findChild<QDoubleSpinBox *>("flatDxfBendNotchDiameter")->value();
                const auto notch = ui::prepareDxfBendNotches(snapshot->info(), diameter);
                check(notch.exterior.has_value(), "The DXF mirror fixture cannot fit edge notches");
                cut->loops.front() = *notch.exterior;
            }
            for (auto &loop : cut->loops) {
                loop.centre = mapped(loop.centre);
                for (auto &vertex : loop.vertices) {
                    vertex.point = mapped(vertex.point);
                    if (flipX != flipY)
                        vertex.bulge = -vertex.bulge;
                }
            }
            expected->data.cutProfile = cut;
            auto &axis = expected->data.bends.front();
            axis.start = mapped(axis.start);
            axis.end = mapped(axis.end);
            ui::FlatDxfPreview reference;
            reference.setPattern(expected);
            reference.setBends(!notched, Qt::red, marks);
            check(paths(*preview) == paths(reference) && controller.dxfFlatPattern() == original &&
                      preview->drawingSize() == (sideways ? QSizeF(90, 100) : QSizeF(100, 90)),
                  "The DXF preview did not orient the cut contour and the bend together");

            const auto bytes =
                saveUiExport(dialog, "flatDxfSave", "flatDxfFileDialog",
                             output.filePath(QStringLiteral("orientation-%1.dxf").arg(index++)));
            QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
            checkExportedCutProfile(expected->data, bytes);
            const auto marking = dxfGeometryEntities(bytes, QStringLiteral("BEND"));
            const auto expectedLines = notched ? std::vector<QLineF>{}
                                       : marks
                                           ? ui::prepareDxfBendMarks(expected->info()).lines(marks)
                                           : ui::dxfBendLines(expected->info());
            checkExportedLines(marking, expectedLines);
            check(controller.dxfExport() && controller.dxfExport()->mirrorX == flipX &&
                      controller.dxfExport()->mirrorY == flipY &&
                      controller.dxfExport()->clockwiseQuarterTurns == turns,
                  "The recorded DXF orientation did not match the preview");
            wait([&] { return status->text() == savedStatus; });
            return bytes;
        };
        const auto initialDxf = verify(false, false);
        controller.saveProject(native(bundle), files);
        wait([&] { return !controller.hasWork(); });
        check(controller.saveError().isEmpty(), "Cannot save the original DXF reference");

        const QPointF focus(85, -35);
        const QPoint wheelPosition = preview->viewport()->rect().center();
        QWheelEvent zoom(wheelPosition, preview->viewport()->mapToGlobal(wheelPosition), {},
                         {0, 120 * 9}, Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
        QApplication::sendEvent(preview->viewport(), &zoom);
        preview->centerOn(focus);
        const auto zoomed = preview->transform();
        const auto isFocused = [&](QPointF point) {
            return preview->transform() == zoomed &&
                   (preview->mapFromScene(point) - preview->viewport()->rect().center())
                           .manhattanLength() <= 6;
        };
        check(isFocused(focus), "Cannot position the zoomed DXF camera at the reference hole");
        for (int turns = 1; turns <= 4; ++turns) {
            rotate->click();
            check(folder->isVisible() && folder->text() == QStringLiteral("Папка последнего DXF") &&
                      status->text() != savedStatus,
                  "Rotating the preview reported the previous orientation as saved");
            if (turns == 1) {
                check(isFocused(QPointF(85, 15)), "Rotating lost the zoomed view of the hole");
                mirrorY->click();
                check(isFocused(QPointF(25, 15)), "Mirroring lost the zoomed view of the hole");
                mirrorY->click();
            }
            const auto rotated = verify(false, false, turns % 4);
            if (turns == 1)
                replacementDxf = rotated;
            if (turns == 4)
                check(rotated == initialDxf && isFocused(focus),
                      "Four quarter turns did not restore the DXF and camera position");
        }
        preview->fitDrawing();

        const auto turnHalf = [&] {
            rotate->click();
            rotate->click();
        };
        const auto mirrorBoth = [&] {
            mirrorX->click();
            mirrorY->click();
        };
        turnHalf();
        mirrorBoth();
        check(status->text() == savedStatus && folder->text() == QStringLiteral("Открыть папку"),
              "Half a turn and two reflections did not match the original DXF orientation");
        mirrorBoth();
        verify(false, false, 2);
        turnHalf();
        mirrorBoth();
        check(status->text() == savedStatus && folder->text() == QStringLiteral("Открыть папку"),
              "Two reflections did not match the saved half-turn orientation");
        mirrorBoth();
        mirrorX->click();
        check(folder->isVisible() && folder->text() == QStringLiteral("Папка последнего DXF") &&
                  !status->text().contains(QStringLiteral("DXF сохранён")),
              "Changing orientation reported the previous DXF as saved for this preview");
        if (const auto path = qEnvironmentVariable("BENDING_FLAT_SNAPSHOT"); !path.isEmpty()) {
            QApplication::processEvents();
            check(dialog.grab().save(path + "-dxf-mirror.png"),
                  "Cannot capture DXF mirror controls");
        }
        verify(true, false);
        mirrorY->click();
        verify(true, true);
        mirrorX->click();
        verify(false, true);
        mirrorY->click();
        verify(false, false);
        mirrorX->click();
        rotate->click();
        for (const int markingMode : {2, 3}) {
            mode->setCurrentIndex(markingMode);
            verify(false, true, 1);
        }
        mode->setCurrentIndex(1);
        verify(false, true, 1);
        if (const auto path = qEnvironmentVariable("BENDING_FLAT_SNAPSHOT"); !path.isEmpty()) {
            QApplication::processEvents();
            check(dialog.grab().save(path + "-dxf-rotate.png"),
                  "Cannot capture the rotated DXF preview");
        }
    }
    ui::FlatDxfDialog reopened(controller, nullptr, bundle, nullptr);
    reopened.show();
    const auto *reopenedX = reopened.findChild<QPushButton *>("flatDxfMirrorX");
    const auto *reopenedY = reopened.findChild<QPushButton *>("flatDxfMirrorY");
    const auto *reopenedPreview = reopened.findChild<ui::FlatDxfPreview *>("flatDxfPreview");
    const auto *lastFolder = reopened.findChild<QPushButton *>("flatDxfOpenFolder");
    check(reopenedX && reopenedY && !reopenedX->isChecked() && !reopenedY->isChecked() &&
              reopenedPreview && reopenedPreview->drawingSize() == QSizeF(100, 90) && lastFolder &&
              lastFolder->isVisible() &&
              lastFolder->text() == QStringLiteral("Папка последнего DXF"),
          "Reopening DXF reused the previous orientation or lost its saved file reference");
    reopened.close();

    ui::ImportController savedController(files, [](auto, auto) { return QString{}; });
    savedController.open(native(bundle));
    wait([&] { return !savedController.hasWork(); });
    check(savedController.dxfExport() && savedController.dxfExport()->path == native(initialPath),
          "The project lost the original DXF reference");
    {
        ui::FlatDxfDialog recorded(savedController, nullptr, bundle, nullptr);
        recorded.show();
        const auto *status = recorded.findChild<QLabel *>("flatDxfStatus");
        check(status, "The restored DXF dialog has no status");
        wait([&] { return status->text() == savedStatus; });
        check(!replacementDxf.isEmpty() && replacementDxf != readDxfTestFile(initialPath),
              "The replacement DXF is not rotated");
        QSaveFile replacement(initialPath);
        check(replacement.open(QIODevice::WriteOnly) &&
                  replacement.write(replacementDxf) == replacementDxf.size() &&
                  replacement.commit(),
              "Cannot replace the previously saved DXF");
        wait([&] { return status->text() == changedStatus; });
    }
    savedController.closeDocument();
    savedController.open(native(bundle));
    wait([&] { return !savedController.hasWork(); });
    ui::FlatDxfDialog afterReplacement(savedController, nullptr, bundle, nullptr);
    afterReplacement.show();
    const auto *staleStatus = afterReplacement.findChild<QLabel *>("flatDxfStatus");
    const auto *staleFolder = afterReplacement.findChild<QPushButton *>("flatDxfOpenFolder");
    check(staleStatus && staleStatus->text() != savedStatus && staleFolder &&
              staleFolder->isVisible(),
          "Reopening the project trusted the replaced DXF or discarded the reference");
    wait([&] { return staleStatus->text() == changedStatus; });
}

void checkCrossBendSample(const std::shared_ptr<project::ProjectFiles> &files, const QString &path,
                          const QDir &output, bool hanTable) {
    ui::MainWindow window({"test", "test"}, files, files,
                          std::make_shared<cad::SingleBendPreviewBuilder>());
    window.setFlatPatternBuilder(std::make_shared<cad::FlatPatternBuilder>());
    window.setDrawingBuilder(std::make_shared<cad::BendingDrawingBuilder>());
    if (hanTable)
        window.setBendRadiusBuilder(std::make_shared<cad::BendRadiusBuilder>());
    window.resize(1280, 850);
    window.show();
    window.openStep(path);
    auto &controller = window.importController();
    QDialog *inputs = nullptr;
    wait([&] {
        inputs = window.findChild<QDialog *>("partInputDialog");
        return inputs && inputs->isVisible();
    });
    auto *material = inputs->findChild<QComboBox *>("sheetMaterial");
    auto *continueButton = inputs->findChild<QPushButton *>("partInputContinue");
    check(material && material->count() > 1 && continueButton, "Part input controls are missing");
    material->setCurrentIndex(1);
    check(continueButton->isEnabled(), "The sample has no accepted thickness");
    continueButton->click();
    wait([&] { return controller.session().hasPartInputs() && !controller.hasWork(); });
    check(controller.session().unfoldSettings().material == core::SheetMaterial::MildSteel &&
              !controller.session().unfoldSettings().manualK,
          "The sample must use the mild steel reference table");
    if (hanTable) {
        auto *editor = window.findChild<QToolButton *>("editModelBendRadius");
        const auto *radius = window.findChild<QDoubleSpinBox *>("modelBendRadius");
        const auto *readOnly = window.findChild<QLabel *>("modelBendRadiusReadOnly");
        const auto *status = window.findChild<QLabel *>("modelBendRadiusStatus");
        check(editor && radius && readOnly && status, "The trimmed part has no radius display");
        editor->click();
        check(!controller.isBendRadiusEditing() &&
                  (radius->isVisible()
                       ? std::abs(radius->value() - 2.58) < 1.e-5
                       : readOnly->isVisible() && readOnly->text() == QStringLiteral("2,58 мм")),
              "The common trimmed radius did not show the current value");
        wait([&] { return controller.flatPattern() || controller.flatPatternError(); });
        check(controller.flatPattern() && radius->isVisible() && radius->isEnabled() &&
                  !readOnly->isVisible(),
              "Opening the trimmed radius editor did not enable the common radius");
    }
    auto *showFlat = window.findChild<QPushButton *>("showFlatPattern");
    check(showFlat && showFlat->isEnabled(),
          "Cannot unfold the real sample through the part panel");
    showFlat->click();
    wait([&] { return controller.flatPattern() || controller.flatPatternError(); });
    if (const auto error = controller.flatPatternError())
        throw std::runtime_error(error->detail);
    const auto flat = controller.flatPattern();
    const auto &info = flat->info();
    const auto profile = info.cutProfile;
    const std::size_t expectedBends = hanTable ? 3 : 6;
    const std::size_t expectedOpenings = hanTable ? 2 : 9;
    check(profile && profile->loops.size() == expectedOpenings + 1 &&
              !profile->loops.front().vertices.empty() && profile->blindOpenings == 0 &&
              info.bends.size() == expectedBends && controller.dxfFlatPattern() == flat &&
              !controller.allowCrossBendCutouts(),
          "Strict unfolding did not confirm the real sample's exterior and through openings");
    const auto &bounds = info.bounds;
    const auto width = bounds.maximum.x - bounds.minimum.x;
    const auto height = bounds.maximum.y - bounds.minimum.y;
    check(std::abs(std::min(width, height) - (hanTable ? 596.244 : 990.202)) < .002 &&
              std::abs(std::max(width, height) - (hanTable ? 628.304 : 1036.012)) < .002,
          "The real blank size differs from the checked geometry");
    if (hanTable) {
        const auto &first = profile->loops[1];
        const auto &second = profile->loops[2];
        check(first.vertices.empty() && second.vertices.empty() &&
                  std::abs(first.radiusMm - 2.5) <= 1.e-4 &&
                  std::abs(second.radiusMm - 2.5) <= 1.e-4 &&
                  std::abs(std::hypot(first.centre.x - second.centre.x,
                                      first.centre.y - second.centre.y) -
                           372.2928932188) < .001,
              "The imported Ø5 holes changed size or their original axis spacing");
    } else {
        check(info.measurements != nullptr,
              "The confirmed source opening measurements are missing");
        int checkedCentres = 0;
        const auto &loops = profile->loops;
        for (const auto &opening : info.measurements->openings) {
            if (!opening.circular || std::abs(opening.widthMm - 16.) > 1.e-4)
                continue;
            check(std::any_of(loops.begin() + 1, loops.end(),
                              [&](const auto &loop) {
                                  return std::abs(loop.radiusMm - 8.) < 1.e-4 &&
                                         std::hypot(loop.centre.x - opening.center.x,
                                                    loop.centre.y - opening.center.y) < 1.e-4;
                              }),
                  "A Ø16 cutting hole moved from its independently mapped STEP centre");
            ++checkedCentres;
        }
        check(checkedCentres == 6, "The six Ø16 hole positions were not checked");
    }

    const auto name = QFileInfo(path).completeBaseName();
    auto *dxf = window.findChild<QAction *>("flatDxfAction");
    check(dxf && dxf->isEnabled(), "DXF was not enabled for the verified stock");
    dxf->trigger();
    auto *dxfDialog = window.findChild<QDialog *>("flatDxfDialog");
    check(dxfDialog && dxfDialog->isVisible(), "The DXF preview did not open");
    const auto dxfBytes = saveUiExport(*dxfDialog, "flatDxfSave", "flatDxfFileDialog",
                                       output.filePath(name + QStringLiteral(".dxf")));
    check(dxfBytes.contains("SECTION") && dxfBytes.contains("EOF") &&
              !dxfGeometryEntities(dxfBytes, QStringLiteral("BEND")).isEmpty(),
          "The saved real-sample DXF lost its geometry or bend layer");
    checkExportedCutProfile(info, dxfBytes);
    dxfDialog->reject();
    std::cout << name.toStdString() << " DXF: " << expectedOpenings << " holes, " << width << " x "
              << height << " mm\n"
              << std::flush;

    auto *pdf = window.findChild<QAction *>("bendingDrawingAction");
    check(pdf && pdf->isEnabled(), "The drawing action was not available");
    pdf->trigger();
    wait([&] { return controller.drawing() || controller.drawingError(); }, 45000);
    if (const auto error = controller.drawingError())
        throw std::runtime_error(error->detail);
    const auto drawing = controller.drawing();
    check(drawing->flatPattern && drawing->preparedFlatPattern == flat,
          "The drawing did not use the verified stock and contours");
    auto *drawingDialog = window.findChild<QDialog *>("bendingDrawingDialog");
    auto *save =
        drawingDialog ? drawingDialog->findChild<QPushButton *>("exportDrawingPdf") : nullptr;
    const auto *status =
        drawingDialog ? drawingDialog->findChild<QLabel *>("drawingStatus") : nullptr;
    check(drawingDialog && save && status, "The drawing preview controls are missing");
    const auto awaitLayout = [&] {
        wait(
            [&] {
                return save->isEnabled() || status->text() == QStringLiteral("Виды не размещены");
            },
            45000);
    };
    awaitLayout();
    const auto paper = save->isEnabled() ? "A4" : "A3";
    if (!save->isEnabled()) {
        std::cerr << name.toStdString() << " A4: " << status->toolTip().toStdString() << '\n';
        auto *a3 = drawingDialog->findChild<QToolButton *>("drawingPaperA3");
        check(a3 && a3->isEnabled(), "Cannot select A3 after a layout failure");
        a3->click();
        awaitLayout();
    }
    if (!save->isEnabled())
        throw std::runtime_error(status->toolTip().toStdString());
    const auto pdfBytes = saveUiExport(*drawingDialog, "exportDrawingPdf", "drawingPdfFileDialog",
                                       output.filePath(name + QStringLiteral(".pdf")));
    check(pdfBytes.startsWith("%PDF-") && pdfBytes.contains("%%EOF"),
          "The real sample did not yield a complete PDF");
    drawingDialog->reject();
    std::cout << name.toStdString() << " PDF: " << paper << '\n';

    if (hanTable) {
        auto *scope = window.findChild<QComboBox *>("modelBendRadiusScope");
        auto *radius = window.findChild<QDoubleSpinBox *>("modelBendRadius");
        const auto *readOnly = window.findChild<QLabel *>("modelBendRadiusReadOnly");
        const auto *radiusStatus = window.findChild<QLabel *>("modelBendRadiusStatus");
        check(scope && radius && readOnly && radiusStatus &&
                  info.trimmedRadiusBends == std::vector<std::size_t>{0, 1, 2},
              "An expected Han bend is unavailable for individual radius editing");
        auto source = controller.session().document();
        const auto settled = [&] {
            return !controller.isBendRadiusEditing() && !controller.hasWork();
        };
        const auto saveRadiusDxf = [&](const application::FlatPattern &pattern,
                                       const QString &suffix) {
            dxf->trigger();
            auto *dialog = window.findChild<QDialog *>("flatDxfDialog");
            check(dialog && dialog->isVisible(), "Cannot preview the changed Han cut profile");
            const auto bytes =
                saveUiExport(*dialog, "flatDxfSave", "flatDxfFileDialog",
                             output.filePath(name + suffix + QStringLiteral(".dxf")));
            checkExportedCutProfile(pattern.info(), bytes);
            dialog->reject();
            QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        };
        const auto saveRadiusStep = [&](const application::Document &document,
                                        const QString &suffix) {
            auto *step = window.findChild<QAction *>("exportStepModelAction");
            check(step && step->isEnabled(), "The changed Han model cannot be exported to STEP");
            step->trigger();
            auto *picker = window.findChild<QFileDialog *>("stepModelFileDialog");
            check(picker && picker->isVisible(), "Cannot open the STEP save dialog");
            const auto stepDestination = output.filePath(name + suffix + QStringLiteral(".step"));
            picker->selectFile(stepDestination);
            wait([&] { return picker->selectedFiles().value(0) == stepDestination; });
            QMetaObject::invokeMethod(picker, "accept", Qt::DirectConnection);
            QFile saved(stepDestination);
            check(saved.open(QIODevice::ReadOnly) &&
                      saved.readAll().toStdString() == document.sourceStep(),
                  "The exported STEP differs from the checked geometry");
            QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        };
        scope->setCurrentIndex(0);
        check(radius->isEnabled(), "The Han bends cannot be edited as a group");
        radius->setValue(3.2);
        wait(settled);
        const auto grouped = controller.session().document();
        const auto groupedFlat = controller.dxfFlatPattern();
        if (grouped == source)
            throw std::runtime_error(radiusStatus->text().toStdString());
        check(grouped->metadata().bendAnalysis.bends.size() == 3 && groupedFlat &&
                  groupedFlat->info().cutProfile &&
                  groupedFlat->info().cutProfile->loops.size() == 3 && dxf->isEnabled() &&
                  std::ranges::all_of(grouped->metadata().bendAnalysis.bends,
                                      [](const auto &bend) {
                                          return std::abs(bend.innerRadiusMm - 3.2) < 1.e-5;
                                      }) &&
                  !window.findChild<QDialog *>("bendRadiusCornerPreview"),
              "The common radius did not publish all three checked bends");
        saveRadiusDxf(*groupedFlat, QStringLiteral(" — все R3,2"));
        saveRadiusStep(*grouped, QStringLiteral(" — все R3,2"));
        radius->setValue(4.);
        wait(settled);
        check(controller.session().document() == grouped &&
                  controller.dxfFlatPattern() == groupedFlat && dxf->isEnabled() &&
                  radiusStatus->text().contains(QStringLiteral("вырез")),
              "A failed common radius changed the approved model or its export");
        QTemporaryDir projectFolder;
        check(projectFolder.isValid(), "Cannot allocate a trimmed-radius project fixture");
        const auto groupPath = projectFolder.filePath("common-radius.bend");
        controller.saveProject(native(groupPath), files);
        wait(settled);
        check(controller.saveError().isEmpty() && QFile::exists(groupPath),
              "Cannot save the common radius variant");
        controller.open(native(groupPath));
        wait(settled);
        const auto restoredGroup = controller.session().document();
        const auto &groupRecipe = restoredGroup->metadata().appliedBendRadius;
        auto *groupEditor = window.findChild<QToolButton *>("editModelBendRadius");
        check(restoredGroup != grouped && restoredGroup->sourceStep() == grouped->sourceStep() &&
                  groupRecipe && groupRecipe->source &&
                  groupRecipe->source->sourceStep() == source->sourceStep() && groupEditor &&
                  !groupEditor->isChecked(),
              "The project did not keep the original and the common radius variant");
        source = groupRecipe->source;
        groupEditor->click();
        wait([&] { return controller.flatPattern() || controller.flatPatternError(); });
        const auto second = scope->findData(QVariant::fromValue<qulonglong>(1));
        check(second > 0, "The restored project lost the physical B02");
        scope->setCurrentIndex(second);
        check(radius->isEnabled(), "A single radius cannot be edited after a common edit");
        radius->setValue(3.1);
        wait(settled);
        const auto &mixedRecipe = controller.session().document()->metadata().appliedBendRadius;
        check(mixedRecipe && controller.dxfFlatPattern() &&
                  mixedRecipe->radii == std::vector<std::optional<double>>{3.2, 3.1, 3.2} &&
                  controller.dxfFlatPattern()->info().cutProfile->loops.size() == 3,
              "An individual edit after reopening changed the other radii");
        scope->setCurrentIndex(0);
        radius->setValue(2.5);
        wait(settled);
        const auto reduced = controller.session().document();
        const auto &reducedRecipe = reduced->metadata().appliedBendRadius;
        const auto reducedFlat = controller.dxfFlatPattern();
        check(reducedRecipe &&
                  reducedRecipe->radii == std::vector<std::optional<double>>{2.5, 2.5, 2.5} &&
                  reducedFlat && reducedFlat->info().cutProfile &&
                  reducedFlat->info().cutProfile->loops.size() == 3 && dxf->isEnabled(),
              "The common trimmed radius could not decrease below the original R2.58");
        saveRadiusDxf(*reducedFlat, QStringLiteral(" — все R2,5"));
        saveRadiusStep(*reduced, QStringLiteral(" — все R2,5"));
        radius->setValue(2.58);
        wait(settled);
        check(controller.session().document() == source,
              "The original Han could not be restored after a common edit");
        const auto checkTrimmedBend = [](const application::Document &document,
                                         std::size_t sourceIndex, double value) {
            const auto &bends = document.metadata().bendAnalysis.bends;
            const auto &bindings = document.metadata().radiusSourceBends;
            const auto originalId = std::optional{sourceIndex};
            check(bends.size() == 3 && bindings.size() == bends.size() &&
                      std::ranges::count(bindings, originalId) == 1,
                  "The edited Han model lost the original zone mapping");
            for (std::size_t i = 0; i < bends.size(); ++i)
                check(bindings[i] && std::abs(bends[i].innerRadiusMm -
                                              (*bindings[i] == sourceIndex ? value : 2.58)) < 1.e-5,
                      "Changing the Han radius affected a different bend");
            return static_cast<int>(std::ranges::find(bindings, originalId) - bindings.begin()) + 1;
        };
        for (const auto sourceIndex : {1U, 2U}) {
            scope->setCurrentIndex(static_cast<int>(sourceIndex) + 1);
            check(radius->isEnabled() && !readOnly->isVisible(),
                  "The individual trimmed radius did not become editable");
            radius->setValue(3.2);
            wait(settled);
            check(
                controller.session().document() != source &&
                    scope->currentIndex() ==
                        checkTrimmedBend(*controller.session().document(), sourceIndex, 3.2) &&
                    controller.dxfFlatPattern()->info().cutProfile->loops.size() == 3,
                "The trimmed radius edit did not publish the same physical bend and its contours");
            radius->setValue(2.58);
            wait(settled);
            check(controller.session().document() == source,
                  "The original trimmed model could not be restored");
        }
        scope->setCurrentIndex(1);
        check(radius->isEnabled(), "The first Han bend cannot be edited");
        radius->setValue(3.2);
        wait(settled);
        const auto accepted = controller.session().document();
        const auto acceptedFlat = controller.dxfFlatPattern();
        check(accepted && accepted != source && acceptedFlat && acceptedFlat->info().cutProfile &&
                  acceptedFlat->info().cutProfile->loops.size() == 3 && dxf->isEnabled(),
              "The trimmed Han radius edit lost the model or the three certified cut loops");
        check(scope->currentIndex() == checkTrimmedBend(*accepted, 0, 3.2),
              "The Han radius editor lost the selected bend after applying R3.2");

        saveRadiusDxf(*acceptedFlat, QStringLiteral(" — R3,2"));

        check(radius->isEnabled() && std::abs(radius->value() - 3.2) < 1.e-5,
              "The accepted trimmed bend could not be edited again");
        radius->setValue(4.);
        wait(settled);
        check(!window.findChild<QDialog *>("bendRadiusCornerPreview") &&
                  !window.findChild<QPushButton *>("previewBendRadiusCorner"),
              "The corner correction required a separate confirmation");
        const auto cornerDocument = controller.session().document();
        const auto cornerFlat = controller.dxfFlatPattern();
        check(cornerDocument != accepted && cornerFlat && cornerFlat->info().cutProfile &&
                  cornerFlat->info().cutProfile->loops.size() == 3 && dxf->isEnabled() &&
                  scope->currentIndex() == checkTrimmedBend(*cornerDocument, 0, 4.),
              "R4 did not publish a checked contour");
        saveRadiusDxf(*cornerFlat, QStringLiteral(" — R4"));
        saveRadiusStep(*cornerDocument, QStringLiteral(" — R4"));

        const auto projectPath = projectFolder.filePath("trimmed-radius.bend");
        controller.saveProject(native(projectPath), files);
        wait([&] { return !controller.hasWork(); });
        check(controller.saveError().isEmpty() && QFile::exists(projectPath),
              "Cannot save the accepted trimmed radius as a project");
        controller.open(native(projectPath));
        wait([&] { return !controller.hasWork(); });
        const auto reopened = controller.session().document();
        auto *editor = window.findChild<QToolButton *>("editModelBendRadius");
        check(reopened && reopened != cornerDocument &&
                  reopened->sourceStep() == cornerDocument->sourceStep() && editor &&
                  !editor->isChecked(),
              "The reopened project did not keep the accepted trimmed radius");
        editor->click();
        wait([&] { return controller.flatPattern() || controller.flatPatternError(); });
        scope->setCurrentIndex(checkTrimmedBend(*reopened, 0, 4.));
        check(radius->isEnabled() && std::abs(radius->value() - 4.) < 1.e-5,
              "The reopened project did not restore the editable physical bend");
        radius->setValue(2.7);
        wait([&] { return !controller.isBendRadiusEditing() && !controller.hasWork(); });
        const auto revised = controller.session().document();
        const auto revisedFlat = controller.dxfFlatPattern();
        check(revised && revised != reopened && revisedFlat && revisedFlat->info().cutProfile &&
                  revisedFlat->info().cutProfile->loops.size() == 3,
              "A radius above the original R2.58 failed after reopening the project");
        checkTrimmedBend(*revised, 0, 2.7);
        std::cout << name.toStdString()
                  << " radii: common R3.2/R2.5, B01 R4 applied directly, R2.7 after reopening\n";
    }
}

void checkMixedBendRadiusSelection(const std::shared_ptr<project::ProjectFiles> &files,
                                   const QString &sample) {
    ui::MainWindow window({"test", "test"}, files, files,
                          std::make_shared<cad::SingleBendPreviewBuilder>());
    window.setAutomaticPartInputPrompt(false);
    window.setFlatPatternBuilder(std::make_shared<cad::FlatPatternBuilder>());
    window.setBendRadiusBuilder(std::make_shared<cad::BendRadiusBuilder>());
    window.resize(1280, 850);
    window.show();
    window.openStep(sample);
    auto &controller = window.importController();
    wait([&] { return !controller.hasWork(); });
    const auto source = controller.session().document();
    check(source && source->metadata().bendAnalysis.bends.size() == 6 &&
              controller.setUnfoldSettings({core::SheetMaterial::MildSteel, {}, 1}),
          "Cannot prepare the six-bend mixed-axis radius fixture");
    auto *editor = window.findChild<QToolButton *>("editModelBendRadius");
    auto *editSelected = window.findChild<QToolButton *>("editSelectedModelBendRadius");
    auto *radius = window.findChild<QDoubleSpinBox *>("modelBendRadius");
    auto *scope = window.findChild<QComboBox *>("modelBendRadiusScope");
    auto *list = window.findChild<QListView *>("bendList");
    check(editor && editSelected && radius && scope && list, "Cannot find mixed-radius controls");
    const auto longBend = [](const auto &bend) { return std::abs(bend.lengthMm - 570.) < 1.e-4; };
    const auto longBendLabel = [&] {
        const auto &bends = controller.session().document()->metadata().bendAnalysis.bends;
        const auto position = std::ranges::find_if(bends, longBend);
        check(position != bends.end(), "Cannot find the intended 570 mm bend");
        return QStringLiteral("B%1").arg(position - bends.begin() + 1, 2, 10, QLatin1Char('0'));
    };
    const auto applyRadius = [&](double value, bool common) {
        const auto previous = controller.session().document();
        radius->setValue(value);
        check(controller.isBendRadiusEditing(), "The radius input did not queue a change");
        wait([&] { return !controller.isBendRadiusEditing() && !controller.hasWork(); });
        const auto applied = controller.session().document();
        check(applied && applied != previous, "The radius edit did not publish a variant");
        const auto &bends = applied->metadata().bendAnalysis.bends;
        check(bends.size() == 6 &&
                  std::ranges::all_of(bends,
                                      [&](const auto &bend) {
                                          return std::abs(bend.innerRadiusMm -
                                                          (common || longBend(bend) ? value
                                                                                    : 2.5)) < 1.e-5;
                                      }),
              "Radius editing changed the wrong physical bend after reordering");
        if (!common)
            check(scope->currentText() == longBendLabel(),
                  "Publication did not retain the selected physical bend");
        return applied;
    };

    editor->click();
    wait([&] { return radius->isEnabled(); });
    const auto &sourceBends = source->metadata().bendAnalysis.bends;
    const auto localBend = std::ranges::find_if(
        sourceBends, [](const auto &bend) { return std::abs(bend.lengthMm - 600.) < 1.e-4; });
    check(localBend != sourceBends.end(), "Cannot find the long bend for the local check");
    const auto localIndex = static_cast<std::size_t>(localBend - sourceBends.begin());
    scope->setCurrentIndex(static_cast<int>(localIndex + 1));
    radius->setValue(3.6);
    check(controller.isBendRadiusEditing(), "The local radius input did not queue a change");
    wait([&] { return !controller.isBendRadiusEditing() && !controller.hasWork(); });
    const auto localVariant = controller.session().document();
    const auto localFlat = controller.dxfFlatPattern();
    const auto &recipe = localVariant->metadata().appliedBendRadius;
    check(localVariant != source && recipe && recipe->radii[localIndex] == 3.6 && localFlat &&
              localFlat->info().cutProfile && localFlat->info().cutProfile->loops.size() == 10,
          "The local radius check did not publish the selected bend and its cutting contour");
    scope->setCurrentIndex(0);
    applyRadius(2.5, true);
    const auto label = longBendLabel();
    QModelIndex row;
    for (int i = 0; i < list->model()->rowCount(); ++i) {
        const auto candidate = list->model()->index(i, 0);
        if (candidate.data().toString().startsWith(label + QStringLiteral(" · "))) {
            row = candidate;
            break;
        }
    }
    check(row.isValid(), "The 570 mm bend is absent from the model's list");
    clickBendRow(*list, row);
    check(editSelected->isVisible(), "The selected bend is not available for editing");
    editSelected->click();
    check(scope->currentText() == label, "The selection did not choose the intended bend label");
    const auto variant = applyRadius(2.4, false);

    QTemporaryDir folder;
    check(folder.isValid(), "Cannot allocate a mixed-radius project fixture");
    const auto projectPath = folder.filePath("mixed-radius.bend");
    controller.saveProject(native(projectPath), files);
    wait([&] { return !controller.hasWork(); });
    check(controller.saveError().isEmpty() && QFile::exists(projectPath),
          "Cannot save the mixed-radius project fixture");
    controller.open(native(projectPath));
    wait([&] { return !controller.hasWork(); });
    const auto reopened = controller.session().document();
    check(reopened && reopened != variant && reopened->sourceStep() == variant->sourceStep(),
          "Cannot reopen the mixed-radius project fixture");
    check(!editor->isChecked(), "The reopened document retained a stale radius editor");
    editor->click();
    wait([&] { return scope->isEnabled(); });
    const auto selection = scope->findText(longBendLabel());
    check(selection > 0, "Cannot select the 570 mm bend in the reopened document");
    scope->setCurrentIndex(selection);
    check(radius->isEnabled() && std::abs(radius->value() - 2.4) < 1.e-5,
          "The reopened scope did not resolve the applied radius");
    const auto accepted = applyRadius(2.3, false);
    const auto acceptedFlat = controller.dxfFlatPattern();
    const auto rejectedLabel = longBendLabel();
    const auto otherScope = scope->currentIndex() == 1 ? 2 : 1;
    const auto otherLabel = scope->itemText(otherScope);
    const auto *status = window.findChild<QLabel *>("modelBendRadiusStatus");
    const auto *dxf = window.findChild<QAction *>("flatDxfAction");
    check(acceptedFlat && status && dxf && dxf->isEnabled() && !otherLabel.isEmpty() &&
              otherLabel != rejectedLabel,
          "Cannot check rejection after switching to a different bend");
    radius->setValue(.001);
    check(controller.isBendRadiusEditing() && !dxf->isEnabled(),
          "An unverified radius edit left DXF enabled");
    scope->setCurrentIndex(otherScope);
    wait([&] { return !controller.isBendRadiusEditing() && !controller.hasWork(); });
    check(scope->currentText() == otherLabel && std::abs(radius->value() - 2.5) < 1.e-5 &&
              status->text().contains(QStringLiteral("R0,001 не применён. Текущий R2,3.")) &&
              status->text().contains(QStringLiteral("\n%1 · ").arg(rejectedLabel)) &&
              controller.session().document() == accepted &&
              controller.dxfFlatPattern() == acceptedFlat && dxf->isEnabled(),
          "Rejection lost its committed radius, physical bend, or the last approved model");
    std::cout << "4405: selected bend survives radius edits and BEND reopening\n";
}

int main(int argc, char **argv) {
    QApplication app(argc, argv);
    try {
        const bool graphics = app.arguments().contains(QStringLiteral("--graphics"));
        auto files = std::make_shared<project::ProjectFiles>();
        QTemporaryDir preferencesDir;
        check(preferencesDir.isValid(), "No temporary settings directory");
        ui::setPreferencesFile(preferencesDir.filePath("settings.ini"));
        const auto mixedRadius =
            app.arguments().indexOf(QStringLiteral("--bend-radius-mixed-source"));
        if (mixedRadius >= 0) {
            check(mixedRadius + 1 < app.arguments().size(), "Missing mixed-radius STEP fixture");
            checkMixedBendRadiusSelection(files, app.arguments().at(mixedRadius + 1));
            return 0;
        }
        const auto cutoutSamples = app.arguments().indexOf(QStringLiteral("--crossbend-samples"));
        if (cutoutSamples >= 0) {
            check(cutoutSamples + 3 < app.arguments().size(),
                  "Use --crossbend-samples output-directory 4405.step han.step");
            const QDir output(QFileInfo(app.arguments().at(cutoutSamples + 1)).absoluteFilePath());
            check(QDir().mkpath(output.absolutePath()), "Cannot create sample export directory");
            ui::preferences()->setValue("materials/presets",
                                        QVariantList{QVariantMap{{"name", "Reference steel"}}});
            bool success = true;
            for (int i = 0; i < 2; ++i) {
                const auto path = app.arguments().at(cutoutSamples + 2 + i);
                try {
                    checkCrossBendSample(files, path, output, i == 1);
                } catch (const std::exception &error) {
                    std::cerr << QFileInfo(path).fileName().toStdString() << ": " << error.what()
                              << '\n';
                    success = false;
                }
            }
            return success ? 0 : 1;
        }
        const auto radiusSource = app.arguments().indexOf(QStringLiteral("--bend-radius-source"));
        if (radiusSource >= 0) {
            check(radiusSource + 1 < app.arguments().size(), "Missing bend radius STEP fixture");
            checkBendRadiusWorkflow(files, app.arguments().at(radiusSource + 1), true);
            return 0;
        }
        const auto radiusExample = QString::fromUtf8(BENDING_EXAMPLE_DIR) + "/bend-90-6mm.step";
        if (app.arguments().contains(QStringLiteral("--bend-radius-only"))) {
            checkBendRadiusWorkflow(files, radiusExample, false);
            return 0;
        }
        checkDxfMirroring(files);
        if (app.arguments().contains(QStringLiteral("--dxf-mirror-only")))
            return 0;
        checkRememberedDxfMarking(files);
        checkDxfNotches();
        checkDxfMeasurements();
        checkSketchExtensionPreview();
        checkSketchReferenceAlignment();
        checkSketchPolarEndAlignment();
        checkSketchAlignmentFallback();
        checkSketchExplicitPolarReference();
        checkSketchExtensionTransactions();
        checkSketchDimensionTransactions();
        checkSketchRadiusModes();
        checkSketchRemovalKeepsAutomaticRadius();
        checkSketchDirectionCamera();
        checkNominalDxfCircles(files);
        checkShortDxfMarks();
        {
            auto starter = project::readStarterToolCatalog();
            check(std::holds_alternative<core::ToolCatalog>(starter), "Cannot read starter tools");
            const auto routeProbe = std::make_shared<ProfileToolRouteProbe>();
            ui::MainWindow profileWindow({"test", "test"}, files, files, routeProbe,
                                         std::get<core::ToolCatalog>(std::move(starter)));
            profileWindow.setBendRadiusBuilder(std::make_shared<cad::BendRadiusBuilder>());
            profileWindow.resize(1280, 850);
            profileWindow.show();
            checkDrawnProfile(profileWindow, files, *routeProbe);
            checkTwoEndedProfileSketch(profileWindow, files);
        }
        if (app.arguments().contains(QStringLiteral("--profile-only")))
            return 0;
        checkBendRadiusWorkflow(files, radiusExample, false);
        const auto setSteelK = [](double factor) {
            auto settings = ui::preferences();
            settings->setValue("materials/presets", QVariantList{QVariantMap{{"k", factor}}});
            settings->sync();
        };
        auto builder = std::make_shared<SharedFlatBuilder>();
        ui::MainWindow window({"test", "test"}, files, files,
                              std::make_shared<cad::SingleBendPreviewBuilder>());
        window.setBendRadiusBuilder(std::make_shared<cad::BendRadiusBuilder>());
        window.resize(1280, 850);
        window.show();
        checkPlanarDxf(window);
        window.importController().closeDocument();
        ui::preferences()->setValue("flatDxf/bendLayer", QStringLiteral("BENDING"));
        window.setFlatPatternBuilder(builder);
        const auto sample =
            app.arguments().contains(QStringLiteral("--sample"))
                ? app.arguments().at(app.arguments().indexOf(QStringLiteral("--sample")) + 1)
                : QString::fromUtf8(BENDING_EXAMPLE_DIR) + "/bend-90-6mm.step";
        sharedFlatWorkflow(QString::fromUtf8(BENDING_EXAMPLE_DIR) + "/bend-90-6mm.step");
        window.openStep(sample);
        auto &c = window.importController();
        wait([&] { return !c.hasWork(); });
        check(c.session().document() != nullptr, "No document");
        wait([&] { return window.findChild<QDialog *>("partInputDialog") != nullptr; });
        auto *material = window.findChild<QComboBox *>("sheetMaterial");
        auto *button = window.findChild<QPushButton *>("showFlatPattern");
        check(material && button && material->currentIndex() == 0 &&
                  !c.session().unfoldSettings().manualK && !c.session().modified() &&
                  !window.findChild<QPushButton *>("partInputContinue")->isEnabled(),
              "New part silently selected a material or modified the session");
        material->setCurrentIndex(1);
        auto *initialGrade = window.findChild<QComboBox *>("partMaterialGrade");
        const auto firstGrade = QStringLiteral("Ст-3");
        const auto secondGrade = QStringLiteral("09Г2С");
        check(initialGrade && initialGrade->currentIndex() == 0 &&
                  initialGrade->findData(firstGrade) > 0 &&
                  initialGrade->findData(secondGrade) > 0 &&
                  initialGrade->findData(QStringLiteral("AISI-304")) < 0,
              "Part inputs did not offer optional grades from the selected category");
        initialGrade->setCurrentIndex(initialGrade->findData(firstGrade));
        window.findChild<QSpinBox *>("partQuantity")->setValue(12);
        window.findChild<QPushButton *>("partInputContinue")->click();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        check(c.session().modified() &&
                  c.session().unfoldSettings().material == core::SheetMaterial::MildSteel &&
                  c.session().unfoldSettings().manualK == .50,
              "Material not edited in project");
        auto *dxfButton = window.findChild<QToolButton *>("flatDxfStageButton");
        check(dxfButton && !dxfButton->isEnabled(), "DXF enabled without a flat snapshot");
        button->click();
        check(c.isPreparingFlatPattern() && !dxfButton->isEnabled(),
              "DXF enabled during flat-pattern preparation");
        builder->release = true;
        wait([&] { return !c.hasWork(); });
        if (!c.flatPattern())
            throw std::runtime_error(c.flatPatternError() ? c.flatPatternError()->detail
                                                          : "No flat snapshot");
        const auto first = c.flatPattern();
        check(!first->info().bends.empty() &&
                  std::all_of(first->info().bends.begin(), first->info().bends.end(),
                              [](const auto &bend) { return bend.k == .50; }),
              "Default 0.50 did not reach the actual flat-pattern calculation");
        check(dxfButton->isEnabled(), "DXF unavailable with verified cut profile");
        dxfButton->click();
        auto *dxfDialog = window.findChild<QDialog *>("flatDxfDialog");
        check(dxfDialog && c.flatPattern() == first && !c.hasWork(),
              "DXF did not use the existing flat snapshot");
        auto *preview = dxfDialog->findChild<ui::FlatDxfPreview *>("flatDxfPreview");
        auto *measure = dxfDialog->findChild<QPushButton *>("flatDxfMeasure");
        auto *measurementHint = dxfDialog->findChild<QLabel *>("flatDxfMeasurementHint");
        check(preview && preview->drawingSize().width() > 0 && measure && measure->isEnabled(),
              "DXF dialog did not present the cutting geometry");
        check(measurementHint && !measurementHint->isVisible(),
              "DXF measurement hint is always shown");
        measure->click();
        check(measurementHint->isVisible() && measurementHint->text().contains("Ctrl") &&
                  measurementHint->text().contains("Alt") &&
                  measurementHint->text().contains("Shift") &&
                  measurementHint->text().contains("Esc"),
              "DXF measurement mode did not show all shortcut keys");
        for (int press = 0; press < 2; ++press) {
            QKeyEvent escape(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
            QApplication::sendEvent(preview, &escape);
            check(dxfDialog->isVisible() && measure->isChecked(),
                  "Escape closed the DXF preview or disabled measurement mode");
        }
        if (const auto path = qEnvironmentVariable("BENDING_FLAT_SNAPSHOT"); !path.isEmpty()) {
            QApplication::processEvents();
            check(dxfDialog->grab().save(path + "-dxf.png"), "Could not capture the DXF preview");
        }
        measure->click();
        check(!measurementHint->isVisible(),
              "DXF measurement hint remained after disabling the mode");
        auto *colorButton = dxfDialog->findChild<QToolButton *>("flatDxfColor");
        check(colorButton && colorButton->menu(), "DXF colour palette is missing");
        colorButton->menu()->popup(colorButton->mapToGlobal(colorButton->rect().bottomLeft()));
        QApplication::processEvents();
        auto *orange = colorButton->menu()->findChild<QToolButton *>("flatDxfColor30");
        check(orange && orange->isVisible(), "DXF colour swatches are hidden");
        orange->click();
        const auto previewItems = preview->scene()->items();
        check(orange->isChecked() && !colorButton->menu()->isVisible() &&
                  std::any_of(previewItems.begin(), previewItems.end(),
                              [](QGraphicsItem *item) {
                                  const auto *path = qgraphicsitem_cast<QGraphicsPathItem *>(item);
                                  return path && path->pen().color() == QColor(255, 127, 0);
                              }),
              "DXF colour selection did not update the bend preview");
        auto *saveDxf = dxfDialog->findChild<QPushButton *>("flatDxfSave");
        auto *layer = dxfDialog->findChild<QLineEdit *>("flatDxfBendLayer");
        auto *bendMode = dxfDialog->findChild<QComboBox *>("flatDxfBendMode");
        auto *markCount = dxfDialog->findChild<QSpinBox *>("flatDxfBendMarkCount");
        auto *notchDiameter = dxfDialog->findChild<QDoubleSpinBox *>("flatDxfBendNotchDiameter");
        check(saveDxf->isEnabled() && layer && layer->text() == "BEND" && bendMode &&
                  bendMode->count() == 4 && bendMode->currentIndex() == 1 && markCount &&
                  !markCount->isVisible() && notchDiameter && !notchDiameter->isVisible(),
              "The legacy DXF defaults or engraving selector are incorrect");
        const auto key = [](QWidget *target, int code, const QString &text) {
            const auto modifiers = code == Qt::Key_Enter ? Qt::KeypadModifier : Qt::NoModifier;
            QKeyEvent press(QEvent::KeyPress, code, modifiers, text);
            QKeyEvent release(QEvent::KeyRelease, code, modifiers, text);
            QApplication::sendEvent(target, &press);
            QApplication::sendEvent(target, &release);
            QApplication::processEvents();
        };
        const auto commitThree = [&](auto *spin, int enterKey) {
            auto *editor = spin->template findChild<QLineEdit *>();
            check(editor && spin->value() == 2, "Cannot begin testing the DXF numeric editor");
            dxfDialog->activateWindow();
            spin->setFocus(Qt::TabFocusReason);
            QApplication::processEvents();
            editor->selectAll();
            key(editor, Qt::Key_3, QStringLiteral("3"));
            check(spin->value() == 2 && editor->text().startsWith(QLatin1Char('3')),
                  "Typing a DXF number did not leave the edit pending before Enter");
            key(editor, enterKey, QStringLiteral("\r"));
            const auto *focus = QApplication::focusWidget();
            check(spin->value() == 3 && (focus == editor || focus == spin) &&
                      dxfDialog->isVisible() &&
                      !dxfDialog->findChild<QFileDialog *>("flatDxfFileDialog"),
                  "Enter did not commit the DXF number in place or unexpectedly opened Save");
        };
        const auto markLayout = ui::prepareDxfBendMarks(first->info());
        if (markLayout.maximumCount >= 2) {
            const auto preparationCalls = builder->calls.load();
            bendMode->setCurrentIndex(2);
            check(markCount->isVisible() && markCount->minimum() == 2 && markCount->value() == 2 &&
                      markCount->maximum() == markLayout.maximumCount && saveDxf->isEnabled(),
                  "The short DXF marking count did not follow the verified blank geometry");
            const auto markZoom = preview->transform();
            if (markLayout.maximumCount >= 3)
                commitThree(markCount, Qt::Key_Enter);
            const auto engravingItems = preview->scene()->items();
            const auto segments = markLayout.lines(markCount->value());
            const bool correctOverlay =
                std::any_of(engravingItems.begin(), engravingItems.end(), [&](QGraphicsItem *item) {
                    const auto *path = qgraphicsitem_cast<QGraphicsPathItem *>(item);
                    return path && path->isVisible() &&
                           path->pen().color() == QColor(255, 127, 0) &&
                           static_cast<std::size_t>(path->path().elementCount()) ==
                               2 * segments.size();
                });
            check(correctOverlay && preview->transform() == markZoom &&
                      builder->calls == preparationCalls && c.flatPattern() == first &&
                      !c.hasWork(),
                  "Updating short marks did not change only the expected preview overlay");
            if (const auto path = qEnvironmentVariable("BENDING_FLAT_SNAPSHOT"); !path.isEmpty()) {
                QApplication::processEvents();
                check(dxfDialog->grab().save(path + "-dxf-marks.png"),
                      "Could not capture the short DXF marking preview");
            }
            bendMode->setCurrentIndex(1);
            check(!markCount->isVisible(), "Short mark count stayed visible in full line mode");
        }
        const auto notchLayout = ui::prepareDxfBendNotches(first->info(), 2.);
        if (notchLayout.exterior) {
            const auto preparationCalls = builder->calls.load();
            const auto cutSize = preview->drawingSize();
            const auto unchangedZoom = preview->transform();
            bendMode->setCurrentIndex(3);
            check(notchDiameter->isVisible() && notchDiameter->isEnabled() &&
                      notchDiameter->value() == 2. && !markCount->isVisible() &&
                      !layer->isEnabled() && !colorButton->isEnabled() && saveDxf->isEnabled() &&
                      preview->drawingSize() == cutSize && preview->transform() == unchangedZoom &&
                      c.flatPattern() == first && !c.hasWork() &&
                      builder->calls == preparationCalls,
                  "Notched DXF mode did not preserve the view and prepared blank or disable "
                  "engraving");
            if (ui::prepareDxfBendNotches(first->info(), 3.).exterior) {
                commitThree(notchDiameter, Qt::Key_Return);
                notchDiameter->setValue(2.);
            }
            if (const auto path = qEnvironmentVariable("BENDING_FLAT_SNAPSHOT"); !path.isEmpty()) {
                QApplication::processEvents();
                check(dxfDialog->grab().save(path + "-dxf-notches.png"),
                      "Could not capture the DXF notch preview");
            }
            bendMode->setCurrentIndex(1);
            check(!notchDiameter->isVisible() && layer->isEnabled() && colorButton->isEnabled(),
                  "Returning to full curves did not restore the engraving controls");
        }
        if (markLayout.maximumCount >= 2 && notchLayout.exterior) {
            const auto labelWithText = [&](const QString &text) -> QLabel * {
                for (auto *label : dxfDialog->findChildren<QLabel *>())
                    if (label->text() == text)
                        return label;
                return nullptr;
            };
            const auto *countLabel = labelWithText(QStringLiteral("Меток на гиб"));
            const auto *diameterLabel = labelWithText(QStringLiteral("Диаметр ⌀"));
            check(countLabel && diameterLabel, "DXF marking parameters lost their labels");
            const auto enteredCount = markCount->value();
            const auto expectedElements = 2 * markLayout.lines(enteredCount).size();
            const auto checkMode = [&](int mode) {
                if (graphics) {
                    bendMode->showPopup();
                    QApplication::processEvents();
                    auto *menu = bendMode->view();
                    const auto item = bendMode->model()->index(mode, bendMode->modelColumn());
                    menu->scrollTo(item);
                    menu->setCurrentIndex(item);
                    QApplication::processEvents();
                    const QPointF point = menu->visualRect(item).center();
                    const QPointF global = menu->viewport()->mapToGlobal(point.toPoint());
                    QMouseEvent down(QEvent::MouseButtonPress, point, global, Qt::LeftButton,
                                     Qt::LeftButton, Qt::NoModifier);
                    QMouseEvent up(QEvent::MouseButtonRelease, point, global, Qt::LeftButton,
                                   Qt::NoButton, Qt::NoModifier);
                    QApplication::sendEvent(menu->viewport(), &down);
                    QApplication::sendEvent(menu->viewport(), &up);
                } else {
                    bendMode->setCurrentIndex(mode);
                }
                QApplication::processEvents();
                check(bendMode->currentIndex() == mode && !bendMode->view()->isVisible(),
                      "The DXF marking menu did not activate and close on the selected mode");
                check(markCount->isVisible() == (mode == 2) &&
                          countLabel->isVisible() == (mode == 2) &&
                          markCount->isEnabled() == (mode == 2) &&
                          notchDiameter->isVisible() == (mode == 3) &&
                          diameterLabel->isVisible() == (mode == 3) &&
                          notchDiameter->isEnabled() == (mode == 3),
                      "Switching DXF marking modes did not restore the correct fields and labels");
                check((mode != 2 ||
                       (!markCount->geometry().isEmpty() && !countLabel->geometry().isEmpty())) &&
                          (mode != 3 || (!notchDiameter->geometry().isEmpty() &&
                                         !diameterLabel->geometry().isEmpty())),
                      "The visible DXF parameter row or its label collapsed to zero size");
                if (mode == 2) {
                    const auto items = preview->scene()->items();
                    check(markCount->value() == enteredCount && saveDxf->isEnabled() &&
                              std::any_of(items.begin(), items.end(),
                                          [&](QGraphicsItem *item) {
                                              const auto *markPath =
                                                  qgraphicsitem_cast<QGraphicsPathItem *>(item);
                                              return markPath && markPath->isVisible() &&
                                                     markPath->pen().color() ==
                                                         QColor(255, 127, 0) &&
                                                     static_cast<std::size_t>(
                                                         markPath->path().elementCount()) ==
                                                         expectedElements;
                                          }),
                          "Returning to short DXF marks lost the count or its preview");
                }
            };
            for (const int mode : {2, 3, 1, 2, 3, 1, 2, 1})
                checkMode(mode);
        }
        dxfDialog->activateWindow();
        saveDxf->setFocus(Qt::TabFocusReason);
        QApplication::processEvents();
        check(QApplication::focusWidget() == saveDxf, "DXF Save did not take keyboard focus");
        key(saveDxf, Qt::Key_Return, QStringLiteral("\r"));
        auto *keyboardPicker = dxfDialog->findChild<QFileDialog *>("flatDxfFileDialog");
        check(keyboardPicker && keyboardPicker->isVisible(),
              "Enter on the focused DXF Save button did not open the file picker");
        keyboardPicker->reject();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        auto drawingBuilder = std::make_shared<SharedDrawingBuilder>();
        window.setDrawingBuilder(drawingBuilder);
        auto *drawingAction = window.findChild<QAction *>("bendingDrawingAction");
        check(!dxfDialog->isModal() && drawingAction && drawingAction->isEnabled(),
              "DXF blocked access to the drawing");
        drawingAction->trigger();
        auto *pdfDialog = window.findChild<QDialog *>("bendingDrawingDialog");
        check(pdfDialog && pdfDialog->isVisible() && !pdfDialog->isModal(),
              "PDF did not open alongside DXF");
        auto *savePdf = pdfDialog->findChild<QPushButton *>("exportDrawingPdf");
        wait([&] { return savePdf->isEnabled(); });
        check(drawingBuilder->prepared == first && c.flatPattern() == first,
              "The two previews did not share the flat pattern");
        measure->click();
        dxfButton->click();
        check(window.findChildren<QDialog *>("flatDxfDialog").size() == 1 &&
                  dxfDialog->isVisible() && measure->isChecked(),
              "Reopening DXF reset the ruler or created a second preview");
        savePdf->click();
        saveDxf->click();
        auto *pdfPicker = pdfDialog->findChild<QFileDialog *>("drawingPdfFileDialog");
        auto *dxfPicker = dxfDialog->findChild<QFileDialog *>("flatDxfFileDialog");
        check(pdfPicker && dxfPicker && pdfPicker->isVisible() && dxfPicker->isVisible() &&
                  pdfPicker->parentWidget() == pdfDialog &&
                  dxfPicker->parentWidget() == dxfDialog &&
                  pdfPicker->windowModality() == Qt::WindowModal &&
                  dxfPicker->windowModality() == Qt::WindowModal &&
                  !pdfPicker->testOption(QFileDialog::DontUseNativeDialog) &&
                  !dxfPicker->testOption(QFileDialog::DontUseNativeDialog),
              "Save pickers did not use native, preview-scoped dialogs");
        auto *pdfQuantity = pdfDialog->findChild<QSpinBox *>("drawingQuantity");
        auto *pdfGrade = pdfDialog->findChild<QComboBox *>("drawingMaterialChoices");
        check(
            pdfQuantity && pdfQuantity->value() == 12 && pdfGrade &&
                pdfGrade->currentText() == firstGrade &&
                dxfPicker->selectedFiles().value(0).endsWith(QStringLiteral(" (Ст-3) — 12 шт.dxf")),
            "Initial grade and quantity did not reach both export dialogs");
        pdfPicker->reject();
        pdfQuantity->setValue(20);
        QTemporaryDir quantityOutput;
        const auto staleQuantity = quantityOutput.filePath("stale-quantity.dxf");
        dxfPicker->selectFile(staleQuantity);
        wait([&] { return dxfPicker->selectedFiles().value(0) == staleQuantity; });
        QMetaObject::invokeMethod(dxfPicker, "accept", Qt::DirectConnection);
        check(!QFileInfo::exists(staleQuantity) && c.session().partQuantity() == 20 &&
                  dxfDialog->findChild<QLabel *>("flatDxfStatus")
                      ->text()
                      .contains(QStringLiteral("Количество изменилось")),
              "A DXF picker with stale quantity could still write the file");
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        const auto drawingWithQuantity = c.drawing();
        const auto geometryRevision = c.session().editRevision();
        saveDxf->click();
        dxfPicker = dxfDialog->findChild<QFileDialog *>("flatDxfFileDialog");
        check(dxfPicker != nullptr && pdfGrade->findText(secondGrade) > 0,
              "Cannot verify a grade change with a DXF save pending");
        pdfGrade->setCurrentIndex(pdfGrade->findText(secondGrade));
        const auto staleGradePath = quantityOutput.filePath("stale-grade.dxf");
        dxfPicker->selectFile(staleGradePath);
        wait([&] { return dxfPicker->selectedFiles().value(0) == staleGradePath; });
        QMetaObject::invokeMethod(dxfPicker, "accept", Qt::DirectConnection);
        check(!QFileInfo::exists(staleGradePath) &&
                  dxfDialog->findChild<QLabel *>("flatDxfStatus")
                      ->text()
                      .contains(QStringLiteral("Марка изменилась")),
              "A DXF picker with a stale grade could still write the file");
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        auto *quantityForm = new ui::PartInputDialog(c, &window);
        quantityForm->show();
        auto *partQuantity = quantityForm->findChild<QSpinBox *>("partQuantity");
        auto *partGrade = quantityForm->findChild<QComboBox *>("partMaterialGrade");
        check(partQuantity && partQuantity->value() == 20 && partGrade &&
                  partGrade->currentData().toString() == secondGrade,
              "Part inputs did not load grade and quantity from PDF");
        partGrade->setCurrentIndex(partGrade->findData(firstGrade));
        partQuantity->setValue(35);
        quantityForm->findChild<QPushButton *>("partInputContinue")->click();
        wait([&] { return pdfQuantity->value() == 35 && pdfGrade->currentText() == firstGrade; });
        saveDxf->click();
        dxfPicker = dxfDialog->findChild<QFileDialog *>("flatDxfFileDialog");
        check(dxfPicker &&
                  dxfPicker->selectedFiles().value(0).endsWith(
                      QStringLiteral(" (Ст-3) — 35 шт.dxf")) &&
                  c.session().editRevision() == geometryRevision && c.flatPattern() == first &&
                  c.drawing() == drawingWithQuantity,
              "Revising part requisites did not update DXF or rebuilt part geometry");
        dxfPicker->reject();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        pdfQuantity->findChild<QLineEdit *>()->clear();
        pdfQuantity->interpretText();
        pdfGrade->setCurrentIndex(0);
        saveDxf->click();
        dxfPicker = dxfDialog->findChild<QFileDialog *>("flatDxfFileDialog");
        check(dxfPicker && c.session().partQuantity() == 0 &&
                  c.session().partMaterialGrade().empty() &&
                  dxfPicker->selectedFiles().value(0).endsWith(
                      QStringLiteral(" — развёртка 6 мм.dxf")),
              "Cleared grade or quantity remained in the DXF filename");
        dxfPicker->reject();
        pdfDialog->reject();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        check(dxfDialog->isVisible() && measure->isChecked(), "Closing PDF reset the DXF view");
        measure->click();
        layer->setText("cut");
        check(!saveDxf->isEnabled(), "Bends can overwrite the cut layer");
        bendMode->setCurrentIndex(0);
        check(saveDxf->isEnabled() && !layer->isEnabled(), "Cut-only mode cannot export");
        QKeyEvent layerEscape(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
        QApplication::sendEvent(layer, &layerEscape);
        check(dxfDialog->isVisible(), "Escape closed the DXF dialog outside measurement mode");
        dxfDialog->findChild<QPushButton *>("flatDxfClose")->click();
        check(!dxfDialog->isVisible(), "The Close button did not close the DXF dialog");
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        QTemporaryDir exportDir;
        check(exportDir.isValid(), "Cannot create DXF output folder");
        const auto dxfFlag = app.arguments().indexOf(QStringLiteral("--dxf-output"));
        const auto dxfPath =
            dxfFlag > 0 ? app.arguments().value(dxfFlag + 1) : exportDir.filePath("Развёртка.dxf");
        check(ui::writeFlatDxf(dxfPath, first->info(), {}).isEmpty(), "DXF export failed");
        const auto cutOnlyPath =
            dxfFlag > 0 ? dxfPath + ".cut-only.dxf" : exportDir.filePath("cut-only.dxf");
        check(ui::writeFlatDxf(cutOnlyPath, first->info(), {false, {}, 0}).isEmpty(),
              "Cut-only export failed");
        QFile exported(dxfPath), cutOnly(cutOnlyPath);
        check(exported.open(QIODevice::ReadOnly) && cutOnly.open(QIODevice::ReadOnly),
              "Cannot read DXF outputs");
        const auto exportedBytes = exported.readAll();
        const auto dxf = unpaddedDxfTags(exportedBytes), cuts = unpaddedDxfTags(cutOnly.readAll());
        check(exportedBytes.startsWith("  0\r\nSECTION\r\n") &&
                  exportedBytes.count('\n') == exportedBytes.count("\r\n") &&
                  dxf.contains("$ACADVER\n1\nAC1027\n") && dxf.contains("$EXTMIN\n10\n") &&
                  dxf.contains("$EXTMAX\n10\n") && dxf.contains("0\nTABLE\n2\nDIMSTYLE\n") &&
                  dxf.contains("0\nMATERIAL\n5\n") && !dxf.contains("\nCUT\n"),
              "DXF did not use the text AutoCAD 2013 cutting format");
        const auto checkModelSpace = [](const QByteArray &bytes, bool withBends) {
            const auto model =
                QRegularExpression(QStringLiteral("\n0\nBLOCK_RECORD\n5\n([0-9A-F]+)\n"
                                                  "330\n[0-9A-F]+\n"
                                                  "100\nAcDbSymbolTableRecord\n"
                                                  "100\nAcDbBlockTableRecord\n"
                                                  "2\n\\*Model_Space\n340\n([0-9A-F]+)\n"
                                                  "70\n0\n280\n1\n281\n0\n"))
                    .match(QString::fromLatin1(bytes));
            check(model.hasMatch() && bytes.contains("9\n$HANDSEED\n5\n") &&
                      bytes.contains("0\nSECTION\n2\nBLOCKS\n") &&
                      bytes.contains("0\nSECTION\n2\nOBJECTS\n"),
                  "DXF lacks model space or document structure");
            const auto owner = "\n330\n" + model.captured(1).toLatin1() + "\n100\nAcDbEntity\n8\n";
            check(bytes.contains("0\nLAYOUT\n5\n" + model.captured(2).toLatin1() + '\n') &&
                      bytes.contains(owner + "0\n100\nAcDbLine\n") &&
                      bytes.contains(owner + "BEND\n100\nAcDbLine\n") == withBends,
                  "DXF model space references do not resolve");
        };
        checkModelSpace(dxf, true);
        checkModelSpace(cuts, false);
        check(dxf.contains("$INSUNITS\n70\n4\n") && !dxf.contains("LWPOLYLINE") &&
                  !cuts.contains("\nBEND\n") && !dxf.contains("\nDIMENSION\n") &&
                  !dxf.contains("\nTEXT\n"),
              "DXF units or cut/bend separation is incorrect");
        ui::rememberFlatDxfDirectory(dxfPath);
        const auto modelPath = QStringLiteral("/missing/01.23 Деталь.step");
        const auto exportFolder = QFileInfo(dxfPath).dir();
        check(
            ui::suggestedFlatDxfPath(modelPath) ==
                    exportFolder.filePath(QStringLiteral("01.23 Деталь — развёртка.dxf")) &&
                ui::suggestedFlatDxfPath(modelPath, 2.5) ==
                    exportFolder.filePath(QStringLiteral("01.23 Деталь — развёртка 2,5 мм.dxf")) &&
                ui::suggestedFlatDxfPath(modelPath, 2.375) ==
                    exportFolder.filePath(QStringLiteral("01.23 Деталь — развёртка 2,375 мм.dxf")),
            "DXF filename lost the STEP basename, last export folder or thickness precision");
        const auto longModelName = QString(120, QChar(0x0411)) + QStringLiteral(".step");
        const QFileInfo longDxfPath(
            ui::suggestedFlatDxfPath(longModelName, 2.5, 20, QStringLiteral("08/пс")));
        const auto longDxfName = longDxfPath.fileName();
        check(longDxfPath.dir() == exportFolder && longDxfName.toUtf8().size() <= 255 &&
                  longDxfName.endsWith(QStringLiteral(" — развёртка 2,5 мм (08_пс) — 20 шт.dxf")),
              "A long STEP name or a grade with a separator broke the DXF path");
        check(ui::flatDxfSubdirectory(2.5, QStringLiteral("08/пс")) ==
                      QStringLiteral("2,5 мм (08_пс)") &&
                  ui::flatDxfSubdirectory({}, QStringLiteral("08/пс")).isEmpty(),
              "A DXF folder had an unsafe name or used a grade without a thickness");
        auto invalid = first->info();
        invalid.cutProfile.reset();
        exported.close();
        check(!ui::writeFlatDxf(dxfPath, invalid, {}).isEmpty() &&
                  exported.open(QIODevice::ReadOnly) && exported.readAll() == exportedBytes,
              "An unconfirmed profile overwrote a valid export");
        const auto edit = c.session().editRevision();
        button->click();
        check(c.flatPattern() == first && !c.hasWork() && edit == c.session().editRevision(),
              "Show recomputed flat or edited project");
        auto *tabs = window.findChild<QTabWidget *>("propertiesTabs");
        tabs->setCurrentIndex(2);
        auto *checkFlat = window.findChild<QPushButton *>("checkFlatPattern");
        checkFlat->click();
        check(c.flatPattern() == first && !c.hasWork(), "Check flow recomputed flat");
        auto *viewer = window.findChild<viewer::ViewerWidget *>("viewer");
        if (graphics) {
            wait([&] { return viewer->isReady(); });
            check(viewer->dimensionsVisible(), "Flat dimensions are not shown");
            const auto *dimensions = viewer->findChild<QToolButton *>("showDimensions");
            check(dimensions != nullptr, "Missing dimensions control");
            auto *bends = window.findChild<QListView *>("bendList");
            check(bends != nullptr, "No bend list");
            // Overview must not carry every bend's full dimensions.
            viewer->highlightFaces({}, c.session().revision());
            check(!dimensions->accessibleDescription().contains(QStringLiteral("ВВЕРХ")) &&
                      !dimensions->accessibleDescription().contains(QStringLiteral("ВНИЗ")),
                  "Overview retained full bend callouts");
            const auto revisionBeforeSelection = c.session().editRevision();
            int picked = -1;
            QObject::connect(viewer, &viewer::ViewerWidget::bendSelectionChanged, &window,
                             [&](quint64, int index) { picked = index; });
            auto *canvas = viewer->findChild<QWidget *>("cadCanvas");
            const auto sendClick = [&](QPoint point) {
                QMouseEvent event(QEvent::MouseButtonPress, QPointF(point),
                                  QPointF(canvas->mapToGlobal(point)), Qt::LeftButton,
                                  Qt::LeftButton, Qt::NoModifier);
                QApplication::sendEvent(canvas, &event);
                QMouseEvent release(QEvent::MouseButtonRelease, QPointF(point),
                                    QPointF(canvas->mapToGlobal(point)), Qt::LeftButton,
                                    Qt::NoButton, Qt::NoModifier);
                QApplication::sendEvent(canvas, &release);
            };
            const auto clickBendLine = [&](const QImage &image) {
                // Use an actual rendered line instead of a fixed camera position.
                for (int y = 30; y < image.height() - 30; ++y)
                    for (int x = 30; x < image.width() - 220; ++x) {
                        const auto color = image.pixelColor(x, y);
                        if (color.red() > 200 && color.blue() > 185 && color.green() < 155) {
                            sendClick(QPoint(x, y) / canvas->devicePixelRatioF());
                            if (picked >= 0)
                                return true;
                        }
                    }
                return false;
            };
            const auto overview = viewer->captureImage();
            if (const auto path = qEnvironmentVariable("BENDING_FLAT_SNAPSHOT"); !path.isEmpty())
                overview.save(path + "-overview.png");
            check(clickBendLine(overview) && bends->currentIndex().row() == picked,
                  "Flat line click did not select its source bend in the list");
            check(dimensions->accessibleDescription().contains(QStringLiteral(" · L ")) &&
                      !dimensions->accessibleDescription().contains(QStringLiteral(" · Y ")) &&
                      !dimensions->accessibleDescription().contains(QStringLiteral(" · X ")) &&
                      !c.hasWork() && c.flatPattern() == first &&
                      c.session().editRevision() == revisionBeforeSelection,
                  "Flat selection recalculated CAD/edited project or omitted selected dimensions");
            if (const auto path = qEnvironmentVariable("BENDING_FLAT_SNAPSHOT"); !path.isEmpty())
                viewer->captureImage().save(path + "-selected-bend.png");
            const auto topLabels = dimensions->accessibleDescription();
            const auto measuredLabels = [](const QString &description) {
                // Compact ID visibility depends on viewport fitting, while the
                // selected measurements and their datum must remain identical.
                const QRegularExpression marker(QStringLiteral("^B[0-9]+(?:/B[0-9]+)*$"));
                QStringList result;
                for (const auto &line : description.split('\n'))
                    if (!marker.match(line).hasMatch())
                        result << line;
                return result;
            };
            const bool up = topLabels.contains(QStringLiteral("ВВЕРХ"));
            viewer->setOrientation(viewer::ViewerWidget::Orientation::Bottom);
            check(dimensions->accessibleDescription().contains(up ? QStringLiteral("ВНИЗ")
                                                                  : QStringLiteral("ВВЕРХ")),
                  "Reverse flat side kept the old bend direction");
            const auto bendFromTop = picked;
            sendClick(QPoint(20, canvas->height() / 2));
            check(picked == -1, "Could not clear the selection from below the flat");
            const auto bottom = viewer->captureImage();
            if (const auto path = qEnvironmentVariable("BENDING_FLAT_SNAPSHOT"); !path.isEmpty())
                bottom.save(path + "-bottom.png");
            check(clickBendLine(bottom) && picked == bendFromTop,
                  "The same bend line is not visible and selectable from below");
            viewer->setOrientation(viewer::ViewerWidget::Orientation::Top);
            if (const auto path = qEnvironmentVariable("BENDING_FLAT_SNAPSHOT"); !path.isEmpty()) {
                viewer->findChild<QAction *>("displayWireframe")->trigger();
                viewer->captureImage().save(path + "-wireframe-top.png");
                viewer->setOrientation(viewer::ViewerWidget::Orientation::Bottom);
                viewer->captureImage().save(path + "-wireframe-bottom.png");
                viewer->findChild<QAction *>("displayEdges")->trigger();
                viewer->setOrientation(viewer::ViewerWidget::Orientation::Top);
            }
            const auto returnedLabels = dimensions->accessibleDescription();
            check(measuredLabels(returnedLabels) == measuredLabels(topLabels),
                  "Returning to the flat side changed the selected measurement");
            viewer->highlightFaces({}, c.session().revision() + 1);
            check(dimensions->accessibleDescription() == returnedLabels,
                  "Stale selection changed flat labels");
            sendClick(QPoint(20, canvas->height() / 2));
            check(picked == -1 && !bends->currentIndex().isValid() &&
                      !dimensions->accessibleDescription().contains(QStringLiteral(" · L ")),
                  "Empty flat click retained selected dimensions");
            // Source-list changes must update this same flat snapshot.
            bends->setCurrentIndex(bends->model()->index(0, 0));
            check(dimensions->accessibleDescription().contains(QStringLiteral("B01 ·")) &&
                      c.flatPattern() == first && !c.hasWork(),
                  "List selection did not refresh the flat bend or triggered a calculation");
            if (const auto measures = first->info().measurements;
                measures && !measures->openings.empty()) {
                const auto image = viewer->captureImage();
                int minX = image.width(), maxX = 0, minY = image.height(), maxY = 0;
                for (int y = 0; y < image.height(); ++y)
                    for (int x = 0; x < image.width(); ++x) {
                        const auto color = image.pixelColor(x, y);
                        if (color.red() > 50 && color.green() > 110 &&
                            color.green() > color.red() * 1.35 && color.blue() > color.green()) {
                            minX = std::min(minX, x);
                            maxX = std::max(maxX, x);
                            minY = std::min(minY, y);
                            maxY = std::max(maxY, y);
                        }
                    }
                check(maxX > minX && maxY > minY, "Cannot locate rendered flat stock");
                const auto &opening = measures->openings.front();
                const auto &bounds = first->info().bounds;
                const QPoint position(
                    qRound(minX + opening.center.x * (maxX - minX) / bounds.maximum.x),
                    qRound(maxY - opening.center.y * (maxY - minY) / bounds.maximum.y));
                const auto beforeClick = c.session().editRevision();
                std::cout << "Opening center " << opening.center.x << ',' << opening.center.y
                          << " pixel " << position.x() << ',' << position.y() << " body " << minX
                          << ',' << minY << ':' << maxX << ',' << maxY << '\n';
                sendClick(position / canvas->devicePixelRatioF());
                check(dimensions->accessibleDescription().contains(
                          opening.circular ? QStringLiteral("Отверстие") : QStringLiteral("Вырез")),
                      "Flat opening click did not reveal measured dimensions");
                check(dimensions->accessibleDescription().contains(QStringLiteral("Развёртка")) &&
                          dimensions->accessibleDescription().contains(QStringLiteral("Ширина")) &&
                          c.session().editRevision() == beforeClick && !c.hasWork(),
                      "Opening selection removed permanent dimensions or changed CAD/project");
                if (const auto path = qEnvironmentVariable("BENDING_FLAT_SNAPSHOT");
                    !path.isEmpty())
                    viewer->captureImage(true).save(path + "-opening.png");
                QKeyEvent escape(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
                QApplication::sendEvent(canvas, &escape);
                check(!dimensions->accessibleDescription().contains(QStringLiteral("Отверстие")) &&
                          !dimensions->accessibleDescription().contains(QStringLiteral("Вырез")) &&
                          dimensions->accessibleDescription().contains(QStringLiteral("Развёртка")),
                      "Escape did not preserve the permanent dimension layer");
            }
            wait([&] { return !viewer->captureImage().isNull(); });
            if (const auto output = qEnvironmentVariable("BENDING_FLAT_SNAPSHOT");
                !output.isEmpty()) {
                check(viewer->captureImage(true).save(output + "-viewport.png"),
                      "Viewport capture failed");
                auto shot = window.grab().toImage();
                QPainter painter(&shot);
                painter.drawImage(viewer->mapTo(&window, QPoint(0, 0)), viewer->captureImage(true));
                painter.end();
                check(shot.save(output + "-ui.png"), "Window capture failed");
                tabs->setCurrentIndex(0);
                QApplication::processEvents();
                auto part = window.grab().toImage();
                QPainter partPainter(&part);
                partPainter.drawImage(viewer->mapTo(&window, QPoint(0, 0)),
                                      viewer->captureImage(true));
                partPainter.end();
                check(part.save(output + "-part.png"), "Part panel capture failed");
                tabs->setCurrentIndex(2);
            }
            const auto revision = c.session().revision();
            check(viewer->presentFlatPattern(first, revision + 1)
                      .contains(QStringLiteral("Неактуальная")),
                  "Stale flat accepted by viewer");
            check(viewer->endBendPreview().isEmpty(), "Return to source failed");
            viewer->setDimensionsVisible(true);
            viewer->highlightFaces({}, revision);
            if (const auto path = qEnvironmentVariable("BENDING_FLAT_SNAPSHOT"); !path.isEmpty()) {
                viewer->setOrientation(viewer::ViewerWidget::Orientation::Isometric);
                viewer->captureImage(true).save(path + "-source.png");
            }
            if (const auto nativeDoc =
                    std::dynamic_pointer_cast<const cad::CadDocument>(c.session().document())) {
                const auto data = cad::OcctDocumentAccess::measurements(*nativeDoc);
                if (data && !data->openings.empty()) {
                    viewer->setOrientation(viewer::ViewerWidget::Orientation::Top);
                    const auto image = viewer->captureImage();
                    int minX = image.width(), maxX = 0, minY = image.height(), maxY = 0;
                    for (int y = 0; y < image.height(); ++y)
                        for (int x = 0; x < image.width(); ++x) {
                            const auto color = image.pixelColor(x, y);
                            if (color.red() > 50 && color.green() > 110 &&
                                color.green() > color.red() * 1.35 &&
                                color.blue() > color.green()) {
                                minX = std::min(minX, x);
                                maxX = std::max(maxX, x);
                                minY = std::min(minY, y);
                                maxY = std::max(maxY, y);
                            }
                        }
                    const auto &bounds = nativeDoc->metadata().bounds;
                    const auto project = [&](application::PointMm p) {
                        return QPoint(qRound(minX + (p.x - bounds.minimum.x) * (maxX - minX) /
                                                        (bounds.maximum.x - bounds.minimum.x)),
                                      qRound(maxY - (p.y - bounds.minimum.y) * (maxY - minY) /
                                                        (bounds.maximum.y - bounds.minimum.y))) /
                               canvas->devicePixelRatioF();
                    };
                    const auto measurementEdit = c.session().editRevision();
                    int drawingSelections = 0;
                    const auto connection =
                        QObject::connect(viewer, &viewer::ViewerWidget::selectionChanged, &window,
                                         [&](quint64, int) { ++drawingSelections; });
                    const auto &opening = data->openings.front();
                    const auto rim =
                        std::find_if(data->edges.begin(), data->edges.end(), [&](const auto &edge) {
                            return std::find(opening.edges.begin(), opening.edges.end(), edge.id) !=
                                   opening.edges.end();
                        });
                    check(rim != data->edges.end(), "Source hole has no prepared rim");
                    sendClick(project(rim->first));
                    check(
                        dimensions->accessibleDescription().contains(QStringLiteral("Отверстие")) &&
                            dimensions->accessibleDescription().contains(QStringLiteral("X ")),
                        "Source hole selection lost permanent dimensions or did not use prepared "
                        "hole data");
                    const auto face = std::max_element(
                        data->faces.begin(), data->faces.end(),
                        [](const auto &a, const auto &b) { return a.areaMm2 < b.areaMm2; });
                    if (face != data->faces.end()) {
                        sendClick(project(face->anchor));
                        check(dimensions->accessibleDescription().contains(
                                  QStringLiteral("Плоская грань")),
                              "Source plane selection did not reveal its measured area");
                    }
                    const auto edge = std::max_element(
                        data->edges.begin(), data->edges.end(),
                        [](const auto &a, const auto &b) { return a.lengthMm < b.lengthMm; });
                    if (edge != data->edges.end() && edge->straight) {
                        sendClick(project({(edge->first.x + edge->second.x) / 2,
                                           (edge->first.y + edge->second.y) / 2,
                                           (edge->first.z + edge->second.z) / 2}));
                        check(dimensions->accessibleDescription().contains(QStringLiteral("Ребро")),
                              "Source edge selection did not reveal its actual length");
                    }
                    check(drawingSelections == 0 && c.session().editRevision() == measurementEdit &&
                              !c.hasWork(),
                          "Measurement picking changed drawing/project inputs or started CAD work");
                    QObject::disconnect(connection);
                }
            }
            check(viewer->presentFlatPattern(first, revision).isEmpty(), "Return to flat failed");
            viewer->setDimensionsVisible(false);
            viewer->setDimensionsVisible(true);
            checkFlat->click();
        }
        dxfButton->click();
        auto *liveDxf = window.findChild<QDialog *>("flatDxfDialog");
        check(liveDxf && liveDxf->isVisible(), "Cannot open DXF before editing the part");
        auto *liveSave = liveDxf->findChild<QPushButton *>("flatDxfSave");
        auto *openDxfFolder = liveDxf->findChild<QPushButton *>("flatDxfOpenFolder");
        check(openDxfFolder && !openDxfFolder->isVisible(),
              "DXF folder action appeared before a successful save");
        drawingAction->trigger();
        auto *livePdf = window.findChild<QDialog *>("bendingDrawingDialog");
        check(livePdf, "Cannot open PDF before editing the part");
        auto *livePdfSave = livePdf->findChild<QPushButton *>("exportDrawingPdf");
        wait([&] { return livePdfSave->isEnabled(); });
        livePdfSave->click();
        liveSave->click();
        auto *oldPicker = liveDxf->findChild<QFileDialog *>("flatDxfFileDialog");
        auto *oldPdfPicker = livePdf->findChild<QFileDialog *>("drawingPdfFileDialog");
        check(oldPicker && oldPdfPicker, "Cannot open export choosers before editing the part");
        const auto stalePath = exportDir.filePath("stale.dxf");
        const auto stalePdfPath = exportDir.filePath("stale.pdf");
        oldPicker->selectFile(stalePath);
        oldPdfPicker->selectFile(stalePdfPath);
        setSteelK(.41);
        window.findChild<QPushButton *>("editPartInputs")->click();
        auto *materialChoice = window.findChild<QComboBox *>("sheetMaterial");
        check(materialChoice && c.session().unfoldSettings().manualK == .50 &&
                  c.flatPattern() == first,
              "A catalog change implicitly replaced the applied rule");
        auto *factor = window.findChild<QLineEdit *>("partUnfoldK");
        check(factor && factor->isEnabled(), "No part coefficient editor");
        factor->setText(QStringLiteral("0,42"));
        window.findChild<QPushButton *>("partInputContinue")->click();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        check(!c.flatPattern() && !c.drawing() && !liveSave->isEnabled() &&
                  !livePdfSave->isEnabled() && c.session().unfoldSettings().manualK == .42,
              "Rule change left obsolete exports available");
        check(!liveDxf->findChild<QFileDialog *>("flatDxfFileDialog") &&
                  !livePdf->findChild<QFileDialog *>("drawingPdfFileDialog") &&
                  !QFile::exists(stalePath) && !QFile::exists(stalePdfPath) &&
                  !openDxfFolder->isVisible(),
              "Editing K did not dismiss both obsolete save dialogs");
        wait([&] { return c.flatPattern() && !c.hasWork(); });
        const auto updatedFlat = c.flatPattern();
        check(updatedFlat && updatedFlat != first &&
                  std::all_of(updatedFlat->info().bends.begin(), updatedFlat->info().bends.end(),
                              [](const auto &bend) { return bend.k == .42; }) &&
                  liveDxf->isVisible() && liveSave->isEnabled(),
              "The new flat and DXF availability did not reflect the part coefficient");
        livePdf->findChild<QPushButton *>("prepareDrawing")->click();
        wait([&] { return livePdfSave->isEnabled(); });
        check(drawingBuilder->prepared == updatedFlat, "PDF did not use the recalculated flat");
        auto *liveMode = liveDxf->findChild<QComboBox *>("flatDxfBendMode");
        auto *liveCount = liveDxf->findChild<QSpinBox *>("flatDxfBendMarkCount");
        check(liveMode && liveCount, "DXF engraving controls are missing");
        const auto liveCapacity = ui::prepareDxfBendMarks(updatedFlat->info()).maximumCount;
        if (!app.arguments().contains(QStringLiteral("--sample")))
            check(liveCapacity >= 3, "The standard STEP cannot exercise short DXF mark settings");
        const int chosenCount = liveCapacity >= 2 ? std::min(3, liveCapacity) : 0;
        const int chosenMode = chosenCount ? 2 : 0;
        liveMode->setCurrentIndex(chosenMode);
        if (chosenCount)
            liveCount->setValue(chosenCount);
        liveSave->click();
        auto *newPicker = liveDxf->findChild<QFileDialog *>("flatDxfFileDialog");
        check(newPicker, "Cannot save the recalculated DXF");
        const auto savedFolder = exportDir.filePath(QStringLiteral("Экспорт DXF"));
        check(QDir().mkpath(savedFolder), "Cannot create the second export folder");
        const auto newPath = QDir(savedFolder).filePath("updated.dxf");
        newPicker->selectFile(newPath);
        QMetaObject::invokeMethod(newPicker, "accept", Qt::DirectConnection);
        check(QFile::exists(newPath) && liveDxf->isVisible(),
              "Saving the current DXF failed or closed the comparison window");
        check(openDxfFolder->isVisible() &&
                  openDxfFolder->toolTip() == QDir::toNativeSeparators(newPath) && c.dxfExport() &&
                  c.dxfExport()->bendMarkCount == chosenCount,
              "DXF folder action did not use the actual destination and marking settings");
        const ui::FlatDxfOptions savedDxfOptions{c.dxfExport()->includeBends,
                                                 QString::fromStdString(c.dxfExport()->bendLayer),
                                                 c.dxfExport()->bendColor, chosenCount};
        if (chosenCount > 2) {
            liveCount->setValue(chosenCount - 1);
            check(!openDxfFolder->isVisible(), "Changing only the mark count reused an old DXF");
            liveCount->setValue(chosenCount);
            check(openDxfFolder->isVisible(), "Restoring the saved mark count lost the DXF link");
        }
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        liveSave->click();
        auto *reopenedPicker = liveDxf->findChild<QFileDialog *>("flatDxfFileDialog");
        check(reopenedPicker && reopenedPicker->directory() == QDir(savedFolder),
              "The next DXF save did not offer the last successful folder");
        reopenedPicker->reject();
        check(openDxfFolder->isVisible(), "Cancelling a save hid the last successful destination");
        liveDxf->findChild<QPushButton *>("flatDxfClose")->click();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        dxfButton->click();
        liveDxf = window.findChild<QDialog *>("flatDxfDialog");
        check(liveDxf && liveDxf->isVisible(), "Cannot reopen the DXF window");
        liveSave = liveDxf->findChild<QPushButton *>("flatDxfSave");
        openDxfFolder = liveDxf->findChild<QPushButton *>("flatDxfOpenFolder");
        auto *liveStatus = liveDxf->findChild<QLabel *>("flatDxfStatus");
        wait([&] { return liveStatus->text() == QStringLiteral("DXF сохранён."); });
        check(openDxfFolder->isVisible() &&
                  openDxfFolder->toolTip() == QDir::toNativeSeparators(newPath) &&
                  liveStatus->text() == QStringLiteral("DXF сохранён.") &&
                  liveDxf->findChild<QComboBox *>("flatDxfBendMode")->currentIndex() ==
                      chosenMode &&
                  (!chosenCount ||
                   liveDxf->findChild<QSpinBox *>("flatDxfBendMarkCount")->value() == chosenCount),
              "Reopening the DXF window lost the saved file or export options");
        const auto originalDxf = [&] {
            QFile file(newPath);
            check(file.open(QIODevice::ReadOnly), "Cannot read the exported DXF");
            return file.readAll();
        }();
        const auto bundle = native(exportDir.filePath("portable.bend"));
        c.saveProject(bundle, files);
        wait([&] { return !c.hasWork(); });
        check(c.saveError().isEmpty(), "Cannot save project with DXF");
        const auto notchBundle = native(exportDir.filePath("portable-notches.bend"));
        const auto savedNotchPath = exportDir.filePath("saved-notches.dxf");
        constexpr double savedDiameter = 2.4;
        const bool verifyNotchRestore =
            ui::prepareDxfBendNotches(updatedFlat->info(), savedDiameter).exterior.has_value();
        if (!app.arguments().contains(QStringLiteral("--sample")))
            check(verifyNotchRestore, "The standard STEP cannot exercise DXF notch settings");
        if (verifyNotchRestore) {
            liveDxf->findChild<QComboBox *>("flatDxfBendMode")->setCurrentIndex(3);
            auto *liveDiameter = liveDxf->findChild<QDoubleSpinBox *>("flatDxfBendNotchDiameter");
            check(liveDiameter && liveDiameter->isVisible() && !openDxfFolder->isVisible(),
                  "Changing to notches reused the earlier engraved export");
            liveDiameter->setValue(savedDiameter);
            liveSave->click();
            auto *notchPicker = liveDxf->findChild<QFileDialog *>("flatDxfFileDialog");
            check(notchPicker, "Cannot save DXF notches through the preview");
            notchPicker->selectFile(savedNotchPath);
            QMetaObject::invokeMethod(notchPicker, "accept", Qt::DirectConnection);
            check(QFile::exists(savedNotchPath) && c.dxfExport() &&
                      c.dxfExport()->bendNotchDiameterMm == savedDiameter &&
                      !c.dxfExport()->includeBends && openDxfFolder->isVisible(),
                  "Saving notches lost the selected diameter or DXF location");
            liveDiameter->setValue(2.);
            check(!openDxfFolder->isVisible(), "Changing only the diameter reused an old DXF");
            liveDiameter->setValue(savedDiameter);
            check(openDxfFolder->isVisible(),
                  "Restoring the saved notch diameter lost the DXF link");
            c.saveProject(notchBundle, files);
            wait([&] { return !c.hasWork(); });
            check(c.saveError().isEmpty(), "Cannot save project with DXF notches");
        }
        QFile packed(qtPath(bundle));
        check(packed.open(QIODevice::ReadOnly), "Cannot read the cached project");
        auto staleRoot = project_fixture::compactRoot(packed.readAll());
        packed.close();
        auto inputs = staleRoot.value("parameters").toMap();
        auto unfold = inputs.value("unfold").toMap();
        unfold.insert(QStringLiteral("manualK"), .49);
        inputs.insert(QStringLiteral("unfold"), unfold);
        staleRoot.insert(QStringLiteral("parameters"), inputs);
        QFile staleBundle(exportDir.filePath("stale-cache.bend"));
        const auto staleBytes = project_fixture::compactBytes(staleRoot);
        check(staleBundle.open(QIODevice::WriteOnly) &&
                  staleBundle.write(staleBytes) == staleBytes.size(),
              "Cannot write the project with stale DXF inputs");
        staleBundle.close();
        QTemporaryDir relocated;
        check(relocated.isValid(), "Cannot create relocated project folder");
        const auto relocatedProject = relocated.filePath("portable.bend");
        const auto relocatedFolder = relocated.filePath(QStringLiteral("Экспорт DXF"));
        const auto relocatedDxf = QDir(relocatedFolder).filePath("updated.dxf");
        check(QFile::copy(qtPath(bundle), relocatedProject) && QDir().mkpath(relocatedFolder) &&
                  QFile::copy(newPath, relocatedDxf),
              "Cannot relocate the project and DXF");
        c.closeDocument();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        c.open(native(staleBundle.fileName()));
        wait([&] { return c.session().document() && !c.hasWork(); });
        check(c.session().unfoldSettings().manualK == .49 && !c.dxfFlatPattern() && !c.dxfExport(),
              "A changed project rule reused stale DXF data");
        c.closeDocument();
        const auto beforeRestore = builder->calls.load();
        if (verifyNotchRestore) {
            c.open(notchBundle);
            wait([&] { return c.session().document() && !c.hasWork(); });
            check(c.dxfFlatPattern() && c.dxfExport() &&
                      c.dxfExport()->bendNotchDiameterMm == savedDiameter &&
                      c.dxfExport()->path == native(savedNotchPath) &&
                      !c.dxfExport()->includeBends && builder->calls == beforeRestore &&
                      dxfButton->isEnabled(),
                  "Restoring a project lost the notched DXF or recalculated its blank");
            dxfButton->click();
            auto *notchedDialog = window.findChild<QDialog *>("flatDxfDialog");
            check(notchedDialog &&
                      notchedDialog->findChild<QComboBox *>("flatDxfBendMode")->currentIndex() ==
                          3 &&
                      notchedDialog->findChild<QDoubleSpinBox *>("flatDxfBendNotchDiameter")
                              ->value() == savedDiameter &&
                      notchedDialog->findChild<QPushButton *>("flatDxfOpenFolder")->isVisible(),
                  "The saved notch diameter or preview mode did not survive project reopening");
            const auto repeatedNotches = exportDir.filePath("repeated-notches.dxf");
            check(ui::writeFlatDxf(repeatedNotches, c.dxfFlatPattern()->info(),
                                   {false, {}, 0, 0, savedDiameter})
                          .isEmpty() &&
                      readDxfTestFile(repeatedNotches) == readDxfTestFile(savedNotchPath),
                  "Re-exporting notches from a saved project changed the actual cut contour");
            c.closeDocument();
            QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        }
        c.open(native(relocatedProject));
        wait([&] { return c.session().document() && !c.hasWork(); });
        check(c.dxfFlatPattern() && c.dxfExport() && c.dxfExport()->path == native(relocatedDxf) &&
                  c.dxfExport()->bendMarkCount == chosenCount && !c.flatPattern() &&
                  builder->calls == beforeRestore && dxfButton->isEnabled(),
              "Restoring a project lost the DXF options or recalculated its blank");
        const auto &restoredBends = c.dxfFlatPattern()->info().bends;
        const auto &originalBends = updatedFlat->info().bends;
        check(
            restoredBends.size() == originalBends.size() &&
                std::equal(restoredBends.begin(), restoredBends.end(), originalBends.begin(),
                           [](const auto &a, const auto &b) { return a.bendIndex == b.bendIndex; }),
            "Restoring the DXF blank lost the source bend identities");
        auto *restoredPreview = window.findChild<QDialog *>("flatDxfDialog");
        check(!restoredPreview, "Import kept a DXF window from the previous document");
        dxfButton->click();
        liveDxf = window.findChild<QDialog *>("flatDxfDialog");
        check(liveDxf && liveDxf->isVisible(), "Cannot open restored DXF preview");
        liveSave = liveDxf->findChild<QPushButton *>("flatDxfSave");
        openDxfFolder = liveDxf->findChild<QPushButton *>("flatDxfOpenFolder");
        liveStatus = liveDxf->findChild<QLabel *>("flatDxfStatus");
        wait([&] { return liveStatus->text() == QStringLiteral("DXF сохранён."); });
        check(openDxfFolder->isVisible() &&
                  liveDxf->findChild<QComboBox *>("flatDxfBendMode")->currentIndex() ==
                      chosenMode &&
                  (!chosenCount ||
                   liveDxf->findChild<QSpinBox *>("flatDxfBendMarkCount")->value() == chosenCount),
              "The saved DXF action or marking mode did not survive reopening the project");
        const auto repeatedDxf = relocated.filePath("repeated.dxf");
        check(ui::writeFlatDxf(repeatedDxf, c.dxfFlatPattern()->info(), savedDxfOptions).isEmpty(),
              "Cannot re-export cached DXF");
        QFile repeated(repeatedDxf);
        check(repeated.open(QIODevice::ReadOnly) && repeated.readAll() == originalDxf &&
                  builder->calls == beforeRestore,
              "Re-export from the cache changed DXF or started a CAD calculation");
        const auto originalMarked = relocated.filePath("original-marked.dxf");
        const auto cachedMarked = relocated.filePath("cached-marked.dxf");
        check(ui::writeFlatDxf(originalMarked, updatedFlat->info(), {}).isEmpty() &&
                  ui::writeFlatDxf(cachedMarked, c.dxfFlatPattern()->info(), {}).isEmpty(),
              "Cannot compare DXF with bend markings");
        QFile originalWithBends(originalMarked), cachedWithBends(cachedMarked);
        check(originalWithBends.open(QIODevice::ReadOnly) &&
                  cachedWithBends.open(QIODevice::ReadOnly) &&
                  originalWithBends.readAll() == cachedWithBends.readAll(),
              "Cached DXF changed bend markings");
        check(QFile::remove(relocatedDxf), "Cannot remove the saved DXF");
        openDxfFolder->click();
        check(liveStatus->text() == QStringLiteral("Сохранённый DXF не найден."),
              "Opening the folder of a missing file did not show a message");
        auto *warning = liveDxf->findChild<QMessageBox *>("flatDxfMissingFile");
        check(warning && warning->isVisible() && warning->isModal() &&
                  warning->standardButtons() == QMessageBox::Ok,
              "Missing DXF did not show a modal confirmation");
        warning->button(QMessageBox::Ok)->click();
        liveDxf->findChild<QPushButton *>("flatDxfClose")->click();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        dxfButton->click();
        liveDxf = window.findChild<QDialog *>("flatDxfDialog");
        check(liveDxf && liveDxf->isVisible(), "Cannot reopen DXF after deleting the export");
        liveSave = liveDxf->findChild<QPushButton *>("flatDxfSave");
        openDxfFolder = liveDxf->findChild<QPushButton *>("flatDxfOpenFolder");
        wait([&] {
            return liveDxf->findChild<QLabel *>("flatDxfStatus")->text() ==
                   QStringLiteral("Сохранённый DXF не найден.");
        });
        check(liveSave->isEnabled(), "A missing saved DXF prevented re-export");
        check(c.setUnfoldSettings({core::SheetMaterial::MildSteel, .43, 1}) &&
                  !c.dxfFlatPattern() && !c.dxfExport() && !liveSave->isEnabled(),
              "Changing K left a saved DXF available");
        check(c.setUnfoldSettings({core::SheetMaterial::MildSteel, .42, 1}),
              "Cannot restore test K after cache invalidation");
        const auto partRevision = c.session().revision();
        c.open(native(exportDir.filePath("missing.step")));
        wait([&] { return c.flatPattern() && !c.hasWork(); });
        check(c.session().error() && c.session().revision() == partRevision &&
                  window.findChild<QDialog *>("flatDxfDialog") == liveDxf &&
                  liveSave->isEnabled() && !openDxfFolder->isVisible() &&
                  c.flatPattern() != updatedFlat && c.flatPattern()->info().settings.manualK == .42,
              "A failed import did not restore DXF for the still-open part");
        QTemporaryDir dir;
        check(dir.isValid(), "No temp folder");
        const auto path = native(dir.path()) / "material.bend";
        c.saveProject(path, files);
        wait([&] { return !c.hasWork(); });
        check(c.saveError().isEmpty(), "Save failed");
        c.closeDocument();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        check(!window.findChild<QDialog *>("flatDxfDialog") &&
                  !window.findChild<QDialog *>("bendingDrawingDialog"),
              "Closed part left an export preview");
        c.open(path);
        wait([&] { return !c.hasWork(); });
        check(c.session().unfoldSettings().material == core::SheetMaterial::MildSteel &&
                  c.session().unfoldSettings().manualK == .42 && !c.session().modified(),
              "Material/K not portable");
        window.setAutomaticPartInputPrompt(false);
        // Malformed rule data is rejected before it can modify the session.
        QFile saved(qtPath(path));
        check(saved.open(QIODevice::ReadOnly), "Cannot read saved project");
        auto root = project_fixture::legacyRoot(saved.readAll());
        saved.close();
        // An explicitly saved material-table mode must not become the new default constant.
        auto tableRoot = root;
        auto tableParams = tableRoot.value("parameters").toObject();
        auto tableRule = tableParams.value("unfold").toObject();
        tableRule.insert("manualK", QJsonValue::Null);
        tableParams.insert("unfold", tableRule);
        tableRoot.insert("parameters", tableParams);
        const auto tablePath = native(dir.path()) / "table.bend";
        QFile tableFile(qtPath(tablePath));
        check(tableFile.open(QIODevice::WriteOnly), "Cannot write table-mode project");
        tableFile.write(QJsonDocument(tableRoot).toJson());
        tableFile.close();
        c.open(tablePath);
        wait([&] { return !c.hasWork(); });
        window.findChild<QPushButton *>("editPartInputs")->click();
        check(!c.session().unfoldSettings().manualK && !c.session().modified(),
              "Saved table mode was silently replaced by a constant");
        window.findChild<QPushButton *>("partInputViewOnly")->click();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        c.open(path);
        wait([&] { return !c.hasWork(); });
        check(c.session().unfoldSettings().manualK == .42 && !c.session().modified(),
              "Saved explicit K was replaced by the new default");
        auto params = root.value("parameters").toObject();
        auto rule = params.value("unfold").toObject();
        rule.insert("referenceVersion", 99);
        params.insert("unfold", rule);
        root.insert("parameters", params);
        check(saved.open(QIODevice::WriteOnly | QIODevice::Truncate), "Cannot write test project");
        saved.write(QJsonDocument(root).toJson());
        saved.close();
        const auto original = c.session().document();
        c.open(path);
        wait([&] { return !c.hasWork(); });
        check(c.session().document() == original && c.session().error(),
              "Invalid material rule replaced document");
        // Legacy projects have no material; they must not inherit the previous document's rule.
        root.insert("version", 5);
        auto legacyParameters = root.value("parameters").toObject();
        legacyParameters.remove("unfold");
        root.insert("parameters", legacyParameters);
        auto legacyBends = root.value("bends").toArray();
        for (qsizetype i = 0; i < legacyBends.size(); ++i) {
            auto bend = legacyBends[i].toObject();
            bend.remove("workpieceReversed"); // v14 field is invalid in a v5 fixture.
            bend.remove("workpieceOffsetMm");
            legacyBends[i] = bend;
        }
        root.insert("bends", legacyBends);
        check(saved.open(QIODevice::WriteOnly | QIODevice::Truncate),
              "Cannot write legacy project");
        saved.write(QJsonDocument(root).toJson());
        saved.close();
        c.open(path);
        wait([&] { return !c.hasWork(); });
        check(!c.session().error() &&
                  c.session().unfoldSettings().material == core::SheetMaterial::Unknown,
              "Legacy project inherited material");
        // A builder that returns after cancellation must never publish its old result.
        auto slow = std::make_shared<LateBuilder>();
        check(c.prepareFlatPattern(slow), "Slow flat not started");
        wait([&] { return slow->entered.load(); });
        c.closeDocument();
        slow->release = true;
        wait([&] { return !c.hasWork(); });
        check(!c.flatPattern() && !c.session().document(), "Late flat result survived close");
        c.open(std::filesystem::path(BENDING_EXAMPLE_DIR) / "bend-90-6mm.step");
        wait([&] { return !c.hasWork(); });
        check(c.session().unfoldSettings().material == core::SheetMaterial::Unknown &&
                  !c.session().unfoldSettings().manualK,
              "Material leaked to another STEP");
        window.findChild<QPushButton *>("editPartInputs")->click();
        window.findChild<QComboBox *>("sheetMaterial")->setCurrentIndex(1);
        window.findChild<QPushButton *>("partInputContinue")->click();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        check(c.session().unfoldSettings().manualK == .41,
              "A fresh STEP did not pick up the latest material preset");
        c.closeDocument();
        c.open(std::filesystem::path(BENDING_EXAMPLE_DIR) / "bend-90-6mm.step");
        wait([&] { return !c.hasWork(); });
        window.findChild<QPushButton *>("editPartInputs")->click();
        window.findChild<QPushButton *>("partInputViewOnly")->click();
        QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        check(!c.session().unfoldSettings().manualK && !c.session().modified() &&
                  !c.session().hasPartInputs(),
              "Cancelling the default applied unconfirmed calculation inputs");
        c.shutdown();
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
