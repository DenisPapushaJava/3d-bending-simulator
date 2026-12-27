#include "BendFixtures.h"
#include "ToolFixtures.h"
#include "bending/cad/SingleBendPreviewBuilder.h"
#include "bending/project/ProjectFiles.h"
#include "bending/project/ToolCatalog.h"
#include "bending/ui/ImportController.h"
#include "bending/ui/MainWindow.h"
#include "bending/ui/Preferences.h"
#include "bending/viewer/ViewerWidget.h"
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QEnterEvent>
#include <QEvent>
#include <QLabel>
#include <QListView>
#include <QPainter>
#include <QPushButton>
#include <QSlider>
#include <QTemporaryDir>
#include <QThread>
#include <QTimer>
#include <QToolButton>
#include <STEPControl_Writer.hxx>
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace bending;
void require(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}
void wait(const std::function<bool()> &done) {
    QElapsedTimer timer;
    timer.start();
    while (!done() && timer.elapsed() < 120000) {
        QApplication::processEvents();
        QThread::msleep(2);
    }
    require(done(), "Workflow timeout");
    QApplication::sendPostedEvents(nullptr, QEvent::LayoutRequest);
    QApplication::processEvents();
}
std::filesystem::path native(const QString &path) {
#ifdef _WIN32
    return std::filesystem::path(path.toStdWString());
#else
    return std::filesystem::path(path.toUtf8().constData());
#endif
}
int main(int argc, char **argv) {
    QApplication app(argc, argv);
    try {
        QTemporaryDir folder;
        require(folder.isValid(), "No folder");
        ui::setPreferencesFile(folder.path() + "/settings.ini");
        auto files = std::make_shared<project::ProjectFiles>();
        const int libraryArgument = app.arguments().indexOf("--library");
        const bool shortTools = app.arguments().contains("--short-tools");
        const bool partialSupport = app.arguments().contains("--partial-support");
        const bool narrowSupport = app.arguments().contains("--narrow-support");
        const bool interruptedSupport = app.arguments().contains("--interrupted-support");
        const bool withTools = app.arguments().contains("--tools") || shortTools ||
                               libraryArgument > 0 || partialSupport || interruptedSupport;
        auto pair = tool_fixture::pair(16);
        if (shortTools) {
            pair.punch.lengthMm = 40;
            pair.die.lengthMm = 40;
        } else if (withTools && libraryArgument < 0) {
            pair.punch.segments = std::vector<core::ToolSegment>{{40, 2}};
            pair.die.segments = std::vector<core::ToolSegment>{{40, 2}};
        }
        core::ToolCatalog catalog =
            withTools ? core::ToolCatalog{pair.punch, pair.die} : core::ToolCatalog{};
        if (libraryArgument > 0) {
            require(libraryArgument + 1 < app.arguments().size(), "Missing library path");
            auto loaded = project::readToolCatalog(native(app.arguments()[libraryArgument + 1]));
            if (const auto *error = std::get_if<std::string>(&loaded))
                throw std::runtime_error(*error);
            catalog = std::get<core::ToolCatalog>(std::move(loaded));
        }
        auto previewBuilder = std::make_shared<cad::SingleBendPreviewBuilder>();
        ui::MainWindow window({"test", "test"}, files, files, previewBuilder, std::move(catalog));
        window.setAutomaticPartInputPrompt(false);
        window.resize(1280, 850);
        window.show();
        const bool sample = app.arguments().size() > 1 && !app.arguments()[1].startsWith("--");
        auto path = sample ? app.arguments()[1] : folder.path() + "/channel.step";
        if (!sample) {
            STEPControl_Writer writer;
            auto shape = fixtures::channel();
            if (partialSupport) {
                BRepBuilderAPI_MakeWire wire;
                const std::array<gp_Pnt, 3> points{
                    {{83, 6, 80}, {83, 42, 80}, {83, 42, narrowSupport ? -200. : 72.}}};
                for (std::size_t i = 0; i < points.size(); ++i)
                    wire.Add(BRepBuilderAPI_MakeEdge(points[i], points[(i + 1) % points.size()]));
                const auto wedge =
                    BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wire.Wire()), gp_Vec(8, 0, 0))
                        .Shape();
                shape = BRepAlgoAPI_Cut(shape, wedge).Shape();
            } else if (interruptedSupport)
                shape = BRepAlgoAPI_Cut(shape, BRepPrimAPI_MakeBox(gp_Pnt(83, 10, 39), 8, 40, 2))
                            .Shape();
            else if (withTools && !shortTools)
                shape = BRepAlgoAPI_Cut(shape, BRepPrimAPI_MakeBox(gp_Pnt(80, -1, 40), 20, 50, 50))
                            .Shape();
            require(writer.Transfer(shape, STEPControl_AsIs) == IFSelect_RetDone &&
                        writer.Write(path.toUtf8().constData()) == IFSelect_RetDone,
                    "Fixture write");
        }
        auto &controller = window.importController();
        window.openStep(path);
        wait([&] { return !controller.hasWork(); });
        require(bool(controller.session().document()), "No document");
        auto *stage = window.findChild<QToolButton *>("processStage2");
        require(stage, "No check stage");
        stage->click();
        wait([&] { return !controller.hasWork(); });
        auto *mode = window.findChild<QComboBox *>("bendRouteMode");
        auto *prepare = window.findChild<QPushButton *>("prepareBendRoute");
        require(mode && prepare, "No route controls");
        const int count =
            static_cast<int>(controller.session().document()->metadata().bendAnalysis.bends.size());
        require(count > 1, "The route fixture must have several bends");
        const auto &bends = controller.session().document()->metadata().bendAnalysis.bends;
        const auto shorter = static_cast<std::size_t>(
            std::min_element(bends.begin(), bends.end(),
                             [](const auto &a, const auto &b) { return a.lengthMm < b.lengthMm; }) -
            bends.begin());
        const auto draftIndex =
            withTools && !sample && !shortTools && !partialSupport && !interruptedSupport
                ? shorter
                : std::size_t{1};
        auto *draft =
            window.findChild<QPushButton *>(QStringLiteral("routeStep%1").arg(draftIndex + 1));
        require(draft && draft->toolTip().contains(QStringLiteral("Черновик")),
                "Unprepared route looks like a ready animation");
        draft->click();
        wait([&] { return !controller.hasWork(); });
        require(controller.routeDraft() && !controller.bendRoute() &&
                    window.findChild<QListView *>("bendList")->currentIndex().row() ==
                        static_cast<int>(draftIndex),
                "A draft step lost the selected bend or was promoted to a checked route");
        if (withTools) {
            if (shortTools) {
                window.findChild<QComboBox *>("punchPreset")->setCurrentIndex(1);
                window.findChild<QComboBox *>("diePreset")->setCurrentIndex(1);
            } else {
                window.findChild<QAction *>("recommendToolsQuick")->trigger();
                if (sample)
                    std::cout
                        << window.findChild<QLabel *>("toolAssemblySummary")->text().toStdString()
                        << '\n'
                        << window.findChild<QLabel *>("toolRecommendation")->text().toStdString()
                        << '\n';
                if (!sample && !partialSupport && !interruptedSupport) {
                    require(bends[draftIndex].lengthMm < std::max_element(
                                                             bends.begin(), bends.end(),
                                                             [](const auto &a, const auto &b) {
                                                                 return a.lengthMm < b.lengthMm;
                                                             })
                                                             ->lengthMm,
                            "The tool sizing fixture must select the shorter bend");
                    require(
                        window.findChild<QLabel *>("toolAssemblySummary")->text().contains("80 мм"),
                        "The common tool request ignored the longer bend");
                }
            }
            if (sample && app.arguments().contains("--selection-only")) {
                controller.shutdown();
                return 0;
            }
            if (!sample && libraryArgument < 0) {
                // Set scope after import/tool selection: a fresh document resets this control.
                // This own DXF fixture tests tool cycles, not mounting in a press holder.
                // Full machine coverage remains in app.machine / cad.machine / cad.floor.
                auto *machine = window.findChild<QCheckBox *>("demoMachine");
                require(machine, "No machine scope control");
                machine->setChecked(false);
                wait([&] { return !controller.hasWork(); });
            }
            // Reproduce the normal user path, including a previously changed route mode.
            mode->setCurrentIndex(0);
            wait([&] { return !controller.hasWork(); });
            auto *check = window.findChild<QPushButton *>("checkBend");
            require(check->isEnabled() && check->text().contains(QStringLiteral("мой порядок")),
                    "The main check does not preserve the manually edited order");
            check->click();
        } else {
            mode->setCurrentIndex(0);
            wait([&] { return !controller.hasWork(); });
            require(prepare->isEnabled(), "Cannot prepare geometry route");
            prepare->click();
        }
        wait([&] { return !controller.hasWork(); });
        if (shortTools) {
            const auto error = controller.bendRouteError();
            const auto status = window.findChild<QLabel *>("bendRouteStatus")->text();
            require(error && error->toolLengths && error->evaluatedOperations == 0 &&
                        !controller.bendRoute() && !controller.bendPreview() &&
                        status.contains("80 мм") && status.contains("40 мм") &&
                        !status.contains(QStringLiteral("порядок не найден")) &&
                        window.findChild<QLabel *>("bendCheckSummary")
                            ->text()
                            .contains(QStringLiteral("80 мм")) &&
                        window.findChild<QPushButton *>("resolveCheckProblem")->isVisible(),
                    "The short-tool diagnostic lacks lengths or pretends a geometry search failed");
            QApplication::sendPostedEvents(nullptr, QEvent::LayoutRequest);
            QApplication::processEvents();
            require(window.findChild<QWidget *>("bendRoutePanel")->height() < 160,
                    "A stale wrapped-label minimum consumed the viewport height");
            if (const auto output = qEnvironmentVariable("BENDING_ROUTE_SNAPSHOT");
                !output.isEmpty())
                require(window.grab().save(output), "Diagnostic layout snapshot failed");
            controller.shutdown();
            return 0;
        }
        if (interruptedSupport || narrowSupport) {
            const auto error = controller.bendRouteError();
            require(error &&
                        error->operationError ==
                            application::BendPreviewErrorCode::SupportNotProven &&
                        !controller.bendRoute() && !controller.bendPreview(),
                    "An interrupted or off-center support strip was allowed as a central "
                    "end-support preview");
            controller.shutdown();
            return 0;
        }
        if (const auto error = controller.bendRouteError()) {
            if (sample) {
                const auto output = qEnvironmentVariable("BENDING_ROUTE_SNAPSHOT");
                if (!output.isEmpty())
                    require(window.grab().save(output), "Error snapshot failed");
            }
            throw std::runtime_error(error->detail);
        }
        const auto route = controller.bendRoute();
        require(route && route->steps.size() == static_cast<std::size_t>(count) &&
                    !controller.bendPreview(),
                "The main check prepared only one bend instead of the complete route");
        require(mode->currentIndex() == (withTools ? 1 : 0), "Route mode differs from its result");
        require(route->withTools == withTools &&
                    route->steps[0].preview->usesDrawingPunch() == withTools &&
                    route->steps[0].preview->usesDrawingDie() == withTools,
                "UI route lost its actual tool profile mode");
        if (partialSupport) {
            require(route->partialEndSupport &&
                        window.findChild<QLabel *>("bendCheckSummary")
                            ->text()
                            .contains(QStringLiteral("Торцевые подрезы: возможна деформация")) &&
                        !window.findChild<QLabel *>("bendCheckSummary")
                             ->text()
                             .contains(QStringLiteral("проверка пройдена")),
                    "The partial support preview was presented as a fully checked setup");
            application::BendRouteRequest strict;
            strict.withTools = true;
            for (auto index : controller.session().orderedBends()) {
                const auto *entry = controller.session().bend(index);
                strict.operations.push_back({entry->id, index,
                                             *controller.session().bendTarget(index), entry->tools,
                                             entry->catalogTools});
            }
            const auto result =
                previewBuilder->buildRoute(controller.session().document(), strict, {});
            require(std::holds_alternative<application::BendRouteError>(result) &&
                        std::get<application::BendRouteError>(result).operationError ==
                            application::BendPreviewErrorCode::SupportNotProven,
                    "The strict route API silently accepted a partial end support");
        }
        if (withTools && !sample)
            for (int i = 0; i < count; ++i) {
                const auto *entry = controller.session().bend(static_cast<std::size_t>(i));
                require(entry->tools && entry->tools->lengthMm == 80 &&
                            entry->catalogTools->punchAssembly->pieces.size() == 2 &&
                            entry->catalogTools->dieAssembly->pieces.size() == 2,
                        "A bend retained an assembly sized only for the shorter line");
            }
        auto *viewerWidget = window.findChild<viewer::ViewerWidget *>("viewer");
        auto *strip = window.findChild<QWidget *>("routeStepStrip");
        require(viewerWidget && strip && viewerWidget->isAncestorOf(strip),
                "The route strip is outside the viewport");
        for (int i = 0; i <= count; ++i) {
            auto expectedCaption = QString::number(i);
            if (i > 0) {
                const auto zone = route->steps[static_cast<std::size_t>(i - 1)].bendIndex;
                const auto label = zone < 26 ? QString(QLatin1Char(static_cast<char>('A' + zone)))
                                             : QStringLiteral("B%1").arg(zone + 1);
                expectedCaption += QStringLiteral(" · ") + label;
            }
            require(window.findChild<QPushButton *>(QStringLiteral("routeStep%1").arg(i))->text() ==
                        expectedCaption,
                    "Route captions lost their number or original bend identity");
        }
        require(window.findChild<QPushButton *>("routeStep0")
                    ->toolTip()
                    .contains(QStringLiteral("заготовка")),
                "Blank stage is ambiguous");
        auto *frame = window.findChild<QSlider *>("bendFrame");
        if (viewerWidget->isReady()) {
            auto *step = window.findChild<QPushButton *>("routeStep1");
            window.findChild<QPushButton *>("routeStep0")->click();
            viewerWidget->setOrientation(viewer::ViewerWidget::Orientation::Isometric);
            const auto baseline = viewerWidget->captureImage();
            QEnterEvent enter(QPointF(5, 5), QPointF(5, 5), step->mapToGlobal(QPoint(5, 5)));
            QApplication::sendEvent(step, &enter);
            const auto highlighted = viewerWidget->captureImage();
            require(!baseline.isNull() && highlighted.size() == baseline.size(),
                    "Missing checked route render");
            int fuchsia = 0;
            for (int y = 0; y < highlighted.height(); ++y)
                for (int x = 0; x < highlighted.width(); ++x) {
                    const auto pixel = highlighted.pixel(x, y);
                    fuchsia += pixel != baseline.pixel(x, y) && qRed(pixel) > 200 &&
                               qBlue(pixel) > 185 && qGreen(pixel) < 175;
                }
            require(fuchsia > 10 && window.findChild<QPushButton *>("routeStep0")->isChecked() &&
                        frame->value() == 0 && controller.bendRoute() == route &&
                        !controller.hasWork(),
                    "Hover did not highlight the first checked bend on the blank in fuchsia");
            QEvent leave(QEvent::Leave);
            QApplication::sendEvent(step, &leave);
            require(viewerWidget->captureImage() == baseline,
                    "Leaving the checked step did not clear the hover highlight");
            if (const auto output = qEnvironmentVariable("BENDING_ROUTE_SNAPSHOT");
                !output.isEmpty()) {
                window
                    .findChild<QPushButton *>(QStringLiteral("routeStep%1").arg(std::min(2, count)))
                    ->click();
                frame->setValue(10);
                viewerWidget->fitAll();
                QApplication::processEvents();
                require(viewerWidget->captureImage(true).save(output + "-labels.png"),
                        "Checked bend labels snapshot failed");
            }
        }
        std::vector<QImage> images;
        for (int index = 0; index <= count; ++index) {
            window.findChild<QPushButton *>(QStringLiteral("routeStep%1").arg(index))->click();
            require(controller.bendRoute() == route && !controller.hasWork() && frame->value() == 0,
                    "Stage navigation recalculated or skipped the initial frame");
            if (index == 0)
                require(!frame->isEnabled(), "The blank stage exposes a bending slider");
            else if (QApplication::platformName() != "offscreen")
                require(frame->isEnabled(), "Native operation playback is unavailable");
            if (index > 0) {
                frame->setValue(10);
                if (viewerWidget->isReady()) {
                    const auto image = viewerWidget->captureImage();
                    for (const auto &previous : images)
                        require(image != previous, "Different steps display the same 3D state");
                    images.push_back(image);
                }
            }
        }
        for (int index : {0, count, 1, count}) {
            window.findChild<QPushButton *>(QStringLiteral("routeStep%1").arg(index))->click();
            require(controller.bendRoute() == route && !controller.hasWork() && frame->value() == 0,
                    "Arbitrary navigation recalculated or failed to open the step at its setup");
        }
        if (viewerWidget->isReady()) {
            auto *play = window.findChild<QPushButton *>("playBend");
            auto *timer = window.findChild<QTimer *>("bendPlaybackTimer");
            window.findChild<QPushButton *>("routeStep0")->click();
            require(play && play->isEnabled() && timer && frame->value() == 0,
                    "Cannot start playback from the blank");
            int frameChanges = 0;
            const auto connection = QObject::connect(frame, &QSlider::valueChanged, frame,
                                                     [&](int) { ++frameChanges; });
            play->click();
            QObject::disconnect(connection);
            require(window.findChild<QPushButton *>("routeStep1")->isChecked() &&
                        frame->maximum() > 0 && frame->value() == 0 && timer->isActive() &&
                        frameChanges == 0 && controller.bendRoute() == route &&
                        !controller.hasWork(),
                    "Play from the blank presented the end of the first bend before its start");
            play->click();
        }
        if (withTools && !sample && viewerWidget->isReady()) {
            auto *play = window.findChild<QPushButton *>("playBend");
            auto *label = window.findChild<QLabel *>("sheetRepositionLabel");
            const auto revision = controller.session().editRevision();
            window.findChild<QPushButton *>("routeStep1")->click();
            frame->setValue(frame->maximum() - 1);
            require(play && label && play->isEnabled(), "Cannot start inter-bend playback");
            play->click();
            QElapsedTimer transition;
            transition.start();
            wait([&] { return viewerWidget->isRepositioning() || transition.elapsed() > 4000; });
            require(viewerWidget->isRepositioning() && label->isVisible() && frame->value() == 0 &&
                        controller.bendRoute() == route && !controller.hasWork(),
                    "The next bend advanced before the visual reposition or launched CAD");
            auto *next = window.findChild<QPushButton *>("routeStep2");
            QEnterEvent enter(QPointF(5, 5), QPointF(5, 5), next->mapToGlobal(QPoint(5, 5)));
            QApplication::sendEvent(next, &enter);
            require(viewerWidget->isRepositioning() && frame->value() == 0,
                    "Hover interrupted the inter-bend reposition");
            QEvent leave(QEvent::Leave);
            QApplication::sendEvent(next, &leave);
            if (const auto output = qEnvironmentVariable("BENDING_REPOSITION_SNAPSHOT");
                !output.isEmpty()) {
                auto shot = window.grab().toImage();
                QPainter painter(&shot);
                painter.drawImage(viewerWidget->mapTo(&window, QPoint()),
                                  viewerWidget->captureImage(true));
                painter.end();
                require(shot.save(output), "Reposition snapshot failed");
            }
            transition.restart();
            wait([&] { return frame->value() > 0 || transition.elapsed() > 3000; });
            require(!viewerWidget->isRepositioning() && !label->isVisible() && frame->value() > 0 &&
                        controller.session().editRevision() == revision,
                    "Playback did not resume at the checked installation");
            play->click();
            window.findChild<QPushButton *>("routeStep1")->click();
            frame->setValue(frame->maximum() - 1);
            play->click();
            transition.restart();
            wait([&] { return viewerWidget->isRepositioning() || transition.elapsed() > 4000; });
            require(viewerWidget->isRepositioning(), "The reposition could not be replayed");
            play->click();
            require(!viewerWidget->isRepositioning() && !label->isVisible() && frame->value() == 0,
                    "Pause left a temporary placement on the screen");
        }
        if (sample) {
            if (route->partialEndSupport)
                for (std::size_t i = 0; i < route->steps.size(); ++i)
                    if (route->steps[i].preview->hasPartialEndSupport()) {
                        const auto *support =
                            &route->steps[i].preview->endSupportIntervals().front().material;
                        std::cout << "B" << route->steps[i].bendIndex + 1 << " support material "
                                  << support->supportedFromMm << ".." << support->supportedToMm
                                  << " / " << support->bendLengthMm << " mm\n";
                        window.findChild<QPushButton *>(QStringLiteral("routeStep%1").arg(i + 1))
                            ->click();
                        frame->setValue(frame->maximum() / 2);
                        break;
                    }
            QApplication::sendPostedEvents(nullptr, QEvent::LayoutRequest);
            QApplication::processEvents();
            const auto *status = window.findChild<QLabel *>("bendCheckSummary");
            require(status->isVisible() && !status->text().isEmpty() &&
                        status->height() >= status->heightForWidth(status->width()),
                    "The real-model warning was captured before its layout settled");
            const auto output = qEnvironmentVariable("BENDING_ROUTE_SNAPSHOT");
            if (!output.isEmpty()) {
                auto shot = window.grab().toImage();
                if (viewerWidget->isReady()) {
                    QPainter painter(&shot);
                    painter.drawImage(viewerWidget->mapTo(&window, QPoint()),
                                      viewerWidget->captureImage(true));
                }
                require(shot.save(output), "Sample snapshot failed");
            }
            controller.shutdown();
            std::cout << count << " route steps navigated successfully\n";
            return 0;
        }
        window.findChild<QPushButton *>(QStringLiteral("routeStep%1").arg(count))->click();
        window.findChild<QPushButton *>("routeMoveEarlier")->click();
        require(!controller.bendRoute() && controller.session().modified(),
                "Reorder not invalidated");
        wait([&] { return !controller.hasWork(); });
        auto expected = controller.session().orderedBends();
        require(expected == std::vector<std::size_t>({1, 0}), "Order not moved");
        window.findChild<QPushButton *>("checkBendRoute")->click();
        wait([&] { return !controller.hasWork(); });
        if (const auto error = controller.bendRouteError())
            throw std::runtime_error(error->detail);
        require(controller.bendRoute() && controller.bendRoute()->steps[0].bendIndex == 1,
                "Manual order ignored");
        window.findChild<QPushButton *>("routeStep2")->click();
        frame->setValue(frame->maximum() / 2);
        window.resize(1120, 760);
        QApplication::sendPostedEvents(nullptr, QEvent::LayoutRequest);
        QApplication::processEvents();
        require(strip->parentWidget()->rect().contains(strip->geometry()) && !controller.hasWork(),
                "Viewport strip clipped on resize");
        const auto *routeStatus = window.findChild<QLabel *>("bendCheckSummary");
        require(routeStatus->isVisible() && !routeStatus->text().isEmpty() &&
                    routeStatus->height() >= routeStatus->heightForWidth(routeStatus->width()),
                "The route warning is clipped instead of wrapping at the current width");
        window.resize(1280, 850);
        QApplication::sendPostedEvents(nullptr, QEvent::LayoutRequest);
        QApplication::processEvents();
        if (const auto output = qEnvironmentVariable("BENDING_ROUTE_SNAPSHOT"); !output.isEmpty()) {
            QApplication::sendPostedEvents(nullptr, QEvent::LayoutRequest);
            QApplication::processEvents();
            auto shot = window.grab().toImage();
            if (auto *viewer = window.findChild<viewer::ViewerWidget *>("viewer");
                viewer && viewer->isReady()) {
                QPainter painter(&shot);
                painter.drawImage(viewer->mapTo(&window, QPoint()), viewer->captureImage(true));
                painter.end();
            }
            require(shot.save(output), "Snapshot failed");
        }
        const auto saved = folder.path() + "/route.bend";
        controller.saveProject(native(saved), files);
        wait([&] { return !controller.hasWork(); });
        require(controller.saveError().isEmpty(), "Save failed");
        window.openStep(saved);
        wait([&] { return !controller.hasWork(); });
        require(controller.session().orderedBends() == expected && !controller.bendRoute(),
                "Saved preference lost or cached validation restored");
        if (!withTools) {
            mode->setCurrentIndex(0); // Geometry-only inspection is an explicit command.
            wait([&] { return !controller.hasWork(); });
        }
        prepare->click();
        require(controller.hasWork(), "No queued route");
        controller.closeDocument();
        wait([&] { return !controller.hasWork(); });
        require(!controller.bendRoute() && !controller.session().document(),
                "Stale route was applied after close");
        if (partialSupport) {
            // The support fixture clips a flange. Use a separate cut through
            // the cylindrical end to check both entry points on a trimmed bend.
            const auto trimmedPath = folder.path() + "/trimmed-channel.step";
            STEPControl_Writer writer;
            require(writer.Transfer(fixtures::cornerTrimmedChannel(), STEPControl_AsIs) ==
                            IFSelect_RetDone &&
                        writer.Write(trimmedPath.toUtf8().constData()) == IFSelect_RetDone,
                    "Trimmed channel fixture write");
            window.openStep(trimmedPath);
            wait([&] { return !controller.hasWork(); });
            const auto &document = controller.session().document();
            require(bool(document), "Trimmed channel did not open");
            const auto &zones = document->metadata().bendAnalysis.bends;
            const auto trimmed = std::find_if(zones.begin(), zones.end(),
                                              [](const auto &bend) { return bend.trimmedEnds; });
            auto *list = window.findChild<QListView *>("bendList");
            auto *motion = window.findChild<QPushButton *>("prepareBendPreview");
            auto *check = window.findChild<QPushButton *>("checkBend");
            require(trimmed != zones.end() && zones.size() > 1 && list &&
                        list->model()->rowCount() == static_cast<int>(zones.size()) && motion &&
                        check,
                    "The channel did not expose a trimmed bend and the check controls");
            stage->click();
            wait([&] { return !controller.hasWork(); });
            window.findChild<QAction *>("recommendToolsQuick")->trigger();
            list->setCurrentIndex(
                list->model()->index(static_cast<int>(trimmed - zones.begin()), 0));
            wait([&] { return !controller.hasWork(); });
            require(check->isEnabled() && !motion->isEnabled(),
                    "Selecting a trimmed bend blocked the full route or allowed single motion");
            for (const auto *name : {"partReadiness", "toolSetupStatus", "bendCheckSummary"}) {
                const auto *label = window.findChild<QLabel *>(QString::fromLatin1(name));
                require(label && !label->text().contains(
                                     QStringLiteral("Сейчас проверяется одна полная")),
                        "Legacy single-bend restriction is shown for an available full route");
            }
            check->click();
            require(controller.isPreparingRoute(),
                    "The trimmed bend did not dispatch to the route");
            controller.closeDocument();
            wait([&] { return !controller.hasWork(); });
        }
        controller.shutdown();
        std::cout << "3D route navigation, reorder, playback frames, save/reopen and stale replies "
                     "passed\n";
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
