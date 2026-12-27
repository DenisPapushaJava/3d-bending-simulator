#include "bending/ui/ImportController.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QSemaphore>
#include <QThread>
#include <QTimer>

#include <array>
#include <atomic>
#include <condition_variable>
#include <functional>
#include <iostream>
#include <mutex>
#include <stdexcept>

namespace {
using namespace bending::application;
using bending::ui::ImportController;
void require(bool value, const char *message) {
    if (!value) {
        throw std::runtime_error(message);
    }
}
void waitUntil(const std::function<bool()> &condition) {
    QElapsedTimer elapsed;
    elapsed.start();
    while (!condition() && elapsed.elapsed() < 5000) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 10);
        QThread::msleep(1);
    }
    require(condition(), "Controller wait timed out");
}
class TestDocument final : public Document {
  public:
    explicit TestDocument(std::filesystem::path source, std::optional<double> radius = {},
                          std::shared_ptr<const AppliedBendRadius> appliedRadius = {})
        : step_(radius ? std::to_string(*radius) : std::string{}) {
        data_.sourcePath = std::move(source);
        data_.bendAnalysis.status = BendRecognitionStatus::Completed;
        data_.bendAnalysis.bends = {
            {{0, 0, 0}, {0, 0, 80}, 1.5, 4, 2, 80, 1, 2, {3, 4, 5, 6}, false, 80}};
        if (data_.sourcePath == "corner.step") {
            data_.bendAnalysis.bends.push_back(
                {{1, 0, 0}, {50, 0, 0}, 1.5, 4, 2, 49, 7, 8, {9, 10, 5, 6}, false, 49});
        }
        if (radius) {
            data_.bendRadiusVariant = true;
            data_.bendAnalysis.bends.front().innerRadiusMm = *radius;
        }
        data_.appliedBendRadius = std::move(appliedRadius);
    }
    const DocumentMetadata &metadata() const noexcept override {
        return data_;
    }
    const std::vector<FaceInfo> &faces() const noexcept override {
        return faces_;
    }
    std::string_view sourceStep() const noexcept override {
        return step_;
    }

  private:
    DocumentMetadata data_{};
    std::vector<FaceInfo> faces_;
    std::string step_;
};
class GatedImporter final : public DocumentImporter {
  public:
    ImportResult load(const std::filesystem::path &path, std::stop_token stop,
                      const ImportProgress &progress) const override {
        require(QThread::currentThread() != QCoreApplication::instance()->thread(),
                "Importer ran on GUI thread");
        progress(ImportPhase::Reading);
        if (path == "slow.step" || path == "cooperative.step") {
            std::unique_lock lock(mutex);
            entered = true;
            std::stop_callback wake(stop, [this] { condition.notify_all(); });
            condition.wait(lock, [&] {
                return released || (path == "cooperative.step" && stop.stop_requested());
            });
            if (path == "cooperative.step" && stop.stop_requested()) {
                return ImportError{ImportErrorCode::Cancelled, "stop", {}};
            }
            // Deliberately ignore stop to emulate an uninterruptible SDK call and a late success.
        }
        if (path == "middle.step") {
            middleCalls++;
        }
        if (path == "broken.step") {
            return ImportError{ImportErrorCode::InvalidStep, "broken", {}};
        }
        progress(ImportPhase::Preparing);
        if (path == "invalid-project.bend") {
            return OpenedProject{std::make_shared<TestDocument>(path),
                                 {},
                                 path,
                                 {{"invalid", {}, BendReview::Confirmed, {}}}};
        }
        return DocumentPtr(std::make_shared<TestDocument>(path));
    }
    void reset() {
        std::lock_guard lock(mutex);
        released = false;
        entered = false;
    }
    void release() {
        std::lock_guard lock(mutex);
        released = true;
        condition.notify_all();
    }
    mutable std::mutex mutex;
    mutable std::condition_variable condition;
    mutable bool released = false;
    mutable std::atomic<bool> entered{false};
    mutable std::atomic<int> middleCalls{0};
};
// Releases a deliberately blocked test adapter before controller destruction even on assertion
// failure.
struct ReleaseGate {
    std::shared_ptr<GatedImporter> importer;
    ~ReleaseGate() {
        importer->release();
    }
};
void testController() {
    auto importer = std::make_shared<GatedImporter>();
    std::vector<std::filesystem::path> presented;
    ImportController controller(importer, [&](DocumentPtr document, std::uint64_t) {
        require(QThread::currentThread() == QCoreApplication::instance()->thread(),
                "Presenter ran outside GUI thread");
        if (document && document->metadata().sourcePath == "cannot-display.step") {
            return QStringLiteral("display failure");
        }
        if (document) {
            presented.push_back(document->metadata().sourcePath);
        }
        return QString{};
    });
    ReleaseGate release{importer};
    QObject::connect(&controller, &ImportController::stateChanged, [&] {
        require(QThread::currentThread() == QCoreApplication::instance()->thread(),
                "State emitted outside GUI thread");
    });
    const auto finished = [&] {
        return !controller.session().activeRequest() && !controller.hasWork();
    };
    controller.open("seed.step");
    waitUntil(finished);
    const auto seed = controller.session().document();
    controller.open("slow.step");
    waitUntil([&] { return importer->entered.load(); });
    int beats = 0;
    QTimer heartbeat;
    QObject::connect(&heartbeat, &QTimer::timeout, [&] { ++beats; });
    heartbeat.start(5);
    waitUntil([&] { return beats >= 5; });
    require(controller.session().document() == seed, "Pending work changed current document");
    controller.open("middle.step");
    controller.open("latest.step");
    importer->release();
    waitUntil(finished);
    require(controller.session().document()->metadata().sourcePath == "latest.step",
            "Latest request was not applied");
    require(controller.session().revision() == 2 && importer->middleCalls == 0,
            "Pending requests were not coalesced");
    require(presented == std::vector<std::filesystem::path>{"seed.step", "latest.step"},
            "Stale geometry reached presenter");
    const auto latest = controller.session().document();
    controller.open("broken.step");
    waitUntil(finished);
    require(controller.session().error() && controller.session().document() == latest,
            "Import error replaced current document");
    controller.open("cannot-display.step");
    waitUntil(finished);
    require(controller.session().error()->code == ImportErrorCode::PresentationFailed &&
                controller.session().revision() == 2,
            "Presentation failure was committed");
    const auto beforeInvalid = presented.size();
    controller.open("invalid-project.bend");
    waitUntil(finished);
    require(controller.session().error()->code == ImportErrorCode::InvalidProject &&
                controller.session().document() == latest && presented.size() == beforeInvalid,
            "Invalid saved preparations reached presenter or replaced scene");
    importer->reset();
    controller.open("slow.step");
    waitUntil([&] { return importer->entered.load(); });
    controller.cancel();
    importer->release();
    waitUntil(finished);
    require(controller.session().document() == latest && controller.session().revision() == 2,
            "Late cancelled success was committed");
    importer->reset();
    controller.open("slow.step");
    waitUntil([&] { return importer->entered.load(); });
    controller.closeDocument();
    importer->release();
    waitUntil(finished);
    require(!controller.session().document() && controller.session().revision() == 3,
            "Late reply reopened closed document");
}
void testShutdown() {
    auto importer = std::make_shared<GatedImporter>();
    auto controller = std::make_unique<ImportController>(
        importer, [](DocumentPtr, std::uint64_t) { return QString{}; });
    controller->open("cooperative.step");
    waitUntil([&] { return importer->entered.load(); });
    QElapsedTimer elapsed;
    elapsed.start();
    controller.reset();
    require(elapsed.elapsed() < 2000, "Cooperative shutdown hung");
    QCoreApplication::processEvents();
}
class GatedWriter final : public ProjectWriter {
  public:
    std::optional<std::string>
    save(const std::filesystem::path &path, const Document &, std::optional<double>,
         const std::vector<BendPreparation> &bends, std::stop_token stop,
         bending::core::UnfoldSettings, const std::optional<ProjectDrawingSettings> &drawing,
         const ProjectDxf &, double, const std::optional<bending::core::PreferredDieGroove> &,
         const std::optional<bending::core::SheetProfileRadiusPolicy> &) const override {
        require(QThread::currentThread() != QCoreApplication::instance()->thread(),
                "Save ran in GUI thread");
        if (path == "failed.bend") {
            return "disk error";
        }
        captured = bends;
        capturedDrawing = drawing;
        entered = true;
        while (!released && !stop.stop_requested()) {
            QThread::msleep(1);
        }
        return {}; // Emulate a completed atomic rename racing with cancellation.
    }
    mutable std::atomic<bool> entered{false};
    std::atomic<bool> released{false};
    mutable std::vector<BendPreparation> captured;
    mutable std::optional<ProjectDrawingSettings> capturedDrawing;
};
void testSaveRace() {
    const auto importer = std::make_shared<GatedImporter>();
    const auto writer = std::make_shared<GatedWriter>();
    ImportController controller(importer, [](DocumentPtr, std::uint64_t) { return QString{}; });
    const auto finished = [&] {
        return !controller.hasWork() && !controller.session().activeRequest();
    };
    controller.open("seed.step");
    waitUntil(finished);
    require(controller.setManualThickness(2.0) == ThicknessValidation::Unverified,
            "Manual edit failed");
    require(controller.setBendReview(0, BendReview::Confirmed) &&
                controller.setBendTarget(0, bending::core::BendTarget{2, 5}),
            "Bend preparation failed");
    controller.saveProject("failed.bend", writer);
    waitUntil(finished);
    require(!controller.saveError().isEmpty() && controller.session().modified(),
            "Failed write cleared unsaved edits");
    const auto documentRevision = controller.session().revision();
    const auto editRevision = controller.session().editRevision();
    ProjectDrawingSettings drawing;
    drawing.quantity = 10;
    require(controller.setDrawingSettings(documentRevision, drawing), "Drawing edit rejected");
    controller.saveProject("drawing.bend", writer);
    waitUntil([&] { return writer->entered.load(); });
    require(writer->capturedDrawing == drawing, "Save did not capture applied drawing settings");
    drawing.quantity = 11;
    require(controller.setDrawingSettings(documentRevision, drawing) &&
                controller.session().editRevision() == editRevision,
            "Drawing edits during save must keep the CAD revision");
    writer->released = true;
    waitUntil(finished);
    require(controller.session().modified() && controller.session().drawingSettings() == drawing,
            "A completed save cleared later drawing edits");
    writer->entered = false;
    writer->released = false;
    controller.saveProject("old.bend", writer);
    waitUntil([&] { return writer->entered.load(); });
    require(writer->captured.size() == 1 && writer->captured[0].review == BendReview::Confirmed &&
                writer->captured[0].target == bending::core::BendTarget{2, 5} &&
                !controller.setBendReview(0, BendReview::Excluded),
            "Writer did not receive immutable preparation snapshot or allowed edits during save");
    int beats = 0;
    QTimer heartbeat;
    QObject::connect(&heartbeat, &QTimer::timeout, [&] { ++beats; });
    heartbeat.start(1);
    waitUntil([&] { return beats >= 5; });
    controller.open("new.step");
    waitUntil(finished);
    require(controller.session().document()->metadata().sourcePath == "new.step" &&
                controller.session().projectPath().empty() &&
                !controller.session().manualThicknessMm() &&
                !controller.session().drawingSettings() &&
                controller.session().bend(0)->review == BendReview::Automatic &&
                !controller.session().bend(0)->target,
            "Late save rebound a new document to an old project");
    writer->entered = false;
    controller.saveProject("closing.bend", writer);
    waitUntil([&] { return writer->entered.load(); });
    controller.closeDocument();
    waitUntil(finished);
    require(!controller.session().document() && controller.session().projectPath().empty(),
            "Late save resurrected a closed project");
}
class TestRadiusFlat final : public FlatPattern {
  public:
    TestRadiusFlat(const FlatPatternRequest &request, double width, bool withCut = true) {
        data_.settings = request.settings;
        data_.thicknessMm = request.manualThicknessMm.value_or(2.);
        data_.bounds = {{0, 0, 0}, {width, 80, data_.thicknessMm}};
        if (withCut) {
            auto cut = std::make_shared<FlatCutProfile>();
            cut->loops.push_back({{{{0, 0, 0}}, {{width, 0, 0}}, {{width, 80, 0}}, {{0, 80, 0}}}});
            data_.cutProfile = std::move(cut);
        }
    }
    const FlatPatternInfo &info() const noexcept override {
        return data_;
    }

  private:
    FlatPatternInfo data_;
};
class TestRadiusFlatBuilder final : public FlatPatternBuilder {
  public:
    FlatPatternResult build(DocumentPtr, FlatPatternRequest request,
                            std::stop_token) const override {
        return FlatPatternPtr(std::make_shared<TestRadiusFlat>(request, 104.));
    }
};
class GatedRadiusBuilder final : public BendRadiusBuilder {
  public:
    BendRadiusResult build(DocumentPtr source, const std::vector<std::optional<double>> &radiusMm,
                           FlatPatternRequest request, std::stop_token stop,
                           FlatPatternPtr sourceFlat, bool allowCornerRelief) const override {
        preparedSource.store(sourceFlat);
        require(QThread::currentThread() != QCoreApplication::instance()->thread(),
                "Radius rebuild ran on GUI thread");
        const auto radius = *radiusMm.front();
        if (radius == 6.) {
            entered.release();
            if (!finish.tryAcquire(1, 5000))
                return ImportError{
                    ImportErrorCode::KernelFailure, "Test radius gate timed out", {}};
            gateCancelled = stop.stop_requested();
        }
        ++calls;
        if (source->metadata().sourcePath == "axial-relief.step")
            return ImportError{ImportErrorCode::BendRadiusAxialReliefAvailable,
                               "The new radius needs an axial relief",
                               {},
                               0};
        if (!sourceFlat)
            sourceFlat = std::make_shared<TestRadiusFlat>(request, 104.);
        return BendRadiusVariant{
            std::make_shared<TestDocument>(
                source->metadata().sourcePath, radius,
                std::make_shared<const AppliedBendRadius>(AppliedBendRadius{source, radiusMm})),
            std::make_shared<TestRadiusFlat>(request, 108. - radius, radius != 9.),
            std::move(sourceFlat),
            allowCornerRelief && source->metadata().sourcePath == "corner.step"
                ? std::optional{BendRadiusCornerChange{0, 1, .95}}
                : std::nullopt};
    }

    BendRadiusResult buildWithAxialRelief(DocumentPtr source,
                                          const std::vector<std::optional<double>> &radiusMm,
                                          FlatPatternRequest request,
                                          const BendRadiusAxialRelief &relief, std::stop_token,
                                          FlatPatternPtr sourceFlat) const override {
        require(QThread::currentThread() != QCoreApplication::instance()->thread(),
                "Axial relief ran on GUI thread");
        ++reliefCalls;
        auto approved = relief;
        if (approved.axialInsetsMm.empty())
            approved.axialInsetsMm = {{relief.clearanceMm + .1, 0.}};
        auto recipe = std::make_shared<const AppliedBendRadius>(AppliedBendRadius{
            source, radiusMm, BendRadiusCutoutMode::PreserveContour, std::move(approved)});
        return BendRadiusVariant{
            std::make_shared<TestDocument>(source->metadata().sourcePath, radiusMm.front(),
                                           std::move(recipe)),
            std::make_shared<TestRadiusFlat>(request, 104.), std::move(sourceFlat)};
    }
    mutable QSemaphore entered, finish;
    mutable std::atomic<int> calls{0};
    mutable std::atomic<int> reliefCalls{0};
    mutable std::atomic<bool> gateCancelled{false};
    mutable std::atomic<FlatPatternPtr> preparedSource;
};

bool requestRadius(ImportController &controller, std::shared_ptr<const BendRadiusBuilder> builder,
                   double radius) {
    return controller.setBendRadiusDraft(std::move(builder),
                                         std::array<std::optional<double>, 1>{radius}) &&
           controller.prepareBendRadiusVariant();
}

void testBendRadiusLifecycle() {
    auto importer = std::make_shared<GatedImporter>();
    auto writer = std::make_shared<GatedWriter>();
    auto builder = std::make_shared<GatedRadiusBuilder>();
    auto flatBuilder = std::make_shared<TestRadiusFlatBuilder>();
    bool rejectPresentation = false;
    DocumentPtr presented;
    ImportController controller(importer, [&](DocumentPtr document, std::uint64_t) {
        if (rejectPresentation && document->metadata().bendRadiusVariant)
            return QString("Presentation failed");
        presented = std::move(document);
        return QString{};
    });
    const auto idle = [&] { return !controller.hasWork(); };
    const auto prepared = [&]() {
        const auto &proposal = controller.bendRadiusProposal();
        return proposal ? std::get_if<BendRadiusVariant>(&*proposal) : nullptr;
    };
    controller.open("original.step");
    waitUntil(idle);
    const auto source = controller.session().document();
    const auto originalRevision = controller.session().revision();
    require(controller.setManualThickness(2.) == ThicknessValidation::Unverified &&
                controller.setUnfoldSettings({bending::core::SheetMaterial::MildSteel, .5}),
            "Cannot set source inputs for the radius variant");
    ProjectDrawingSettings drawing;
    drawing.name = "Example";
    drawing.quantity = 2;
    drawing.baseFace = 1;
    require(controller.setDrawingSettings(originalRevision, drawing),
            "Cannot set source drawing metadata");
    writer->released = true;
    controller.saveProject("radius.bend", writer);
    waitUntil(idle);
    require(controller.prepareFlatPattern(flatBuilder), "Cannot prepare the original flat");
    waitUntil(idle);
    const auto oldFlat = controller.flatPattern();
    require(requestRadius(controller, builder, 6.), "Cannot start radius proposal");
    bool entered = false;
    waitUntil([&] {
        if (!entered)
            entered = builder->entered.tryAcquire();
        return entered;
    });
    require(controller.isBendRadiusEditing() && controller.isPreparingBendRadiusVariant() &&
                controller.flatPattern() == oldFlat && controller.session().document() == source,
            "A pending radius proposal replaced the current model or flat");
    require(oldFlat && builder->preparedSource.load() == oldFlat,
            "The radius worker did not receive the exact prepared source flat");
    require(requestRadius(controller, builder, 7.) && requestRadius(controller, builder, 7.) &&
                requestRadius(controller, builder, 8.43),
            "Cannot request the latest radius while rebuilding");
    builder->finish.release();
    waitUntil(idle);
    require(prepared() &&
                prepared()->document->metadata().bendAnalysis.bends.front().innerRadiusMm == 8.43 &&
                builder->calls == 2,
            "An old radius proposal blocked the latest one");
    require(builder->preparedSource.load() == oldFlat,
            "The latest radius request lost the exact source flat");
    require(presented == source && controller.flatPattern() == oldFlat,
            "A radius proposal reached presentation before Apply");
    require(!controller.canPrepareDrawing(), "Drawing was enabled for a pending radius edit");
    require(controller.setUnfoldSettings({bending::core::SheetMaterial::MildSteel, .47}) &&
                !controller.bendRadiusProposal() && !controller.applyBendRadiusVariant(),
            "A radius proposal survived a change to the unfolding inputs");
    require(requestRadius(controller, builder, 9.), "Cannot prepare invalid variant");
    waitUntil(idle);
    require(controller.bendRadiusProposal() &&
                std::holds_alternative<ImportError>(*controller.bendRadiusProposal()) &&
                !controller.applyBendRadiusVariant() && controller.session().document() == source,
            "A variant without a cut profile was accepted");
    require(!builder->preparedSource.load(),
            "A radius worker received a source flat built for a different K");
    require(controller.prepareFlatPattern(flatBuilder), "Cannot rebuild the source flat for K");
    waitUntil(idle);
    const auto updatedSourceFlat = controller.flatPattern();
    require(updatedSourceFlat && updatedSourceFlat != oldFlat &&
                updatedSourceFlat->info().settings.manualK == .47,
            "The source flat did not update to the new K");
    require(requestRadius(controller, builder, 8.43), "Cannot rebuild candidate after a failure");
    waitUntil(idle);
    require(prepared() && prepared()->flat->info().settings.manualK == .47,
            "The rebuild did not receive current unfolding settings");
    rejectPresentation = true;
    require(!controller.applyBendRadiusVariant() && presented == source &&
                controller.session().document() == source,
            "A presentation failure replaced the published shape");
    rejectPresentation = false;
    require(requestRadius(controller, builder, 8.43),
            "Cannot rebuild candidate after presentation failure");
    waitUntil(idle);
    require(prepared(), "No validated radius candidate to apply");
    const auto newFlat = prepared()->flat;
    const auto newDocument = prepared()->document;
    require(controller.applyBendRadiusVariant() && !controller.isBendRadiusEditing() &&
                !controller.bendRadiusProposal() && presented == newDocument &&
                controller.session().document() == newDocument &&
                controller.session().revision() == originalRevision + 1 &&
                controller.session().projectPath() == "radius.bend" &&
                controller.session().manualThicknessMm() == 2. && controller.session().modified() &&
                controller.flatPattern() == newFlat && controller.dxfFlatPattern() == newFlat &&
                controller.canPrepareDrawing(),
            "Applying a valid radius did not publish the same revision to the scene and DXF");
    const auto &savedDrawing = controller.session().drawingSettings();
    require(savedDrawing && savedDrawing->name == drawing.name &&
                savedDrawing->quantity == drawing.quantity && !savedDrawing->baseFace,
            "Replacing the shape retained stale face references or lost drawing metadata");

    require(requestRadius(controller, builder, 6.),
            "Cannot start a proposal before document replacement");
    entered = false;
    waitUntil([&] {
        if (!entered)
            entered = builder->entered.tryAcquire();
        return entered;
    });
    require(builder->preparedSource.load() == updatedSourceFlat &&
                builder->preparedSource.load() != newFlat,
            "The next radius edit received the applied variant instead of the original flat");
    controller.open("replacement.step");
    controller.cancel();
    builder->finish.release();
    waitUntil(idle);
    require(!controller.bendRadiusProposal() && !controller.isBendRadiusEditing() &&
                controller.session().document() == newDocument,
            "The cancelled radius job intercepted cancellation of the new import");
}

void testBendRadiusReuse() {
    auto importer = std::make_shared<GatedImporter>();
    auto builder = std::make_shared<GatedRadiusBuilder>();
    ImportController controller(importer, [](DocumentPtr, std::uint64_t) { return QString{}; });
    const auto idle = [&] { return !controller.hasWork(); };
    const auto setK = [&](double k) {
        return controller.setUnfoldSettings({bending::core::SheetMaterial::MildSteel, k});
    };
    const auto open = [&](double k) {
        controller.open("original.step");
        waitUntil(idle);
        require(controller.setManualThickness(2.) == ThicknessValidation::Unverified && setK(k),
                "Cannot set inputs for radius cache test");
    };
    const auto prepared = [&] {
        const auto &proposal = controller.bendRadiusProposal();
        const auto *candidate = proposal ? std::get_if<BendRadiusVariant>(&*proposal) : nullptr;
        require(candidate, "No verified radius proposal");
        return *candidate;
    };
    const auto build = [&](double radius) {
        require(requestRadius(controller, builder, radius), "Cannot prepare radius");
        waitUntil(idle);
        return prepared();
    };

    open(.5);
    require(requestRadius(controller, builder, 6.), "Cannot start gated radius");
    bool entered = false;
    waitUntil([&] { return entered || (entered = builder->entered.tryAcquire()); });
    require(requestRadius(controller, builder, 6.), "Cannot join active radius");
    require(controller.setBendRadiusDraft(builder, std::array<std::optional<double>, 1>{8.43}),
            "Cannot edit the pending draft");
    builder->finish.release();
    waitUntil(idle);
    require(builder->calls == 1 && !builder->gateCancelled && !controller.bendRadiusProposal() &&
                !controller.applyBendRadiusVariant(),
            "The duplicate stopped a healthy job or an obsolete draft became applicable");
    require(requestRadius(controller, builder, 6.) && idle(),
            "A completed radius result was not reusable after changing the draft");
    const auto a = prepared();
    const auto b = build(8.43);
    require(builder->preparedSource.load() && builder->preparedSource.load() != a.flat &&
                builder->preparedSource.load()->info().bounds.maximum.x == 104.,
            "The original flat built by CAD was not reused for a different radius");
    require(requestRadius(controller, builder, 6.) && idle() && prepared().document == a.document &&
                prepared().flat == a.flat && builder->calls == 2,
            "Returning to the first radius rebuilt the confirmed geometry");
    build(8.2);
    require(build(8.43).document != b.document && builder->calls == 4,
            "The third confirmed radius did not evict the least recently used result");

    require(setK(.43), "Cannot change K for radius cache test");
    const auto withNewK = build(8.43);
    require(builder->calls == 5 && withNewK.flat->info().settings.manualK == .43 &&
                !builder->preparedSource.load(),
            "A radius variant was reused with a different K");
    open(.43);
    require(build(8.43).document != withNewK.document && builder->calls == 6,
            "A radius variant was reused for a reopened source with the same pathname");
    require(controller.setManualThickness(3.) == ThicknessValidation::Unverified &&
                build(8.43).flat->info().thicknessMm == 3. && builder->calls == 7,
            "A radius variant was reused with a different thickness");

    require(requestRadius(controller, builder, 6.), "Cannot restart gated radius");
    entered = false;
    waitUntil([&] { return entered || (entered = builder->entered.tryAcquire()); });
    require(requestRadius(controller, builder, 7.5), "Cannot queue radius");
    require(controller.setBendRadiusDraft(builder, std::array<std::optional<double>, 1>{7.8}),
            "Cannot replace unstarted draft");
    builder->finish.release();
    waitUntil(idle);
    require(builder->calls == 8 && builder->gateCancelled && !controller.bendRadiusProposal(),
            "An obsolete queued radius ran while waiting for the newest input");

    const auto ready = build(8.43);
    build(8.2);
    const auto callsBeforeGate = builder->calls.load();
    require(requestRadius(controller, builder, 6.), "Cannot start alternate radius");
    entered = false;
    waitUntil([&] { return entered || (entered = builder->entered.tryAcquire()); });
    require(controller.setBendRadiusDraft(builder, std::array<std::optional<double>, 1>{8.43}) &&
                controller.bendRadiusProposal() && prepared().document == ready.document,
            "The selected cache entry was not exposed before the busy worker finished");
    builder->finish.release();
    waitUntil(idle);
    require(requestRadius(controller, builder, 8.43) && idle() &&
                builder->calls == callsBeforeGate + 1 && builder->gateCancelled &&
                prepared().flat == ready.flat,
            "A late alternate radius evicted the selected ready result");
}

void testBendRadiusCornerReuse() {
    auto importer = std::make_shared<GatedImporter>();
    auto builder = std::make_shared<GatedRadiusBuilder>();
    ImportController controller(importer, [](DocumentPtr, std::uint64_t) { return QString{}; });
    const auto idle = [&] { return !controller.hasWork(); };
    controller.open("corner.step");
    waitUntil(idle);
    const auto source = controller.session().document();
    require(controller.setManualThickness(2.) == ThicknessValidation::Unverified &&
                controller.setUnfoldSettings({bending::core::SheetMaterial::MildSteel, .5}),
            "Cannot set inputs for the corner relief test");

    const auto requestCorner = [&](double radius) {
        require(controller.setBendRadiusDraft(
                    builder, std::array<std::optional<double>, 2>{radius, std::nullopt}) &&
                    controller.prepareBendRadiusVariant(),
                "Cannot request a radius with a corner relief");
        waitUntil(idle);
        const auto &proposal = controller.bendRadiusProposal();
        const auto *ready = proposal ? std::get_if<BendRadiusVariant>(&*proposal) : nullptr;
        require(ready && ready->cornerChange && controller.session().document() == source &&
                    !controller.canPrepareDrawing(),
                "An unpublished corner relief reached the model or drawing");
        return ready->document;
    };

    const auto stale = requestCorner(10.);
    controller.cancelBendRadiusDraft();
    require(!controller.applyBendRadiusVariant(), "A cancelled radius was published");
    const auto current = requestCorner(11.);
    require(current != stale && controller.session().document() == source,
            "The current request inherited an obsolete corner contour");
    controller.cancelBendRadiusDraft();
    require(requestCorner(11.) == current && builder->calls == 2,
            "The cached radius variant lost the verified corner relief");
    require(controller.applyBendRadiusVariant() && controller.session().document() == current &&
                !controller.isBendRadiusEditing(),
            "The verified radius with a corner relief did not use ordinary publication");
}

void testBendRadiusAxialRelief() {
    auto importer = std::make_shared<GatedImporter>();
    auto builder = std::make_shared<GatedRadiusBuilder>();
    DocumentPtr presented;
    ImportController controller(importer, [&](DocumentPtr document, std::uint64_t) {
        presented = std::move(document);
        return QString{};
    });
    controller.setBendRadiusBuilder(builder);
    const auto idle = [&] { return !controller.hasWork(); };
    const auto setK = [&](double k) {
        return controller.setUnfoldSettings({bending::core::SheetMaterial::MildSteel, k});
    };
    controller.open("axial-relief.step");
    waitUntil(idle);
    const auto source = controller.session().document();
    require(controller.setManualThickness(2.) == ThicknessValidation::Unverified && setK(.5),
            "Cannot initialize the axial relief fixture");
    constexpr double radius = 5.;
    const std::array<std::optional<double>, 1> targets{radius};
    const auto result = [&]() -> const BendRadiusResult & {
        const auto &proposal = controller.bendRadiusProposal();
        require(proposal.has_value(), "Axial relief proposal missing");
        return *proposal;
    };
    require(requestRadius(controller, builder, radius), "Cannot request ordinary radius");
    waitUntil(idle);
    const auto *error = std::get_if<ImportError>(&result());
    require(error && error->code == ImportErrorCode::BendRadiusAxialReliefAvailable &&
                !controller.applyBendRadiusVariant() && presented == source &&
                builder->reliefCalls == 0,
            "The ordinary radius request performed an unsolicited relief");
    require(!controller.setBendRadiusDraft(builder, targets, BendRadiusAxialRelief{0., .2, {}}),
            "The controller accepted an unset relief clearance");

    const auto draft = [&](const BendRadiusAxialRelief &relief) {
        require(controller.setBendRadiusDraft(builder, targets, relief) &&
                    controller.prepareBendRadiusVariant(),
                "Cannot start the explicit relief check");
        waitUntil(idle);
        const auto *candidate = std::get_if<BendRadiusVariant>(&result());
        const auto recipe = candidate ? candidate->document->metadata().appliedBendRadius : nullptr;
        require(recipe && recipe->axialRelief &&
                    recipe->axialRelief->clearanceMm == relief.clearanceMm && presented == source &&
                    controller.session().document() == source && !controller.canPrepareDrawing(),
                "A repaired contour was published before confirmation or came from a stale key");
        return candidate->document;
    };
    const BendRadiusAxialRelief settings{.5, .2, {}};
    const auto stale = draft(settings);
    require(setK(.43) && !controller.isBendRadiusEditing() && !controller.bendRadiusProposal() &&
                !controller.applyBendRadiusVariant(),
            "A material input change did not invalidate the ready relief");
    const auto discarded = draft(settings);
    require(discarded != stale, "The relief cache ignored changed inputs");
    controller.cancelBendRadiusDraft();
    require(!controller.bendRadiusProposal() && !controller.applyBendRadiusVariant(),
            "The cancelled relief was still applicable");

    const auto confirmed = draft({.6, .2, {}});
    require(confirmed != discarded && builder->reliefCalls == 3 &&
                controller.applyBendRadiusVariant() && presented == confirmed &&
                controller.session().document() == confirmed && !controller.isBendRadiusEditing(),
            "The relief constraints did not reach explicit publication");
    const auto approved = confirmed->metadata().appliedBendRadius->axialRelief;
    const auto oldFlat = controller.flatPattern();
    require(oldFlat && setK(.45) && controller.session().document() == confirmed &&
                controller.session().document()->metadata().appliedBendRadius->axialRelief ==
                    approved &&
                !controller.flatPattern() && !controller.dxfFlatPattern(),
            "A compensation change lost the approved STEP or retained its old flat");
    require(controller.prepareFlatPattern(std::make_shared<TestRadiusFlatBuilder>()),
            "Cannot calculate the new flat for the already approved STEP");
    waitUntil(idle);
    require(controller.session().document() == confirmed && builder->reliefCalls == 3 &&
                controller.flatPattern() && controller.flatPattern() != oldFlat &&
                controller.flatPattern()->info().settings.manualK == .45,
            "A compensation change rebuilt the approved folded contours or reused the old flat");
}
class TestPreview final : public SingleBendPreview {
  public:
    explicit TestPreview(bool tools = false, bool motion = false, bool certified = true,
                         bending::core::MachineModel machine = bending::core::MachineModel::None,
                         bool support = true, std::optional<double> supportLimit = 0)
        : withTools_(tools), withMotion_(motion), certified_(certified), machine_(machine),
          support_(support), supportLimit_(supportLimit) {}
    std::optional<double> endSupportLimitMm() const noexcept override {
        return supportLimit_;
    }
    std::span<const BendSupportInterval> endSupportIntervals() const noexcept override {
        return withTools_ && support_ ? std::span<const BendSupportInterval>(intervals_)
                                      : std::span<const BendSupportInterval>{};
    }
    bending::core::MachineModel machineModel() const noexcept override {
        return machine_;
    }
    const bending::simulation::PressMotion *pressMotion() const noexcept override {
        return withMotion_ ? &motion_ : nullptr;
    }
    const bending::simulation::PressState *pressState(std::size_t index) const noexcept override {
        return withMotion_ ? (index == 0 ? &state_ : &returned_) : nullptr;
    }
    const PunchRetractionCheck *punchRetraction() const noexcept override {
        return withMotion_ && certified_ ? &retraction_ : nullptr;
    }
    const bending::simulation::FlatToolSetup *toolSetup() const noexcept override {
        return withTools_ ? &setup_ : nullptr;
    }
    const bending::simulation::SingleBend &model() const noexcept override {
        return model_;
    }
    std::size_t frameCount() const noexcept override {
        return withMotion_ ? 61 : withTools_ ? 1 : 21;
    }
    BoundsMm bounds() const noexcept override {
        return {{-30, -2, 0}, {50, 40, 80}};
    }

  private:
    bool withTools_;
    bool withMotion_;
    bool certified_;
    bending::core::MachineModel machine_;
    bool support_;
    std::optional<double> supportLimit_;
    std::array<BendSupportInterval, 1> intervals_{{{0, {80, 0, 80}}}};
    bending::simulation::PressMotion motion_{};
    bending::simulation::PressState state_{};
    bending::simulation::PressState returned_{
        {}, bending::simulation::PressPhase::Retracting, 12, 0, 1};
    PunchRetractionCheck retraction_{10, 5};
    bending::simulation::FlatToolSetup setup_{};
    bending::simulation::SingleBend model_{2, 4, 1.5, 80, 30, 30};
};
class GatedPreviewBuilder final : public SingleBendPreviewBuilder {
  public:
    BendPreviewResult buildToolMotion(DocumentPtr document, std::size_t index,
                                      bending::core::BendTarget target, bending::core::PressTools,
                                      std::stop_token stop, std::optional<double> limit = 0,
                                      bool = false, double = 0) const override {
        const auto result = build(document, index, target, false, stop);
        if (const auto *failure = std::get_if<BendPreviewError>(&result)) {
            return *failure;
        }
        return BendPreviewPtr(std::make_shared<TestPreview>(
            true, true, !omitRetraction.load(), bending::core::MachineModel::None,
            !omitSupport.load(), wrongPolicy ? std::optional<double>(0) : limit));
    }
    BendPreviewResult buildToolSetup(DocumentPtr document, std::size_t index,
                                     bending::core::BendTarget target, bending::core::PressTools,
                                     std::stop_token stop, std::optional<double> limit = 0,
                                     bool = false, double = 0) const override {
        const auto result = build(document, index, target, false, stop);
        if (const auto *failure = std::get_if<BendPreviewError>(&result)) {
            return *failure;
        }
        return BendPreviewPtr(std::make_shared<TestPreview>(
            true, false, true,
            omitFloor ? bending::core::MachineModel::DemoPressV3
                      : bending::core::MachineModel::None,
            !omitSupport.load(), wrongPolicy ? std::optional<double>(0) : limit));
    }
    BendPreviewResult build(DocumentPtr, std::size_t, bending::core::BendTarget, bool,
                            std::stop_token) const override {
        require(QThread::currentThread() != QCoreApplication::instance()->thread(),
                "Preview built in GUI thread");
        std::unique_lock lock(mutex);
        entered = true;
        condition.wait(lock, [&] { return released; }); // Deliberately ignore cancellation.
        if (fail) {
            return BendPreviewError{BendPreviewErrorCode::UnsupportedGeometry, "unsupported"};
        }
        return BendPreviewPtr(std::make_shared<TestPreview>());
    }
    void reset() {
        std::lock_guard lock(mutex);
        entered = false;
        released = false;
    }
    void release() {
        std::lock_guard lock(mutex);
        released = true;
        condition.notify_all();
    }
    mutable std::mutex mutex;
    mutable std::condition_variable condition;
    mutable std::atomic<bool> entered{false};
    mutable bool released = true;
    std::atomic<bool> fail{false};
    std::atomic<bool> omitRetraction{false};
    std::atomic<bool> omitFloor{false};
    std::atomic<bool> omitSupport{false};
    std::atomic<bool> wrongPolicy{false};
};
void testPreviewLifecycle(BendPreviewMode mode = BendPreviewMode::Kinematic) {
    const auto importer = std::make_shared<GatedImporter>();
    const auto builder = std::make_shared<GatedPreviewBuilder>();
    ImportController controller(importer, [](DocumentPtr, std::uint64_t) { return QString{}; });
    struct ReleasePreview {
        std::shared_ptr<GatedPreviewBuilder> service;
        ~ReleasePreview() {
            service->release();
        }
    } release{builder};
    const auto finished = [&] {
        return !controller.hasWork() && !controller.session().activeRequest();
    };
    const auto prepare = [&] {
        if (mode != BendPreviewMode::Kinematic) {
            require(
                controller.setBendReview(0, BendReview::Confirmed) &&
                    controller.setBendTools(0, bending::core::PressTools{48, 1.5, 1.4, 2, 100, 10}),
                "Cannot set tools");
        }
        require(controller.setBendReview(0, BendReview::Confirmed) &&
                    controller.setBendTarget(0, bending::core::BendTarget{1.5, 4}) &&
                    controller.prepareBendPreview(0, false, builder, mode),
                "Cannot start preview");
    };
    controller.open("part.step");
    waitUntil(finished);
    require(controller.setBendReview(0, BendReview::Pending) &&
                !controller.prepareBendPreview(0, false, builder, mode),
            "Pending bend was simulated");
    const auto source = controller.session().document();
    prepare();
    waitUntil(finished);
    require(controller.bendPreview() && !controller.bendPreviewError() &&
                controller.session().document() == source,
            "Preview replaced source document");
    if (mode == BendPreviewMode::Kinematic) {
        require(controller.setManualThickness(2.) == ThicknessValidation::Unverified &&
                    controller.setUnfoldSettings({bending::core::SheetMaterial::MildSteel, .5}) &&
                    requestRadius(controller, std::make_shared<GatedRadiusBuilder>(), 8.43),
                "Cannot prepare a radius draft before preview cancellation");
        waitUntil(finished);
        builder->reset();
        require(controller.prepareBendPreview(0, false, builder, mode),
                "Cannot start preview with a ready radius draft");
        waitUntil([&] { return builder->entered.load(); });
        controller.cancel();
        builder->release();
        waitUntil(finished);
        require(!controller.bendPreview() && !controller.isBendRadiusEditing(),
                "A radius draft intercepted cancellation of an active preview");
    }
    if (mode != BendPreviewMode::Kinematic) {
        require(controller.setBendWorkpieceOrientation(0, true) &&
                    controller.prepareBendPreview(0, false, builder, mode),
                "Cannot request a turned workpiece");
        waitUntil(finished);
        require(!controller.bendPreview() && controller.bendPreviewError() &&
                    controller.bendPreviewError()->code == BendPreviewErrorCode::Failed,
                "Unturned snapshot accepted for a turned workpiece request");
        require(controller.setBendWorkpieceOrientation(0, false), "Cannot restore workpiece");
        bending::core::PressTools flipped{48, 1.5, 1.4, 2, 100, 10};
        flipped.punchReversed = true;
        require(controller.setBendTools(0, flipped) &&
                    controller.prepareBendPreview(0, false, builder, mode),
                "Cannot request reversed punch");
        waitUntil(finished);
        require(!controller.bendPreview() && controller.bendPreviewError() &&
                    controller.bendPreviewError()->code == BendPreviewErrorCode::Failed,
                "Normal snapshot accepted for reversed punch request");
        prepare();
        waitUntil(finished);
        builder->omitSupport = true;
        prepare();
        waitUntil(finished);
        require(!controller.bendPreview() && controller.bendPreviewError() &&
                    controller.bendPreviewError()->code == BendPreviewErrorCode::Failed,
                "Tool preview without its support-interval proof was accepted");
        builder->omitSupport = false;
        prepare();
        waitUntil(finished);
        require(controller.prepareBendPreview(0, false, builder, mode, {}),
                "Cannot request an end-relief warning cycle");
        waitUntil(finished);
        require(controller.bendPreview() && !controller.bendPreview()->endSupportLimitMm(),
                "Conditional cycle did not retain its scope");
        builder->wrongPolicy = true;
        require(controller.prepareBendPreview(0, false, builder, mode, {}),
                "Cannot request a conditional cycle for scope validation");
        waitUntil(finished);
        require(!controller.bendPreview() && controller.bendPreviewError() &&
                    controller.bendPreviewError()->code == BendPreviewErrorCode::Failed,
                "A mismatched support-policy snapshot was accepted");
        builder->wrongPolicy = false;
        prepare();
        waitUntil(finished);
    }
    if (mode == BendPreviewMode::ToolMotion) {
        builder->omitRetraction = true;
        prepare();
        waitUntil(finished);
        require(!controller.bendPreview() && controller.bendPreviewError() &&
                    controller.bendPreviewError()->code == BendPreviewErrorCode::Failed,
                "Incomplete forward-only motion was published as a verified full cycle");
        builder->omitRetraction = false;
        prepare();
        waitUntil(finished);
        require(controller.bendPreview() && !controller.bendPreviewError(),
                "Complete cycle did not recover");
    }
    if (mode == BendPreviewMode::ToolSetup) {
        auto withFloor = bending::core::PressTools{48, 1.5, 1.4, 2, 100, 10};
        withFloor.machineModel = bending::core::MachineModel::DemoPressV3;
        builder->omitFloor = true;
        require(controller.setBendTools(0, withFloor) &&
                    controller.prepareBendPreview(0, false, builder, mode),
                "Cannot request floor-checked setup");
        waitUntil(finished);
        require(!controller.bendPreview() && controller.bendPreviewError() &&
                    controller.bendPreviewError()->code == BendPreviewErrorCode::Failed,
                "V3 model label accepted without the floor check scope");
        builder->omitFloor = false;
        prepare();
        waitUntil(finished);
    }
    const auto revision = controller.session().editRevision();
    controller.discardBendPreview();
    require(!controller.bendPreview() && controller.session().editRevision() == revision,
            "Discarding view dirtied project");
    controller.prepareBendPreview(0, true, builder, mode);
    waitUntil(finished);
    controller.setBendTarget(0, bending::core::BendTarget{2, 4});
    require(!controller.bendPreview(), "Changed target retained stale states");
    builder->reset();
    prepare();
    waitUntil([&] { return builder->entered.load(); });
    require(controller.isPreparingPreview() && !controller.setBendReview(0, BendReview::Excluded),
            "Editing accepted during preview preparation");
    int beats = 0;
    QTimer heartbeat;
    QObject::connect(&heartbeat, &QTimer::timeout, [&] { ++beats; });
    heartbeat.start(1);
    waitUntil([&] { return beats >= 5; });
    controller.open("replacement.step");
    builder->release();
    waitUntil(finished);
    require(!controller.bendPreview() &&
                controller.session().document()->metadata().sourcePath == "replacement.step",
            "Late preview applied to a new document");
    builder->reset();
    prepare();
    waitUntil([&] { return builder->entered.load(); });
    controller.cancel();
    builder->release();
    waitUntil(finished);
    require(!controller.bendPreview() && !controller.bendPreviewError() &&
                controller.session().document(),
            "Cancelled preview was published or dropped source");
    builder->reset();
    prepare();
    waitUntil([&] { return builder->entered.load(); });
    controller.setManualThickness(3); // Direct API edit exercises revision protection.
    builder->release();
    waitUntil(finished);
    require(!controller.bendPreview(), "Preview ignored edit revision");
    require(!controller.prepareBendPreview(0, false, builder, mode),
            "Conflicting manual thickness simulated");
    controller.useAutomaticThickness();
    builder->fail = true;
    prepare();
    waitUntil(finished);
    require(controller.bendPreviewError() && controller.session().document(),
            "Unsupported preview destroyed source");
    builder->fail = false;
    builder->reset();
    prepare();
    waitUntil([&] { return builder->entered.load(); });
    controller.closeDocument();
    builder->release();
    waitUntil(finished);
    require(!controller.bendPreview() && !controller.session().document(),
            "Late preview resurrected closed model");
}

class GatedDrawingBuilder final : public BendingDrawingBuilder {
  public:
    DrawingResult build(DocumentPtr document, DrawingRequest request,
                        std::stop_token) const override {
        // The first SDK call completes successfully even if its input was superseded.
        if (first) {
            first = false;
            entered.release();
            if (!finish.tryAcquire(1, 5000))
                return DrawingError{"Test drawing gate timed out"};
        }
        auto drawing = std::make_shared<BendingDrawing>();
        drawing->sourceName = document->metadata().sourcePath.string();
        drawing->declaredThicknessMm = request.manualThicknessMm;
        for (auto &view : drawing->views) {
            view.maximum = {20, 10};
            view.paths.push_back({{{0, 0}, view.maximum}});
        }
        return BendingDrawingPtr(drawing);
    }

    mutable QSemaphore entered, finish;

  private:
    mutable bool first = true; // Accessed only by the CAD worker.
};

void testDrawingLifecycle(bool replaceDocument) {
    bool stalePublished = false;
    bool superseded = false;
    auto builder = std::make_shared<GatedDrawingBuilder>();
    ImportController controller(std::make_shared<GatedImporter>(),
                                [](DocumentPtr, std::uint64_t) { return QString{}; });
    const auto idle = [&] { return !controller.hasWork(); };
    controller.open("original.step");
    waitUntil(idle);

    QObject::connect(&controller, &ImportController::stateChanged, &controller, [&] {
        if (superseded && (controller.drawing() || controller.drawingError()))
            stalePublished = true;
    });
    require(controller.prepareDrawing(builder, {}), "Could not start initial drawing");
    bool entered = false;
    waitUntil([&] {
        if (!entered)
            entered = builder->entered.tryAcquire();
        return entered;
    });
    superseded = true;
    if (replaceDocument)
        controller.open("replacement.step");
    else
        controller.setManualThickness(3.);
    builder->finish.release();
    waitUntil(idle);
    require(!stalePublished && !controller.drawing() && !controller.drawingError(),
            "Superseded drawing was published");
    superseded = false;

    require(controller.prepareDrawing(builder, {}), "Could not rebuild drawing");
    waitUntil(idle);
    const auto drawing = controller.drawing();
    require(drawing &&
                drawing->sourceName == (replaceDocument ? "replacement.step" : "original.step") &&
                drawing->declaredThicknessMm ==
                    (replaceDocument ? std::nullopt : std::optional<double>(3.)),
            "Rebuild did not use the current drawing inputs");
}

} // namespace
int main(int argc, char *argv[]) {
    QCoreApplication app(argc, argv);
    try {
        testController();
        testShutdown();
        testSaveRace();
        testBendRadiusLifecycle();
        testBendRadiusReuse();
        testBendRadiusCornerReuse();
        testBendRadiusAxialRelief();
        testDrawingLifecycle(true);
        testDrawingLifecycle(false);
        testPreviewLifecycle();
        testPreviewLifecycle(BendPreviewMode::ToolSetup);
        testPreviewLifecycle(BendPreviewMode::ToolMotion);
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    std::cout << "Import controller: responsive GUI, latest-only queue, cancel, close, failure and "
                 "shutdown passed\n";
}
