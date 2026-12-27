#include "bending/ui/ImportController.h"
#include "bending/application/BendRouteAcceptance.h"
#include "bending/core/ToolSelection.h"

#include <QPointer>
#include <QThread>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>

namespace bending::ui {
using namespace application;

namespace {
bool finiteRelief(const BendRadiusAxialRelief &relief,
                  std::span<const std::optional<double>> radii) {
    if (!std::isfinite(relief.clearanceMm) || relief.clearanceMm <= 0. ||
        !std::isfinite(relief.supportMm) || relief.supportMm <= 0. ||
        std::ranges::none_of(radii, [](const auto &radius) { return radius.has_value(); }))
        return false;
    if (relief.axialInsetsMm.empty())
        return true;
    if (relief.axialInsetsMm.size() != radii.size())
        return false;
    bool hasCut = false;
    for (std::size_t i = 0; i < radii.size(); ++i)
        for (const double inset : relief.axialInsetsMm[i]) {
            if (!std::isfinite(inset) || inset < 0. || (inset > 0. && !radii[i]))
                return false;
            hasCut |= inset > 0.;
        }
    return hasCut;
}
} // namespace

class ImportController::Impl {
  public:
    struct ProfileJob {
        std::shared_ptr<const SheetProfileBuilder> builder;
        core::SheetProfile profile;
        SheetProfilePublication publication;
    };

    Impl(ImportController *controller, std::shared_ptr<const DocumentImporter> service,
         Presenter display)
        : owner(controller), importer(std::move(service)), presenter(std::move(display)) {
        if (!importer || !presenter) {
            throw std::invalid_argument("ImportController needs an importer and presenter");
        }
        worker = new QObject;
        worker->moveToThread(&thread);
        QObject::connect(&thread, &QThread::finished, worker, &QObject::deleteLater);
        thread.setObjectName(QStringLiteral("cadImportWorker"));
        thread.start();
    }

    void dispatch() {
        if (stopping || running || !pending) {
            return;
        }
        const auto request = *pending;
        pending.reset();
        auto profile = std::exchange(pendingProfile, {});
        beginForeground();
        const auto token = stop.get_token();
        running = true;
        // Only this task executes in the worker. Session and presentation stay in the GUI thread.
        QMetaObject::invokeMethod(
            worker,
            [this, request, token, service = importer, profile = std::move(profile)] {
                ImportResult result =
                    ImportError{ImportErrorCode::Cancelled, "Import cancelled", {}};
                if (!token.stop_requested()) {
                    try {
                        const auto progress = [this, request](ImportPhase phase) {
                            QMetaObject::invokeMethod(
                                owner,
                                [this, request, phase] {
                                    if (!stopping && session.updateProgress(request, phase)) {
                                        emit owner->stateChanged();
                                    }
                                },
                                Qt::QueuedConnection);
                        };
                        result = profile ? profile->builder->build(profile->profile, request.source,
                                                                   token, progress)
                                         : service->load(request.source, token, progress);
                        if (profile) {
                            const auto document = resultDocument(result);
                            if (document &&
                                (document->metadata().sheetProfile != profile->profile ||
                                 !std::holds_alternative<DocumentPtr>(result)))
                                result = ImportError{ImportErrorCode::InvalidGeometry,
                                                     "The built profile differs from the sketch",
                                                     {}};
                        }
                    } catch (const std::exception &error) {
                        result = ImportError{ImportErrorCode::UnexpectedFailure, error.what(), {}};
                    } catch (...) {
                        result = ImportError{
                            ImportErrorCode::UnexpectedFailure, "Unknown import exception", {}};
                    }
                }
                QMetaObject::invokeMethod(
                    owner,
                    [this, request, result = std::move(result),
                     publication =
                         profile ? std::optional{profile->publication} : std::nullopt]() mutable {
                        running = false;
                        if (profileRequestId == request.id)
                            profileRequestId.reset();
                        if (stopping) {
                            return;
                        }
                        if (session.isCurrent(request)) {
                            if (auto document = resultDocument(result)) {
                                try {
                                    const auto *project = std::get_if<OpenedProject>(&result);
                                    const auto invalid =
                                        project ? projectSettingsError(*project) : std::nullopt;
                                    if (invalid) {
                                        result = ImportError{
                                            ImportErrorCode::InvalidProject, *invalid, {}};
                                    } else if (const auto error =
                                                   presenter(document, session.revision() + 1);
                                               !error.isEmpty()) {
                                        result = ImportError{ImportErrorCode::PresentationFailed,
                                                             error.toStdString(),
                                                             {}};
                                    }
                                } catch (const std::exception &error) {
                                    result = ImportError{
                                        ImportErrorCode::PresentationFailed, error.what(), {}};
                                }
                            }
                            const auto revision = session.revision();
                            auto *project = std::get_if<OpenedProject>(&result);
                            auto restoredDxf = project ? std::move(project->dxf) : ProjectDxf{};
                            session.complete(request, std::move(result), publication);
                            if (session.revision() != revision) {
                                if (publication) {
                                    discardRouteCache();
                                    invalidateRoute();
                                    invalidateFlat();
                                    invalidatePreview();
                                    invalidateDrawing();
                                }
                                dxf = std::move(restoredDxf);
                            }
                        }
                        dispatch();
                        emit owner->stateChanged();
                    },
                    Qt::QueuedConnection);
            },
            Qt::QueuedConnection);
    }

    ImportController *owner;
    std::shared_ptr<const DocumentImporter> importer;
    Presenter presenter;
    DocumentSession session;
    QThread thread;
    QObject *worker = nullptr;
    std::stop_source stop; // Foreground cancellation; read-ahead has its own source.
    std::optional<ImportRequest> pending;
    std::optional<ProfileJob> pendingProfile;
    std::optional<std::uint64_t> profileRequestId;
    struct RadiusSource {
        DocumentPtr document;
        std::uint64_t revision;
        std::uint64_t editRevision;
        FlatPatternRequest flat;
        bool operator==(const RadiusSource &) const = default;
    };
    struct RadiusInputEdit {
        std::function<void(QString)> completion;
        std::optional<int> quantity;
        std::optional<std::string> grade;
    };
    struct RadiusKey {
        DocumentPtr original;
        std::shared_ptr<const BendRadiusBuilder> builder;
        FlatPatternRequest request;
        std::vector<std::optional<double>> radii;
        std::optional<BendRadiusAxialRelief> relief{};
        bool operator==(const RadiusKey &) const = default;
    };
    struct RadiusJob {
        RadiusSource source;
        RadiusKey key;
        std::stop_source stop;
        std::optional<RadiusInputEdit> inputEdit;
    };
    struct ReadyRadius {
        RadiusKey key;
        BendRadiusVariant variant;
    };
    struct RadiusDraft {
        RadiusSource source;
        RadiusKey key;
        std::optional<BendRadiusResult> result;
        [[nodiscard]] bool matches(const RadiusJob &job) const {
            return !job.inputEdit && !job.stop.stop_requested() && source == job.source &&
                   key == job.key;
        }
    };
    struct RadiusSourceFlat {
        DocumentPtr document;
        FlatPatternRequest request;
        FlatPatternPtr flat;
    };
    std::optional<RadiusSourceFlat> radiusSourceFlat;
    std::shared_ptr<const BendRadiusBuilder> radiusBuilder;
    std::shared_ptr<RadiusJob> activeRadius;
    std::optional<RadiusJob> pendingRadius;
    std::vector<ReadyRadius> readyRadii;
    std::optional<RadiusDraft> radiusDraft;
    bool running = false; // Foreground queued/running; speculative work has its own slot.
    bool stopping = false;
    bool saving = false;
    bool preparingToolProfile = false;
    std::uint64_t toolProfileId = 0;
    std::uint64_t saveId = 0;
    QString writeError;
    BendPreviewPtr preview;
    std::optional<BendPreviewError> previewError;
    std::uint64_t previewId = 0;
    bool preparingPreview = false;
    BendRoutePtr route;
    std::optional<BendRouteError> routeError;
    std::optional<BendRouteProgress> routeProgress;
    std::uint64_t routeId = 0, routeRevision = 0, routeEditRevision = 0;
    enum class RouteTask { None, BuildRoute, CheckPlacement };
    RouteTask routeTask = RouteTask::None;
    RouteDraftPtr draft;
    std::optional<BendRouteError> draftError;
    std::optional<RouteDraftPose> draftPose;
    std::uint64_t draftId = 0;
    struct DraftJob {
        DocumentPtr document;
        RouteDraftRequest request;
        std::shared_ptr<const SingleBendPreviewBuilder> builder;
        std::uint64_t id, revision, edit;
    };
    std::shared_ptr<const DraftJob> runningDraft;
    std::optional<DraftJob> pendingDraft;
    struct DraftPrefetch {
        DraftJob job;
        std::stop_source stop;
        std::optional<RouteDraftPose> pose = {};
        std::optional<std::uint64_t> promotedId = {};
    };
    std::shared_ptr<DraftPrefetch> activePrefetch;
    std::optional<DraftJob> pendingPrefetch;
    std::shared_ptr<const DraftPrefetch> completedPrefetch;
    static bool sameDraft(const DraftJob &a, const DraftJob &b) {
        return a.document == b.document && a.builder == b.builder && a.revision == b.revision &&
               a.edit == b.edit && a.request == b.request;
    }
    void cancelPrefetch(const DraftJob *keep = nullptr) {
        pendingPrefetch.reset();
        completedPrefetch.reset();
        if (activePrefetch && (!keep || !sameDraft(activePrefetch->job, *keep)))
            activePrefetch->stop.request_stop();
    }
    void beginForeground(const DraftJob *keep = nullptr, bool keepFlat = false) {
        cancelPrefetch(keep);
        if (!keepFlat)
            cancelFlatJob();
        stop = std::stop_source{};
    }
    void dispatchPrefetch();
    void dispatchDraft();
    bool currentDraftPose(std::uint64_t id, std::uint64_t revision, std::uint64_t edit,
                          std::stop_token token) const {
        return !stopping && runningDraft && id == draftId && revision == session.revision() &&
               edit == session.editRevision() && !session.activeRequest() &&
               !token.stop_requested();
    }
    void invalidateDraft(bool keepPrefetch = false) {
        if (!keepPrefetch)
            cancelPrefetch();
        ++draftId;
        draft.reset();
        draftError.reset();
        draftPose.reset();
        pendingDraft.reset();
        if (runningDraft)
            stop.request_stop();
    }
    std::weak_ptr<const SingleBendPreviewBuilder> routeBuilder;
    void discardRouteCache() {
        // Stop before clearing: a late warm-up must not repopulate an invalidated cache.
        cancelPrefetch();
        if (const auto builder = routeBuilder.lock())
            builder->discardRouteCache();
    }
    std::optional<BendRouteError> placementError;
    void invalidateRoute(bool keepPreviousPreview = false) {
        if (keepPreviousPreview)
            cancelPrefetch();
        else {
            invalidateDraft();
            route.reset();
        }
        ++routeId;
        routeError.reset();
        placementError.reset();
        routeProgress.reset();
        if (routeTask != RouteTask::None) {
            stop.request_stop();
            routeTask = RouteTask::None;
        }
    }
    BendingDrawingPtr drawing;
    std::optional<DrawingError> drawingError;
    std::uint64_t drawingId = 0;
    bool preparingDrawing = false;
    std::optional<DrawingRequest> drawingRequest;
    std::function<void(const FlatPatternResult *)> drawingAfterFlat;
    FlatPatternPtr flat;
    ProjectDxf dxf;
    std::optional<FlatPatternError> flatError;
    std::optional<FlatPatternRequest> flatRequest;
    std::optional<FlatPatternError> crossBendCutError;
    bool allowCrossBendCutouts = false;
    struct FlatJob {
        DocumentPtr document;
        FlatPatternRequest request;
        std::uint64_t revision;
        std::stop_source stop;
        bool show = false; // GUI-thread intent. Drawing can independently await the same job.
    };
    std::shared_ptr<FlatJob> activeFlat;
    [[nodiscard]] FlatPatternRequest currentFlatRequest() const {
        return {session.unfoldSettings(), session.manualThicknessMm(), allowCrossBendCutouts};
    }
    [[nodiscard]] RadiusSource currentRadiusSource() const {
        // A published variant must have a confirmed cut profile even if the source preview
        // was permitted to ignore unverified crossings.
        return {session.document(),
                session.revision(),
                session.editRevision(),
                {session.unfoldSettings(), session.manualThicknessMm(), false}};
    }
    [[nodiscard]] bool currentRadiusSource(const RadiusSource &source) const {
        return !stopping && !session.activeRequest() && source == currentRadiusSource();
    }
    bool clearRadius() {
        const auto interrupted = activeRadius && activeRadius->stop.request_stop();
        const bool changed = interrupted || pendingRadius || radiusDraft;
        pendingRadius.reset();
        radiusDraft.reset();
        return changed;
    }
    void rememberRadius(const RadiusKey &key, const BendRadiusVariant &variant) {
        std::erase_if(readyRadii, [&](const auto &entry) { return entry.key == key; });
        constexpr std::size_t readyLimit = 2;
        if (readyRadii.size() >= readyLimit)
            readyRadii.erase(readyRadii.begin());
        readyRadii.push_back({key, {variant.document, variant.flat, {}, variant.cornerChange}});
    }
    void rememberRadiusSource(const RadiusKey &key, const FlatPatternPtr &sourceFlat) {
        if (validFlat(sourceFlat, key.request) && sourceFlat->info().cutProfile &&
            !sourceFlat->info().cutProfile->loops.empty())
            radiusSourceFlat = RadiusSourceFlat{key.original, key.request, sourceFlat};
    }
    void dispatchRadius();
    [[nodiscard]] QString publishRadiusVariant(const BendRadiusVariant &, DocumentSession);
    static bool shareableWithDrawing(const FlatPatternPtr &pattern) {
        return pattern && application::canUseFlatPatternOnDrawing(pattern->info());
    }
    static bool validFlat(const FlatPatternPtr &pattern, const FlatPatternRequest &request) {
        if (!pattern)
            return false;
        const auto &info = pattern->info();
        const bool restoredCutoutsAllowed =
            info.cutProfile ? !info.cutProfile->loops.empty() : request.allowCrossBendCutouts;
        return (!info.ignoredCrossBendCutouts || restoredCutoutsAllowed) &&
               info.settings == request.settings && std::isfinite(info.thicknessMm) &&
               info.thicknessMm > 0 && std::isfinite(info.bounds.maximum.x) &&
               info.bounds.maximum.x > 0 && std::isfinite(info.bounds.maximum.y) &&
               info.bounds.maximum.y > 0;
    }
    void startFlat(std::shared_ptr<const FlatPatternBuilder>, bool show);
    void cancelFlatJob() {
        if (activeFlat) {
            activeFlat->stop.request_stop();
            activeFlat.reset();
        }
    }
    void clearFlatPreview() {
        cancelFlatJob();
        flat.reset();
        flatError.reset();
        flatRequest.reset();
    }
    void invalidateFlat() {
        clearFlatPreview();
        crossBendCutError.reset();
        allowCrossBendCutouts = false;
        dxf = {};
    }
    void rememberCrossBendCutError(const FlatPatternError &error) {
        if (error.code != FlatPatternErrorCode::UnsupportedGeometry || !error.crossBendCutouts)
            return;
        crossBendCutError = error;
        if (!allowCrossBendCutouts)
            flatError = error;
        dxf = {};
    }
    void invalidateDrawing() {
        ++drawingId;
        drawingAfterFlat = {};
        drawing.reset();
        drawingError.reset();
        drawingRequest.reset();
        if (preparingDrawing) {
            stop.request_stop();
            preparingDrawing = false;
        }
    }
    void invalidatePreview() {
        cancelPrefetch();
        ++previewId;
        preview.reset();
        previewError.reset();
        if (preparingPreview) {
            stop.request_stop();
            preparingPreview = false;
        }
    }
};

void ImportController::Impl::dispatchRadius() {
    if (stopping || running || !pendingRadius)
        return;
    auto job = std::move(*pendingRadius);
    pendingRadius.reset();
    if (!currentRadiusSource(job.source))
        return;
    const auto &requestedKey = job.key;
    // Keep the original proof when applying a variant replaces the displayed flat.
    if (session.document() == requestedKey.original && flatRequest == requestedKey.request)
        rememberRadiusSource(requestedKey, flat);
    FlatPatternPtr preparedSource;
    if (radiusSourceFlat && radiusSourceFlat->document == requestedKey.original &&
        radiusSourceFlat->request == requestedKey.request)
        preparedSource = radiusSourceFlat->flat;
    cancelPrefetch();
    cancelFlatJob();
    activeRadius = std::make_shared<RadiusJob>(std::move(job));
    running = true;
    QMetaObject::invokeMethod(
        worker,
        [this, work = activeRadius, preparedSource = std::move(preparedSource)] {
            const auto token = work->stop.get_token();
            const auto &key = work->key;
            BendRadiusResult result =
                ImportError{ImportErrorCode::Cancelled, "Radius change cancelled", {}};
            try {
                if (!token.stop_requested()) {
                    result = key.relief
                                 ? key.builder->buildWithAxialRelief(key.original, key.radii,
                                                                     key.request, *key.relief,
                                                                     token, preparedSource)
                                 : key.builder->build(key.original, key.radii, key.request, token,
                                                      preparedSource, true);
                    if (const auto *variant = std::get_if<BendRadiusVariant>(&result)) {
                        const auto &recipe = work->source.document->metadata().appliedBendRadius;
                        const auto candidateRecipe =
                            variant->document ? variant->document->metadata().appliedBendRadius
                                              : nullptr;
                        const auto *appliedRelief = candidateRecipe && candidateRecipe->axialRelief
                                                        ? &*candidateRecipe->axialRelief
                                                        : nullptr;
                        const bool restoringOriginal = std::ranges::none_of(
                            key.radii, [](const auto &r) { return r.has_value(); });
                        const bool expectedDocument =
                            variant->document && variant->document != work->source.document &&
                            (restoringOriginal ? recipe && recipe->source == variant->document
                                               : variant->document->metadata().bendRadiusVariant);
                        const auto &corner = variant->cornerChange;
                        const bool validCorner =
                            !corner ||
                            (!restoringOriginal && corner->sourceBendIndex < key.radii.size() &&
                             key.radii[corner->sourceBendIndex] &&
                             corner->adjacentBendIndex < key.radii.size() &&
                             corner->sourceBendIndex != corner->adjacentBendIndex &&
                             std::isfinite(corner->clearanceMm) && corner->clearanceMm > 0.);
                        const bool validRelief =
                            key.relief
                                ? appliedRelief && candidateRecipe->source == key.original &&
                                      candidateRecipe->radii == key.radii &&
                                      candidateRecipe->mode ==
                                          BendRadiusCutoutMode::PreserveContour &&
                                      !appliedRelief->axialInsetsMm.empty() &&
                                      finiteRelief(*appliedRelief, key.radii) &&
                                      appliedRelief->clearanceMm == key.relief->clearanceMm &&
                                      appliedRelief->supportMm == key.relief->supportMm &&
                                      (key.relief->axialInsetsMm.empty() ||
                                       *appliedRelief == *key.relief)
                                : !appliedRelief;
                        if (!expectedDocument || !validCorner || !validRelief ||
                            variant->document->sourceStep().empty() ||
                            !validFlat(variant->flat, key.request) ||
                            !variant->flat->info().cutProfile ||
                            variant->flat->info().cutProfile->loops.empty() ||
                            variant->flat->info().cutProfile->blindOpenings)
                            result = ImportError{ImportErrorCode::InvalidGeometry,
                                                 "The variant has no confirmed cut contour",
                                                 {}};
                    }
                }
            } catch (const std::exception &error) {
                result = ImportError{ImportErrorCode::UnexpectedFailure, error.what(), {}};
            } catch (...) {
                result = ImportError{
                    ImportErrorCode::UnexpectedFailure, "Unexpected radius change failure", {}};
            }
            QMetaObject::invokeMethod(
                owner,
                [this, work, result = std::move(result)]() mutable {
                    running = false;
                    activeRadius.reset();
                    if (stopping)
                        return;
                    QString error;
                    const bool inputEdit = work->inputEdit.has_value();
                    if (!work->stop.stop_requested() && currentRadiusSource(work->source)) {
                        const auto *variant = std::get_if<BendRadiusVariant>(&result);
                        if (variant)
                            rememberRadiusSource(work->key, variant->verifiedSourceFlat);
                        if (!inputEdit) {
                            if (variant)
                                rememberRadius(work->key, *variant);
                            if (radiusDraft && radiusDraft->matches(*work))
                                radiusDraft->result = std::move(result);
                        } else if (variant) {
                            auto updated = session;
                            const auto &radiusFlatInputs = work->key.request;
                            if (updated.setPartInputs(
                                    work->source.revision, work->source.editRevision,
                                    radiusFlatInputs.manualThicknessMm, radiusFlatInputs.settings,
                                    work->inputEdit->quantity, work->inputEdit->grade))
                                error = publishRadiusVariant(*variant, std::move(updated));
                            else
                                error = QStringLiteral("Параметры детали изменились.");
                        } else {
                            error = QString::fromStdString(std::get<ImportError>(result).detail);
                            if (error.isEmpty())
                                error = QStringLiteral("Не удалось перестроить деталь.");
                        }
                    } else if (inputEdit) {
                        error = QStringLiteral("Перестроение детали отменено.");
                    }
                    dispatch();
                    dispatchRadius();
                    dispatchPrefetch();
                    emit owner->stateChanged();
                    if (inputEdit && work->inputEdit->completion)
                        work->inputEdit->completion(std::move(error));
                },
                Qt::QueuedConnection);
        },
        Qt::QueuedConnection);
}

void ImportController::Impl::dispatchPrefetch() {
    if (stopping || running || pending || pendingDraft || activePrefetch || activeFlat ||
        !pendingPrefetch)
        return;
    auto job = std::move(*pendingPrefetch);
    pendingPrefetch.reset();
    if (job.document != session.document() || job.revision != session.revision() ||
        job.edit != session.editRevision() || session.activeRequest()) {
        return;
    }
    auto work = std::make_shared<DraftPrefetch>(DraftPrefetch{std::move(job), {}});
    activePrefetch = work;
    const auto token = work->stop.get_token();
    QMetaObject::invokeMethod(
        worker,
        [this, work, token] {
            // The same serialized CAD worker warms its bounded cache. No result bypasses
            // dispatchDraft's validation, and even a failed speculation stays invisible.
            try {
                if (!token.stop_requested())
                    (void)work->job.builder->buildRouteDraftWithPose(
                        work->job.document, work->job.request, token,
                        [this, work, token](RouteDraftPose pose) {
                            QMetaObject::invokeMethod(
                                owner,
                                [this, work, token, pose = std::move(pose)]() mutable {
                                    if (stopping || activePrefetch != work ||
                                        token.stop_requested())
                                        return;
                                    work->pose = std::move(pose);
                                    if (work->promotedId &&
                                        currentDraftPose(*work->promotedId, work->job.revision,
                                                         work->job.edit, token)) {
                                        draftPose = work->pose;
                                        emit owner->routeDraftPoseChanged();
                                    }
                                },
                                Qt::QueuedConnection);
                        });
            } catch (...) {
                // An explicit request will report its own preparation failure normally.
            }
            QMetaObject::invokeMethod(
                owner,
                [this, work, token] {
                    if (activePrefetch == work)
                        activePrefetch.reset();
                    if (stopping)
                        return;
                    if (!token.stop_requested() && work->job.document == session.document() &&
                        work->job.revision == session.revision() &&
                        work->job.edit == session.editRevision())
                        completedPrefetch = work;
                    dispatchPrefetch();
                },
                Qt::QueuedConnection);
        },
        Qt::QueuedConnection);
}

void ImportController::Impl::dispatchDraft() {
    if (stopping || running || !pendingDraft)
        return;
    const auto work = std::make_shared<const DraftJob>(std::move(*pendingDraft));
    pendingDraft.reset();
    beginForeground(work.get());
    const auto token = stop.get_token();
    running = true;
    runningDraft = work;
    if (activePrefetch && sameDraft(activePrefetch->job, *work) &&
        !activePrefetch->stop.stop_requested()) {
        activePrefetch->promotedId = work->id;
        draftPose = activePrefetch->pose;
    }
    QMetaObject::invokeMethod(
        worker,
        [this, work, token] {
            RouteDraftResult result = BendRouteError{BendRouteErrorCode::Cancelled, "Cancelled"};
            try {
                if (!token.stop_requested())
                    result = work->builder->buildRouteDraftWithPose(
                        work->document, work->request, token,
                        [this, id = work->id, revision = work->revision, edit = work->edit,
                         token](RouteDraftPose pose) {
                            QMetaObject::invokeMethod(
                                owner,
                                [this, id, revision, edit, token,
                                 pose = std::move(pose)]() mutable {
                                    if (!currentDraftPose(id, revision, edit, token) || draftPose)
                                        return;
                                    draftPose = std::move(pose);
                                    emit owner->routeDraftPoseChanged();
                                },
                                Qt::QueuedConnection);
                        });
            } catch (const std::exception &e) {
                result = BendRouteError{BendRouteErrorCode::Failed, e.what()};
            } catch (...) {
                result = BendRouteError{BendRouteErrorCode::Failed, "Unexpected draft failure"};
            }
            QMetaObject::invokeMethod(
                owner,
                [this, work, token, result = std::move(result)] {
                    const auto &job = *work;
                    running = false;
                    runningDraft.reset();
                    if (stopping)
                        return;
                    if (job.id == draftId && job.revision == session.revision() &&
                        job.edit == session.editRevision() && job.document == session.document() &&
                        !session.activeRequest() && !token.stop_requested()) {
                        draftPose.reset();
                        if (const auto *value = std::get_if<RouteDraftPtr>(&result)) {
                            const auto p = *value ? (*value)->visual : nullptr;
                            bool valid =
                                *value && (*value)->source == job.document &&
                                (*value)->request == job.request && p && p->unverifiedDraft() &&
                                !p->punchRetraction() && !p->pressMotion() &&
                                (!p->backgauge() ||
                                 p->backgauge()->addedRetractionPositions <= 4) &&
                                p->frameCount() ==
                                    (job.request.step ? 21u : 1u) +
                                        (p->backgauge() ? p->backgauge()->addedRetractionPositions
                                                        : 0) &&
                                (!p->toolSetup() ||
                                 (*value)->checkedToolPositions == p->frameCount());
                            const auto &analysis = job.document->metadata().bendAnalysis;
                            const auto strokes = routeDraftStrokes(job.request, analysis);
                            if (valid && !strokes.empty() && job.request.step <= strokes.size()) {
                                const auto &stroke =
                                    strokes[job.request.step ? job.request.step - 1 : 0];
                                const auto &op = job.request.operations[stroke.front()];
                                BendStroke zones;
                                for (const auto position : stroke)
                                    zones.push_back(job.request.operations[position].bendIndex);
                                const double width = routeStrokeLengthMm(analysis, zones);
                                const bool tools = job.request.withTools && op.tools &&
                                                   core::validPressTools(*op.tools);
                                valid =
                                    p->activeBendCount() == zones.size() &&
                                    std::abs(p->model().widthMm - width) <=
                                        analysis.lengthToleranceMm &&
                                    bool(p->toolSetup()) == tools &&
                                    p->workpieceReversed() == op.workpieceReversed &&
                                    p->workpieceOffsetMm() == (tools ? op.workpieceOffsetMm : 0);
                                if (tools)
                                    valid =
                                        valid && p->toolSetup() &&
                                        p->toolSetup()->tools == *op.tools &&
                                        (!op.tools->backgauge ||
                                         (p->backgauge() &&
                                          p->backgauge()->setup == *op.tools->backgauge)) &&
                                        p->machineModel() == op.tools->machineModel &&
                                        p->floorChecked() == (op.tools->machineModel ==
                                                              core::MachineModel::DemoPressV3) &&
                                        p->usesDrawingPunch() ==
                                            bool(op.assignment &&
                                                 op.assignment->useDrawingGeometry &&
                                                 op.assignment->punch.drawing) &&
                                        p->usesDrawingDie() ==
                                            bool(op.assignment &&
                                                 op.assignment->useDrawingGeometry &&
                                                 op.assignment->die.drawing);
                                std::optional<BendRouteToolLengthIssue> expectedLengths;
                                if (tools) {
                                    const BendRouteToolLengthIssue lengths{
                                        p->model().widthMm, core::punchLengthMm(*op.tools),
                                        op.tools->lengthMm};
                                    if (!lengths.coversBend(analysis.lengthToleranceMm) &&
                                        !compactDraftCoverage(job.request, analysis))
                                        expectedLengths = lengths;
                                }
                                valid &= (*value)->toolLengths == expectedLengths;
                            } else
                                valid = false;
                            if (valid)
                                draft = *value;
                            else
                                draftError = BendRouteError{BendRouteErrorCode::Failed,
                                                            "Invalid draft result"};
                        } else if (const auto &e = std::get<BendRouteError>(result);
                                   e.code != BendRouteErrorCode::Cancelled)
                            draftError = e;
                    }
                    dispatch();
                    dispatchDraft();
                    emit owner->stateChanged();
                },
                Qt::QueuedConnection);
        },
        Qt::QueuedConnection);
}

ImportController::ImportController(std::shared_ptr<const DocumentImporter> importer,
                                   Presenter presenter, QObject *parent)
    : QObject(parent),
      impl_(std::make_unique<Impl>(this, std::move(importer), std::move(presenter))) {}

ImportController::~ImportController() {
    shutdown();
}

void ImportController::open(std::filesystem::path path) {
    if (impl_->stopping) {
        return;
    }
    impl_->stop.request_stop();
    impl_->clearRadius();
    impl_->radiusSourceFlat.reset();
    impl_->readyRadii.clear();
    impl_->discardRouteCache();
    impl_->invalidateRoute();
    impl_->invalidateFlat();
    impl_->invalidatePreview();
    impl_->invalidateDrawing();
    ++impl_->saveId;
    impl_->writeError.clear();
    impl_->profileRequestId.reset();
    impl_->pendingProfile.reset();
    impl_->pending = impl_->session.beginImport(std::move(path));
    impl_->dispatch();
    emit stateChanged();
}

bool ImportController::prepareSheetProfile(std::shared_ptr<const SheetProfileBuilder> builder,
                                           std::filesystem::path name, core::SheetProfile profile,
                                           SheetProfilePublication publication) {
    auto &state = *impl_;
    const auto &current = state.session.document();
    if (!builder || state.stopping || hasWork() || state.session.activeRequest() || name.empty() ||
        (profile.radiusPolicy &&
         !core::validSheetProfileRadiusPolicy(*profile.radiusPolicy, profile.bends)) ||
        !core::validUnfoldSettings(publication.unfold) ||
        !validSheetProfileOrientation(publication.sheetProfileOrientationRadians) ||
        (publication.preferredDieGroove &&
         !core::validPreferredDieGroove(*publication.preferredDieGroove)) ||
        (!publication.unfold.manualK &&
         publication.unfold.material == core::SheetMaterial::Unknown) ||
        (publication.editExisting && (!current || !current->metadata().sheetProfile)))
        return false;
    state.clearRadius();
    state.radiusSourceFlat.reset();
    state.readyRadii.clear();
    state.pending = state.session.beginImport(std::move(name));
    state.profileRequestId = state.pending->id;
    state.pendingProfile =
        Impl::ProfileJob{std::move(builder), std::move(profile), std::move(publication)};
    state.dispatch();
    emit stateChanged();
    return true;
}

bool ImportController::setBendRadiusDraft(std::shared_ptr<const BendRadiusBuilder> builder,
                                          std::span<const std::optional<double>> radiusMm,
                                          std::optional<BendRadiusAxialRelief> relief) {
    auto &state = *impl_;
    const auto &source = state.session.document();
    if (!builder || state.stopping || !source || source->metadata().sheetProfile ||
        state.session.activeRequest() || !state.session.hasPartInputs() ||
        (state.activeRadius && state.activeRadius->inputEdit) ||
        (relief && !finiteRelief(*relief, radiusMm)) ||
        std::ranges::any_of(radiusMm, [](const auto &radius) {
            return radius && (!std::isfinite(*radius) || *radius <= 0.);
        }))
        return false;
    const auto &recipe = source->metadata().appliedBendRadius;
    const auto &original = recipe ? recipe->source : source;
    if (!original || radiusMm.empty() ||
        radiusMm.size() != original->metadata().bendAnalysis.bends.size() ||
        (!recipe && std::ranges::none_of(radiusMm, [](const auto &r) { return r.has_value(); })))
        return false;

    const auto snapshot = state.currentRadiusSource();
    Impl::RadiusKey key{original,
                        std::move(builder),
                        snapshot.flat,
                        {radiusMm.begin(), radiusMm.end()},
                        std::move(relief)};
    if (state.radiusDraft && state.radiusDraft->source == snapshot && state.radiusDraft->key == key)
        return true;
    auto &draft = state.radiusDraft.emplace(Impl::RadiusDraft{snapshot, std::move(key), {}});
    if (state.pendingRadius && !draft.matches(*state.pendingRadius))
        state.pendingRadius.reset();
    const auto cached = std::ranges::find(state.readyRadii, draft.key, &Impl::ReadyRadius::key);
    if (cached != state.readyRadii.end() && cached->variant.document != source) {
        draft.result = cached->variant;
        std::rotate(cached, cached + 1, state.readyRadii.end());
        // A ready result needs no debounce. Stop work for the abandoned radii.
        if (state.activeRadius && !draft.matches(*state.activeRadius))
            state.activeRadius->stop.request_stop();
    }
    emit stateChanged();
    return true;
}

bool ImportController::prepareBendRadiusVariant() {
    auto &state = *impl_;
    auto &draft = state.radiusDraft;
    if (!draft || !state.currentRadiusSource(draft->source) ||
        (hasWork() && (!state.activeRadius || state.activeRadius->inputEdit)))
        return false;
    if ((draft->result && std::holds_alternative<BendRadiusVariant>(*draft->result)) ||
        (state.pendingRadius && draft->matches(*state.pendingRadius)) ||
        (state.activeRadius && draft->matches(*state.activeRadius)))
        return true;

    if (state.activeRadius)
        state.activeRadius->stop.request_stop();
    draft->result.reset();
    state.pendingRadius = Impl::RadiusJob{draft->source, draft->key, {}, {}};
    state.dispatchRadius();
    emit stateChanged();
    return true;
}

void ImportController::setBendRadiusBuilder(std::shared_ptr<const BendRadiusBuilder> builder) {
    impl_->radiusBuilder = std::move(builder);
}

bool ImportController::isPreparingBendRadiusVariant() const {
    return impl_->pendingRadius ||
           (impl_->activeRadius && !impl_->activeRadius->stop.stop_requested());
}

const std::optional<BendRadiusResult> &ImportController::bendRadiusProposal() const {
    static const std::optional<BendRadiusResult> empty;
    const auto &state = *impl_;
    if (state.radiusDraft && state.currentRadiusSource(state.radiusDraft->source))
        return state.radiusDraft->result;
    return empty;
}

bool ImportController::applyBendRadiusVariant() {
    auto &state = *impl_;
    const auto &proposal = bendRadiusProposal();
    const auto *variant = proposal ? std::get_if<BendRadiusVariant>(&*proposal) : nullptr;
    if (hasWork() || !variant)
        return false;

    const auto error = state.publishRadiusVariant(*variant, state.session);
    if (!error.isEmpty()) {
        const auto &key = state.radiusDraft->key;
        std::erase_if(state.readyRadii, [&](const auto &entry) { return entry.key == key; });
        state.radiusDraft->result =
            ImportError{ImportErrorCode::PresentationFailed, error.toStdString(), {}};
    }
    emit stateChanged();
    return error.isEmpty();
}

QString ImportController::Impl::publishRadiusVariant(const BendRadiusVariant &variant,
                                                     DocumentSession updated) {
    if (!updated.applyBendRadiusVariant(updated.revision(), updated.editRevision(),
                                        variant.document))
        return QStringLiteral("Не удалось применить вариант детали.");
    QString error;
    try {
        error = presenter(variant.document, updated.revision());
    } catch (const std::exception &failure) {
        error = QString::fromStdString(failure.what());
    } catch (...) {
        error = QStringLiteral("Не удалось показать изменённую деталь.");
    }
    if (!error.isEmpty())
        return error;

    auto computed = variant.flat;
    session = std::move(updated);
    clearRadius();
    discardRouteCache();
    invalidateRoute();
    invalidatePreview();
    invalidateDrawing();
    invalidateFlat();
    flat = std::move(computed);
    flatRequest = currentFlatRequest();
    writeError.clear();
    return {};
}

void ImportController::cancelBendRadiusDraft() {
    auto &state = *impl_;
    if (state.stopping || !state.radiusDraft)
        return;
    state.clearRadius();
    emit stateChanged();
}

bool ImportController::isBendRadiusEditing() const {
    const auto &state = *impl_;
    return state.radiusDraft || (state.activeRadius && state.activeRadius->inputEdit) ||
           (state.pendingRadius && state.pendingRadius->inputEdit);
}

bool ImportController::setSheetProfileOrientationRadians(double radians) {
    if (impl_->stopping || !impl_->session.setSheetProfileOrientationRadians(radians))
        return false;
    emit stateChanged();
    return true;
}

bool ImportController::setSheetProfileRadiusPolicy(core::SheetProfileRadiusPolicy policy) {
    if (impl_->stopping || hasWork() ||
        !impl_->session.setSheetProfileRadiusPolicy(std::move(policy)))
        return false;
    emit stateChanged();
    return true;
}

bool ImportController::setPreferredDieGroove(std::optional<core::PreferredDieGroove> preference) {
    if (impl_->stopping || hasWork() ||
        !impl_->session.setPreferredDieGroove(std::move(preference)))
        return false;
    emit stateChanged();
    return true;
}

void ImportController::cancel() {
    if (impl_->profileRequestId) {
        impl_->stop.request_stop();
        impl_->profileRequestId.reset();
        impl_->pendingProfile.reset();
        impl_->pending.reset();
        impl_->session.cancel();
        emit stateChanged();
        return;
    }
    if (impl_->session.activeRequest()) {
        cancelDocumentWork();
        return;
    }
    if (impl_->activeRadius || (impl_->radiusDraft && !hasWork())) {
        if (impl_->clearRadius())
            emit stateChanged();
        return;
    }
    if (impl_->routeTask == Impl::RouteTask::CheckPlacement) {
        impl_->stop.request_stop();
        return;
    }
    if (impl_->runningDraft || impl_->pendingDraft) {
        impl_->invalidateDraft();
        emit stateChanged();
        return;
    }
    cancelDocumentWork();
}

void ImportController::cancelDocumentWork() {
    impl_->stop.request_stop();
    impl_->clearRadius();
    impl_->discardRouteCache();
    impl_->invalidateRoute();
    impl_->invalidateFlat();
    impl_->invalidatePreview();
    impl_->invalidateDrawing();
    ++impl_->saveId;
    impl_->writeError.clear();
    impl_->pending.reset();
    impl_->pendingProfile.reset();
    impl_->profileRequestId.reset();
    impl_->session.cancel();
    emit stateChanged();
}

void ImportController::closeDocument() {
    impl_->radiusSourceFlat.reset();
    impl_->readyRadii.clear();
    impl_->invalidateFlat();
    cancelDocumentWork();
    impl_->presenter({}, impl_->session.revision() + 1);
    impl_->session.close();
    emit stateChanged();
}

void ImportController::shutdown() {
    if (impl_->stopping) {
        return;
    }
    impl_->stopping = true;
    impl_->clearRadius();
    impl_->radiusSourceFlat.reset();
    impl_->readyRadii.clear();
    impl_->cancelPrefetch();
    impl_->cancelFlatJob();
    impl_->stop.request_stop();
    impl_->pending.reset();
    impl_->pendingProfile.reset();
    impl_->profileRequestId.reset();
    impl_->session.cancel();
    // No terminate(): a non-interruptible OCCT call must finish before its dependencies die.
    impl_->thread.quit();
    impl_->thread.wait();
    impl_->activePrefetch.reset();
    impl_->discardRouteCache();
}

const DocumentSession &ImportController::session() const {
    return impl_->session;
}

bool ImportController::hasWork() const {
    return impl_->running || impl_->pending.has_value() || impl_->pendingDraft.has_value() ||
           impl_->preparingDrawing || isPreparingFlatPattern();
}

bool ImportController::prepareToolProfile(ToolProfileInput input,
                                          std::shared_ptr<const ToolProfileImporter> importer,
                                          std::function<void(ToolProfileResult)> completion) {
    if (impl_->stopping || hasWork() || !importer || !completion)
        return false;
    auto *s = impl_.get();
    const auto id = ++s->toolProfileId;
    s->beginForeground();
    const auto stop = s->stop.get_token();
    s->running = s->preparingToolProfile = true;
    QMetaObject::invokeMethod(
        s->worker,
        [s, id, input = std::move(input), importer = std::move(importer),
         completion = std::move(completion), stop]() mutable {
            ToolProfileResult result = ToolProfileError{"Импорт отменён."};
            try {
                if (!stop.stop_requested())
                    result = importer->run(input, stop);
            } catch (...) {
                result = ToolProfileError{"Не удалось обработать сечение инструмента."};
            }
            QMetaObject::invokeMethod(
                s->owner,
                [s, id, stop, result = std::move(result),
                 completion = std::move(completion)]() mutable {
                    s->running = s->preparingToolProfile = false;
                    if (s->stopping)
                        return;
                    if (id == s->toolProfileId)
                        completion(stop.stop_requested()
                                       ? ToolProfileResult{ToolProfileError{"Обработка отменена."}}
                                       : std::move(result));
                    s->dispatch();
                    emit s->owner->stateChanged();
                },
                Qt::QueuedConnection);
        },
        Qt::QueuedConnection);
    emit stateChanged();
    return true;
}
void ImportController::cancelToolProfile() {
    if (impl_->preparingToolProfile) {
        ++impl_->toolProfileId;
        impl_->stop.request_stop();
    }
}

ThicknessValidation ImportController::setManualThickness(double valueMm) {
    const auto &session = impl_->session;
    const auto &document = session.document();
    if (document && document->metadata().appliedBendRadius &&
        document->metadata().appliedBendRadius->mode == BendRadiusCutoutMode::NominalCircles) {
        const auto validation = validateThickness(valueMm, document->metadata().thickness);
        if (validation != ThicknessValidation::Invalid &&
            validation != ThicknessValidation::ConflictsWithGeometry &&
            !setPartInputs(session.revision(), session.editRevision(), valueMm,
                           session.unfoldSettings()))
            return ThicknessValidation::Invalid;
        return validation;
    }
    const auto before = impl_->session.editRevision();
    const auto result = impl_->session.setManualThickness(valueMm);
    if (before != impl_->session.editRevision()) {
        impl_->clearRadius();
        impl_->invalidateRoute();
        impl_->invalidateFlat();
        impl_->invalidatePreview();
        impl_->invalidateDrawing();
    }
    emit stateChanged();
    return result;
}
void ImportController::useAutomaticThickness() {
    const auto &session = impl_->session;
    const auto &document = session.document();
    if (document && document->metadata().appliedBendRadius &&
        document->metadata().appliedBendRadius->mode == BendRadiusCutoutMode::NominalCircles) {
        setPartInputs(session.revision(), session.editRevision(), std::nullopt,
                      session.unfoldSettings());
        return;
    }
    const auto before = impl_->session.editRevision();
    impl_->session.useAutomaticThickness();
    if (before != impl_->session.editRevision()) {
        impl_->clearRadius();
        impl_->invalidateRoute();
        impl_->invalidateFlat();
        impl_->invalidatePreview();
        impl_->invalidateDrawing();
    }
    emit stateChanged();
}
bool ImportController::setBendReview(std::size_t recognizedIndex, BendReview review) {
    return setBendReview(std::span(&recognizedIndex, 1), review);
}
bool ImportController::setBendReview(std::span<const std::size_t> zones, BendReview review) {
    if (impl_->stopping || hasWork() || zones.empty()) {
        return false;
    }
    const auto before = impl_->session.editRevision();
    auto candidate = impl_->session;
    for (const auto index : zones)
        if (!candidate.setBendReview(index, review))
            return false;
    if (before != candidate.editRevision()) {
        impl_->session = std::move(candidate);
        impl_->invalidateRoute();
        impl_->invalidatePreview();
    }
    emit stateChanged();
    return true;
}
bool ImportController::setBendTools(std::size_t recognizedIndex,
                                    std::optional<core::PressTools> tools) {
    if (impl_->stopping || hasWork()) {
        return false;
    }
    const auto before = impl_->session.editRevision();
    const bool result = impl_->session.setBendTools(recognizedIndex, tools);
    if (before != impl_->session.editRevision()) {
        impl_->invalidateRoute();
        impl_->invalidatePreview();
    }
    emit stateChanged();
    return result;
}
bool ImportController::setBendToolAssignment(std::size_t index, core::ToolAssignment assignment) {
    if (impl_->stopping || hasWork()) {
        return false;
    }
    const auto before = impl_->session.editRevision();
    const bool result = impl_->session.setBendToolAssignment(index, std::move(assignment));
    if (before != impl_->session.editRevision()) {
        impl_->invalidateRoute();
        impl_->invalidatePreview();
    }
    emit stateChanged();
    return result;
}
bool ImportController::setBendWorkpieceOrientation(std::size_t index, bool reversed) {
    if (impl_->stopping || hasWork())
        return false;
    const auto before = impl_->session.editRevision();
    const bool result = impl_->session.setBendWorkpieceOrientation(index, reversed);
    if (before != impl_->session.editRevision()) {
        impl_->invalidateRoute();
        impl_->invalidatePreview();
    }
    emit stateChanged();
    return result;
}
bool ImportController::setBendToolAssignments(
    const std::vector<application::BendToolUpdate> &updates) {
    if (impl_->stopping || hasWork())
        return false;
    const auto before = impl_->session.editRevision();
    if (!impl_->session.setBendToolAssignments(updates))
        return false;
    if (before != impl_->session.editRevision()) {
        impl_->invalidateRoute();
        impl_->invalidatePreview();
        emit stateChanged();
    }
    return true;
}
bool ImportController::setAllBendPunchOrientations(
    bool reversed, std::optional<core::PressTools> sharedTools,
    std::optional<core::ToolAssignment> sharedAssignment) {
    if (impl_->stopping || hasWork() || !impl_->session.document())
        return false;
    auto candidate = impl_->session;
    const auto before = candidate.editRevision();
    bool assigned = false;
    for (const auto index : candidate.orderedBends()) {
        const auto *entry = candidate.bend(index);
        if (!entry || !included(entry->review))
            continue;
        auto assignment = sharedAssignment ? sharedAssignment
                          : sharedTools    ? std::nullopt
                                           : entry->catalogTools;
        auto tools = assignment    ? core::toolParameters(*assignment)
                     : sharedTools ? sharedTools
                                   : entry->tools;
        if (!tools) {
            if (assignment || sharedTools)
                return false;
            continue; // Unassigned bends remain unassigned.
        }
        assigned = true;
        const bool changed = tools->punchReversed != reversed;
        tools->punchReversed = reversed;
        if (changed && tools->machineModel == core::MachineModel::DemoPressV1)
            tools->machineModel = core::MachineModel::DemoPressV2;
        if (assignment) {
            assignment->punchReversed = reversed;
            assignment->machineModel = tools->machineModel;
        }
        if (assignment ? !candidate.setBendToolAssignment(index, std::move(*assignment))
                       : !candidate.setBendTools(index, *tools))
            return false;
    }
    if (!assigned)
        return false;
    if (before != candidate.editRevision()) {
        impl_->session = std::move(candidate);
        impl_->invalidateRoute();
        impl_->invalidatePreview();
        emit stateChanged();
    }
    return true;
}
bool ImportController::setBendTarget(std::size_t recognizedIndex,
                                     std::optional<core::BendTarget> target) {
    return setBendTarget(std::span(&recognizedIndex, 1), target);
}
bool ImportController::setBendTarget(std::span<const std::size_t> zones,
                                     std::optional<core::BendTarget> target) {
    if (impl_->stopping || hasWork() || zones.empty()) {
        return false;
    }
    const auto before = impl_->session.editRevision();
    auto candidate = impl_->session;
    for (const auto index : zones)
        if (!candidate.setBendTarget(index, target))
            return false;
    if (before != candidate.editRevision()) {
        impl_->session = std::move(candidate);
        impl_->invalidateRoute();
        impl_->invalidatePreview();
    }
    emit stateChanged();
    return true;
}
bool ImportController::isSaving() const {
    return impl_->saving;
}
QString ImportController::saveError() const {
    return impl_->writeError;
}
bool ImportController::setDrawingSettings(std::uint64_t revision, ProjectDrawingSettings settings) {
    if (impl_->stopping || !impl_->session.setDrawingSettings(revision, std::move(settings)))
        return false;
    QMetaObject::invokeMethod(this, [this] { emit stateChanged(); }, Qt::QueuedConnection);
    return true;
}

bool ImportController::setPartQuantity(std::uint64_t revision, int quantity) {
    if (impl_->stopping || isPreparingBendRadiusVariant() ||
        !impl_->session.setPartQuantity(revision, quantity))
        return false;
    QMetaObject::invokeMethod(this, [this] { emit stateChanged(); }, Qt::QueuedConnection);
    return true;
}

bool ImportController::setPartMaterialGrade(std::uint64_t revision, std::string grade) {
    if (impl_->stopping || isPreparingBendRadiusVariant() ||
        !impl_->session.setPartMaterialGrade(revision, std::move(grade)))
        return false;
    QMetaObject::invokeMethod(this, [this] { emit stateChanged(); }, Qt::QueuedConnection);
    return true;
}

void ImportController::saveProject(std::filesystem::path path,
                                   std::shared_ptr<const ProjectWriter> writer) {
    if (impl_->stopping || hasWork() || isBendRadiusEditing() || !impl_->session.document() ||
        !writer) {
        return;
    }
    auto *state = impl_.get();
    const auto document = state->session.document();
    const auto manual = state->session.manualThicknessMm();
    const auto unfold = state->session.unfoldSettings();
    const auto bends = state->session.bends();
    const auto drawing = state->session.drawingSettings();
    const ProjectDxf dxf{dxfFlatPattern(), state->dxf.exported};
    const auto sheetProfileOrientationRadians = state->session.sheetProfileOrientationRadians();
    const auto sheetProfileRadiusPolicy = state->session.sheetProfileRadiusPolicy();
    const auto preferredDieGroove = state->session.preferredDieGroove();
    const auto drawingRevision = state->session.drawingRevision();
    const auto revision = state->session.editRevision();
    const auto id = ++state->saveId;
    state->beginForeground();
    const auto stop = state->stop.get_token();
    state->running = true;
    state->saving = true;
    state->writeError.clear();
    QMetaObject::invokeMethod(
        state->worker,
        [state, document, manual, unfold, bends, drawing, dxf, sheetProfileOrientationRadians,
         preferredDieGroove, sheetProfileRadiusPolicy, drawingRevision, revision, id, stop,
         path = std::move(path), writer = std::move(writer)] {
            std::optional<std::string> error;
            try {
                error = writer->save(path, *document, manual, bends, stop, unfold, drawing, dxf,
                                     sheetProfileOrientationRadians, preferredDieGroove,
                                     sheetProfileRadiusPolicy);
            } catch (const std::exception &failure) {
                error = failure.what();
            } catch (...) {
                error = "Unknown project save exception";
            }
            QMetaObject::invokeMethod(
                state->owner,
                [state, revision, drawingRevision, sheetProfileRadiusPolicy, id, path, error] {
                    state->running = false;
                    state->saving = false;
                    if (state->stopping) {
                        return;
                    }
                    if (id == state->saveId) {
                        if (error) {
                            state->writeError = QString::fromStdString(*error);
                        } else if (state->session.drawingRevision() == drawingRevision &&
                                   state->session.sheetProfileRadiusPolicy() ==
                                       sheetProfileRadiusPolicy) {
                            state->session.markSaved(revision, path);
                        }
                    }
                    state->dispatch();
                    emit state->owner->stateChanged();
                },
                Qt::QueuedConnection);
        },
        Qt::QueuedConnection);
    emit stateChanged();
}
bool ImportController::prepareBendPreview(std::size_t recognizedIndex, bool fixedSecond,
                                          std::shared_ptr<const SingleBendPreviewBuilder> builder,
                                          BendPreviewMode mode,
                                          std::optional<double> maximumEndSupportLossMm) {
    if (impl_->stopping || hasWork() || !builder || !impl_->session.document() ||
        (maximumEndSupportLossMm && !validEndSupportLimitMm(*maximumEndSupportLossMm))) {
        return false;
    }
    const auto *entry = impl_->session.bend(recognizedIndex);
    if (!entry || !included(entry->review) || !impl_->session.bendTarget(recognizedIndex) ||
        (mode != BendPreviewMode::Kinematic && !entry->tools)) {
        return false;
    }
    const auto &metadata = impl_->session.document()->metadata();
    if (recognizedIndex >= metadata.bendAnalysis.bends.size() ||
        (impl_->session.manualThicknessMm() &&
         std::abs(*impl_->session.manualThicknessMm() -
                  metadata.bendAnalysis.bends[recognizedIndex].thicknessMm) >
             metadata.bendAnalysis.lengthToleranceMm)) {
        return false;
    }
    if (mode != BendPreviewMode::Kinematic && entry->tools &&
        !core::standardAirBendOpening(metadata.bendAnalysis.bends[recognizedIndex].thicknessMm,
                                      entry->tools->openingMm)) {
        impl_->invalidatePreview();
        impl_->previewError = BendPreviewError{BendPreviewErrorCode::NarrowDieOpening,
                                               "V is below the current standard air-bending scope"};
        emit stateChanged();
        return false;
    }
    auto *state = impl_.get();
    state->invalidatePreview();
    if (const auto previous = state->routeBuilder.lock(); previous && previous != builder)
        previous->discardRouteCache();
    state->routeBuilder = builder;
    const bool workpieceReversed =
        mode == BendPreviewMode::Kinematic ? fixedSecond : entry->workpieceReversed;
    const double workpieceOffsetMm =
        mode == BendPreviewMode::Kinematic ? 0 : entry->workpieceOffsetMm;
    const auto id = state->previewId;
    const auto document = state->session.document();
    const auto revision = state->session.revision();
    const auto editRevision = state->session.editRevision();
    const auto target = *state->session.bendTarget(recognizedIndex);
    const auto tools = mode == BendPreviewMode::Kinematic ? std::nullopt : entry->tools;
    const auto assignment = mode == BendPreviewMode::Kinematic ? std::nullopt : entry->catalogTools;
    state->beginForeground();
    const auto stop = state->stop.get_token();
    state->running = true;
    state->preparingPreview = true;
    QMetaObject::invokeMethod(
        state->worker,
        [state, document, revision, editRevision, id, target, recognizedIndex, fixedSecond, stop,
         tools, assignment, mode, maximumEndSupportLossMm, workpieceReversed, workpieceOffsetMm,
         builder = std::move(builder)] {
            BendPreviewResult result =
                BendPreviewError{BendPreviewErrorCode::Cancelled, "Cancelled"};
            try {
                result =
                    mode == BendPreviewMode::ToolMotion
                        ? (assignment
                               ? builder->buildAssignedToolMotion(
                                     document, recognizedIndex, target, *assignment, stop,
                                     maximumEndSupportLossMm, workpieceReversed, workpieceOffsetMm)
                               : builder->buildToolMotion(document, recognizedIndex, target, *tools,
                                                          stop, maximumEndSupportLossMm,
                                                          workpieceReversed, workpieceOffsetMm))
                    : tools
                        ? (assignment
                               ? builder->buildAssignedToolSetup(
                                     document, recognizedIndex, target, *assignment, stop,
                                     maximumEndSupportLossMm, workpieceReversed, workpieceOffsetMm)
                               : builder->buildToolSetup(document, recognizedIndex, target, *tools,
                                                         stop, maximumEndSupportLossMm,
                                                         workpieceReversed, workpieceOffsetMm))
                        : builder->build(document, recognizedIndex, target, fixedSecond, stop);
            } catch (const std::exception &error) {
                result = BendPreviewError{BendPreviewErrorCode::Failed, error.what()};
            } catch (...) {
                result = BendPreviewError{BendPreviewErrorCode::Failed, "Unknown preview failure"};
            }
            QMetaObject::invokeMethod(
                state->owner,
                [state, revision, editRevision, id, mode, maximumEndSupportLossMm,
                 expectedPunch = assignment && assignment->useDrawingGeometry &&
                                 assignment->punch.drawing.has_value(),
                 expectedDie = assignment && assignment->useDrawingGeometry &&
                               assignment->die.drawing.has_value(),
                 expectedMachine = tools ? tools->machineModel : core::MachineModel::None,
                 expectedGauge = tools ? tools->backgauge : std::nullopt,
                 expectedReversed = tools && tools->punchReversed, workpieceReversed,
                 workpieceOffsetMm, result = std::move(result)] {
                    state->running = false;
                    state->preparingPreview = false;
                    if (state->stopping) {
                        return;
                    }
                    if (id == state->previewId && revision == state->session.revision() &&
                        editRevision == state->session.editRevision() &&
                        !state->session.activeRequest()) {
                        if (const auto *preview = std::get_if<BendPreviewPtr>(&result)) {
                            bool matchingMode =
                                *preview && !(*preview)->unverifiedDraft() &&
                                (*preview)->workpieceOffsetMm() == workpieceOffsetMm &&
                                (mode == BendPreviewMode::Kinematic ||
                                 (*preview)->workpieceReversed() == workpieceReversed) &&
                                (*preview)->machineModel() == expectedMachine &&
                                (*preview)->floorChecked() ==
                                    (expectedMachine == core::MachineModel::DemoPressV3) &&
                                (!(*preview)->toolSetup() ||
                                 ((*preview)->toolSetup()->tools.punchReversed ==
                                      expectedReversed &&
                                  (*preview)->toolSetup()->tools.backgauge == expectedGauge)) &&
                                (*preview)->usesDrawingPunch() == expectedPunch &&
                                (*preview)->usesDrawingDie() == expectedDie &&
                                (!expectedGauge ||
                                 ((*preview)->toolSetup() &&
                                  (*preview)->toolSetup()->tools.backgauge == expectedGauge &&
                                  (*preview)->backgauge() &&
                                  (*preview)->backgauge()->setup == *expectedGauge &&
                                  (*preview)->backgauge()->status == BackgaugeStatus::Checked)) &&
                                (mode == BendPreviewMode::ToolSetup
                                     ? (*preview)->toolSetup() && !(*preview)->pressMotion() &&
                                           (*preview)->frameCount() == 1
                                 : mode == BendPreviewMode::ToolMotion
                                     ? (*preview)->toolSetup() && (*preview)->pressMotion() &&
                                           (*preview)->frameCount() >= 2 &&
                                           (*preview)->pressState(0) &&
                                           (*preview)->pressState(0)->phase ==
                                               simulation::PressPhase::Approach &&
                                           (*preview)->pressState((*preview)->frameCount() - 1) &&
                                           (*preview)
                                                   ->pressState((*preview)->frameCount() - 1)
                                                   ->phase == simulation::PressPhase::Retracting &&
                                           (*preview)->punchRetraction() &&
                                           std::isfinite((*preview)->punchRetraction()->liftMm) &&
                                           (*preview)->punchRetraction()->liftMm > 0 &&
                                           std::isfinite(
                                               (*preview)->punchRetraction()->finalClearanceMm) &&
                                           (*preview)->punchRetraction()->finalClearanceMm > 0
                                     : !(*preview)->toolSetup() && !(*preview)->pressMotion() &&
                                           (*preview)->frameCount() >= 2);
                            if (*preview)
                                for (std::size_t f = 0; f < (*preview)->frameCount(); ++f)
                                    matchingMode &= !(*preview)->machineCollisionAtFrame(f);
                            if (*preview)
                                matchingMode &= validEndSupportIntervals(
                                    **preview, maximumEndSupportLossMm,
                                    state->session.document()
                                                ->metadata()
                                                .bendAnalysis.lengthToleranceMm *
                                            4 +
                                        1.e-8);
                            if (matchingMode) {
                                state->preview = *preview;
                            } else {
                                state->previewError = BendPreviewError{
                                    BendPreviewErrorCode::Failed, "Empty or mismatched preview"};
                            }
                        } else if (const auto &error = std::get<BendPreviewError>(result);
                                   error.code != BendPreviewErrorCode::Cancelled) {
                            state->previewError = error;
                            if (error.diagnostic) {
                                const auto count = error.diagnostic->frameCount();
                                const auto last = count ? count - 1 : 0;
                                const bool collision =
                                    (error.code == BendPreviewErrorCode::ToolIntersection &&
                                     error.diagnostic->collisionAtFrame(last)) ||
                                    (error.code == BendPreviewErrorCode::MachineIntersection &&
                                     error.diagnostic->machineCollisionAtFrame(last));
                                bool prefix = count == 1;
                                const auto gauge = error.diagnostic->backgauge();
                                const auto added = gauge ? gauge->addedRetractionPositions : 0;
                                if (count > 1 && added <= 4 && count <= 61 + added &&
                                    mode == BendPreviewMode::ToolMotion &&
                                    error.frameIndex == last && error.diagnostic->pressMotion() &&
                                    !error.diagnostic->punchRetraction()) {
                                    prefix = true;
                                    for (std::size_t f = 0; f < count; ++f)
                                        prefix &= error.diagnostic->pressState(f) &&
                                                  (f == last ||
                                                   (!error.diagnostic->collisionAtFrame(f) &&
                                                    !error.diagnostic->machineCollisionAtFrame(f)));
                                }
                                const bool matchingSupport = validEndSupportIntervals(
                                    *error.diagnostic, maximumEndSupportLossMm,
                                    state->session.document()
                                                ->metadata()
                                                .bendAnalysis.lengthToleranceMm *
                                            4 +
                                        1.e-8);
                                if (!collision || !prefix || !matchingSupport ||
                                    error.diagnostic->workpieceReversed() != workpieceReversed ||
                                    error.diagnostic->workpieceOffsetMm() != workpieceOffsetMm ||
                                    !error.diagnostic->toolSetup() ||
                                    error.diagnostic->machineModel() != expectedMachine ||
                                    error.diagnostic->floorChecked() !=
                                        (expectedMachine == core::MachineModel::DemoPressV3) ||
                                    error.diagnostic->toolSetup()->tools.punchReversed !=
                                        expectedReversed ||
                                    error.diagnostic->toolSetup()->tools.backgauge != expectedGauge)
                                    state->previewError->diagnostic.reset();
                            }
                        }
                    }
                    state->dispatch();
                    emit state->owner->stateChanged();
                },
                Qt::QueuedConnection);
        },
        Qt::QueuedConnection);
    emit stateChanged();
    return true;
}
void ImportController::discardBendPreview() {
    impl_->invalidatePreview();
    emit stateChanged();
}
void ImportController::discardBendRoute() {
    impl_->invalidateRoute();
    emit stateChanged();
}
void ImportController::discardToolChecks() {
    impl_->invalidateRoute();
    impl_->invalidatePreview();
    emit stateChanged();
}
bool ImportController::setBendOrder(const std::vector<std::string> &ids) {
    if (impl_->stopping || impl_->session.activeRequest() || (hasWork() && !impl_->runningDraft))
        return false;
    const auto before = impl_->session.editRevision();
    const bool changed = impl_->session.setBendOrder(ids);
    if (before != impl_->session.editRevision())
        impl_->invalidateRoute();
    emit stateChanged();
    return changed;
}
BendRoutePtr ImportController::bendRoute() const {
    return impl_->routeRevision == impl_->session.revision() &&
                   impl_->routeEditRevision == impl_->session.editRevision()
               ? impl_->route
               : nullptr;
}
std::optional<BendRouteError> ImportController::bendRouteError() const {
    return impl_->routeError;
}
const std::optional<BendRouteError> &ImportController::placementCheckError() const {
    return impl_->placementError;
}
bool ImportController::isPreparingRoute() const {
    return impl_->routeTask != Impl::RouteTask::None;
}
std::optional<BendRouteProgress> ImportController::bendRouteProgress() const {
    return impl_->routeProgress;
}
bool ImportController::isPreparingDraft() const {
    return impl_->runningDraft || impl_->pendingDraft.has_value();
}
const std::optional<RouteDraftPose> &ImportController::routeDraftPose() const {
    return impl_->draftPose;
}
RouteDraftPtr ImportController::routeDraft() const {
    return impl_->draft;
}
std::optional<BendRouteError> ImportController::routeDraftError() const {
    return impl_->draftError;
}
void ImportController::discardRouteDraft() {
    impl_->invalidateDraft();
    emit stateChanged();
}
bool ImportController::editStrokes(std::uint64_t revision, std::uint64_t editRevision,
                                   std::span<const StrokeEdit> edits) {
    auto &session = impl_->session;
    if (impl_->stopping || hasWork() || edits.empty() || session.revision() != revision ||
        session.editRevision() != editRevision)
        return false;
    auto candidate = session;
    for (const auto &edit : edits)
        if (!(edit.setupSource ? candidate.mergeStrokes(edit.zones, *edit.setupSource)
                               : candidate.splitStroke(edit.zones, edit.detached)))
            return false;
    session = std::move(candidate);
    impl_->invalidateRoute();
    impl_->invalidatePreview();
    emit stateChanged();
    return true;
}
bool ImportController::prepareRouteDraft(RouteDraftRequest request,
                                         std::shared_ptr<const SingleBendPreviewBuilder> builder) {
    auto *s = impl_.get();
    if (s->stopping || s->session.activeRequest() || (hasWork() && !s->runningDraft) || !builder ||
        !s->session.document())
        return false;
    const auto &session = s->session;
    const auto indices = session.orderedBends();
    if (request.operations.size() != indices.size() ||
        request.step > session.bendStrokes(indices).size() ||
        indices.size() != session.document()->metadata().bendAnalysis.bends.size())
        return false;
    for (std::size_t i = 0; i < indices.size(); ++i) {
        const auto *entry = session.bend(indices[i]);
        const auto &op = request.operations[i];
        if (!entry || !included(entry->review) || op.bendIndex != indices[i] ||
            op.id != entry->id || op.workpieceReversed != entry->workpieceReversed ||
            op.workpieceOffsetMm != entry->workpieceOffsetMm ||
            op.strokePartition != entry->strokePartition ||
            session.bendTarget(indices[i]) != std::optional{op.target})
            return false;
    }
    request.manualThicknessMm = session.manualThicknessMm();
    const auto previous = s->routeBuilder.lock();
    // Reselecting the current immutable, checked draft needs no worker round-trip.
    if (previous == builder && s->draft && s->draft->source == session.document() &&
        s->draft->request == request) {
        emit stateChanged();
        return true;
    }
    Impl::DraftJob wanted{session.document(), std::move(request),    builder, 0,
                          session.revision(), session.editRevision()};
    const auto sameCurrentJob = [&](const Impl::DraftJob &job) {
        return job.id == s->draftId && Impl::sameDraft(job, wanted);
    };
    if ((s->pendingDraft && sameCurrentJob(*s->pendingDraft)) ||
        (s->runningDraft && !s->stop.stop_requested() && sameCurrentJob(*s->runningDraft)))
        return true;
    s->cancelPrefetch(&wanted);
    if (previous && previous != builder)
        previous->discardRouteCache();
    s->routeBuilder = builder;
    s->invalidateDraft(true);
    s->routeError.reset();
    wanted.id = s->draftId;
    s->pendingDraft = std::move(wanted);
    s->dispatchDraft();
    emit stateChanged();
    return true;
}
bool ImportController::prefetchNextRouteDraft(
    std::shared_ptr<const SingleBendPreviewBuilder> builder) {
    auto *s = impl_.get();
    if (s->stopping || hasWork() || s->activeFlat || !builder || !s->draft ||
        s->routeBuilder.lock() != builder || s->session.activeRequest() ||
        s->draft->source != s->session.document() ||
        s->draft->request.step >=
            routeDraftStrokes(s->draft->request, s->draft->source->metadata().bendAnalysis).size())
        return false;
    auto request = s->draft->request;
    ++request.step;
    Impl::DraftJob job{s->session.document(), std::move(request),       std::move(builder), 0,
                       s->session.revision(), s->session.editRevision()};
    if ((s->activePrefetch && !s->activePrefetch->stop.stop_requested() &&
         Impl::sameDraft(s->activePrefetch->job, job)) ||
        (s->pendingPrefetch && Impl::sameDraft(*s->pendingPrefetch, job)) ||
        (s->completedPrefetch && Impl::sameDraft(s->completedPrefetch->job, job)))
        return true;
    s->cancelPrefetch();
    s->pendingPrefetch = std::move(job);
    s->dispatchPrefetch();
    return true;
}
void ImportController::cancelRouteDraftPrefetch() {
    // A matching warm-up may already be feeding an explicit queued draft request.
    // Only normal invalidation/cancel may abort that foreground prerequisite.
    if (!impl_->runningDraft)
        impl_->cancelPrefetch();
}
bool ImportController::isPrefetchingRouteDraft() const {
    return impl_->activePrefetch || impl_->pendingPrefetch.has_value();
}
bool ImportController::prepareBendRoute(BendRouteRequest request,
                                        std::shared_ptr<const SingleBendPreviewBuilder> builder,
                                        bool keepPreviousPreview) {
    if (impl_->stopping || hasWork() || !builder || !impl_->session.document() ||
        (keepPreviousPreview && (request.automatic || !request.withTools)))
        return false;
    const auto &session = impl_->session;
    if (!prepareBendRouteRequest(session, request))
        return false;
    auto *s = impl_.get();
    s->cancelPrefetch();
    if (const auto previous = s->routeBuilder.lock(); previous && previous != builder)
        previous->discardRouteCache();
    s->routeBuilder = builder;
    s->invalidateRoute(keepPreviousPreview);
    if (!keepPreviousPreview)
        s->invalidatePreview();
    const auto id = s->routeId, revision = session.revision(), edit = session.editRevision();
    const auto document = session.document();
    s->beginForeground();
    const auto stop = s->stop.get_token();
    s->running = true;
    s->routeTask =
        keepPreviousPreview ? Impl::RouteTask::CheckPlacement : Impl::RouteTask::BuildRoute;
    s->routeProgress = BendRouteProgress{};
    struct ProgressGate {
        std::chrono::steady_clock::time_point sent = {};
        std::optional<BendRouteProgress> previous;
    };
    request.onProgress = [owner = QPointer<ImportController>(this), id, revision, edit, stop,
                          gate = std::make_shared<ProgressGate>()](BendRouteProgress progress) {
        if (!owner || stop.stop_requested())
            return;
        const auto now = std::chrono::steady_clock::now();
        if (gate->previous && gate->previous->phase == progress.phase &&
            gate->previous->variant == progress.variant &&
            now - gate->sent < std::chrono::milliseconds(100))
            return;
        gate->previous = progress;
        gate->sent = now;
        QMetaObject::invokeMethod(
            owner,
            [owner, id, revision, edit, stop, progress] {
                if (!owner)
                    return;
                auto *state = owner->impl_.get();
                if (state->routeTask != Impl::RouteTask::None && state->routeId == id &&
                    state->session.revision() == revision &&
                    state->session.editRevision() == edit && !stop.stop_requested()) {
                    state->routeProgress = progress;
                    emit owner->stateChanged();
                }
            },
            Qt::QueuedConnection);
    };
    QMetaObject::invokeMethod(
        s->worker,
        [s, id, revision, edit, document, stop, request = std::move(request), builder,
         keepPreviousPreview]() mutable {
            BendRouteResult result = BendRouteError{BendRouteErrorCode::Cancelled, "Cancelled"};
            try {
                if (!stop.stop_requested())
                    result = builder->buildRoute(document, request, stop);
            } catch (const std::exception &e) {
                result = BendRouteError{BendRouteErrorCode::Failed, e.what()};
            } catch (...) {
                result = BendRouteError{BendRouteErrorCode::Failed, "Unexpected route failure"};
            }
            QMetaObject::invokeMethod(
                s->owner,
                [s, id, revision, edit, stop, request = std::move(request), keepPreviousPreview,
                 result = std::move(result)]() mutable {
                    s->running = false;
                    s->routeTask = Impl::RouteTask::None;
                    if (s->stopping)
                        return;
                    if (id == s->routeId && revision == s->session.revision() &&
                        edit == s->session.editRevision() && !stop.stop_requested() &&
                        !s->session.activeRequest()) {
                        auto &failure = keepPreviousPreview ? s->placementError : s->routeError;
                        if (const auto *route = std::get_if<BendRoutePtr>(&result)) {
                            if (applyBendRouteResult(s->session, std::move(request), *route)) {
                                if (keepPreviousPreview) {
                                    s->invalidateDraft();
                                    s->invalidatePreview();
                                }
                                s->route = *route;
                                s->routeRevision = revision;
                                s->routeEditRevision = s->session.editRevision();
                            } else
                                failure = BendRouteError{BendRouteErrorCode::Failed,
                                                         "Invalid route result"};
                        } else if (const auto &e = std::get<BendRouteError>(result);
                                   e.code != BendRouteErrorCode::Cancelled)
                            failure = e;
                    }
                    s->dispatch();
                    emit s->owner->stateChanged();
                },
                Qt::QueuedConnection);
        },
        Qt::QueuedConnection);
    emit stateChanged();
    return true;
}
BendPreviewPtr ImportController::bendPreview() const {
    return impl_->preview;
}
const std::optional<BendPreviewError> &ImportController::bendPreviewError() const {
    return impl_->previewError;
}
bool ImportController::isPreparingPreview() const {
    return impl_->preparingPreview;
}
} // namespace bending::ui

namespace bending::ui {
bool ImportController::canPrepareDrawing() const {
    const auto &s = *impl_;
    return !s.stopping && !s.running && !s.preparingDrawing && !s.pending && !s.pendingDraft &&
           !s.radiusDraft && s.session.document() && !s.session.activeRequest();
}

bool ImportController::prepareDrawing(
    std::shared_ptr<const application::BendingDrawingBuilder> builder,
    application::DrawingRequest request) {
    if (!builder || !canPrepareDrawing())
        return false;
    auto *state = impl_.get();
    request.manualThicknessMm = state->session.manualThicknessMm();
    request.unfoldSettings = state->session.unfoldSettings();
    const auto document = state->session.document();
    const bool tube = document->metadata().confirmedTubeProfile;
    request.preparedFlatPattern =
        !tube && Impl::shareableWithDrawing(state->flat) ? state->flat : nullptr;
    request.preparedFlatError =
        !tube && !request.preparedFlatPattern ? state->crossBendCutError : std::nullopt;
    if (state->drawing && state->drawingRequest == request &&
        (!request.preparedFlatPattern ||
         state->drawing->preparedFlatPattern == request.preparedFlatPattern) &&
        (!state->activeFlat || state->drawing->preparedFlatPattern ||
         state->drawing->tubeProfile)) {
        emit stateChanged();
        return true;
    }
    state->invalidateDrawing();
    state->drawingRequest = request;
    const auto id = state->drawingId;
    const auto revision = state->session.revision();
    const auto editRevision = state->session.editRevision();
    auto flatJob = state->activeFlat;
    const bool keepApproximatePreview = flatJob && flatJob->request.allowCrossBendCutouts;
    if (flatJob &&
        (keepApproximatePreview || (tube && !flatJob->show) || flatJob->document != document ||
         flatJob->revision != revision || flatJob->request != state->currentFlatRequest() ||
         flatJob->stop.stop_requested()))
        flatJob.reset();
    state->beginForeground(nullptr, bool(flatJob) || keepApproximatePreview);
    const auto stop = state->stop.get_token();
    state->preparingDrawing = true;
    auto submit = [state, builder = std::move(builder), request = std::move(request), id, document,
                   revision, editRevision, stop, tube](const FlatPatternResult *prepared) mutable {
        if (prepared && !tube) {
            if (const auto *flat = std::get_if<FlatPatternPtr>(prepared)) {
                if (Impl::shareableWithDrawing(*flat)) {
                    request.preparedFlatPattern = *flat;
                    request.preparedFlatError.reset();
                }
            } else
                request.preparedFlatError = std::get<FlatPatternError>(*prepared);
        }
        state->running = true;
        QMetaObject::invokeMethod(
            state->worker,
            [state, builder = std::move(builder), request = std::move(request), id, document,
             revision, editRevision, stop] {
                application::DrawingResult result = application::DrawingError{"Cancelled", true};
                if (!stop.stop_requested()) {
                    try {
                        result = builder->build(document, request, stop);
                    } catch (const std::exception &e) {
                        result = application::DrawingError{e.what()};
                    } catch (...) {
                        result = application::DrawingError{"Unexpected drawing failure"};
                    }
                }
                QMetaObject::invokeMethod(
                    state->owner,
                    [state, result = std::move(result), id, revision, editRevision, stop] {
                        state->running = false;
                        state->preparingDrawing = false;
                        if (state->stopping)
                            return;
                        if (!stop.stop_requested() && id == state->drawingId &&
                            revision == state->session.revision() &&
                            editRevision == state->session.editRevision() &&
                            !state->session.activeRequest()) {
                            if (const auto *drawing =
                                    std::get_if<application::BendingDrawingPtr>(&result)) {
                                if (*drawing && application::drawingScale(**drawing)) {
                                    state->drawing = *drawing;
                                    const auto inputs = state->currentFlatRequest();
                                    if (!state->flat && !inputs.allowCrossBendCutouts &&
                                        Impl::shareableWithDrawing(
                                            (*drawing)->preparedFlatPattern) &&
                                        Impl::validFlat((*drawing)->preparedFlatPattern, inputs)) {
                                        state->flat = (*drawing)->preparedFlatPattern;
                                        state->flatRequest = inputs;
                                        state->flatError.reset();
                                        state->crossBendCutError.reset();
                                    } else if (const auto &error = (*drawing)->flatPatternError;
                                               !state->flat && error) {
                                        state->rememberCrossBendCutError(*error);
                                    }
                                } else
                                    state->drawingError =
                                        application::DrawingError{"Invalid drawing snapshot"};
                            } else {
                                state->drawingError = std::get<application::DrawingError>(result);
                            }
                        }
                        state->dispatch();
                        emit state->owner->stateChanged();
                    },
                    Qt::QueuedConnection);
            },
            Qt::QueuedConnection);
    };
    if (flatJob)
        state->drawingAfterFlat = std::move(submit);
    else
        submit(nullptr);
    emit stateChanged();
    return true;
}
application::BendingDrawingPtr ImportController::drawing() const {
    return impl_->drawing;
}
std::optional<application::DrawingError> ImportController::drawingError() const {
    return impl_->drawingError;
}
bool ImportController::isPreparingDrawing() const {
    return impl_->preparingDrawing;
}
void ImportController::cancelDrawing() {
    impl_->invalidateDrawing();
    emit stateChanged();
}
} // namespace bending::ui

namespace bending::ui {
bool ImportController::setPartInputs(std::uint64_t revision, std::uint64_t editRevision,
                                     std::optional<double> manualThicknessMm,
                                     core::UnfoldSettings settings,
                                     std::function<void(QString)> completion,
                                     std::optional<int> quantity,
                                     std::optional<std::string> grade) {
    auto &state = *impl_;
    if (state.stopping || hasWork())
        return false;
    auto updated = state.session;
    if (!updated.setPartInputs(revision, editRevision, manualThicknessMm, settings, quantity,
                               grade))
        return false;
    if (editRevision != updated.editRevision()) {
        const auto &metadata = state.session.document()->metadata();
        const auto &recipe = metadata.appliedBendRadius;
        const auto oldManual = state.session.manualThicknessMm();
        if (recipe && recipe->mode == BendRadiusCutoutMode::NominalCircles) {
            const auto measured = suggestThickness(metadata.thickness);
            const auto oldThickness = oldManual ? oldManual : measured;
            const auto thickness = manualThicknessMm ? manualThicknessMm : measured;
            if (!oldThickness || !thickness)
                return false;
            const bool compensationChanged =
                *oldThickness != *thickness ||
                std::any_of(recipe->radii.begin(), recipe->radii.end(), [&](const auto radius) {
                    return radius &&
                           core::unfoldK(state.session.unfoldSettings(), *radius, *oldThickness) !=
                               core::unfoldK(settings, *radius, *thickness);
                });
            if (compensationChanged) {
                if (!state.radiusBuilder || !recipe->source)
                    return false;
                state.clearRadius();
                state.pendingRadius = Impl::RadiusJob{
                    state.currentRadiusSource(),
                    {recipe->source,
                     state.radiusBuilder,
                     {std::move(settings), manualThicknessMm, false},
                     recipe->radii},
                    {},
                    Impl::RadiusInputEdit{std::move(completion), quantity, std::move(grade)}};
                state.dispatchRadius();
                emit stateChanged();
                return true;
            }
        }
        state.clearRadius();
        state.session = std::move(updated);
        state.invalidateRoute();
        state.invalidateFlat();
        state.invalidateDrawing();
        if (oldManual != state.session.manualThicknessMm())
            state.invalidatePreview();
    } else if (updated.drawingRevision() != state.session.drawingRevision()) {
        state.session = std::move(updated);
    }
    emit stateChanged();
    if (completion)
        completion({});
    return true;
}

bool ImportController::setUnfoldSettings(core::UnfoldSettings settings) {
    if (impl_->stopping || hasWork())
        return false;
    const auto &session = impl_->session;
    const auto &document = session.document();
    if (document && document->metadata().appliedBendRadius &&
        document->metadata().appliedBendRadius->mode == BendRadiusCutoutMode::NominalCircles)
        return setPartInputs(session.revision(), session.editRevision(),
                             session.manualThicknessMm(), std::move(settings));
    const auto before = session.editRevision();
    const bool changed = impl_->session.setUnfoldSettings(settings);
    if (before != impl_->session.editRevision()) {
        impl_->clearRadius();
        impl_->invalidateRoute();
        impl_->invalidateFlat();
        impl_->invalidateDrawing();
    }
    emit stateChanged();
    return changed;
}
std::size_t ImportController::crossBendCutouts() const {
    const auto &error = impl_->crossBendCutError;
    return error ? error->crossBendCutouts : 0;
}
bool ImportController::allowCrossBendCutouts() const {
    return impl_->allowCrossBendCutouts;
}
bool ImportController::setAllowCrossBendCutouts(bool allow) {
    auto &state = *impl_;
    if (state.stopping || hasWork() || state.session.activeRequest() ||
        !state.session.hasPartInputs() || allow == state.allowCrossBendCutouts ||
        (allow && !state.crossBendCutError))
        return false;
    state.clearFlatPreview();
    state.allowCrossBendCutouts = allow;
    emit stateChanged();
    return true;
}
void ImportController::Impl::startFlat(std::shared_ptr<const FlatPatternBuilder> builder,
                                       bool show) {
    cancelPrefetch();
    auto job = std::make_shared<FlatJob>(
        FlatJob{session.document(), currentFlatRequest(), session.revision(), {}, show});
    activeFlat = job;
    flatRequest = job->request;
    flatError.reset();
    QMetaObject::invokeMethod(
        worker,
        [this, job, builder = std::move(builder)] {
            const auto token = job->stop.get_token();
            FlatPatternResult result =
                FlatPatternError{FlatPatternErrorCode::Cancelled, "Cancelled"};
            if (!token.stop_requested()) {
                try {
                    result = builder->build(job->document, job->request, token);
                    if (const auto *pattern = std::get_if<FlatPatternPtr>(&result);
                        pattern && !validFlat(*pattern, job->request))
                        result =
                            FlatPatternError{FlatPatternErrorCode::Failed, "Empty flat pattern"};
                } catch (const std::exception &e) {
                    result = FlatPatternError{FlatPatternErrorCode::Failed, e.what()};
                } catch (...) {
                    result = FlatPatternError{FlatPatternErrorCode::Failed,
                                              "Unexpected flat pattern failure"};
                }
            }
            QMetaObject::invokeMethod(
                owner,
                [this, job, token, result = std::move(result)] {
                    if (stopping || activeFlat != job)
                        return;
                    activeFlat.reset();
                    if (!token.stop_requested() && job->document == session.document() &&
                        job->revision == session.revision() &&
                        job->request == currentFlatRequest() && !session.activeRequest()) {
                        if (const auto *pattern = std::get_if<FlatPatternPtr>(&result)) {
                            flat = *pattern;
                            if (flat->info().cutProfile || !flat->info().ignoredCrossBendCutouts) {
                                crossBendCutError.reset();
                                allowCrossBendCutouts = false;
                            }
                            flatRequest = currentFlatRequest();
                        } else {
                            const auto &error = std::get<FlatPatternError>(result);
                            if (job->show)
                                flatError = error;
                            if (!job->request.allowCrossBendCutouts)
                                rememberCrossBendCutError(error);
                        }
                        if (auto submit = std::exchange(drawingAfterFlat, {}))
                            submit(&result);
                    } else if (drawingAfterFlat) {
                        invalidateDrawing();
                    }
                    dispatch();
                    dispatchPrefetch();
                    emit owner->stateChanged();
                },
                Qt::QueuedConnection);
        },
        Qt::QueuedConnection);
    if (show)
        emit owner->stateChanged();
}

bool ImportController::canPrepareFlatPattern() const {
    const auto &s = *impl_;
    return !s.stopping && s.session.document() && !s.session.activeRequest() &&
           (!hasWork() || s.activeFlat || (s.preparingDrawing && s.flat));
}

bool ImportController::prepareFlatPattern(std::shared_ptr<const FlatPatternBuilder> builder) {
    if (!builder || !canPrepareFlatPattern())
        return false;
    auto *s = impl_.get();
    if (s->flat && s->flatRequest == s->currentFlatRequest()) {
        emit stateChanged();
        return true;
    }
    if (s->activeFlat) {
        s->activeFlat->show = true;
        emit stateChanged();
        return true;
    }
    s->startFlat(std::move(builder), true);
    return true;
}

bool ImportController::prefetchFlatPattern(std::shared_ptr<const FlatPatternBuilder> builder) {
    auto *s = impl_.get();
    if (s->stopping || hasWork() || !builder || s->allowCrossBendCutouts ||
        !s->session.hasPartInputs() || s->session.activeRequest() || s->activeFlat ||
        s->activePrefetch || s->pendingPrefetch || s->flatRequest == s->currentFlatRequest())
        return false;
    const auto &metadata = s->session.document()->metadata();
    const auto &analysis = metadata.bendAnalysis;
    if (metadata.confirmedTubeProfile || analysis.status != BendRecognitionStatus::Completed ||
        analysis.bends.empty())
        return false;
    s->startFlat(std::move(builder), false);
    return true;
}
application::FlatPatternPtr ImportController::flatPattern() const {
    return impl_->flat;
}
application::FlatPatternPtr ImportController::dxfFlatPattern() const {
    const auto &state = *impl_;
    if (state.crossBendCutError)
        return {};
    if (state.flat && state.flat->info().ignoredCrossBendCutouts)
        return state.flat->info().cutProfile ? state.flat : nullptr;
    if (state.dxf.flat)
        return state.dxf.flat;
    if (state.flat && state.flat->info().cutProfile)
        return state.flat;
    return {};
}
const std::optional<application::DxfExportReference> &ImportController::dxfExport() const {
    return impl_->dxf.exported;
}
void ImportController::recordDxfExport(application::DxfExportReference reference) {
    impl_->dxf.exported = std::move(reference);
}
std::optional<application::FlatPatternError> ImportController::flatPatternError() const {
    return impl_->flatError;
}
bool ImportController::isPreparingFlatPattern() const {
    return impl_->activeFlat && impl_->activeFlat->show;
}
} // namespace bending::ui
