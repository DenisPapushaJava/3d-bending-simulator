#include "Backgauge.h"
#include "BendOperation.h"
#include "CadPreview.h"
#include "GeometryCacheInternal.h"
#include "JointBends.h"
#include "RouteDraftCache.h"
#include "RouteDraftGeometry.h"
#include "RouteGeometry.h"
#include "RouteSheetFeatures.h"
#include "RouteState.h"
#include "ShapeVolumeDifference.h"
#include "SheetGeometry.h"
#include "bending/cad/SingleBendPreviewBuilder.h"
#include "bending/cad/occt/DocumentAccess.h"
#include "bending/cad/occt/FlatPatternAccess.h"
#include "bending/cad/occt/PreviewAccess.h"
#include "bending/core/ToolSelection.h"
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS_Compound.hxx>
#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <gp_Lin.hxx>
#include <iomanip>
#include <limits>
#include <list>
#include <map>
#include <mutex>
#include <numbers>
#include <numeric>
#include <set>
#include <sstream>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace bending::cad {
namespace {
using namespace application;
using Mask = std::uint64_t;
static_assert(maximumSheetBends < 64, "Route masks need a wider representation beyond 63 bends");
gp_Pnt point(PointMm p) {
    return {p.x, p.y, p.z};
}
double volume(const TopoDS_Shape &s) {
    GProp_GProps p;
    BRepGProp::VolumeProperties(s, p);
    return std::abs(p.Mass());
}
void check(bool ok, const char *detail) {
    if (!ok)
        throw BendRouteError{BendRouteErrorCode::Unsupported, detail};
}
void cancelled(std::stop_token stop) {
    if (stop.stop_requested())
        throw BendRouteError{BendRouteErrorCode::Cancelled, "Cancelled"};
}
BendRouteError sheetPreparationError(const FlatPatternError &failure) {
    return {.code = failure.code == FlatPatternErrorCode::Cancelled
                        ? BendRouteErrorCode::Cancelled
                        : BendRouteErrorCode::Unsupported,
            .detail = failure.detail,
            .sheetPreparationFailed = failure.code == FlatPatternErrorCode::UnsupportedGeometry};
}
FlatPatternPtr routeFlat(FlatPatternPtr flat, const BendAnalysis &analysis) try {
    const auto &layout = OcctFlatPatternAccess::layout(*flat);
    check(!layout.usesJoinedWallFaces, "Bend route requires the original wall topology");
    check(!layout.hasPresentationOnlyBends, "Bend route requires complete unfolded solids");
    check(layout.bends.size() == analysis.bends.size(),
          "Bend route requires all bend zones to belong to the imported sheet");
    std::vector<std::size_t> parents(layout.walls.size(), layout.walls.size());
    check(!parents.empty(), "Bend route requires a root wall");
    parents.front() = 0;
    for (const auto &link : layout.bends) {
        check(link.child != 0 && parents[link.parent] != parents.size() &&
                  (parents[link.child] == parents.size() || parents[link.child] == link.parent),
              "Bend route requires a tree of wall links");
        parents[link.child] = link.parent;
    }
    check(std::none_of(parents.begin(), parents.end(),
                       [&](auto parent) { return parent == parents.size(); }),
          "Bend route requires connected walls");
    if (layout.bends.size() != layout.walls.size() - 1) {
        std::vector<std::size_t> order, counts(parents.size());
        std::vector<const SheetBendRegion *> links(analysis.bends.size());
        for (const auto &link : layout.bends) {
            order.push_back(link.bendIndex);
            links[link.bendIndex] = &link;
            ++counts[link.child];
        }
        for (const auto &stroke : routeBendStrokes(analysis, order, false)) {
            const auto &primary = *links[stroke.front()];
            const auto child = primary.child;
            check(stroke.size() == counts[child] &&
                      std::all_of(stroke.begin(), stroke.end(),
                                  [&](auto bend) { return links[bend]->child == child; }) &&
                      (stroke.size() == 1 || jointBendEnvelope(analysis, stroke)),
                  "Bend route requires compatible zones on each shared wall link");
            if (stroke.size() == 1)
                continue;
            const auto reference = primary.childAtProgress(.5);
            const auto origin = primary.sectionAxes.Location();
            for (const auto bend : stroke) {
                const auto &link = *links[bend];
                const auto pose = link.childAtProgress(.5);
                check(origin.Transformed(reference).Distance(origin.Transformed(pose)) <=
                              analysis.lengthToleranceMm &&
                          gp_Dir(1, 0, 0).Transformed(reference).Angle(gp_Dir(1, 0, 0).Transformed(
                              pose)) <= analysis.angleToleranceRadians &&
                          gp_Dir(0, 1, 0).Transformed(reference).Angle(
                              gp_Dir(0, 1, 0).Transformed(pose)) <= analysis.angleToleranceRadians,
                      "Shared bend zones disagree on the motion of their wall");
            }
        }
    }
    return flat;
} catch (BendRouteError &error) {
    error.sheetPreparationFailed = error.code == BendRouteErrorCode::Unsupported;
    throw;
}
template <class Op>
TopoDS_Shape boolean(const TopoDS_Shape &a, const TopoDS_Shape &b, double tolerance,
                     std::stop_token stop) {
    cancelled(stop);
    Op op;
    TopTools_ListOfShape arguments, tools;
    arguments.Append(a);
    tools.Append(b);
    op.SetArguments(arguments);
    op.SetTools(tools);
    op.SetNonDestructive(true);
    op.SetRunParallel(false);
    op.SetFuzzyValue(tolerance);
    op.Build();
    cancelled(stop);
    if (!op.IsDone() || op.HasErrors() || !BRepCheck_Analyzer(op.Shape()).IsValid())
        throw BendRouteError{BendRouteErrorCode::Failed, "Route geometry Boolean failed"};
    return op.Shape();
}
TopoDS_Shape moved(const TopoDS_Shape &s, const gp_Trsf &map) {
    return BRepBuilderAPI_Transform(s, map, true).Shape();
}
struct CheckedTransition {
    BendPreviewPtr preview;
    std::size_t rootSide; // Verified by the comparison with the complete predecessor.
};
struct CheckedRouteStep {
    BendRouteStep step;
    std::size_t rootSide;
};
using CheckedTransitionResult = std::variant<CheckedTransition, BendPreviewError>;

std::vector<std::vector<PointMm>> routeLabelAnchors(const SheetLayout &layout,
                                                    const BendAnalysis &analysis, Mask mask,
                                                    const CheckedRouteStep &checked,
                                                    std::stop_token stop) {
    const auto &step = checked.step;
    const auto &preview = *step.preview;
    const auto width = analysis.bends.size();
    auto active = Mask{1} << step.bendIndex;
    for (const auto &member : step.additionalBends)
        active |= Mask{1} << member.bendIndex;
    std::vector<double> progress(width);
    for (std::size_t i = 0; i < width; ++i)
        progress[i] = (mask & (Mask{1} << i)) ? 1. : 0.;
    const auto placement = routePlacement(layout, progress);
    const auto link = std::find_if(layout.bends.begin(), layout.bends.end(), [&](const auto &bend) {
        return bend.bendIndex == step.bendIndex;
    });
    if (link == layout.bends.end())
        return {};
    const auto axes = link->sectionAxes.Transformed(placement.walls[link->parent]);
    const gp_Vec axis(axes.Direction());
    const auto axial = [&](const gp_Pnt &p) { return gp_Vec(axes.Location(), p).Dot(axis); };
    std::vector<gp_Pnt> anchors(width);
    std::vector<std::size_t> walls(layout.walls.size()), sides(width);
    walls[0] = checked.rootSide;
    double low = std::numeric_limits<double>::infinity(), high = -low;
    for (const auto &region : layout.bends) {
        const auto i = region.bendIndex;
        const auto &bend = analysis.bends[i];
        const bool forming = (active & (Mask{1} << i)) != 0;
        sides[i] = walls[region.parent];
        // Once the active edges are cut, every other zone moves with one flange.
        walls[region.child] = forming ? 1 - sides[i] : sides[i];
        const auto &place = placement.bends[i];
        anchors[i] = place(bendLabelPoint(region, bend));
        if (forming) {
            const auto a = axial(place(point(bend.axisStart)));
            const auto b = axial(place(point(bend.axisEnd)));
            low = std::min({low, a, b});
            high = std::max({high, a, b});
        }
    }
    const auto middle = std::midpoint(low, high);
    std::vector<std::vector<PointMm>> frames;
    frames.reserve(preview.frameCount());
    for (std::size_t f = 0; f < preview.frameCount(); ++f) {
        cancelled(stop);
        const auto &frame = OcctPreviewAccess::frame(preview, f);
        if (!frame.dimensions)
            return {};
        const auto &section = *frame.dimensions;
        const auto centre = section.bendMiddle.Translated(section.widthVector * .5);
        const auto frameAxis = axis.Transformed(frame.materialTransforms[checked.rootSide]);
        auto &points = frames.emplace_back();
        points.reserve(width);
        for (std::size_t i = 0; i < width; ++i) {
            const auto p = (active & (Mask{1} << i))
                               ? centre.Translated(frameAxis * (axial(anchors[i]) - middle))
                               : anchors[i].Transformed(frame.materialTransforms[sides[i]]);
            points.push_back({p.X(), p.Y(), p.Z()});
        }
    }
    return frames;
}
struct TransitionInputs {
    RouteOperation operation;
    bool withTools, partialEndSupport;
    std::optional<double> maximumEndSupportLossMm;
    bool manualExtraction = false;
    bool operator==(const TransitionInputs &) const = default;
};
struct TransitionKey {
    Mask mask;
    std::shared_ptr<const TransitionInputs> inputs;
    bool fixedSecond;
    std::vector<std::shared_ptr<const TransitionInputs>> jointInputs = {};
    double axialOffset = 0;
    bool operator==(const TransitionKey &) const = default;
};
struct TransitionHash {
    std::size_t operator()(const TransitionKey &key) const noexcept {
        auto hash = std::hash<Mask>{}(key.mask);
        hash ^= std::hash<std::shared_ptr<const TransitionInputs>>{}(key.inputs) + 0x9e3779b9u +
                (hash << 6) + (hash >> 2);
        hash ^= std::hash<double>{}(key.axialOffset) + 0x9e3779b9u + (hash << 6) + (hash >> 2);
        hash ^= std::hash<bool>{}(key.fixedSecond) + 0x9e3779b9u + (hash << 6) + (hash >> 2);
        for (const auto &member : key.jointInputs)
            hash ^= std::hash<std::shared_ptr<const TransitionInputs>>{}(member) + 0x9e3779b9u +
                    (hash << 6) + (hash >> 2);
        return hash;
    }
};
// Stable list nodes provide LRU eviction; the hash index never scans CAD/profile data.
template <class Value, std::size_t Capacity> class TransitionLru {
    using Entries = std::list<std::pair<TransitionKey, Value>>;
    Entries entries;
    std::unordered_map<TransitionKey, typename Entries::iterator, TransitionHash> index;
    std::size_t limit = Capacity;

    void trim() {
        while (entries.size() > limit) {
            index.erase(entries.back().first);
            entries.pop_back();
        }
    }

  public:
    TransitionLru() = default;
    TransitionLru(const TransitionLru &) = delete;
    TransitionLru &operator=(const TransitionLru &) = delete;
    void setLimit(std::size_t value) {
        limit = std::clamp(value, std::size_t{1}, Capacity);
        trim();
    }
    template <class Predicate> bool any(Predicate matches) const {
        return std::any_of(entries.begin(), entries.end(), matches);
    }
    const Value *peek(const TransitionKey &key) const {
        const auto found = index.find(key);
        return found == index.end() ? nullptr : &found->second->second;
    }
    const Value *find(const TransitionKey &key) {
        const auto found = index.find(key);
        if (found == index.end())
            return nullptr;
        entries.splice(entries.begin(), entries, found->second);
        return &found->second->second;
    }
    template <class Predicate> const Value *findMatching(Predicate predicate) {
        for (auto it = entries.begin(); it != entries.end(); ++it)
            if (predicate(it->first, it->second)) {
                entries.splice(entries.begin(), entries, it);
                return &entries.front().second;
            }
        return nullptr;
    }
    void put(TransitionKey key, Value value) {
        if (const auto found = index.find(key); found != index.end()) {
            found->second->second = std::move(value);
            entries.splice(entries.begin(), entries, found->second);
            return;
        }
        entries.emplace_front(std::move(key), std::move(value));
        try {
            index.emplace(entries.front().first, entries.begin());
        } catch (...) {
            entries.pop_front();
            throw;
        }
        trim();
    }
};
struct CacheData {
    DocumentPtr source;
    std::optional<double> thickness;
    FlatPatternPtr flat;
    std::optional<std::vector<ReverseTabHint>> reverseTabs;
    std::optional<std::vector<BackgaugeRankingFace>> gaugeFaces;
    std::shared_ptr<const RouteDraftBasis> draftBasis;
    RouteDraftCache drafts;
    std::map<Mask, std::shared_ptr<const RouteState>> states;
    std::list<Mask> stateOrder;
    // Exact inputs are compared once per operation/request and shared by all its state keys.
    std::vector<std::weak_ptr<const TransitionInputs>> inputs;
    // Bound retained motion geometry independently of the supported route size.
    TransitionLru<CheckedTransition, 32> transitions;
    // Null rejection is a success hint. A positive verdict alone cannot publish a cycle.
    TransitionLru<std::optional<BendPreviewError>, 512> verdicts;
    BendWorkpieceReuse workpieces;
    std::mutex mutex;

    std::shared_ptr<const TransitionInputs> intern(TransitionInputs wanted) {
        for (auto it = inputs.begin(); it != inputs.end();) {
            if (auto value = it->lock()) {
                if (*value == wanted)
                    return value;
                ++it;
            } else {
                it = inputs.erase(it);
            }
        }
        auto value = std::make_shared<const TransitionInputs>(std::move(wanted));
        inputs.push_back(value);
        return value;
    }
};
bool stableRejection(BendPreviewErrorCode code) {
    switch (code) {
    case BendPreviewErrorCode::ToolIntersection:
    case BendPreviewErrorCode::MachineIntersection:
    case BendPreviewErrorCode::SheetIntersection:
    case BendPreviewErrorCode::MissingLeftSupport:
    case BendPreviewErrorCode::MissingRightSupport:
    case BendPreviewErrorCode::EndSupportLimitExceeded:
    case BendPreviewErrorCode::SupportNotProven:
    case BendPreviewErrorCode::ToolAngleConflict:
    case BendPreviewErrorCode::NoseTooLarge:
    case BendPreviewErrorCode::NarrowDieOpening:
    case BendPreviewErrorCode::ContactLost:
    case BendPreviewErrorCode::RetractionNotProven:
    case BendPreviewErrorCode::UnsupportedToolGeometry:
    // Memoizes this bounded solver's exact-input answer, not manufacturing impossibility.
    case BendPreviewErrorCode::BackgaugeUnavailable:
        return true;
    default:
        return false;
    }
}
class RouteSearch {
  public:
    using AssemblyPair =
        std::pair<std::optional<core::ToolAssembly>, std::optional<core::ToolAssembly>>;
    struct AssemblyPlans {
        std::shared_ptr<const TransitionInputs> snapshot;
        double required, gap;
        core::PunchAssemblyPlans punch;
        core::SegmentPlan die;
    };
    DocumentPtr source;
    std::shared_ptr<const CadDocument> native;
    FlatPatternPtr flat;
    BendRouteRequest request;
    std::stop_token stop;
    const SheetLayout *layout = nullptr;
    double tolerance = 0, expectedVolume = 0, budget = 0;
    CacheData *cache = nullptr;
    std::vector<std::shared_ptr<const TransitionInputs>> inputs;
    std::vector<std::shared_ptr<const TransitionInputs>> assemblyInputs;
    std::vector<AssemblyPlans> assemblyPlans; // Bounded numeric plans shared by equal stock/length.
    std::optional<AssemblyPair> commonAssemblyOverride;
    std::vector<std::shared_ptr<const TransitionInputs>> commonInputs;
    bool assemblyLimitReached = false;
    bool observedPunchCollision = false;
    std::string windowHint; // Qualified explanation only after a real collision-driven attempt.
    BendRouteStatistics statistics;
    RouteSheetFeatures sheetFeatures;
    std::span<const ReverseTabHint> reverseTabs;
    std::vector<gp_Dir> referenceAxes;
    std::vector<Mask> jointNeighbours;
    std::vector<Mask> requiredStroke;
    std::vector<Mask> partitionStroke;
    Mask earlyStroke = 0, earlyStrokeNeighbours = 0;
    std::vector<double> requiredStrokeLength;
    std::vector<Bnd_Box> wallBounds;
    std::vector<double> wallVolumes;
    struct AccessObstacle {
        std::size_t bend;
        double from, to;
    };
    std::vector<std::vector<AccessObstacle>> accessObstacles;
    bool commonAssemblyPhase = false;
    bool earlyAssemblyOnly = false;
    bool pairedEndPhase = false, originalAssemblyTried = false;
    struct CommonAssemblyBudget {};
    std::size_t phaseCheckLimit = 0;
    unsigned pairedContinuationTimeMs = 0;
    struct ProgressContinuation {
        std::chrono::steady_clock::time_point deadline;
        std::size_t depth = 0;
        std::size_t builds = 0;
        std::optional<TransitionKey> lastConfirmed = {};
    };
    std::optional<ProgressContinuation> progressContinuation;
    struct FeedExtent {
        bool reversed;
        bool majorityInFront = false;
        double frontMm = 0;
        double rearMm = 0;
    };
    struct FeedPreference {
        bool reversed;
        bool singleProbe = false;
    };
    std::map<std::pair<Mask, std::size_t>, FeedExtent> frontPreferences;
    FeedExtent feedExtent(const RoutePlacement &placement, const gp_Trsf &machine,
                          const RecognizedBend &bend, bool preferredReversed) const {
        Bnd_Box box;
        double front = 0, rear = 0, crossing = 0;
        bool materialKnown = true;
        for (std::size_t i = 0; i < wallBounds.size(); ++i) {
            const auto bounds = wallBounds[i].Transformed(machine * placement.walls[i]);
            box.Add(bounds);
            const double amount = wallVolumes[i];
            if (bounds.IsVoid() || bounds.IsOpen() || !std::isfinite(amount) || amount <= 0)
                materialKnown = false;
            else if (bounds.CornerMax().X() <= 0)
                front += amount;
            else if (bounds.CornerMin().X() >= 0)
                rear += amount;
            else
                crossing += amount;
        }
        // Crossing walls could all be on the smaller side. Count that uncertainty in full.
        const bool majority =
            materialKnown && std::abs(front - rear) > crossing + .01 * (front + rear + crossing);
        if (majority)
            preferredReversed = rear > front;
        if (box.IsVoid() || box.IsOpen())
            return {preferredReversed};
        const double frontMm = -box.CornerMin().X(), rearMm = box.CornerMax().X();
        if (!majority && std::abs(frontMm - rearMm) > std::max(.5, bend.thicknessMm))
            preferredReversed = rearMm > frontMm;
        return {preferredReversed, majority, preferredReversed ? rearMm : frontMm,
                preferredReversed ? frontMm : rearMm};
    }
    FeedPreference preferredSide(Mask mask, const RouteOperation &op, Mask removed) {
        if (!request.withTools || !request.allowWorkpieceRotation || !op.tools)
            return {op.workpieceReversed};
        const auto key = std::pair{mask, static_cast<std::size_t>(removed)};
        const bool rankGauge = request.automatic && request.rankCandidates && op.tools->backgauge &&
                               std::has_single_bit(removed) && cache->gaugeFaces &&
                               !cache->gaugeFaces->empty();
        auto cached = frontPreferences.find(key);
        if (!rankGauge && cached != frontPreferences.end())
            return {cached->second.reversed};
        const auto link = std::find_if(layout->bends.begin(), layout->bends.end(),
                                       [&](const auto &b) { return b.bendIndex == op.bendIndex; });
        if (link == layout->bends.end())
            return {op.workpieceReversed};
        std::vector<double> progress(request.operations.size());
        for (std::size_t i = 0; i < progress.size(); ++i)
            progress[i] = !(removed & (Mask{1} << i)) && (mask & (Mask{1} << i)) ? 1. : 0.;
        const auto positions = routePlacement(*layout, progress);
        const auto &b = source->metadata().bendAnalysis.bends[op.bendIndex];
        const auto state = simulation::draftPressState(
            {b.thicknessMm, b.innerRadiusMm, b.angleRadians, b.lengthMm, 1, 1}, *op.tools, 0);
        if (!state)
            return {op.workpieceReversed};
        const auto a = state->section.fixed[0], end = state->section.fixed[1];
        gp_Trsf machine;
        machine.SetDisplacement(link->sectionAxes.Transformed(positions.walls[link->parent]),
                                gp_Ax3(gp_Pnt(a.x, a.y, (op.tools->lengthMm - b.lengthMm) / 2),
                                       gp_Dir(0, 0, 1), gp_Dir(a.x - end.x, a.y - end.y, 0)));
        gp_Trsf turn;
        turn.SetRotation(gp_Ax1(gp_Pnt(0, 0, op.tools->lengthMm / 2), gp_Dir(0, 1, 0)),
                         std::numbers::pi);
        if (referenceAxes[op.bendIndex].Dot(link->sectionAxes.Direction()) < 0)
            machine = turn * machine;
        if (cached == frontPreferences.end())
            cached = frontPreferences
                         .emplace(key, feedExtent(positions, machine, b, op.workpieceReversed))
                         .first;
        const auto &handling = cached->second;
        if (rankGauge) {
            const auto first = backgaugeContactRank(*cache->gaugeFaces, positions.walls, machine,
                                                    *op.tools, b.thicknessMm, stop);
            const auto second =
                backgaugeContactRank(*cache->gaugeFaces, positions.walls, turn * machine, *op.tools,
                                     b.thicknessMm, stop);
            cancelled(stop);
            if (first != second) {
                const bool gaugeSide = second && (!first || *second < *first);
                const auto &handlingGauge = handling.reversed ? second : first;
                if (handling.majorityInFront && handling.reversed != gaugeSide) {
                    if (handlingGauge && handling.frontMm > handling.rearMm)
                        return {handling.reversed};
                    // shortcut: the 2:1 ratio orders unknown contacts until curved outlines have a
                    // hint.
                    if (!handlingGauge && handling.rearMm > 0 &&
                        handling.frontMm >= 2 * handling.rearMm &&
                        handling.rearMm + tolerance >= op.tools->backgauge->xMinMm)
                        return {handling.reversed, true};
                }
                return {gaugeSide};
            }
        }
        return {handling.reversed};
    }
    std::set<Mask> dead;
    std::vector<CheckedRouteStep> reversed;
    std::vector<TransitionKey> reversedKeys;
    struct ConfirmedPath {
        Mask remaining;
        std::vector<CheckedRouteStep> steps;
        std::vector<TransitionKey> keys;
    };
    std::optional<ConfirmedPath> savedPath;
    std::size_t attempts = 0;
    std::string lastFailure;
    std::optional<std::size_t> failedBend;
    std::optional<BendPreviewErrorCode> lastOperationError;
    bool incomplete = false;
    std::chrono::steady_clock::time_point started = std::chrono::steady_clock::now();

    void checkBudget() const {
        cancelled(stop);
        const unsigned timeLimit = pairedEndPhase && !reversed.empty()
                                       ? std::max(request.maximumTimeMs, pairedContinuationTimeMs)
                                       : request.maximumTimeMs;
        const auto now = std::chrono::steady_clock::now();
        // The next new build consumes this credit. Cache hits may still advance the branch.
        const bool mayContinue =
            !commonAssemblyPhase && progressContinuation && progressContinuation->lastConfirmed &&
            progressContinuation->depth <= reversedKeys.size() &&
            progressContinuation->builds == statistics.builtTransitions &&
            now < progressContinuation->deadline &&
            reversedKeys[progressContinuation->depth - 1] == *progressContinuation->lastConfirmed;
        const bool outOfTrialTime = progressContinuation && now >= progressContinuation->deadline;
        if (attempts >= request.maximumChecks || outOfTrialTime ||
            (now - started > std::chrono::milliseconds(timeLimit) && !mayContinue))
            throw BendRouteError{BendRouteErrorCode::SearchLimit,
                                 lastFailure.empty() ? "Route search budget reached" : lastFailure,
                                 failedBend, attempts, lastOperationError};
        if (commonAssemblyPhase && (attempts >= phaseCheckLimit ||
                                    (!pairedEndPhase && !earlyAssemblyOnly &&
                                     std::chrono::steady_clock::now() - started >
                                         std::chrono::milliseconds(request.maximumTimeMs / 2))))
            throw CommonAssemblyBudget{};
    }

    void prepareToolAccess() {
        if (!request.automatic || !request.withTools ||
            (!request.rankToolAccess && !request.preferCommonAssembly && !request.assemblySearch))
            return;
        accessObstacles.resize(inputs.size());
        const auto &bends = source->metadata().bendAnalysis.bends;
        for (const auto &a : layout->bends) {
            cancelled(stop);
            const auto &bend = bends[a.bendIndex];
            const gp_Vec axis(referenceAxes[a.bendIndex]);
            const auto origin = gp_Vec(point(bend.axisStart), point(bend.axisEnd)).Dot(axis) >= 0
                                    ? point(bend.axisStart)
                                    : point(bend.axisEnd);
            for (const auto &b : layout->bends) {
                if (a.bendIndex == b.bendIndex ||
                    referenceAxes[a.bendIndex].IsParallel(
                        referenceAxes[b.bendIndex],
                        source->metadata().bendAnalysis.angleToleranceRadians))
                    continue;
                const auto farWall = adjacentSheetWall(a, b);
                if (!farWall || wallBounds[*farWall].IsVoid() || wallBounds[*farWall].IsOpen())
                    continue;
                const auto &box = wallBounds[*farWall];
                const auto min = box.CornerMin(), max = box.CornerMax();
                double low = std::numeric_limits<double>::infinity(), high = -low;
                for (int corner = 0; corner < 8; ++corner) {
                    const gp_Pnt p(corner & 1 ? max.X() : min.X(), corner & 2 ? max.Y() : min.Y(),
                                   corner & 4 ? max.Z() : min.Z());
                    const double z = gp_Vec(origin, p).Dot(axis);
                    low = std::min(low, z);
                    high = std::max(high, z);
                }
                // The attached wall keeps its projection along the active bend
                // axis when the active bend opens. Read its actual extrema for
                // trimmed fits, where a world-aligned box can consume the gap.
                if (bend.trimmedEnds && mayPlan(a.bendIndex)) {
                    if (const auto span = projectedWallSpan(layout->walls[*farWall].solid, origin,
                                                            referenceAxes[a.bendIndex])) {
                        low = (*span)[0];
                        high = (*span)[1];
                    }
                    cancelled(stop);
                }
                accessObstacles[a.bendIndex].push_back({b.bendIndex, low, high});
            }
        }
    }
    std::optional<std::array<double, 2>> punchWindow(Mask mask, std::size_t bendIndex,
                                                     bool reversedSide = false) const {
        if (accessObstacles.empty())
            return {};
        const double width = source->metadata().bendAnalysis.bends[bendIndex].lengthMm;
        const double open = std::numeric_limits<double>::infinity();
        std::array window{-open, open};
        for (const auto &wall : accessObstacles[bendIndex]) {
            if (!(mask & (Mask{1} << wall.bend)))
                continue;
            if (wall.to < width / 2)
                window[0] = std::max(window[0], wall.to);
            else if (wall.from > width / 2)
                window[1] = std::min(window[1], wall.from);
        }
        if (!std::isfinite(window[0]) && !std::isfinite(window[1]))
            return {};
        if (reversedSide)
            window = {width - window[1], width - window[0]};
        return window;
    }
    std::optional<std::array<double, 2>> requiredMaterial(std::size_t index,
                                                          bool reversedSide) const {
        const auto &bend = source->metadata().bendAnalysis.bends[index];
        auto core = trimmedAxialCore(bend);
        if (!core || !allowsShortToolEndSupport(request.allowPartialEndSupport,
                                                request.maximumEndSupportLossMm))
            return {};
        const double width = bend.lengthMm;
        const gp_Vec axis(point(bend.axisStart), point(bend.axisEnd));
        if ((axis.Dot(gp_Vec(referenceAxes[index])) < 0) != reversedSide)
            *core = {width - (*core)[1], width - (*core)[0]};
        if (const auto limit = request.maximumEndSupportLossMm) {
            (*core)[0] = std::min((*core)[0], *limit);
            (*core)[1] = std::max((*core)[1], width - *limit);
        }
        return core;
    }
    double toolAccessRisk(Mask mask, const RouteOperation &op) const {
        if (accessObstacles.empty() || !op.tools)
            return 0;
        const auto &bend = source->metadata().bendAnalysis.bends[op.bendIndex];
        const double length = bend.lengthMm;
        const double punch = core::punchLengthMm(*op.tools), die = op.tools->lengthMm;
        if (std::max(punch, die) <= length + tolerance)
            return 0;
        const double half = request.allowAxialPlacement
                                ? std::max(0., axialPlacementHalfRange(*op.tools, length))
                                : 0;
        double best = std::numeric_limits<double>::infinity();
        for (const double offset : {-half, half, 0.}) {
            double risk = 0;
            for (const auto &obstacle : accessObstacles[op.bendIndex]) {
                if (!(mask & (Mask{1} << obstacle.bend)))
                    continue;
                for (const double span : {punch, die}) {
                    const double extra = std::max(0., span - length);
                    const double from = (length - span) / 2 - offset;
                    const double to = (length + span) / 2 - offset;
                    const double overlap =
                        std::max(0., std::min(to, obstacle.to) - std::max(from, obstacle.from));
                    risk += extra / length * overlap /
                            std::max(bend.thicknessMm, obstacle.to - obstacle.from);
                }
            }
            best = std::min(best, risk);
        }
        return best; // Bounding intervals rank candidates only; overlap proves no collision.
    }
    double commonRequiredLength() const {
        double required = 0;
        const auto &flatBends = flat->info().bends;
        for (const auto &a : flatBends) {
            const auto line = a.centreLine();
            const auto origin = point(line[0]);
            const gp_Vec axis(gp_Dir(gp_Vec(origin, point(line[1]))));
            double low = 0, high = a.lengthMm();
            for (const auto &b : flatBends)
                if (jointNeighbours[a.bendIndex] & (Mask{1} << b.bendIndex))
                    for (const auto p : b.centreLine()) {
                        const double z = gp_Vec(origin, point(p)).Dot(axis);
                        low = std::min(low, z);
                        high = std::max(high, z);
                    }
            required = std::max(required, high - low);
        }
        return required;
    }
    void resetRestrictedPath() {
        dead.clear();
        reversed.clear();
        reversedKeys.clear();
        frontPreferences.clear();
        incomplete = false;
        lastFailure.clear();
        lastOperationError.reset();
        failedBend.reset();
    }
    void rememberConfirmedPath() {
        if (earlyAssemblyOnly || !request.continueAfterProgress || !request.reuseCalculations ||
            reversed.empty())
            return;
        const auto &last = reversed.back().step;
        Mask remaining = reversedKeys.back().mask & ~(Mask{1} << last.bendIndex);
        for (const auto &member : last.additionalBends)
            remaining &= ~(Mask{1} << member.bendIndex);
        if (!savedPath || std::popcount(remaining) < std::popcount(savedPath->remaining))
            savedPath = ConfirmedPath{remaining, std::move(reversed), std::move(reversedKeys)};
    }
    bool resumeConfirmedPath(ConfirmedPath path) {
        // The carried transitions already contain the exact tools, poses and frames.
        reversed = std::move(path.steps);
        reversedKeys = std::move(path.keys);
        if (search(path.remaining))
            return true;
        resetRestrictedPath();
        return false;
    }
    bool searchUnrestricted(Mask full) {
        auto path = std::exchange(savedPath, std::nullopt);
        return (path && resumeConfirmedPath(std::move(*path))) || search(full);
    }
    void prepareEarlyStroke() {
        if (!request.automatic || !request.withTools || !request.assemblySearch ||
            request.assemblySearch->compactOnly || !request.rankCandidates ||
            !request.rankToolAccess || !request.allowJointBends || !request.preferCommonAssembly)
            return;
        const auto &analysis = native->metadata().bendAnalysis;
        Mask examined = 0;
        for (const auto &link : layout->bends) {
            cancelled(stop);
            const auto index = link.bendIndex;
            const auto id = analysis.bends[index].interruptedStroke;
            if (!id || requiredStroke[index] || partitionStroke[index] ||
                (examined & (Mask{1} << index)))
                continue;
            Mask members = 0;
            for (const auto &other : layout->bends) {
                const auto i = other.bendIndex;
                if (other.parent == link.parent && !requiredStroke[i] && !partitionStroke[i] &&
                    analysis.bends[i].interruptedStroke == id)
                    members |= Mask{1} << i;
            }
            examined |= members;
            if (std::popcount(members) < 2 ||
                std::any_of(reverseTabs.begin(), reverseTabs.end(), [&](const auto &hint) {
                    return (hint.neighbours & members) == hint.neighbours;
                }))
                continue;

            Mask connected = members;
            Mask pending = members;
            while (pending) {
                const auto i = static_cast<std::size_t>(std::countr_zero(pending));
                pending &= pending - 1;
                for (Mask adjacent = sheetFeatures.neighbours[i] & ~connected; adjacent;
                     adjacent &= adjacent - 1) {
                    const auto j = static_cast<std::size_t>(std::countr_zero(adjacent));
                    if (referenceAxes[index].IsParallel(referenceAxes[j],
                                                        analysis.angleToleranceRadians)) {
                        const Mask bit = Mask{1} << j;
                        connected |= bit;
                        pending |= bit;
                    }
                }
            }
            const Mask neighbours = connected & ~members;
            if (!neighbours)
                continue;
            earlyStroke = members;
            earlyStrokeNeighbours = neighbours;
            return; // One ordering hint per tool variant, within the existing common pass.
        }
    }
    bool tryCommonAssembly(Mask full) {
        if (!request.preferCommonAssembly || !request.automatic || !request.withTools ||
            !request.assemblySearch || request.assemblySearch->compactOnly ||
            accessObstacles.empty() || request.operations.size() < 2)
            return false;
        const auto &first = request.operations.front();
        if (!first.assignment || !first.assignment->punchAssembly ||
            !first.assignment->dieAssembly || !first.assignment->punch.segments ||
            !first.assignment->die.segments ||
            std::any_of(
                request.operations.begin(), request.operations.end(),
                [&](const auto &op) {
                    return op.assignment != first.assignment || !op.tools ||
                           core::punchLengthMm(*op.tools) + tolerance <
                               source->metadata().bendAnalysis.bends[op.bendIndex].lengthMm ||
                           op.tools->lengthMm + tolerance <
                               source->metadata().bendAnalysis.bends[op.bendIndex].lengthMm;
                }) ||
            (earlyAssemblyOnly && !earlyStroke) ||
            (!earlyStroke &&
             std::none_of(request.operations.begin(), request.operations.end(),
                          [&](const auto &op) { return toolAccessRisk(full, op) > 0; })))
            return false;
        // Include the whole potential joint stroke, never only its longest member.
        if (commonRequiredLength() >
            std::min(core::punchLengthMm(*first.tools), first.tools->lengthMm) + tolerance)
            return false;
        const auto quota =
            std::min(earlyAssemblyOnly ? request.maximumChecks : request.maximumChecks / 3,
                     request.operations.size() * 2);
        if (quota < request.operations.size())
            return false;
        phaseCheckLimit = attempts + quota;
        originalAssemblyTried = commonAssemblyPhase = true;
        ++statistics.commonAssemblyPasses;
        const auto before = attempts;
        try {
            if (search(full)) {
                statistics.commonAssemblyChecks += attempts - before;
                statistics.usedCommonAssembly = true;
                commonAssemblyPhase = false;
                return true;
            }
        } catch (const CommonAssemblyBudget &) {
            rememberConfirmedPath();
        } catch (...) {
            statistics.commonAssemblyChecks += attempts - before;
            commonAssemblyPhase = false;
            throw;
        }
        statistics.commonAssemblyChecks += attempts - before;
        commonAssemblyPhase = false;
        resetRestrictedPath();
        return false;
    }
    bool hasObstructedEnds(Mask mask, const RouteOperation &op) const {
        const auto window = punchWindow(mask, op.bendIndex);
        return window && std::isfinite((*window)[0]) && std::isfinite((*window)[1]);
    }
    bool hasPairedEnds(const core::ToolAssignment &assignment,
                       const std::optional<core::ToolAssembly> &assembly) const {
        if (!assignment.punch.segments || !assembly)
            return false;
        const auto ends = core::punchAssemblyEnds(*assignment.punch.segments, *assembly);
        return ends && ends->left && ends->right;
    }
    bool searchCommonAssembly(Mask full, const AssemblyPair &candidate, std::size_t quota,
                              bool pairedEnds = false) {
        resetRestrictedPath();
        commonAssemblyOverride = candidate;
        commonInputs.resize(inputs.size());
        for (auto operation : request.operations) {
            operation.assignment->punchAssembly = candidate.first;
            operation.assignment->dieAssembly = candidate.second;
            operation.tools = core::toolParameters(*operation.assignment);
            commonInputs[operation.bendIndex] = assemblyInput(operation);
        }
        commonAssemblyPhase = true;
        pairedEndPhase = pairedEnds;
        phaseCheckLimit = attempts + quota;
        ++statistics.commonAssemblyPasses;
        const auto before = attempts;
        const auto cleanup = [&] {
            statistics.commonAssemblyChecks += attempts - before;
            pairedEndPhase = commonAssemblyPhase = false;
            commonAssemblyOverride.reset();
            commonInputs.clear();
        };
        try {
            if (search(full)) {
                statistics.usedCommonAssembly = true;
                cleanup();
                return true;
            }
        } catch (const CommonAssemblyBudget &) {
            rememberConfirmedPath();
        } catch (...) {
            cleanup();
            throw;
        }
        cleanup();
        resetRestrictedPath();
        return false;
    }
    bool tryCommonHornAssemblies(Mask full, bool pairedFirst = false) {
        if (!request.preferCommonAssembly || !request.automatic || !request.withTools ||
            !request.assemblySearch || request.assemblySearch->compactOnly ||
            request.operations.size() < 2)
            return false;
        const auto &first = request.operations.front();
        if (!first.assignment || !first.assignment->punch.segments ||
            std::none_of(
                first.assignment->punch.segments->begin(), first.assignment->punch.segments->end(),
                [](const auto &s) { return s.quantity && s.horn && core::usableToolSegment(s); }) ||
            std::any_of(request.operations.begin(), request.operations.end(), [&](const auto &op) {
                return !mayPlan(op.bendIndex) || op.assignment != first.assignment;
            }))
            return false;
        const auto &flangeDepth = sheetFeatures.flangeDepth;
        if (pairedFirst &&
            (flangeDepth.empty() || std::none_of(request.operations.begin(),
                                                 request.operations.end(), [&](const auto &op) {
                                                     return flangeDepth[op.bendIndex] > 0 &&
                                                            hasObstructedEnds(full, op);
                                                 })))
            return false;
        // This extra preference pass is useful after a real punch obstruction.
        // Other failures still reach the complete bounded per-operation family below.
        // A warm preference pass can hit its quota before revisiting the old
        // collision. Read only exact-input compact reports as a scheduling hint.
        observedPunchCollision |= cache->verdicts.any([&](const auto &entry) {
            const auto current = [&](const auto &input) {
                return std::find(inputs.begin(), inputs.end(), input) != inputs.end();
            };
            return entry.second && entry.second->toolCollision == ToolCollisionPair::SheetPunch &&
                   current(entry.first.inputs) &&
                   std::all_of(entry.first.jointInputs.begin(), entry.first.jointInputs.end(),
                               current);
        });
        const auto required = commonRequiredLength();
        const bool needsLength = core::punchLengthMm(*first.tools) + tolerance < required;
        const bool retainedHorn =
            core::usesHornSections(first.assignment->punch, first.assignment->punchAssembly);
        if (pairedFirst && hasPairedEnds(*first.assignment, first.assignment->punchAssembly) &&
            !needsLength && first.tools->lengthMm + tolerance >= required &&
            request.maximumChecks / 2 >= request.operations.size()) {
            originalAssemblyTried = true;
            return searchCommonAssembly(
                full, {first.assignment->punchAssembly, first.assignment->dieAssembly},
                std::min(request.maximumChecks / 2, request.operations.size() * 2), true);
        }
        if (!pairedFirst && !retainedHorn && !needsLength && originalAssemblyTried &&
            !observedPunchCollision)
            return false;
        if (!pairedFirst && !retainedHorn && !needsLength && !observedPunchCollision &&
            !originalAssemblyTried &&
            (accessObstacles.empty() ||
             std::none_of(request.operations.begin(), request.operations.end(),
                          [&](const auto &op) { return toolAccessRisk(full, op) > 0; })))
            return false;
        auto candidates = assemblyAlternatives(first, required);
        std::stable_sort(candidates.begin(), candidates.end(), [&](const auto &a, const auto &b) {
            return (a.second != first.assignment->dieAssembly) <
                   (b.second != first.assignment->dieAssembly);
        });
        std::vector<AssemblyPair> commonCandidates;
        for (const auto &candidate : candidates) {
            if (!core::usesHornSections(first.assignment->punch, candidate.first) ||
                (pairedFirst && !hasPairedEnds(*first.assignment, candidate.first)) ||
                (originalAssemblyTried &&
                 candidate == AssemblyPair{first.assignment->punchAssembly,
                                           first.assignment->dieAssembly}) ||
                std::any_of(commonCandidates.begin(), commonCandidates.end(),
                            [&](const auto &p) { return p.first == candidate.first; }))
                continue;
            const auto punch = core::toolLength(first.assignment->punch, candidate.first);
            const auto die = core::toolLength(first.assignment->die, candidate.second);
            if (!punch || !die || std::min(*punch, *die) + tolerance < required ||
                (candidate.first && !candidate.first->jointGapsMm.empty() &&
                 candidate.first != first.assignment->punchAssembly) ||
                (candidate.second && !candidate.second->jointGapsMm.empty() &&
                 candidate.second != first.assignment->dieAssembly))
                continue;
            commonCandidates.push_back(candidate);
            if (commonCandidates.size() == 4)
                break;
        }
        if (request.rankToolAccess)
            std::stable_sort(commonCandidates.begin(), commonCandidates.end(),
                             [&](const auto &a, const auto &b) {
                                 // Excess axial body is a soft risk for corner access, never a
                                 // rejection.
                                 return *core::toolLength(first.assignment->punch, a.first) <
                                        *core::toolLength(first.assignment->punch, b.first);
                             });
        // Share the reserved half across families, so an early one cannot starve paired ends.
        const auto commonLimit = request.maximumChecks / 2;
        for (std::size_t i = 0; i < commonCandidates.size(); ++i) {
            const auto &candidate = commonCandidates[i];
            if (attempts >= commonLimit ||
                (!pairedFirst && std::chrono::steady_clock::now() - started >
                                     std::chrono::milliseconds(request.maximumTimeMs / 2)))
                break;
            const auto quota = std::min(request.operations.size() * 4,
                                        (commonLimit - attempts) / (commonCandidates.size() - i));
            if (quota < request.operations.size())
                break;
            if (pairedFirst)
                return searchCommonAssembly(full, candidate,
                                            std::min(quota, request.operations.size() * 2), true);
            if (searchCommonAssembly(full, candidate, quota))
                return true;
        }
        resetRestrictedPath();
        return false;
    }
    void touchState(Mask mask) {
        cache->stateOrder.remove(mask);
        cache->stateOrder.push_front(mask);
    }
    std::shared_ptr<const RouteState> state(Mask mask) {
        if (auto found = cache->states.find(mask); found != cache->states.end()) {
            ++statistics.reusedStates;
            touchState(mask);
            return found->second;
        }
        cancelled(stop);
        if (!request.reuseCalculations && cache->states.size() >= 128)
            throw BendRouteError{BendRouteErrorCode::SearchLimit,
                                 "Intermediate state cache limit reached",
                                 {},
                                 attempts};
        auto value = std::make_shared<const RouteState>(
            buildRouteState(*native, *layout, mask, tolerance, expectedVolume, budget, stop));
        cache->states.emplace(mask, value);
        ++statistics.builtStates;
        touchState(mask);
        // Shared local handles keep an active before/after state alive during eviction.
        while (request.reuseCalculations && cache->states.size() > 32) {
            const auto oldest = cache->stateOrder.back();
            cache->stateOrder.pop_back();
            if (oldest == (Mask{1} << request.operations.size()) - 1) {
                cache->stateOrder.push_front(oldest);
                continue;
            }
            cache->states.erase(oldest);
        }
        return value;
    }

    TransitionKey key(Mask mask, const RouteOperation &op, bool side,
                      const std::vector<RouteOperation> &additional = {}) const {
        const auto &active = commonAssemblyOverride ? commonInputs : inputs;
        if (additional.empty())
            return {
                mask, active[op.bendIndex], side, {}, request.withTools ? op.workpieceOffsetMm : 0};
        std::vector<std::shared_ptr<const TransitionInputs>> members;
        for (const auto &member : additional)
            members.push_back(active[member.bendIndex]);
        return {mask, active[op.bendIndex], side, std::move(members),
                request.withTools ? op.workpieceOffsetMm : 0};
    }
    bool mayPlan(std::size_t index) const {
        return request.assemblySearch &&
               std::find(request.assemblySearch->bendIndices.begin(),
                         request.assemblySearch->bendIndices.end(),
                         index) != request.assemblySearch->bendIndices.end();
    }
    std::shared_ptr<const TransitionInputs> assemblyInput(const RouteOperation &op) {
        if (!request.withTools)
            return inputs[op.bendIndex];
        const auto same = [&](const auto &entry) {
            const auto &stored = entry->operation;
            return stored.id == op.id && stored.bendIndex == op.bendIndex &&
                   stored.target == op.target && stored.tools == op.tools &&
                   stored.assignment == op.assignment;
        };
        if (same(inputs[op.bendIndex]))
            return inputs[op.bendIndex];
        for (const auto &entry : assemblyInputs)
            if (same(entry))
                return entry;
        auto normalized = op;
        normalized.workpieceReversed = false;
        normalized.workpieceOffsetMm = 0;
        auto entry =
            cache->intern({std::move(normalized), request.withTools, request.allowPartialEndSupport,
                           request.maximumEndSupportLossMm, request.manualExtraction});
        assemblyInputs.push_back(entry);
        return entry;
    }
    TransitionKey assemblyKey(Mask mask, const RouteOperation &op,
                              const std::vector<RouteOperation> &additional) {
        TransitionKey result{mask, assemblyInput(op), false, {}, op.workpieceOffsetMm};
        for (const auto &member : additional)
            result.jointInputs.push_back(assemblyInput(member));
        return result;
    }
    const AssemblyPlans *plansFor(const RouteOperation &op, double required, double gap) {
        const auto &original = *op.assignment;
        const auto found =
            std::find_if(assemblyPlans.begin(), assemblyPlans.end(), [&](const auto &p) {
                const auto &saved = *p.snapshot->operation.assignment;
                return p.required == required && p.gap == gap && saved.punch == original.punch &&
                       saved.die == original.die;
            });
        if (found != assemblyPlans.end()) {
            ++statistics.reusedAssemblyPlans;
            return &*found;
        }
        if (assemblyPlans.size() >= 128) {
            assemblyLimitReached = true;
            return nullptr;
        }
        AssemblyPlans plans{assemblyInput(op), required, gap, {}, {}};
        if (original.punch.segments) {
            checkBudget();
            plans.punch =
                core::planPunchAssemblies(*original.punch.segments, required, 200000, gap, stop);
            ++statistics.plannedAssemblies;
            cancelled(stop);
            assemblyLimitReached |= plans.punch.status == core::SegmentPlanStatus::SearchLimit;
        }
        if (original.die.segments) {
            checkBudget();
            plans.die = core::planToolSegments(*original.die.segments, required, 200000, gap, stop);
            ++statistics.plannedAssemblies;
            cancelled(stop);
            assemblyLimitReached |= plans.die.status == core::SegmentPlanStatus::SearchLimit;
        }
        assemblyPlans.push_back(std::move(plans));
        return &assemblyPlans.back();
    }
    std::vector<AssemblyPair> assemblyAlternatives(const RouteOperation &op, double required) {
        const auto &original = *op.assignment;
        const auto *plans = plansFor(op, required, request.assemblySearch->maximumGapMm);
        const AssemblyPair originalPair{original.punchAssembly, original.dieAssembly};
        if (!plans)
            return {originalPair};
        auto fitted = originalPair;
        if (!plans->punch.plans.empty())
            fitted.first = plans->punch.plans.front().assembly;
        if (plans->die.status == core::SegmentPlanStatus::Complete)
            fitted.second = plans->die.assembly;
        std::vector<AssemblyPair> result;
        const auto add = [&](AssemblyPair candidate) {
            if (std::find(result.begin(), result.end(), candidate) == result.end())
                result.push_back(std::move(candidate));
        };
        // Preserve the four original pairs and their order before trying ends.
        if (request.allowAxialPlacement)
            add(originalPair);
        add(fitted);
        add(originalPair);
        add({fitted.first, originalPair.second});
        add({originalPair.first, fitted.second});
        for (const auto &punch : plans->punch.plans) {
            add({punch.assembly, fitted.second});
            add({punch.assembly, originalPair.second});
        }
        return result;
    }
    std::vector<AssemblyPair> compactEndAssemblies(Mask mask, const RouteOperation &op,
                                                   double required, bool afterPunchCollision) {
        const auto material = requiredMaterial(op.bendIndex, false);
        if (!material || !op.tools || !op.assignment->useDrawingGeometry ||
            !op.assignment->punch.drawing || !op.assignment->die.drawing)
            return {};
        const auto window = punchWindow(mask, op.bendIndex);
        const auto overflow = [&](const core::PressTools &tools) {
            if (!window)
                return 0.;
            const double punch = core::punchLengthMm(tools);
            const bool shortPair = std::min(punch, tools.lengthMm) + tolerance < required;
            auto range = axialSupportOffsets(tools, required,
                                             shortPair ? *material : std::array{0., required});
            if (!request.allowAxialPlacement || range[0] > range[1])
                range = {op.workpieceOffsetMm, op.workpieceOffsetMm};
            const double offset = preferredPunchOffset(required, punch, *window, range);
            return std::max({0., (*window)[0] - (required - punch) / 2 + offset,
                             (required + punch) / 2 - offset - (*window)[1]});
        };
        if (!afterPunchCollision && overflow(*op.tools) <= tolerance &&
            toolAccessRisk(mask, op) <= 0)
            return {};

        const auto &assignment = *op.assignment;
        std::vector<AssemblyPair> result;
        const auto add = [&](AssemblyPair candidate) {
            if (std::find(result.begin(), result.end(), candidate) == result.end())
                result.push_back(std::move(candidate));
        };
        const auto collect = [&](double minimum) {
            if (minimum + tolerance >= required)
                return;
            const auto *plans = plansFor(op, minimum, 0);
            if (!plans)
                return;
            const auto die = plans->die.status == core::SegmentPlanStatus::Complete
                                 ? std::optional{plans->die.assembly}
                                 : assignment.dieAssembly;
            for (const auto &p : plans->punch.plans) {
                if (p.lengthMm + tolerance >= required)
                    continue;
                add({p.assembly, assignment.dieAssembly});
                if (die != assignment.dieAssembly)
                    add({p.assembly, die});
            }
            if (die != assignment.dieAssembly && plans->die.lengthMm + tolerance < required)
                add({assignment.punchAssembly, die});
        };
        const double centred =
            std::max(required - 2 * (*material)[0], 2 * (*material)[1] - required);
        const double shifted = (*material)[1] - (*material)[0];
        collect(centred);
        if (window && request.allowAxialPlacement && shifted + tolerance < centred)
            collect(shifted);
        const auto rank = [&](const AssemblyPair &candidate) {
            auto tools = *op.tools;
            tools.punchLengthMm = core::toolLength(assignment.punch, candidate.first);
            tools.lengthMm = core::toolLength(assignment.die, candidate.second).value_or(0);
            const double excess = overflow(tools);
            return std::tuple{excess > tolerance ? excess : 0.,
                              core::usesHornSections(assignment.punch, candidate.first),
                              candidate.second != assignment.dieAssembly};
        };
        std::stable_sort(result.begin(), result.end(),
                         [&](const auto &a, const auto &b) { return rank(a) < rank(b); });
        return result;
    }
    // 0 = verified success, 1 = unknown, 2 = stable rejection of this exact transition.
    int priorResult(Mask mask, const RouteOperation &op, bool side,
                    const std::vector<RouteOperation> &additional = {}) const {
        if (!request.reuseCalculations)
            return 1;
        if (const auto *verdict = cache->verdicts.peek(key(mask, op, side, additional)))
            return verdict->has_value() ? 2 : 0;
        return 1;
    }
    std::array<double, 2> supportRank(Mask mask, const RouteOperation &op, bool side,
                                      const std::vector<RouteOperation> &additional = {}) const {
        if (request.withTools && request.reuseCalculations)
            if (const auto *preview = cache->transitions.peek(key(mask, op, side, additional)))
                return endSupportLossRank(*preview->preview);
        return {}; // Unknown is neutral. Ranking never requests a new CAD transition.
    }
    void remember(TransitionKey key, const BendPreviewError &error) {
        if (!request.reuseCalculations)
            return;
        cancelled(stop);
        // The search retains the report, while diagnostic geometry has its own cache.
        cache->verdicts.put(std::move(key), BendPreviewError{error.code,
                                                             error.detail,
                                                             error.frameIndex,
                                                             {},
                                                             error.endSupport,
                                                             error.axialSupportGap,
                                                             error.toolCollision,
                                                             error.dieWindow});
    }
    void remember(TransitionKey key, CheckedTransition transition) {
        if (!request.reuseCalculations)
            return;
        cancelled(stop);
        cache->transitions.put(key, std::move(transition));
        cache->verdicts.put(std::move(key), std::nullopt);
    }
    CheckedTransitionResult transition(Mask mask, const RouteOperation &op, bool fixedSecond,
                                       const std::vector<RouteOperation> &additional,
                                       const TransitionKey &wanted,
                                       PreparedBendOperationPtr &prepared) {
        if (request.reuseCalculations) {
            if (const auto *preview = cache->transitions.find(wanted)) {
                ++statistics.reusedTransitions;
                return *preview;
            }
            if (const auto *verdict = cache->verdicts.find(wanted); verdict && *verdict) {
                ++statistics.reusedTransitions;
                ++statistics.reusedRejections;
                if ((**verdict).code == BendPreviewErrorCode::BackgaugeUnavailable)
                    ++statistics.backgauge.reusedNoReferenceTransitions;
                return **verdict;
            }
        }
        ++statistics.builtTransitions;
        const auto after = state(mask);
        Mask removed = Mask{1} << op.bendIndex;
        std::vector<std::size_t> joint;
        if (!additional.empty()) {
            joint.push_back(*after->indices[op.bendIndex]);
            for (const auto &member : additional) {
                removed |= Mask{1} << member.bendIndex;
                joint.push_back(*after->indices[member.bendIndex]);
            }
        }
        const auto link = std::find_if(layout->bends.begin(), layout->bends.end(),
                                       [&](const auto &b) { return b.bendIndex == op.bendIndex; });
        check(link != layout->bends.end(), "Missing workpiece placement reference");
        std::vector<double> progress(request.operations.size());
        for (std::size_t i = 0; i < progress.size(); ++i)
            progress[i] = (mask & (Mask{1} << i)) ? 1. : 0.;
        const auto placements = routePlacement(*layout, progress);
        const auto reference =
            referenceAxes[op.bendIndex].Transformed(placements.walls[link->parent]);
        for (const auto &member : additional) {
            const auto memberLink =
                std::find_if(layout->bends.begin(), layout->bends.end(),
                             [&](const auto &b) { return b.bendIndex == member.bendIndex; });
            check(memberLink != layout->bends.end(), "Missing joint placement reference");
            const auto memberReference =
                referenceAxes[member.bendIndex].Transformed(placements.walls[memberLink->parent]);
            check(memberReference.IsParallel(reference, 1e-6),
                  "Joint zones use different workpiece orientation references");
        }
        if (!request.reusePlacementPreparation || !request.reuseCalculations)
            prepared.reset();
        const auto elapsedUs = [](const auto &start) {
            return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
                                                  std::chrono::steady_clock::now() - start)
                                                  .count());
        };
        BendPreviewResult preview =
            BendPreviewError{BendPreviewErrorCode::Failed, "Operation preparation unavailable"};
        if (!prepared) {
            const auto start = std::chrono::steady_clock::now();
            const auto built = cache->workpieces.built, reused = cache->workpieces.reused;
            TopoDS_Shape sector;
            const auto &live = OcctDocumentAccess::simulationBends(*after->document)
                                   .bends[*after->indices[op.bendIndex]];
            if (additional.empty() && live.trimmedEnds)
                sector = moved(link->solid, placements.walls[link->parent]);
            auto result = prepareBendOperation(
                after->document, *after->indices[op.bendIndex], op.target, fixedSecond, stop,
                request.withTools ? op.tools : std::nullopt, request.withTools,
                request.withTools ? op.assignment : std::nullopt, request.allowPartialEndSupport,
                request.maximumEndSupportLossMm, reference, joint,
                request.reuseCalculations && request.reusePlacementPreparation &&
                        request.reuseWorkpiecePreparation
                    ? &cache->workpieces
                    : nullptr,
                cache->flat, request.manualExtraction, sector);
            statistics.preparedWorkpieces += cache->workpieces.built - built;
            statistics.reusedWorkpieces += cache->workpieces.reused - reused;
            ++statistics.preparedOperations;
            statistics.operationPreparationUs += elapsedUs(start);
            if (const auto *failure = std::get_if<BendPreviewError>(&result))
                preview = *failure;
            else
                prepared = std::get<PreparedBendOperationPtr>(std::move(result));
        } else
            ++statistics.reusedOperationPreparations;
        if (prepared) {
            const auto start = std::chrono::steady_clock::now();
            const auto checked = cache->workpieces.checked, reused = cache->workpieces.reusedChecks;
            preview = prepared->at(wanted.axialOffset, stop, false, &statistics.backgauge);
            statistics.checkedWorkpieceSections += cache->workpieces.checked - checked;
            statistics.reusedWorkpieceSections += cache->workpieces.reusedChecks - reused;
            statistics.placementEvaluationUs += elapsedUs(start);
        }
        if (const auto *failure = std::get_if<BendPreviewError>(&preview)) {
            if (failure->code == BendPreviewErrorCode::BackgaugeUnavailable)
                ++statistics.backgauge.noReferenceTransitions;
            if (stableRejection(failure->code))
                remember(wanted, *failure);
            return *failure;
        }
        const auto p = std::get<BendPreviewPtr>(preview);
        const auto missing = p->uncoveredToolLengthMm();
        if (missing[0] > tolerance || missing[1] > tolerance) {
            BendPreviewError failure{
                BendPreviewErrorCode::SupportNotProven,
                "Internal tool gap crosses active bend material; local support is not proven"};
            failure.axialSupportGap = true;
            remember(wanted, failure);
            return failure;
        }
        // A rejected cycle never needs a canonical predecessor. Successful cycles still
        // undergo both independent volume differences against the complete before state.
        const auto before = state(mask ^ removed);
        // The first state must agree with the independently assembled
        // predecessor up to the same placement of the reference wall.
        const auto &components = OcctPreviewAccess::sourceComponents(*p);
        std::optional<std::size_t> rootSide;
        for (std::size_t side = 0; side < 2; ++side) {
            const auto overlap = volume(boolean<BRepAlgoAPI_Common>(
                layout->walls[0].solid, components[side], tolerance, stop));
            const double rootVolume = volume(layout->walls[0].solid);
            if (std::abs(overlap - rootVolume) <= std::max(1.e-6, rootVolume * 1.e-7)) {
                check(!rootSide, "Reference wall crosses both material components");
                rootSide = side;
            }
        }
        check(rootSide.has_value(), "Reference wall lost from the operation");
        const auto &first = OcctPreviewAccess::frame(*p, 0);
        BRep_Builder materialBuilder;
        TopoDS_Compound material;
        materialBuilder.MakeCompound(material);
        for (const auto &region : first.regions)
            materialBuilder.Add(material, region);
        const auto expected = moved(OcctDocumentAccess::simulationShape(*before->document),
                                    first.materialTransforms[*rootSide]);
        const bool trimmed =
            OcctDocumentAccess::simulationBends(*native).bends[op.bendIndex].trimmedEnds;
        const bool matchesPredecessor =
            sameVolumeWithin(expected, material, tolerance, budget, stop, /*runParallel=*/trimmed);
        cancelled(stop);
        check(matchesPredecessor, "Operation start does not match the complete preceding state");
        const CheckedTransition result{p, *rootSide};
        remember(wanted, result);
        return result;
    }
    std::vector<std::size_t> candidates(Mask mask) {
        std::vector<std::size_t> result;
        for (std::size_t order = request.operations.size(); order-- > 0;) {
            const auto index = request.operations[order].bendIndex;
            const auto stroke = requiredStroke[index];
            const bool candidate =
                request.automatic
                    ? !stroke || index == static_cast<std::size_t>(std::countr_zero(stroke))
                    : static_cast<std::size_t>(std::popcount(mask)) == order + 1;
            if (candidate && (mask & (Mask{1} << index)))
                result.push_back(order);
        }
        if (request.automatic && request.rankCandidates) {
            const auto original = result;
            std::array<double, maximumSheetBends> access{};
            if (request.rankToolAccess) {
                for (const auto order : result)
                    access[request.operations[order].bendIndex] =
                        toolAccessRisk(mask, request.operations[order]);
                statistics.toolAccessRankedStates +=
                    std::any_of(access.begin(), access.end(), [](double risk) { return risk > 0; });
            }
            const auto &flangeDepth = sheetFeatures.flangeDepth;
            const auto &profileRank = sheetFeatures.profileRank;
            // Undo the longer bends first in the common pass. In forward
            // order this leaves room for the punch during the shorter bends.
            const bool longerFirst =
                pairedEndPhase || (commonAssemblyPhase && !flangeDepth.empty() &&
                                   std::none_of(flangeDepth.begin(), flangeDepth.end(),
                                                [](int depth) { return depth > 0; }));
            const auto score = [&](std::size_t order) {
                const auto &op = request.operations[order];
                // Soft accessibility estimate: fewer still-formed bends on the adjacent
                // walls. It changes order only, never rejects a candidate or an orientation.
                const auto prior =
                    request.allowWorkpieceRotation
                        ? std::min(
                              std::pair{priorResult(mask, op, false), supportRank(mask, op, false)},
                              std::pair{priorResult(mask, op, true), supportRank(mask, op, true)})
                        : std::pair{priorResult(mask, op, op.workpieceReversed),
                                    supportRank(mask, op, op.workpieceReversed)};
                // A parallel open chain has a useful continuation direction. This is a
                // tie-breaker only: interior bends and the other end remain candidates.
                const auto continuation =
                    profileRank.empty() ? std::size_t{0}
                    : reversed.empty()
                        ? profileRank[op.bendIndex]
                        : static_cast<std::size_t>(std::abs(
                              static_cast<int>(profileRank[op.bendIndex]) -
                              static_cast<int>(profileRank[reversed.back().step.bendIndex])));
                // Preserve a potential common stroke while undoing its separating
                // neighbours. This is only a ranking preference, never precedence.
                const bool separatesJoint =
                    request.allowJointBends && (jointNeighbours[op.bendIndex] & mask) != 0;
                // The search runs backwards: try undoing inner walls before their
                // return flanges, so the forward route starts at free edges.
                const int depth = flangeDepth.empty() ? 0 : flangeDepth[op.bendIndex];
                const auto closingLength =
                    longerFirst ? -source->metadata().bendAnalysis.bends[op.bendIndex].lengthMm
                                : 0.;
                return std::tuple{
                    prior,          -depth,
                    closingLength,  access[op.bendIndex],
                    separatesJoint, std::popcount(sheetFeatures.neighbours[op.bendIndex] & mask),
                    continuation};
            };
            std::stable_sort(result.begin(), result.end(),
                             [&](auto a, auto b) { return score(a) < score(b); });
            statistics.reorderedStates += result != original ? 1 : 0;
        }
        return result;
    }
    struct WindowSeed {
        TransitionKey key;
        core::ToolWindow window;
    };
    struct WindowPlanEntry {
        TransitionKey key;
        core::ToolWindow window;
        double maximumGap;
        core::SegmentPlan plan;
    };
    std::vector<WindowPlanEntry> windowPlans; // At most 32 compact numeric plans per worker.
    bool tryDieWindows(Mask mask, const RouteOperation &op,
                       const std::vector<RouteOperation> &additional,
                       const std::vector<bool> &reverseReference, double required,
                       const std::vector<WindowSeed> &seeds) {
        std::size_t attemptsHere = 0;
        for (const auto &seed : seeds) {
            auto window = seed.window;
            for (unsigned refinement = 0; refinement < 2; ++refinement) {
                cancelled(stop);
                checkBudget();
                if (attemptsHere >= 4) {
                    assemblyLimitReached = true;
                    return false;
                }
                const auto &original = *seed.key.inputs->operation.assignment;
                const double maximumGap = request.assemblySearch->maximumGapMm;
                auto found =
                    std::find_if(windowPlans.begin(), windowPlans.end(), [&](const auto &p) {
                        return p.key == seed.key && p.window == window &&
                               p.maximumGap == maximumGap;
                    });
                core::SegmentPlan plan;
                if (found != windowPlans.end()) {
                    plan = found->plan;
                    ++statistics.reusedDieWindowPlans;
                } else {
                    plan = core::planToolWindow(*original.die.segments, window, maximumGap, 200000,
                                                stop);
                    ++statistics.plannedDieWindows;
                    if (windowPlans.size() >= 32) {
                        assemblyLimitReached = true;
                        break;
                    }
                    windowPlans.push_back({seed.key, window, maximumGap, plan});
                }
                cancelled(stop);
                checkBudget();
                assemblyLimitReached |= plan.status == core::SegmentPlanStatus::SearchLimit;
                if (plan.status != core::SegmentPlanStatus::Complete) {
                    if (plan.status == core::SegmentPlanStatus::InsufficientStock)
                        windowHint =
                            window.conflictToMm - window.conflictFromMm > maximumGap
                                ? " Для одной из установок предел зазора меньше зоны столкновения."
                                : " Для одной из установок не удалось собрать окно из наличия в "
                                  "пределах заданного зазора.";
                    break;
                }
                auto candidate = op;
                candidate.assignment = original;
                candidate.assignment->dieAssembly = plan.assembly;
                candidate.tools = core::toolParameters(*candidate.assignment);
                auto members = additional;
                for (auto &m : members) {
                    m.assignment->punchAssembly = original.punchAssembly;
                    m.assignment->dieAssembly = plan.assembly;
                    m.tools = core::toolParameters(*m.assignment);
                }
                ++attemptsHere;
                std::vector<WindowSeed> next;
                const auto pose = std::pair{seed.key.fixedSecond, seed.key.axialOffset};
                if (tryInstallation(mask, candidate, members, reverseReference,
                                    assemblyKey(mask, candidate, members), required, &next, pose))
                    return true;
                // A later checked frame can enlarge this same single window. Never
                // infer a second window or relax support after a different refusal.
                if (next.empty() || next.front().window.freeFromMm != window.freeFromMm ||
                    next.front().window.freeToMm != window.freeToMm)
                    break;
                const auto previous = window;
                window.conflictFromMm =
                    std::min(window.conflictFromMm, next.front().window.conflictFromMm);
                window.conflictToMm =
                    std::max(window.conflictToMm, next.front().window.conflictToMm);
                if (window == previous)
                    break;
            }
        }
        return false;
    }
    bool tryCandidate(Mask mask, std::size_t order,
                      const std::vector<RouteOperation> &additional = {}) {
        const auto &op = request.operations[order];
        if (requiredStroke[op.bendIndex] && request.withTools &&
            std::any_of(additional.begin(), additional.end(), [&](const auto &member) {
                return (!request.allowAxialPlacement &&
                        member.workpieceOffsetMm != op.workpieceOffsetMm) ||
                       ((member.tools != op.tools || member.assignment != op.assignment) &&
                        !(mayPlan(op.bendIndex) && mayPlan(member.bendIndex) &&
                          !request.assemblySearch->compactOnly && op.assignment &&
                          member.assignment &&
                          sameToolSetupExceptAssemblies(*op.assignment, *member.assignment)));
            })) {
            lastFailure = "Для участков одного гиба нужна общая оснастка и установка.";
            lastOperationError.reset();
            failedBend = op.bendIndex;
            return false;
        }
        std::vector<bool> reverseReference;
        double required = OcctDocumentAccess::simulationBends(*native).bends[op.bendIndex].lengthMm;
        if (requiredStroke[op.bendIndex]) {
            // These zones have one parent transform in every state. Their
            // relative orientation and axial span are invariant.
            required = requiredStrokeLength[op.bendIndex];
            for (const auto &member : additional)
                reverseReference.push_back(
                    referenceAxes[op.bendIndex].Dot(referenceAxes[member.bendIndex]) < 0);
        } else if (!additional.empty()) {
            const auto &bends = OcctDocumentAccess::simulationBends(*native);
            const auto group = bends.bends[op.bendIndex].interruptedStroke;
            if (group && request.automatic && request.withTools && op.tools &&
                !commonAssemblyOverride &&
                (commonAssemblyPhase || !request.assemblySearch ||
                 request.assemblySearch->compactOnly)) {
                std::vector<std::size_t> indices{op.bendIndex};
                for (const auto &member : additional)
                    indices.push_back(member.bendIndex);
                const auto link = [&](std::size_t index) {
                    return std::find_if(layout->bends.begin(), layout->bends.end(),
                                        [&](const auto &b) { return b.bendIndex == index; });
                };
                const auto parent = link(op.bendIndex)->parent;
                if (std::all_of(indices.begin(), indices.end(), [&](auto index) {
                        return bends.bends[index].interruptedStroke == group &&
                               link(index)->parent == parent;
                    })) {
                    // A shared parent moves rigidly. Its source axial span is
                    // also the required span in the current reverse state.
                    const auto envelope = jointBendEnvelope(bends, indices);
                    if (envelope &&
                        std::min(core::punchLengthMm(*op.tools), op.tools->lengthMm) + tolerance <
                            envelope->lengthMm) {
                        lastFailure = "The selected tool assembly is shorter than the bend line";
                        lastOperationError = BendPreviewErrorCode::ToolTooShort;
                        failedBend = op.bendIndex;
                        return false;
                    }
                }
            }
            const auto after = state(mask);
            std::vector<std::size_t> indices{*after->indices[op.bendIndex]};
            for (const auto &member : additional)
                indices.push_back(*after->indices[member.bendIndex]);
            const auto envelope =
                jointBendEnvelope(OcctDocumentAccess::simulationBends(*after->document), indices);
            if (!envelope)
                return false;
            required = envelope->lengthMm; // A flat signature alone is not a current common stroke.
            std::vector<double> progress(request.operations.size());
            for (std::size_t i = 0; i < progress.size(); ++i)
                progress[i] = (mask & (Mask{1} << i)) ? 1. : 0.;
            const auto placements = routePlacement(*layout, progress);
            const auto reference = [&](std::size_t index) {
                const auto link = std::find_if(layout->bends.begin(), layout->bends.end(),
                                               [&](const auto &b) { return b.bendIndex == index; });
                check(link != layout->bends.end(), "Missing joint reference");
                return referenceAxes[index].Transformed(placements.walls[link->parent]);
            };
            const auto primary = reference(op.bendIndex);
            for (const auto &member : additional) {
                const auto axis = reference(member.bendIndex);
                if (!axis.IsParallel(primary, 1e-6))
                    return false;
                reverseReference.push_back(axis.Dot(primary) < 0);
            }
        }
        if (commonAssemblyOverride) {
            auto candidate = op;
            candidate.assignment->punchAssembly = commonAssemblyOverride->first;
            candidate.assignment->dieAssembly = commonAssemblyOverride->second;
            candidate.tools = core::toolParameters(*candidate.assignment);
            auto members = additional;
            for (auto &member : members) {
                member.assignment->punchAssembly = commonAssemblyOverride->first;
                member.assignment->dieAssembly = commonAssemblyOverride->second;
                member.tools = candidate.tools;
            }
            return tryInstallation(mask, candidate, members, reverseReference,
                                   assemblyKey(mask, candidate, members), required);
        }
        const bool planning =
            !commonAssemblyPhase && mayPlan(op.bendIndex) && op.assignment &&
            (!request.assemblySearch->compactOnly || additional.empty()) &&
            std::all_of(additional.begin(), additional.end(), [&](const auto &m) {
                return mayPlan(m.bendIndex) && m.assignment &&
                       sameToolSetupExceptAssemblies(*op.assignment, *m.assignment);
            });
        if (!planning)
            return tryInstallation(mask, op, additional, reverseReference,
                                   key(mask, op, false, additional), required);
        std::vector<WindowSeed> windowSeeds;
        const bool windows = request.assemblySearch->allowDieWindows && !additional.empty() &&
                             op.assignment->useDrawingGeometry && op.assignment->die.segments;
        bool punchObstruction = false;
        const auto tryAssembly = [&](const AssemblyPair &assemblies) {
            cancelled(stop);
            auto candidate = op;
            candidate.assignment->punchAssembly = assemblies.first;
            candidate.assignment->dieAssembly = assemblies.second;
            candidate.tools = core::toolParameters(*candidate.assignment);
            if (request.assemblySearch->compactOnly && candidate.assignment != op.assignment &&
                !continuousDrawingTools(*candidate.assignment))
                return false;
            auto members = additional;
            for (auto &member : members) {
                member.assignment->punchAssembly = assemblies.first;
                member.assignment->dieAssembly = assemblies.second;
                member.tools = candidate.tools;
            }
            const auto permitted = [&](const auto &before) {
                const auto reusable = [](const auto &oldAssembly, const auto &nextAssembly,
                                         bool allow) {
                    return !nextAssembly || nextAssembly->jointGapsMm.empty() ||
                           oldAssembly == nextAssembly || allow;
                };
                return reusable(before.punchAssembly, assemblies.first, false) &&
                       reusable(before.dieAssembly, assemblies.second,
                                request.assemblySearch->allowDieWindows);
            };
            if (!permitted(*op.assignment) ||
                !std::all_of(additional.begin(), additional.end(),
                             [&](const auto &member) { return permitted(*member.assignment); }))
                return false;
            const auto wanted = assemblyKey(mask, candidate, members);
            return tryInstallation(mask, candidate, members, reverseReference, wanted, required,
                                   windows ? &windowSeeds : nullptr, {}, &punchObstruction);
        };
        auto compact = additional.empty() ? compactEndAssemblies(mask, op, required, false)
                                          : std::vector<AssemblyPair>{};
        for (const auto &assemblies : compact)
            if (tryAssembly(assemblies))
                return true;
        bool triedAfterCollision = !compact.empty();
        const auto ordinary = request.assemblySearch->compactOnly
                                  ? std::vector<AssemblyPair>{{op.assignment->punchAssembly,
                                                               op.assignment->dieAssembly}}
                                  : assemblyAlternatives(op, required);
        for (const auto &assemblies : ordinary) {
            if (std::find(compact.begin(), compact.end(), assemblies) == compact.end() &&
                tryAssembly(assemblies))
                return true;
            if (additional.empty() && punchObstruction && !triedAfterCollision) {
                triedAfterCollision = true;
                compact = compactEndAssemblies(mask, op, required, true);
                for (const auto &candidate : compact)
                    if (candidate != assemblies && tryAssembly(candidate))
                        return true;
            }
        }
        std::stable_sort(windowSeeds.begin(), windowSeeds.end(), [](const auto &a, const auto &b) {
            return std::pair{a.window.lengthMm, a.window.conflictToMm - a.window.conflictFromMm} <
                   std::pair{b.window.lengthMm, b.window.conflictToMm - b.window.conflictFromMm};
        });
        return windows &&
               tryDieWindows(mask, op, additional, reverseReference, required, windowSeeds);
    }
    std::vector<double> axialPlacements(Mask mask, const RouteOperation &op, bool reversedSide,
                                        double required,
                                        const std::vector<RouteOperation> &additional,
                                        const TransitionKey &baseKey) {
        if (!request.allowAxialPlacement || !request.withTools)
            return {request.withTools ? op.workpieceOffsetMm : 0};
        const auto verifiedOffset = [&](double offset) {
            if (!request.reuseCalculations)
                return false;
            auto wanted = baseKey;
            wanted.fixedSecond = reversedSide;
            wanted.axialOffset = offset;
            const auto *verdict = cache->verdicts.peek(wanted);
            return verdict && !*verdict;
        };
        const double half = axialPlacementHalfRange(*op.tools, required);
        if (request.assemblySearch && additional.empty() && op.assignment &&
            continuousDrawingTools(*op.assignment) &&
            std::min(core::punchLengthMm(*op.tools), op.tools->lengthMm) + tolerance < required) {
            const auto material = requiredMaterial(op.bendIndex, reversedSide);
            const auto window = punchWindow(mask, op.bendIndex, reversedSide);
            if (material && window) {
                const auto range = axialSupportOffsets(*op.tools, required, *material);
                if (range[0] <= range[1]) {
                    const auto preferred = preferredPunchOffset(
                        required, core::punchLengthMm(*op.tools), *window, range);
                    std::vector<double> positions;
                    for (const auto offset :
                         {preferred, std::clamp(0., range[0], range[1]), range[0], range[1]}) {
                        if (verifiedOffset(offset))
                            return {offset};
                        if (std::none_of(positions.begin(), positions.end(), [&](double previous) {
                                return std::abs(previous - offset) <= tolerance;
                            }))
                            positions.push_back(offset);
                    }
                    return positions;
                }
            }
        }
        if (half <= tolerance)
            return {0};
        checkBudget();
        for (const double offset : {-half, half, 0.})
            if (verifiedOffset(offset))
                // Independent installations share one canonical predecessor. A
                // known successful pose needs neither SDK ranking nor other poses.
                return {offset};
        if (commonAssemblyPhase && !commonAssemblyOverride && earlyStroke)
            return {0}; // Reserve this pass for the centred pose on the original assembly.
        // The first paired pass tests both sides at the center before spending
        // its budget on alternate axial placements in the fallback search.
        if (pairedEndPhase)
            return {0};
        double preferred = -half;
        try {
            const auto current = state(mask);
            const auto &analysis = OcctDocumentAccess::simulationBends(*current->document);
            const auto &b = analysis.bends[*current->indices[op.bendIndex]];
            const auto link =
                std::find_if(layout->bends.begin(), layout->bends.end(),
                             [&](const auto &v) { return v.bendIndex == op.bendIndex; });
            std::vector<double> progress(request.operations.size());
            for (std::size_t i = 0; i < progress.size(); ++i)
                progress[i] = (mask & (Mask{1} << i)) ? 1. : 0.;
            const auto placements = routePlacement(*layout, progress);
            auto axis = referenceAxes[op.bendIndex].Transformed(placements.walls[link->parent]);
            if (reversedSide)
                axis.Reverse();
            gp_Trsf toLocal;
            toLocal.SetTransformation(gp_Ax3(point(b.axisStart), axis));
            Bnd_Box box;
            BRepBndLib::AddOptimal(OcctDocumentAccess::simulationShape(*current->document)
                                       .Moved(TopLoc_Location(toLocal)),
                                   box, false, false);
            if (!box.IsVoid() && !box.IsOpen()) {
                double low = 0, high = 0;
                const auto include = [&](const RecognizedBend &zone) {
                    for (const auto p : {zone.axisStart, zone.axisEnd}) {
                        const double z = gp_Vec(point(b.axisStart), point(p)).Dot(gp_Vec(axis));
                        low = std::min(low, z);
                        high = std::max(high, z);
                    }
                };
                include(b);
                for (const auto &member : additional)
                    include(analysis.bends[*current->indices[member.bendIndex]]);
                const double before = low - box.CornerMin().Z(), after = box.CornerMax().Z() - high;
                // Rank only: the box may include flat material and is never a
                // collision verdict. Use the complete current joint envelope.
                preferred = before >= after ? -half : half;
            }
        } catch (const Standard_Failure &) {
            // A failed optional ranking query must not discard a full-check candidate.
        }
        cancelled(stop);
        return {preferred, -preferred, 0};
    }
    bool tryInstallation(Mask mask, const RouteOperation &op,
                         const std::vector<RouteOperation> &additional,
                         const std::vector<bool> &reverseReference, const TransitionKey &baseKey,
                         double required, std::vector<WindowSeed> *windowSeeds = nullptr,
                         std::optional<std::pair<bool, double>> fixedPose = {},
                         bool *punchObstruction = nullptr) {
        const auto core =
            allowsShortToolEndSupport(request.allowPartialEndSupport,
                                      request.maximumEndSupportLossMm) &&
                    additional.empty() && op.assignment && continuousDrawingTools(*op.assignment)
                ? trimmedAxialCore(native->metadata().bendAnalysis.bends[op.bendIndex])
                : std::nullopt;
        const double minimum = core ? (*core)[1] - (*core)[0] : required;
        if (request.withTools &&
            (!op.tools || core::punchLengthMm(*op.tools) + tolerance < minimum ||
             op.tools->lengthMm + tolerance < minimum)) {
            lastFailure = "The selected tool assembly is shorter than the bend line";
            lastOperationError = BendPreviewErrorCode::ToolTooShort;
            failedBend = op.bendIndex;
            return false;
        }
        auto bit = Mask{1} << op.bendIndex;
        for (const auto &member : additional)
            bit |= Mask{1} << member.bendIndex;
        const auto preference =
            fixedPose ? FeedPreference{fixedPose->first} : preferredSide(mask, op, bit);
        std::array<bool, 2> sides{preference.reversed, !preference.reversed};
        const auto prior = [&](bool side) {
            auto wanted = baseKey;
            wanted.fixedSecond = side;
            int verdict = 1;
            std::array<double, 2> support{};
            if (request.reuseCalculations) {
                if (const auto *v = cache->verdicts.peek(wanted))
                    verdict = v->has_value() ? 2 : 0;
                if (const auto *p = cache->transitions.peek(wanted))
                    support = endSupportLossRank(*p->preview);
            }
            return std::pair{verdict, support};
        };
        if (!fixedPose && request.allowWorkpieceRotation && request.rankCandidates &&
            prior(sides[1]) < prior(sides[0]))
            std::swap(sides[0], sides[1]);
        const std::size_t sideCount = !fixedPose && request.allowWorkpieceRotation ? 2 : 1;
        std::vector<double> deferredOffsets;
        PreparedBendOperationPtr deferredPreparation;
        for (std::size_t visit = 0; visit <= sideCount; ++visit) {
            const bool deferred = visit == sideCount;
            if (deferred && deferredOffsets.empty())
                break;
            const bool fixedSecond = sides[deferred ? 0 : visit];
            auto resolved = additional;
            bool matching = true;
            for (std::size_t i = 0; i < resolved.size(); ++i) {
                resolved[i].workpieceReversed = fixedSecond != reverseReference[i];
                matching &= request.allowWorkpieceRotation ||
                            resolved[i].workpieceReversed == additional[i].workpieceReversed;
            }
            if (!matching)
                continue;
            auto prepared = deferred ? std::move(deferredPreparation) : PreparedBendOperationPtr{};
            const auto positions =
                deferred    ? std::exchange(deferredOffsets, {})
                : fixedPose ? std::vector<double>{fixedPose->second}
                            : axialPlacements(mask, op, fixedSecond, required, additional, baseKey);
            const bool singleProbe = visit == 0 && sideCount == 2 &&
                                     fixedSecond == preference.reversed && preference.singleProbe;
            const auto deferRemaining = [&](std::size_t position) {
                deferredOffsets.assign(positions.begin() + position + 1, positions.end());
                deferredPreparation = std::move(prepared);
            };
            for (std::size_t position = 0; position < positions.size(); ++position) {
                const double offset = positions[position];
                cancelled(stop);
                if (dead.contains(mask ^ bit))
                    break;
                checkBudget();
                ++attempts;
                if (request.onProgress)
                    request.onProgress(
                        {BendRoutePhase::Checking, 0, 0, attempts - 1, op.bendIndex});
                const auto depth = reversed.size();
                try {
                    auto wanted = baseKey;
                    wanted.fixedSecond = fixedSecond;
                    wanted.axialOffset = offset;
                    // A replay, even when its frames had to be rebuilt, earns no extra probe.
                    const bool newVerdict =
                        !request.reuseCalculations || !cache->verdicts.peek(wanted);
                    const auto builds = statistics.builtTransitions;
                    auto preview = transition(mask, op, fixedSecond, additional, wanted, prepared);
                    if (request.onProgress)
                        request.onProgress(
                            {BendRoutePhase::Checking, 0, 0, attempts, op.bendIndex});
                    if (const auto *failure = std::get_if<BendPreviewError>(&preview)) {
                        if (failure->code == BendPreviewErrorCode::Cancelled)
                            cancelled(stop);
                        if (failure->toolCollision == ToolCollisionPair::SheetPunch) {
                            observedPunchCollision = true;
                            if (punchObstruction)
                                *punchObstruction = true;
                        }
                        lastFailure = failure->detail;
                        lastOperationError = failure->code;
                        failedBend = op.bendIndex;
                        if (windowSeeds && failure->toolCollision == ToolCollisionPair::SheetDie) {
                            incomplete =
                                true; // One window/four seeds are not an exhaustive search.
                            if (failure->dieWindow &&
                                std::none_of(windowSeeds->begin(), windowSeeds->end(),
                                             [&](const auto &s) { return s.key == wanted; })) {
                                const auto score = [](const WindowSeed &s) {
                                    return std::pair{s.window.lengthMm,
                                                     s.window.conflictToMm -
                                                         s.window.conflictFromMm};
                                };
                                WindowSeed seed{wanted, *failure->dieWindow};
                                if (seed.window.conflictToMm - seed.window.conflictFromMm >
                                    request.assemblySearch->maximumGapMm) {
                                    windowHint = " Для одной из установок предел зазора меньше "
                                                 "зоны столкновения.";
                                } else if (windowSeeds->size() < 4)
                                    windowSeeds->push_back(std::move(seed));
                                else {
                                    assemblyLimitReached = true;
                                    const auto worst =
                                        std::max_element(windowSeeds->begin(), windowSeeds->end(),
                                                         [&](const auto &a, const auto &b) {
                                                             return score(a) < score(b);
                                                         });
                                    if (score(seed) < score(*worst))
                                        *worst = std::move(seed);
                                }
                            }
                        }
                        incomplete |= failure->code == BendPreviewErrorCode::Failed ||
                                      failure->code == BendPreviewErrorCode::UnsupportedGeometry;
                        if (failure->code != BendPreviewErrorCode::ToolIntersection &&
                            failure->code != BendPreviewErrorCode::MachineIntersection &&
                            failure->code != BendPreviewErrorCode::BackgaugeUnavailable &&
                            failure->code != BendPreviewErrorCode::ContactLost &&
                            failure->code != BendPreviewErrorCode::RetractionNotProven &&
                            failure->code != BendPreviewErrorCode::Failed &&
                            !failure->axialSupportGap)
                            break;
                        incomplete |= request.allowAxialPlacement &&
                                      (positions.size() > 1 ||
                                       axialPlacementHalfRange(*op.tools, required) > tolerance);
                        const bool gaugeRefused =
                            failure->code == BendPreviewErrorCode::BackgaugeUnavailable &&
                            visit == 0 && sideCount == 2 && request.automatic &&
                            request.rankCandidates && !reversedKeys.empty();
                        if ((singleProbe || gaugeRefused) && position + 1 < positions.size()) {
                            deferRemaining(position);
                            break;
                        }
                        continue;
                    }
                    // Do not retain a preparation for every depth of the route.
                    // The accepted preview owns its independent frames/components.
                    prepared.reset();
                    deferredPreparation.reset();
                    for (auto &member : resolved)
                        member.workpieceOffsetMm = offset;
                    auto checked = std::get<CheckedTransition>(std::move(preview));
                    reversed.push_back({{op.id, op.bendIndex, fixedSecond,
                                         std::move(checked.preview), std::move(resolved)},
                                        checked.rootSide});
                    const auto original = std::find_if(
                        request.operations.begin(), request.operations.end(),
                        [&](const auto &value) { return value.bendIndex == op.bendIndex; });
                    if (op.assignment != original->assignment)
                        reversed.back().step.assemblyAssignment =
                            std::shared_ptr<const core::ToolAssignment>(
                                wanted.inputs, &*wanted.inputs->operation.assignment);
                    reversedKeys.push_back(wanted);
                    if (newVerdict && statistics.builtTransitions != builds) {
                        ++statistics.confirmedTransitions;
                        if (progressContinuation && !commonAssemblyPhase &&
                            depth >= progressContinuation->depth) {
                            progressContinuation->depth = reversedKeys.size();
                            progressContinuation->builds = statistics.builtTransitions;
                            progressContinuation->lastConfirmed = wanted;
                        }
                    }
                    if (search(mask ^ bit))
                        return true;
                    reversed.pop_back();
                    reversedKeys.pop_back();
                    break;
                } catch (const BendRouteError &e) {
                    if (e.code == BendRouteErrorCode::Cancelled ||
                        e.code == BendRouteErrorCode::SearchLimit)
                        throw;
                    reversed.resize(depth);
                    reversedKeys.resize(depth);
                    incomplete = true;
                    lastFailure = e.detail;
                    lastOperationError.reset();
                    failedBend = op.bendIndex;
                    if (singleProbe && position + 1 < positions.size()) {
                        deferRemaining(position);
                        break;
                    }
                }
            }
        }
        return false;
    }
    bool tryJointCandidate(Mask mask, std::size_t order, std::vector<RouteOperation> members) {
        members.push_back(request.operations[order]);
        std::sort(members.begin(), members.end(),
                  [](const auto &a, const auto &b) { return a.bendIndex < b.bendIndex; });
        const auto primary =
            std::find_if(request.operations.begin(), request.operations.end(),
                         [&](const auto &op) { return op.bendIndex == members.front().bendIndex; });
        const auto primaryOrder = static_cast<std::size_t>(primary - request.operations.begin());
        members.erase(members.begin());
        return tryCandidate(mask, primaryOrder, members);
    }
    bool search(Mask mask) {
        cancelled(stop);
        if (!mask)
            return true;
        if (dead.contains(mask))
            return false;
        const auto singles = candidates(mask);
        const Mask prioritized = commonAssemblyPhase && !commonAssemblyOverride ? earlyStroke : 0;
        const auto earlyGroup = [&](std::size_t index) -> Mask {
            return (prioritized & (Mask{1} << index)) ? prioritized : 0;
        };
        Mask triedSingles = 0;
        // In reverse search, undo an intervening tab first so the continuous
        // die can be checked with that tab flat in the forward operation.
        for (const auto order : singles) {
            const auto &op = request.operations[order];
            const auto index = op.bendIndex;
            if (!earlyGroup(index) && !requiredStroke[index] &&
                std::popcount(partitionStroke[index]) <= 1 &&
                std::any_of(reverseTabs.begin(), reverseTabs.end(), [&](const auto &hint) {
                    return hint.bend == index && (mask & hint.neighbours) == hint.neighbours;
                })) {
                triedSingles |= Mask{1} << index;
                if (tryCandidate(mask, order))
                    return true;
            }
        }
        std::set<Mask> triedGroups;
        for (const auto order : singles) {
            const auto group = requiredStroke[request.operations[order].bendIndex];
            if (!group || (mask & group) != group || !triedGroups.insert(group).second)
                continue;
            std::vector<RouteOperation> members;
            const auto groupSize = static_cast<std::size_t>(std::popcount(group));
            for (std::size_t i = 0; i < request.operations.size(); ++i) {
                const auto &member = request.operations[i];
                if (i != order && (group & (Mask{1} << member.bendIndex)) &&
                    (request.automatic || (i < order && order - i < groupSize)))
                    members.push_back(member);
            }
            if (members.size() + 1 != groupSize)
                continue;
            if (tryJointCandidate(mask, order, std::move(members)))
                return true;
        }
        for (const auto order : singles) {
            const auto &op = request.operations[order];
            const auto early = earlyGroup(op.bendIndex);
            if (requiredStroke[op.bendIndex] || !request.allowJointBends ||
                !jointNeighbours[op.bendIndex] || (early && (mask & earlyStrokeNeighbours)))
                continue;
            std::vector<RouteOperation> additional;
            Mask group = Mask{1} << op.bendIndex;
            // One maximal compatible class and a local pair, not all subsets.
            const auto &analysis = OcctDocumentAccess::simulationBends(*native);
            for (std::size_t other = request.operations.size(); other-- > 0;) {
                const auto &member = request.operations[other];
                const Mask bit = Mask{1} << member.bendIndex;
                if (requiredStroke[member.bendIndex] || !(mask & bit) ||
                    !(jointNeighbours[op.bendIndex] & bit) ||
                    earlyGroup(member.bendIndex) != early ||
                    member.strokePartition != op.strokePartition ||
                    (op.strokePartition && !(partitionStroke[op.bendIndex] & bit)) ||
                    (!request.allowAxialPlacement && request.withTools &&
                     member.workpieceOffsetMm != op.workpieceOffsetMm) ||
                    std::abs(member.target.angleRadians - op.target.angleRadians) >
                        analysis.angleToleranceRadians ||
                    std::abs(member.target.innerRadiusMm - op.target.innerRadiusMm) > tolerance ||
                    (request.withTools &&
                     (member.tools != op.tools || member.assignment != op.assignment) &&
                     !(mayPlan(op.bendIndex) && mayPlan(member.bendIndex) &&
                       !request.assemblySearch->compactOnly && op.assignment && member.assignment &&
                       sameToolSetupExceptAssemblies(*op.assignment, *member.assignment))))
                    continue;
                if (!request.automatic &&
                    (other >= order || order - other != additional.size() + 1))
                    continue;
                additional.push_back(member);
                group |= bit;
            }
            if (additional.empty() || !triedGroups.insert(group).second)
                continue;
            if ((early && group != early) ||
                (op.strokePartition && group != partitionStroke[op.bendIndex]))
                continue;
            if (tryJointCandidate(mask, order, additional))
                return true;
            if (!early && !op.strokePartition && additional.size() > 1) {
                const auto &flatBends = flat->info().bends;
                const auto centre = [&](std::size_t index) {
                    const auto at =
                        std::find_if(flatBends.begin(), flatBends.end(),
                                     [&](const auto &b) { return b.bendIndex == index; });
                    const auto line = at->centreLine();
                    return gp_Pnt((line[0].x + line[1].x) / 2, (line[0].y + line[1].y) / 2, 0);
                };
                const auto origin = centre(op.bendIndex);
                const auto closest = std::min_element(
                    additional.begin(), additional.end(), [&](const auto &a, const auto &b) {
                        return origin.SquareDistance(centre(a.bendIndex)) <
                               origin.SquareDistance(centre(b.bendIndex));
                    });
                const Mask pair = (Mask{1} << op.bendIndex) | (Mask{1} << closest->bendIndex);
                if (triedGroups.insert(pair).second && tryJointCandidate(mask, order, {*closest}))
                    return true;
            }
        }
        for (const auto order : singles)
            if (const auto index = request.operations[order].bendIndex;
                !(triedSingles & (Mask{1} << index)) && !earlyGroup(index) &&
                !requiredStroke[index] && std::popcount(partitionStroke[index]) <= 1 &&
                tryCandidate(mask, order))
                return true;
        dead.insert(mask);
        return false;
    }
};
} // namespace
struct SingleBendPreviewBuilder::RouteCache : CacheData {};
struct SingleBendPreviewBuilder::RouteContinuation {
    std::optional<RouteSearch::ConfirmedPath> path;
};
SingleBendPreviewBuilder::SingleBendPreviewBuilder(std::shared_ptr<ToolGeometryCache> cache)
    : toolCache_(std::move(cache)) {}
SingleBendPreviewBuilder::~SingleBendPreviewBuilder() = default;
struct SingleBendPreviewBuilder::SingleCache {
    struct Key {
        std::size_t bend;
        core::BendTarget target;
        bool reversed, motion;
        core::PressTools tools;
        std::optional<core::ToolAssignment> assignment;
        std::optional<double> supportLimit;
        double axialOffset;
        bool operator==(const Key &) const = default;
    };
    DocumentPtr source;
    std::mutex mutex;
    std::list<std::pair<Key, BendPreviewResult>> entries;
    std::mutex workpieceMutex;
    BendWorkpieceReuse workpieces;
};
BendPreviewResult SingleBendPreviewBuilder::cachedOperation(
    DocumentPtr document, std::size_t index, core::BendTarget target, bool reversed,
    std::stop_token stop, core::PressTools tools, bool motion,
    std::optional<core::ToolAssignment> assignment, std::optional<double> limit,
    double workpieceOffsetMm) const {
    if (stop.stop_requested())
        return BendPreviewError{BendPreviewErrorCode::Cancelled, "Cancelled"};
    std::shared_ptr<SingleCache> cache;
    std::shared_ptr<RouteCache> checked;
    {
        std::lock_guard guard(routeCacheMutex_);
        if (!singleCache_ || singleCache_->source != document) {
            singleCache_ = std::make_shared<SingleCache>();
            singleCache_->source = document;
        }
        cache = singleCache_;
        if (routeCache_ && routeCache_->source == document)
            checked = routeCache_;
    }
    const SingleCache::Key key{index, target,     reversed, motion,
                               tools, assignment, limit,    workpieceOffsetMm};
    {
        std::lock_guard guard(cache->mutex);
        for (auto it = cache->entries.begin(); it != cache->entries.end(); ++it)
            if (it->first == key) {
                auto result = it->second;
                cache->entries.splice(cache->entries.begin(), cache->entries, it);
                return result;
            }
    }
    const auto native = std::dynamic_pointer_cast<const CadDocument>(document);
    BendPreviewPtr reused;
    if (motion && checked && native) {
        const auto &analysis = OcctDocumentAccess::simulationBends(*native);
        const auto &bends = analysis.bends;
        // A standalone operation keeps every other source bend formed. Only a
        // complete-source state with one active zone is equivalent; intermediate
        // route states and grouped strokes cannot satisfy this request.
        if (analysis.status == BendRecognitionStatus::Completed &&
            analysis.interiorContourDiagnostics.empty() && index < bends.size() &&
            bends.size() <= maximumSheetBends &&
            (!checked->thickness || *checked->thickness == bends[index].thicknessMm)) {
            const auto full = (Mask{1} << bends.size()) - 1;
            std::lock_guard guard(checked->mutex);
            const auto found = checked->transitions.findMatching([&](const auto &entry,
                                                                     const auto &transition) {
                const auto &preview = transition.preview;
                const auto &input = *entry.inputs;
                const auto &op = input.operation;
                return entry.mask == full && entry.jointInputs.empty() &&
                       entry.fixedSecond == reversed && entry.axialOffset == workpieceOffsetMm &&
                       input.withTools && !input.manualExtraction &&
                       input.partialEndSupport == (!limit || *limit > 0) &&
                       (!input.partialEndSupport || input.maximumEndSupportLossMm == limit) &&
                       op.bendIndex == index && op.target == target && op.tools == tools &&
                       op.assignment == assignment && preview && !preview->unverifiedDraft() &&
                       preview->activeBendCount() == 1 &&
                       preview->otherFormedBends() == bends.size() - 1 && preview->pressMotion() &&
                       preview->punchRetraction() && preview->endSupportLimitMm() == limit;
            });
            if (found)
                reused = found->preview;
        }
    }
    if (stop.stop_requested())
        return BendPreviewError{BendPreviewErrorCode::Cancelled, "Cancelled"};
    const auto reference = native && index < native->metadata().bendAnalysis.bends.size()
                               ? std::optional{normalBendAxis(*native, index)}
                               : std::nullopt;
    BendPreviewResult result = reused;
    if (!reused) {
        // Tool changes can share the prepared sheet. The new installation still
        // runs all its own collision, support and return checks.
        std::lock_guard guard(cache->workpieceMutex);
        if (stop.stop_requested())
            return BendPreviewError{BendPreviewErrorCode::Cancelled, "Cancelled"};
        result = buildBendOperation(document, index, target, reversed, stop, tools, motion,
                                    std::move(assignment), !limit || *limit > 0, limit, reference,
                                    true, nullptr, {}, workpieceOffsetMm, &cache->workpieces);
    }
    const auto *error = std::get_if<BendPreviewError>(&result);
    if (!stop.stop_requested() && (!error || stableRejection(error->code))) {
        std::lock_guard guard(cache->mutex);
        cache->entries.emplace_front(key, result);
        while (cache->entries.size() > 4)
            cache->entries.pop_back();
    }
    return result;
}
void SingleBendPreviewBuilder::discardRouteCache() const {
    std::shared_ptr<RouteCache> old;
    std::shared_ptr<SingleCache> oldSingle;
    {
        std::lock_guard lock(routeCacheMutex_);
        old = std::move(routeCache_);
        oldSingle = std::move(singleCache_);
    }
}
RouteDraftResult SingleBendPreviewBuilder::buildRouteDraft(DocumentPtr document,
                                                           RouteDraftRequest request,
                                                           std::stop_token stop) const {
    return buildRouteDraftWithPose(std::move(document), std::move(request), stop, {});
}
RouteDraftResult
SingleBendPreviewBuilder::buildRouteDraftWithPose(DocumentPtr document, RouteDraftRequest request,
                                                  std::stop_token stop,
                                                  const RouteDraftPoseObserver &onPose) const {
    GeometryCacheScope cacheScope(toolCache_, stop);
    try {
        cancelled(stop);
        const auto native = std::dynamic_pointer_cast<const CadDocument>(document);
        check(bool(native), "Unsupported draft document");
        const auto &analysis = native->metadata().bendAnalysis;
        const auto n = analysis.bends.size();
        if (!n || n > maximumSheetBends || request.operations.size() != n || request.step > n)
            return BendRouteError{BendRouteErrorCode::InvalidInput,
                                  "Requires every bend, up to " +
                                      std::to_string(maximumSheetBends) + " zones"};
        if ((request.allowPartialEndSupport && !request.withTools) ||
            (request.maximumEndSupportLossMm &&
             (!request.allowPartialEndSupport ||
              !validEndSupportLimitMm(*request.maximumEndSupportLossMm))))
            return BendRouteError{BendRouteErrorCode::InvalidInput,
                                  "Partial end support requires explicit tool preview"};
        std::set<std::size_t> indices;
        std::set<std::string> ids;
        for (const auto &op : request.operations) {
            if (!validWorkpieceOffset(op.workpieceOffsetMm) || op.bendIndex >= n ||
                !indices.insert(op.bendIndex).second || op.id.empty() ||
                !ids.insert(op.id).second || !core::validBendTarget(op.target))
                return BendRouteError{BendRouteErrorCode::InvalidInput, "Invalid draft operations"};
            const auto &b = analysis.bends[op.bendIndex];
            if (std::abs(op.target.angleRadians - b.angleRadians) >
                    analysis.angleToleranceRadians ||
                std::abs(op.target.innerRadiusMm - b.innerRadiusMm) > analysis.lengthToleranceMm ||
                (request.manualThicknessMm &&
                 (!std::isfinite(*request.manualThicknessMm) ||
                  std::abs(*request.manualThicknessMm - b.thicknessMm) >
                      analysis.lengthToleranceMm)))
                return BendRouteError{BendRouteErrorCode::InvalidInput,
                                      "Draft target must match CAD", op.bendIndex};
        }
        const auto strokes = routeDraftStrokes(request, analysis);
        if (request.step > strokes.size())
            return BendRouteError{BendRouteErrorCode::InvalidInput, "Invalid draft stroke"};
        const auto &stroke = strokes[request.step ? request.step - 1 : 0];
        const auto &active = request.operations[stroke.front()];
        if (request.withTools && std::any_of(stroke.begin(), stroke.end(), [&](auto position) {
                const auto &member = request.operations[position];
                return member.tools != active.tools || member.assignment != active.assignment ||
                       member.workpieceReversed != active.workpieceReversed ||
                       member.workpieceOffsetMm != active.workpieceOffsetMm;
            }))
            return BendRouteError{BendRouteErrorCode::InvalidInput,
                                  "Для участков одного гиба нужна общая оснастка и установка.",
                                  active.bendIndex};
        if (request.withTools && active.tools &&
            !core::standardAirBendOpening(analysis.bends[active.bendIndex].thicknessMm,
                                          active.tools->openingMm))
            return BendRouteError{BendRouteErrorCode::InvalidInput,
                                  "V is below the current standard air-bending scope",
                                  active.bendIndex, 0, BendPreviewErrorCode::NarrowDieOpening};
        std::shared_ptr<RouteCache> work;
        {
            std::lock_guard lock(routeCacheMutex_);
            cancelled(stop);
            if (!routeCache_ || routeCache_->source != document ||
                routeCache_->thickness != request.manualThicknessMm) {
                routeCache_ = std::make_shared<RouteCache>();
                routeCache_->source = document;
                routeCache_->thickness = request.manualThicknessMm;
            }
            work = routeCache_;
        }
        std::lock_guard lock(work->mutex);
        cancelled(stop);
        if (const auto result = work->drafts.find(document, request)) {
            cancelled(stop);
            return result;
        }
        if (!work->flat) {
            const auto result = prepareRouteFlatPattern(document, request.manualThicknessMm, stop);
            if (const auto *e = std::get_if<FlatPatternError>(&result))
                return sheetPreparationError(*e);
            cancelled(stop);
            work->flat = routeFlat(std::get<FlatPatternPtr>(result), analysis);
        }
        const bool reused = bool(work->draftBasis);
        if (!work->draftBasis) {
            const auto &layout = OcctFlatPatternAccess::layout(*work->flat);
            work->draftBasis = std::make_shared<RouteDraftBasis>(
                document, std::shared_ptr<const SheetLayout>(work->flat, &layout), stop);
        }
        const auto result = work->draftBasis->build(std::move(request), reused, stop, onPose);
        cancelled(stop);
        work->drafts.remember(result);
        return result;
    } catch (const BendRouteError &e) {
        return e;
    } catch (const Standard_Failure &e) {
        return BendRouteError{BendRouteErrorCode::Failed,
                              e.GetMessageString() ? e.GetMessageString() : "Draft CAD failure"};
    } catch (const std::exception &e) {
        if (stop.stop_requested())
            return BendRouteError{BendRouteErrorCode::Cancelled, "Cancelled"};
        return BendRouteError{BendRouteErrorCode::Failed, e.what()};
    }
}
BendRouteResult SingleBendPreviewBuilder::buildRoute(DocumentPtr document, BendRouteRequest request,
                                                     std::stop_token stop) const {
    return buildRouteImpl(std::move(document), std::move(request), stop, 0);
}
BendRouteResult
SingleBendPreviewBuilder::buildRouteImpl(DocumentPtr document, BendRouteRequest request,
                                         std::stop_token stop, unsigned pairedContinuationTimeMs,
                                         bool earlyAssemblyOnly, bool rewardProgress,
                                         RouteContinuation *checkpoint) const {
    const auto trialStarted = std::chrono::steady_clock::now();
    GeometryCacheScope cacheScope(toolCache_, stop);
    try {
        cancelled(stop);
        const auto native = std::dynamic_pointer_cast<const CadDocument>(document);
        check(native != nullptr, "Unsupported document type");
        const auto &analysis = OcctDocumentAccess::simulationBends(*native);
        const auto n = analysis.bends.size();
        if (request.onProgress)
            request.onProgress({BendRoutePhase::Preparing, 0, 0, 0, std::nullopt});
        if (request.manualExtraction && !request.withTools)
            return BendRouteError{BendRouteErrorCode::InvalidInput,
                                  "Manual extraction requires tools"};
        if ((request.allowPartialEndSupport && !request.withTools) ||
            (request.maximumEndSupportLossMm &&
             (!request.allowPartialEndSupport ||
              !validEndSupportLimitMm(*request.maximumEndSupportLossMm))))
            return BendRouteError{BendRouteErrorCode::InvalidInput,
                                  "Partial end support requires explicit tool preview"};
        if (!n || n > maximumSheetBends || request.operations.size() != n ||
            !request.maximumChecks || request.maximumChecks > 512 || !request.maximumTimeMs ||
            request.maximumTimeMs > 120000 ||
            (request.manualThicknessMm &&
             (!std::isfinite(*request.manualThicknessMm) || *request.manualThicknessMm <= 0)))
            return BendRouteError{BendRouteErrorCode::InvalidInput,
                                  "Requires every recognized bend, up to " +
                                      std::to_string(maximumSheetBends) + " zones"};
        if ((request.allowAxialPlacement && (!request.automatic || !request.withTools)) ||
            !validRouteAssemblySearch(request))
            return BendRouteError{BendRouteErrorCode::InvalidInput,
                                  "Invalid assembly search scope"};
        if (!request.toolVariants.empty()) {
            if (!request.automatic || !request.withTools || request.toolVariants.size() > 64)
                return BendRouteError{
                    BendRouteErrorCode::InvalidInput,
                    "Checked tooling requires an automatic tool route and up to 64 variants"};
            const auto started = std::chrono::steady_clock::now();
            BendRouteStatistics totals;
            std::size_t attempts = 0;
            BendRouteError last{BendRouteErrorCode::NoRoute, "No checked tooling variant passed"};
            std::optional<double> invariantGaugeSpan;
            std::vector<std::size_t> toolOrder;
            std::vector<std::pair<double, std::size_t>> shapeRanks;
            const auto rankStarted = std::chrono::steady_clock::now();
            bool attemptedShapeRanking = false;
            for (std::size_t choice = 0; choice < request.toolVariants.size(); ++choice) {
                cancelled(stop);
                toolOrder.push_back(choice);
                if (!request.rankToolShapes)
                    continue;
                const auto &variant = request.toolVariants[choice];
                std::vector<core::ToolFlangeHint> hints;
                for (const auto &hint : document->metadata().toolShapeHints) {
                    if (!routeToolVariantApplies(variant, hint.bendIndex))
                        continue;
                    const auto present = [&](std::size_t id) {
                        return id < analysis.bends.size() &&
                               std::any_of(
                                   request.operations.begin(), request.operations.end(),
                                   [&](const auto &op) {
                                       const auto &b = analysis.bends[id];
                                       return op.bendIndex == id &&
                                              std::abs(op.target.angleRadians - b.angleRadians) <=
                                                  analysis.angleToleranceRadians &&
                                              std::abs(op.target.innerRadiusMm - b.innerRadiusMm) <=
                                                  analysis.lengthToleranceMm;
                                   });
                    };
                    if (present(hint.bendIndex) && present(hint.neighbourBendIndex))
                        hints.push_back(hint);
                }
                const double thickness =
                    request.manualThicknessMm.value_or(analysis.bends.front().thicknessMm);
                attemptedShapeRanking |= !hints.empty();
                if (const auto risk =
                        core::toolShapeRisk(variant.assignment, hints, thickness, stop))
                    shapeRanks.emplace_back(*risk, choice);
            }
            std::stable_sort(shapeRanks.begin(), shapeRanks.end(),
                             [](auto a, auto b) { return a.first < b.first; });
            std::vector<std::size_t> knownSlots;
            for (const auto &rank : shapeRanks)
                knownSlots.push_back(rank.second);
            std::sort(knownSlots.begin(), knownSlots.end());
            for (std::size_t i = 0; i < knownSlots.size(); ++i)
                toolOrder[knownSlots[i]] = shapeRanks[i].second;
            totals.shapeRankedToolVariants = shapeRanks.size();
            totals.toolShapeRankingUs =
                attemptedShapeRanking ? static_cast<std::uint64_t>(
                                            std::chrono::duration_cast<std::chrono::microseconds>(
                                                std::chrono::steady_clock::now() - rankStarted)
                                                .count())
                                      : 0;
            if (std::any_of(request.toolVariants.begin(), request.toolVariants.end(),
                            [](const auto &variant) { return variant.preferredFirst; }))
                std::stable_partition(toolOrder.begin(), toolOrder.end(), [&](std::size_t index) {
                    return request.toolVariants[index].preferredFirst;
                });
            const auto add = [&](const BendRouteStatistics &s) {
                totals.builtStates += s.builtStates;
                totals.reusedStates += s.reusedStates;
                totals.builtTransitions += s.builtTransitions;
                totals.reusedTransitions += s.reusedTransitions;
                totals.confirmedTransitions += s.confirmedTransitions;
                totals.reusedRejections += s.reusedRejections;
                totals.reorderedStates += s.reorderedStates;
                totals.reusedFlatPattern |= s.reusedFlatPattern;
                totals.usedProfilePriority |= s.usedProfilePriority;
                totals.gaugePrunedToolVariants += s.gaugePrunedToolVariants;
                totals.backgauge += s.backgauge;
                totals.shapeRankedToolVariants += s.shapeRankedToolVariants;
                totals.toolShapeRankingUs += s.toolShapeRankingUs;
                totals.plannedAssemblies += s.plannedAssemblies;
                totals.reusedAssemblyPlans += s.reusedAssemblyPlans;
                totals.plannedDieWindows += s.plannedDieWindows;
                totals.reusedDieWindowPlans += s.reusedDieWindowPlans;
                totals.preparedOperations += s.preparedOperations;
                totals.reusedOperationPreparations += s.reusedOperationPreparations;
                totals.operationPreparationUs += s.operationPreparationUs;
                totals.placementEvaluationUs += s.placementEvaluationUs;
                totals.preparedWorkpieces += s.preparedWorkpieces;
                totals.reusedWorkpieces += s.reusedWorkpieces;
                totals.checkedWorkpieceSections += s.checkedWorkpieceSections;
                totals.reusedWorkpieceSections += s.reusedWorkpieceSections;
                totals.toolAccessRankedStates += s.toolAccessRankedStates;
                totals.commonAssemblyPasses += s.commonAssemblyPasses;
                totals.commonAssemblyChecks += s.commonAssemblyChecks;
                totals.usedCommonAssembly |= s.usedCommonAssembly;
            };
            bool limited = false, unsupported = false;
            std::vector<bool> tested(toolOrder.size(), false);
            std::vector<std::size_t> earlyChoices;
            const auto earlyChecks = request.maximumChecks / 3;
            if (request.preferCommonAssembly && request.rankCandidates && request.rankToolAccess &&
                request.allowJointBends && request.assemblySearch &&
                !request.assemblySearch->compactOnly && n > 2 && earlyChecks / 2 >= n &&
                !request.toolVariants[toolOrder.front()].bendIndex &&
                std::any_of(request.operations.begin(), request.operations.end(),
                            [&](const auto &op) {
                                return !op.strokePartition && op.bendIndex < n &&
                                       analysis.bends[op.bendIndex].interruptedStroke;
                            })) {
                const auto first = toolOrder.front();
                const auto &pair = request.toolVariants[first].assignment;
                const auto other =
                    std::find_if(toolOrder.begin() + 1, toolOrder.end(), [&](auto index) {
                        const auto &variant = request.toolVariants[index];
                        const auto &a = variant.assignment;
                        return !variant.bendIndex &&
                               (a.punch.id != pair.punch.id || a.die.id != pair.die.id ||
                                a.groove != pair.groove);
                    });
                if (other != toolOrder.end())
                    earlyChoices = {first, *other};
            }
            const auto earlyTime = request.maximumTimeMs - request.maximumTimeMs / 3;
            const auto timeBudget = std::chrono::milliseconds(request.maximumTimeMs);
            bool continued = false;
            struct TrialContinuation {
                RouteContinuation checkpoint;
                std::size_t choice = 0;
            };
            TrialContinuation bestPreferred, bestAlternative;
            const bool preferredFirst = request.toolVariants[toolOrder.front()].preferredFirst;
            std::size_t nextPass = 0;
            while (true) {
                cancelled(stop);
                const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - started);
                const auto spent =
                    (elapsed - (continued ? timeBudget : std::chrono::milliseconds{0})).count();
                const bool outOfTime = spent >= request.maximumTimeMs;
                const bool exhausted = nextPass == earlyChoices.size() + toolOrder.size();
                if (attempts >= request.maximumChecks || outOfTime || exhausted) {
                    if (!continued && request.continueAfterProgress && request.reuseCalculations &&
                        outOfTime && elapsed < 2 * timeBudget && (!exhausted || limited) &&
                        attempts < request.maximumChecks && totals.confirmedTransitions > 0) {
                        // The fallback can resume when its turn arrives, without taking priority.
                        const auto &priority = preferredFirst ? bestPreferred : bestAlternative;
                        if (priority.checkpoint.path) {
                            const auto found =
                                std::find(toolOrder.begin(), toolOrder.end(), priority.choice);
                            std::rotate(toolOrder.begin(), found, std::next(found));
                        }
                        continued = true;
                        limited = true;
                        earlyChoices.clear();
                        nextPass = 0;
                        continue;
                    }
                    limited |= !exhausted;
                    break;
                }
                const auto pass = nextPass++;
                const bool early = pass < earlyChoices.size();
                const auto slot = early ? pass : pass - earlyChoices.size();
                const auto choice = early ? earlyChoices[slot] : toolOrder[slot];
                if (early && (spent >= earlyTime || attempts + n > earlyChecks))
                    continue;
                auto trial = request;
                if (!applyRouteToolVariant(trial, choice))
                    return BendRouteError{BendRouteErrorCode::InvalidInput,
                                          "Invalid checked-tooling snapshot"};
                for (const auto &op : trial.operations)
                    if (!op.tools || op.bendIndex >= n ||
                        !core::standardAirBendOpening(request.manualThicknessMm.value_or(
                                                          analysis.bends[op.bendIndex].thicknessMm),
                                                      op.tools->openingMm))
                        return BendRouteError{BendRouteErrorCode::InvalidInput,
                                              "Checked tooling violates the minimum opening rule"};
                trial.toolVariants.clear();
                if (request.onProgress)
                    trial.onProgress = [report = request.onProgress, choice,
                                        count = request.toolVariants.size(), attempts,
                                        continued](BendRouteProgress p) {
                        if (continued && p.phase != BendRoutePhase::Checking)
                            return;
                        p.variant = choice;
                        p.variants = count;
                        p.checkedOperations += attempts;
                        report(std::move(p));
                    };
                const auto checksLeft = request.maximumChecks - attempts;
                const auto timeLeft = request.maximumTimeMs - static_cast<unsigned>(spent);
                // Give the highest ranked pairs a useful first pass while reserving
                // budget for alternatives. Leave at least one stroke per bend when
                // the remaining check budget permits a split.
                const auto shares = std::min({std::size_t{3}, toolOrder.size() - slot,
                                              std::max(std::size_t{1}, checksLeft / n)});
                trial.maximumChecks = early
                                          ? (earlyChecks - attempts) / (earlyChoices.size() - slot)
                                          : checksLeft / shares;
                trial.maximumTimeMs = early
                                          ? (earlyTime - static_cast<unsigned>(spent)) /
                                                static_cast<unsigned>(earlyChoices.size() - slot)
                                          : std::max(1u, timeLeft / static_cast<unsigned>(shares));
                if (!trial.maximumTimeMs)
                    continue;
                if (invariantGaugeSpan &&
                    std::any_of(trial.operations.begin(), trial.operations.end(),
                                [&](const auto &op) {
                                    return op.tools && op.tools->backgauge &&
                                           core::minimumGaugeSpanMm(*op.tools->backgauge) >
                                               *invariantGaugeSpan + analysis.lengthToleranceMm * 4;
                                })) {
                    ++totals.gaugePrunedToolVariants;
                    continue;
                }
                // A promising shared assembly can finish its existing path before
                // another profile takes the worker. Reserve time for alternatives.
                const auto continuation = shares > 1 ? timeLeft - timeLeft / 5 : 0;
                const bool canResume = request.continueAfterProgress && request.reuseCalculations &&
                                       !early && !request.toolVariants[choice].bendIndex;
                auto &best =
                    request.toolVariants[choice].preferredFirst ? bestPreferred : bestAlternative;
                RouteContinuation saved;
                if (continued && choice == best.choice)
                    saved.path = std::exchange(best.checkpoint.path, std::nullopt);
                auto result =
                    buildRouteImpl(document, std::move(trial), stop, early ? 0 : continuation,
                                   early, !early && slot == 0, canResume ? &saved : nullptr);
                if (!continued && saved.path &&
                    (!best.checkpoint.path || std::popcount(saved.path->remaining) <
                                                  std::popcount(best.checkpoint.path->remaining)))
                    best = {std::move(saved), choice};
                if (const auto *error = std::get_if<BendRouteError>(&result);
                    error && error->code == BendRouteErrorCode::InvalidInput &&
                    error->operationError == BendPreviewErrorCode::ToolTooShort &&
                    error->evaluatedOperations == 0) {
                    // The fixed assembly cannot cover a bend in any pose.
                    // The next variant has its own assembly and retains the check budget.
                    if (totals.testedToolVariants == 0)
                        last = *error;
                    continue;
                }
                const auto markTested = [&] {
                    if (!tested[choice]) {
                        tested[choice] = true;
                        ++totals.testedToolVariants;
                    }
                };
                if (const auto *route = std::get_if<BendRoutePtr>(&result)) {
                    markTested();
                    attempts += (*route)->evaluatedOperations;
                    add((*route)->statistics);
                    auto accepted = std::make_shared<BendRoute>(**route);
                    accepted->selectedToolVariant = choice;
                    accepted->evaluatedOperations = attempts;
                    accepted->statistics = totals;
                    return BendRoutePtr(std::move(accepted));
                }
                auto error = std::get<BendRouteError>(std::move(result));
                if (!early || error.statistics.commonAssemblyPasses)
                    markTested();
                if (error.invariantGaugeSpanMm)
                    invariantGaugeSpan = error.invariantGaugeSpanMm;
                attempts += error.evaluatedOperations;
                add(error.statistics);
                if (early && error.code == BendRouteErrorCode::SearchLimit)
                    continue;
                last = std::move(error);
                // A partial verdict for one pair does not preclude testing another.
                // Document-wide errors still terminate the request immediately.
                if (last.code == BendRouteErrorCode::SearchLimit)
                    limited = true;
                else if (last.code == BendRouteErrorCode::Unsupported && last.bendIndex)
                    unsupported = true;
                else if (last.code != BendRouteErrorCode::NoRoute)
                    break;
                if (!early && (last.code == BendRouteErrorCode::SearchLimit ||
                               last.code == BendRouteErrorCode::Unsupported)) {
                    const auto &pair = request.toolVariants[choice].assignment;
                    const auto next = toolOrder.begin() + static_cast<std::ptrdiff_t>(slot + 1);
                    const auto different = std::find_if(next, toolOrder.end(), [&](std::size_t i) {
                        const auto &other = request.toolVariants[i].assignment;
                        return pair.punch.id != other.punch.id || pair.die.id != other.die.id ||
                               pair.groove != other.groove;
                    });
                    if (different != toolOrder.end())
                        std::rotate(next, different, std::next(different));
                }
            }
            if (last.code == BendRouteErrorCode::NoRoute ||
                (last.code == BendRouteErrorCode::Unsupported && last.bendIndex)) {
                if (limited)
                    last.code = BendRouteErrorCode::SearchLimit;
                else if (unsupported)
                    last.code = BendRouteErrorCode::Unsupported;
            }
            last.evaluatedOperations = attempts;
            last.statistics = totals;
            last.invariantGaugeSpanMm = invariantGaugeSpan;
            return last;
        }
        std::set<std::size_t> indices;
        std::set<std::string> ids;
        std::optional<BendRouteError> shortAssembly;
        for (const auto &op : request.operations) {
            if (!validWorkpieceOffset(op.workpieceOffsetMm) || op.bendIndex >= n ||
                !indices.insert(op.bendIndex).second || op.id.empty() ||
                !ids.insert(op.id).second || !core::validBendTarget(op.target))
                return BendRouteError{BendRouteErrorCode::InvalidInput, "Invalid route operations"};
            const auto &b = analysis.bends[op.bendIndex];
            if (std::abs(op.target.angleRadians - b.angleRadians) >
                    analysis.angleToleranceRadians ||
                std::abs(op.target.innerRadiusMm - b.innerRadiusMm) > analysis.lengthToleranceMm ||
                (request.manualThicknessMm &&
                 std::abs(*request.manualThicknessMm - b.thicknessMm) > analysis.lengthToleranceMm))
                return BendRouteError{BendRouteErrorCode::InvalidInput,
                                      "Route target/thickness must match the CAD", op.bendIndex};
            if (request.withTools &&
                (!op.tools || !core::validPressTools(*op.tools) ||
                 !core::standardAirBendOpening(b.thicknessMm, op.tools->openingMm) ||
                 (op.assignment && core::toolParameters(*op.assignment) != op.tools)))
                return BendRouteError{BendRouteErrorCode::InvalidInput,
                                      "Missing or inconsistent route tool", op.bendIndex};
            if (request.withTools) {
                const BendRouteToolLengthIssue lengths{b.lengthMm, core::punchLengthMm(*op.tools),
                                                       op.tools->lengthMm};
                const bool planning =
                    request.assemblySearch && op.assignment &&
                    std::find(request.assemblySearch->bendIndices.begin(),
                              request.assemblySearch->bendIndices.end(),
                              op.bendIndex) != request.assemblySearch->bendIndices.end();
                const auto core = allowsShortToolEndSupport(request.allowPartialEndSupport,
                                                            request.maximumEndSupportLossMm) &&
                                          op.assignment && continuousDrawingTools(*op.assignment)
                                      ? trimmedAxialCore(b)
                                      : std::nullopt;
                const bool coreLength =
                    core && std::min(lengths.punchLengthMm, lengths.dieLengthMm) +
                                    analysis.lengthToleranceMm >=
                                (*core)[1] - (*core)[0];
                if (!lengths.coversBend(analysis.lengthToleranceMm) && !planning && !coreLength &&
                    !shortAssembly)
                    shortAssembly =
                        BendRouteError{BendRouteErrorCode::InvalidInput,
                                       "The selected tool assembly is shorter than the bend line",
                                       op.bendIndex,
                                       0,
                                       BendPreviewErrorCode::ToolTooShort,
                                       lengths};
            }
        }
        if (shortAssembly)
            return *shortAssembly;
        if (request.withTools &&
            std::any_of(request.operations.begin(), request.operations.end(), [](const auto &op) {
                return op.tools && op.tools->backgauge &&
                       core::minimumGaugeSpanMm(*op.tools->backgauge) > 0;
            })) {
            if (const auto span = backgaugeInvariantSpan(*native, stop))
                for (const auto &op : request.operations)
                    if (op.tools && op.tools->backgauge &&
                        core::minimumGaugeSpanMm(*op.tools->backgauge) >
                            *span + analysis.lengthToleranceMm * 4) {
                        std::ostringstream reason;
                        reason << std::setprecision(6) << "Для контактов упора доступно не более "
                               << *span << " мм; текущая схема базирования требует "
                               << core::minimumGaugeSpanMm(*op.tools->backgauge)
                               << " мм. Проверьте настройки упора.";
                        BendRouteError failure{BendRouteErrorCode::NoRoute, reason.str(),
                                               op.bendIndex, 0,
                                               BendPreviewErrorCode::BackgaugeUnavailable};
                        failure.invariantGaugeSpanMm = span;
                        return failure;
                    }
        }
        std::shared_ptr<RouteCache> work;
        if (request.reuseCalculations) {
            std::lock_guard lock(routeCacheMutex_);
            cancelled(stop);
            if (!routeCache_ || routeCache_->source != document ||
                routeCache_->thickness != request.manualThicknessMm) {
                routeCache_ = std::make_shared<RouteCache>();
                routeCache_->source = document;
                routeCache_->thickness = request.manualThicknessMm;
            }
            work = routeCache_;
        } else {
            work = std::make_shared<RouteCache>();
            work->source = document;
            work->thickness = request.manualThicknessMm;
        }
        std::lock_guard workLock(work->mutex);
        work->transitions.setLimit(std::max(std::size_t{8}, n));
        cancelled(stop);
        const bool reusedFlat = bool(work->flat);
        if (!work->flat) {
            auto flatResult = prepareRouteFlatPattern(document, request.manualThicknessMm, stop);
            if (const auto *e = std::get_if<FlatPatternError>(&flatResult)) {
                if (e->code == FlatPatternErrorCode::Cancelled)
                    discardRouteCache();
                return sheetPreparationError(*e);
            }
            cancelled(stop);
            work->flat = routeFlat(std::get<FlatPatternPtr>(std::move(flatResult)),
                                   native->metadata().bendAnalysis);
        }
        RouteSearch search;
        search.source = document;
        search.native = native;
        search.cache = work.get();
        search.statistics.reusedFlatPattern = reusedFlat;
        search.flat = work->flat;
        search.request = std::move(request);
        search.stop = stop;
        search.pairedContinuationTimeMs = pairedContinuationTimeMs;
        // Include layout preparation in the reserve for the next pair.
        if (rewardProgress && pairedContinuationTimeMs)
            search.progressContinuation.emplace(RouteSearch::ProgressContinuation{
                trialStarted + std::chrono::milliseconds(pairedContinuationTimeMs)});
        search.earlyAssemblyOnly = earlyAssemblyOnly;
        search.inputs.resize(n);
        for (auto operation : search.request.operations) {
            // This flag is a preference; the resolved physical side belongs to the key.
            operation.workpieceReversed = false;
            operation.workpieceOffsetMm = 0;
            if (!search.request.withTools) {
                operation.tools.reset();
                operation.assignment.reset();
            }
            const auto bend = operation.bendIndex;
            search.inputs[bend] = work->intern({std::move(operation), search.request.withTools,
                                                search.request.allowPartialEndSupport,
                                                search.request.maximumEndSupportLossMm,
                                                search.request.manualExtraction});
        }
        search.layout = &OcctFlatPatternAccess::layout(*search.flat);
        if (!search.request.automatic &&
            (search.layout->walls.size() - 1 != n ||
             (search.request.allowJointBends &&
              std::any_of(native->metadata().bendAnalysis.bends.begin(),
                          native->metadata().bendAnalysis.bends.end(),
                          [](const auto &bend) { return bend.interruptedStroke != 0; })))) {
            RouteDraftRequest ordered;
            ordered.operations = std::move(search.request.operations);
            const auto strokes = routeDraftStrokes(ordered, native->metadata().bendAnalysis,
                                                   search.request.allowJointBends);
            search.request.operations.clear();
            search.request.operations.reserve(n);
            for (const auto &stroke : strokes)
                for (const auto position : stroke)
                    search.request.operations.push_back(std::move(ordered.operations[position]));
        }
        search.tolerance = analysis.lengthToleranceMm;
        search.expectedVolume = volume(OcctDocumentAccess::simulationShape(*native));
        double minimumLength = analysis.bends.front().lengthMm;
        for (const auto &bend : analysis.bends)
            minimumLength = std::min(minimumLength, bend.lengthMm);
        search.budget = std::max(1.e-5, minimumLength * analysis.bends.front().thicknessMm *
                                            analysis.lengthToleranceMm * 2.);
        RouteState original{native, std::vector<std::optional<std::size_t>>(n)};
        for (std::size_t i = 0; i < n; ++i)
            original.indices[i] = i;
        const auto full = (Mask{1} << n) - 1;
        work->states.try_emplace(full, std::make_shared<const RouteState>(std::move(original)));
        search.touchState(full);
        if (search.request.automatic && search.request.withTools && search.request.rankCandidates &&
            search.request.allowWorkpieceRotation && !work->gaugeFaces &&
            std::ranges::any_of(search.request.operations,
                                [](const auto &op) { return op.tools && op.tools->backgauge; })) {
            auto references = backgaugeRankingFaces(*native, *search.layout, stop);
            cancelled(stop);
            work->gaugeFaces = std::move(references);
        }
        search.referenceAxes.resize(n);
        for (std::size_t i = 0; i < n; ++i)
            search.referenceAxes[i] = normalBendAxis(*native, i);
        for (const auto &wall : search.layout->walls) {
            cancelled(stop);
            Bnd_Box box;
            BRepBndLib::AddOptimal(wall.solid, box, false, false);
            search.wallBounds.push_back(box);
            double amount = 0;
            if (request.withTools && request.allowWorkpieceRotation)
                try {
                    amount = volume(wall.solid);
                } catch (const Standard_Failure &) {
                    // An unavailable soft hint must not reject a valid route.
                }
            search.wallVolumes.push_back(amount);
        }
        search.jointNeighbours.resize(n);
        search.requiredStroke.resize(n);
        search.partitionStroke.resize(n);
        search.requiredStrokeLength.resize(n);
        std::vector<Mask> wallLinks(search.layout->walls.size());
        for (const auto &link : search.layout->bends)
            wallLinks[link.child] |= Mask{1} << link.bendIndex;
        for (const auto &link : search.layout->bends)
            if (std::popcount(wallLinks[link.child]) > 1)
                search.requiredStroke[link.bendIndex] = wallLinks[link.child];
        const auto &sourceAnalysis = native->metadata().bendAnalysis;
        for (const auto &op : search.request.operations) {
            for (const auto &other : search.request.operations) {
                const Mask bit = Mask{1} << other.bendIndex;
                if ((search.requiredStroke[op.bendIndex] & bit) &&
                    op.strokePartition != other.strokePartition)
                    return BendRouteError{BendRouteErrorCode::Unsupported,
                                          "Участки общей полки должны гнуться вместе.",
                                          op.bendIndex};
                if (op.strokePartition && op.strokePartition == other.strokePartition &&
                    sourceAnalysis.bends[op.bendIndex].interruptedStroke ==
                        sourceAnalysis.bends[other.bendIndex].interruptedStroke)
                    search.partitionStroke[op.bendIndex] |= bit;
            }
        }
        if (search.layout->walls.size() - 1 != n) {
            std::vector<std::size_t> order;
            order.reserve(n);
            for (const auto &link : search.layout->bends)
                order.push_back(link.bendIndex);
            for (const auto &stroke : routeBendStrokes(sourceAnalysis, order, false))
                if (stroke.size() > 1) {
                    const auto length = routeStrokeLengthMm(sourceAnalysis, stroke);
                    for (const auto index : stroke)
                        search.requiredStrokeLength[index] = length;
                }
        }
        const auto &flatBends = search.flat->info().bends;
        for (const auto &a : flatBends)
            for (const auto &b : flatBends) {
                if (a.bendIndex == b.bendIndex || a.direction != b.direction ||
                    std::abs(a.turnRadians - b.turnRadians) > analysis.angleToleranceRadians ||
                    std::abs(a.radiusMm - b.radiusMm) > analysis.lengthToleranceMm)
                    continue;
                const auto line = a.centreLine(), other = b.centreLine();
                const gp_Lin axis(point(line[0]), gp_Dir(gp_Vec(point(line[0]), point(line[1]))));
                if (axis.Distance(point(other[0])) <= analysis.lengthToleranceMm &&
                    axis.Distance(point(other[1])) <= analysis.lengthToleranceMm)
                    search.jointNeighbours[a.bendIndex] |= Mask{1} << b.bendIndex;
            }
        const bool rank = search.request.automatic && search.request.rankCandidates;
        if (rank && search.request.withTools && search.request.rankToolAccess &&
            search.request.allowJointBends) {
            if (!work->reverseTabs)
                work->reverseTabs = reverseTabHints(*search.layout, analysis, flatBends);
            search.reverseTabs = *work->reverseTabs;
        }
        search.sheetFeatures = analyseRouteSheet(*search.layout, n, analysis.angleToleranceRadians,
                                                 rank, rank && search.request.withTools);
        search.statistics.usedProfilePriority = !search.sheetFeatures.profileRank.empty();
        search.prepareToolAccess();
        search.prepareEarlyStroke();
        bool found = false;
        if (search.request.onProgress)
            search.request.onProgress({BendRoutePhase::ToolCandidate, 0, 0, 0, std::nullopt});
        try {
            if (checkpoint && checkpoint->path) {
                auto path = std::exchange(checkpoint->path, std::nullopt);
                found = search.resumeConfirmedPath(std::move(*path));
            }
            if (!found)
                found = earlyAssemblyOnly ? search.tryCommonAssembly(full)
                                          : search.tryCommonHornAssemblies(full, true) ||
                                                search.tryCommonAssembly(full) ||
                                                search.tryCommonHornAssemblies(full) ||
                                                search.searchUnrestricted(full);
        } catch (BendRouteError &e) {
            if (checkpoint && e.code == BendRouteErrorCode::SearchLimit) {
                search.rememberConfirmedPath();
                checkpoint->path = std::move(search.savedPath);
            }
            e.statistics = search.statistics;
            throw;
        }
        if (!found)
            return BendRouteError{earlyAssemblyOnly || search.assemblyLimitReached
                                      ? BendRouteErrorCode::SearchLimit
                                  : search.incomplete ? BendRouteErrorCode::Unsupported
                                                      : BendRouteErrorCode::NoRoute,
                                  search.lastFailure + search.windowHint,
                                  search.failedBend,
                                  search.attempts,
                                  search.lastOperationError,
                                  {},
                                  search.statistics};
        cancelled(stop);
        auto result = std::make_shared<BendRoute>();
        result->source = document;
        result->withTools = search.request.withTools;
        result->manualExtraction = search.request.manualExtraction;
        result->evaluatedOperations = search.attempts;
        result->statistics = search.statistics;
        result->steps.reserve(search.reversed.size());
        for (std::size_t i = search.reversed.size(); i-- > 0;) {
            auto &checked = search.reversed[i];
            const auto &key = search.reversedKeys[i];
            try {
                checked.step.bendLabelAnchors =
                    routeLabelAnchors(*search.layout, analysis, key.mask, checked, stop);
            } catch (const Standard_Failure &) {
                // Display anchors are optional, independent of the checked cycle.
            } catch (const std::runtime_error &) {
                // An unsupported display mapping leaves the checked route available.
            }
            // Retain the successful route beyond the search working set.
            search.remember(key, CheckedTransition{checked.step.preview, checked.rootSide});
            result->steps.push_back(std::move(checked.step));
        }
        if (search.request.reuseCalculations) {
            const auto &first = result->steps.front();
            if (first.additionalBends.empty()) {
                const auto input =
                    std::find_if(search.request.operations.begin(), search.request.operations.end(),
                                 [&](const auto &op) { return op.bendIndex == first.bendIndex; });
                check(input != search.request.operations.end(), "Missing first route input");
                auto active = *input;
                if (first.assemblyAssignment) {
                    active.assignment = *first.assemblyAssignment;
                    active.tools = core::toolParameters(*active.assignment);
                }
                active.workpieceReversed = first.fixedSecond;
                active.workpieceOffsetMm = first.preview->workpieceOffsetMm();
                cancelled(stop);
                work->drafts.rememberBlank(document, std::move(active), first.preview,
                                           first.bendLabelAnchors);
            }
        }
        result->partialEndSupport =
            std::any_of(result->steps.begin(), result->steps.end(),
                        [](const auto &step) { return step.preview->hasPartialEndSupport(); });
        return BendRoutePtr(result);
    } catch (const BendRouteError &e) {
        if (e.code == BendRouteErrorCode::Cancelled)
            discardRouteCache();
        return e;
    } catch (const FlatPatternError &e) {
        return BendRouteError{e.code == FlatPatternErrorCode::Cancelled
                                  ? BendRouteErrorCode::Cancelled
                                  : BendRouteErrorCode::Failed,
                              e.detail};
    } catch (const Standard_Failure &e) {
        return BendRouteError{BendRouteErrorCode::Failed,
                              e.GetMessageString() ? e.GetMessageString() : "OCCT route failure"};
    } catch (const std::exception &e) {
        return BendRouteError{BendRouteErrorCode::Failed, e.what()};
    }
}
} // namespace bending::cad
