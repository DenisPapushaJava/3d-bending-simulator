#include "BendFixtures.h"
#include "ToolFixtures.h"
#include "TrayFixtures.h"
#include "bending/cad/SingleBendPreviewBuilder.h"
#include "bending/cad/StepImporter.h"
#include "bending/cad/occt/PreviewAccess.h"
#include "bending/core/ToolSelection.h"
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <STEPControl_Writer.hxx>
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <set>
#include <stdexcept>
#include <thread>
using namespace bending;
namespace {
void check(bool ok, const char *why) {
    if (!ok)
        throw std::runtime_error(why);
}
application::BendRouteRequest request(application::DocumentPtr doc, double extra = 0) {
    const auto &bends = doc->metadata().bendAnalysis.bends;
    double longest = 0, shortest = 1.e9;
    for (const auto &b : bends) {
        longest = std::max(longest, b.lengthMm);
        shortest = std::min(shortest, b.lengthMm);
    }
    longest = std::round(longest * 1000) / 1000;
    shortest = std::round(shortest * 1000) / 1000;
    auto a = tool_fixture::explicitPair(
        {16, std::numbers::pi / 3, std::numbers::pi / 6, .8, longest + extra, 10});
    std::vector<core::ToolSegment> stock{{longest + extra, 1}, {shortest, 1}};
    if (extra > 0)
        stock.push_back({longest, 1});
    a.punch.segments = a.die.segments = stock;
    a.punchAssembly = a.dieAssembly = core::ToolAssembly{{0}, 0};
    application::BendRouteRequest q;
    q.automatic = q.withTools = q.allowAxialPlacement = true;
    q.maximumChecks = 128;
    q.maximumTimeMs = 120000;
    q.assemblySearch = application::RouteAssemblySearch{{}, 0};
    for (std::size_t i = 0; i < bends.size(); ++i) {
        const auto &b = bends[i];
        q.operations.push_back({"B" + std::to_string(i + 1),
                                i,
                                {b.angleRadians, b.innerRadiusMm},
                                core::toolParameters(a),
                                a});
        q.assemblySearch->bendIndices.push_back(i);
    }
    return q;
}
application::BendRoutePtr success(const application::BendRouteResult &r) {
    if (const auto *e = std::get_if<application::BendRouteError>(&r))
        throw std::runtime_error(e->detail);
    return std::get<application::BendRoutePtr>(r);
}
void verify(application::DocumentPtr doc, const application::BendRouteRequest &q,
            const application::BendRoutePtr &route) {
    auto resolved = q;
    check(application::applyRouteAssemblyResult(resolved, *route), "Assignments rejected");
    check(route->steps.size() == 4, "Incomplete or merged perpendicular bends");
    std::set<std::size_t> seen;
    for (const auto &s : route->steps) {
        check(seen.insert(s.bendIndex).second && s.preview && !s.preview->collision() &&
                  s.preview->frameCount() == 61 && s.preview->punchRetraction(),
              "Missing full checked cycle");
        for (const auto f : {std::size_t{0}, std::size_t{30}, std::size_t{60}}) {
            const auto &frame = cad::OcctPreviewAccess::frame(*s.preview, f);
            double material = 0;
            for (const auto &region : frame.regions) {
                GProp_GProps props;
                BRepGProp::VolumeProperties(region, props);
                material += std::abs(props.Mass());
            }
            check(BRepCheck_Analyzer(frame.shape).IsValid() &&
                      std::abs(material - doc->metadata().volumeMm3) < .02,
                  "Changed material in a checked cycle");
        }
    }
}
void unchanged(const application::BendRoutePtr &p) {
    for (const auto &s : p->steps)
        check(!s.assemblyAssignment, "Common pass changed a captured assembly");
}
void verifyCatalogueLengthTolerance(const std::filesystem::path &folder) {
    constexpr double stockLengthMm = 100;
    const auto path = folder / "catalogue-length-tolerance.step";
    STEPControl_Writer writer;
    check(writer.Transfer(
              fixtures::bentStrip(4, 2, std::numbers::pi / 2, stockLengthMm + .000004, true, 35),
              STEPControl_AsIs) == IFSelect_RetDone &&
              writer.Write(path.string().c_str()) == IFSelect_RetDone,
          "Catalogue length tolerance fixture write failed");
    const auto doc = application::resultDocument(cad::StepImporter{}.load(path, {}, {}));
    check(doc && doc->metadata().bendAnalysis.bends.size() == 1, "Expected one STEP bend");
    const auto &analysis = doc->metadata().bendAnalysis;
    const auto &bend = analysis.bends.front();
    check(bend.lengthMm > stockLengthMm &&
              bend.lengthMm - stockLengthMm < analysis.lengthToleranceMm,
          "Expected a positive deficit within the CAD comparison tolerance");

    auto assignment = tool_fixture::explicitPair(
        {16, std::numbers::pi / 3, std::numbers::pi / 6, .8, stockLengthMm, 10});
    assignment.punch.segments = assignment.die.segments = {{stockLengthMm, 1}};
    const core::ToolCatalog catalog{assignment.punch, assignment.die};
    core::ToolSelectionRequest selection{bend.thicknessMm, bend.angleRadians, bend.innerRadiusMm,
                                         bend.lengthMm};
    selection.lengthToleranceMm = analysis.lengthToleranceMm;
    const auto candidates = core::selectTools(catalog, selection).candidates;
    check(candidates.size() == 1 && candidates.front().punchAssembly &&
              candidates.front().dieAssembly,
          "Catalogue lost a stocked pair within CAD tolerance");
    const auto &candidate = candidates.front();
    assignment.punch = catalog[candidate.punch];
    assignment.die = catalog[candidate.die];
    assignment.groove = candidate.groove;
    assignment.punchAssembly = *candidate.punchAssembly;
    assignment.dieAssembly = *candidate.dieAssembly;
    const auto tools = core::toolParameters(assignment);
    check(tools && core::punchLengthMm(*tools) == stockLengthMm && tools->lengthMm == stockLengthMm,
          "Catalogue changed the physical stock length");

    application::BendRouteRequest route;
    route.automatic = route.withTools = true;
    route.operations.push_back(
        {"B1", 0, {bend.angleRadians, bend.innerRadiusMm}, tools, assignment});
    const auto checked = success(cad::SingleBendPreviewBuilder{}.buildRoute(doc, route, {}));
    check(checked->withTools && checked->source == doc && checked->steps.size() == 1 &&
              checked->steps.front().preview && !checked->steps.front().preview->collision() &&
              checked->steps.front().preview->punchRetraction(),
          "The catalogue assembly did not complete the route with punch return");

    selection.bendLengthMm += selection.lengthToleranceMm;
    check(core::selectTools(catalog, selection).candidates.empty(),
          "Catalogue accepted stock beyond the CAD comparison tolerance");
}
void verifyCatalogueContinuation(const std::filesystem::path &folder) {
    const auto path = folder / "catalogue-channel.step";
    STEPControl_Writer writer;
    check(writer.Transfer(fixtures::channel(80, 60, 40), STEPControl_AsIs) == IFSelect_RetDone &&
              writer.Write(path.string().c_str()) == IFSelect_RetDone,
          "Catalogue channel STEP write failed");
    const auto doc = application::resultDocument(cad::StepImporter{}.load(path, {}, {}));
    check(doc && doc->metadata().bendAnalysis.bends.size() == 2, "Expected two channel bends");

    auto q = request(doc, 20);
    q.allowAxialPlacement = false;
    q.preferCommonAssembly = false;
    q.manualExtraction = true;
    q.continueAfterProgress = true;
    q.maximumTimeMs = 6000;
    q.maximumChecks = 2;
    auto pair = *q.operations.front().assignment;
    pair.punch.segments = std::vector<core::ToolSegment>{{100, 1}, {40, 2}};
    pair.die.segments = std::vector<core::ToolSegment>{{100, 1}, {80, 1}};
    for (auto &op : q.operations) {
        op.assignment = pair;
        op.tools = core::toolParameters(pair);
    }
    auto shortPair = pair;
    shortPair.punch.segments = shortPair.die.segments = std::vector<core::ToolSegment>{{20, 1}};
    q.toolVariants = {{shortPair, {}, {}, true}, {pair, {}}};

    const auto run = [&](bool cancel) {
        std::stop_source stop;
        std::chrono::steady_clock::time_point deadline;
        std::optional<std::size_t> firstBend;
        bool triedPreferred = false;
        bool resumed = false;
        q.onProgress = [&](application::BendRouteProgress p) {
            if (p.phase == application::BendRoutePhase::Preparing && p.variants == 2 &&
                p.variant == 0)
                triedPreferred = true;
            if (p.variant != 1)
                return;
            if (p.phase == application::BendRoutePhase::ToolCandidate)
                deadline = std::chrono::steady_clock::now() +
                           std::chrono::milliseconds(q.maximumTimeMs + 1);
            if (p.phase != application::BendRoutePhase::Checking || p.checkedOperations != 1)
                return;
            if (!firstBend) {
                // Cross the first window at the first checked result. A replay would
                // exhaust the shared two-check budget before checking the other bend.
                firstBend = p.bendIndex;
                std::this_thread::sleep_until(deadline);
            } else if (p.bendIndex != firstBend) {
                resumed = true;
                if (cancel)
                    stop.request_stop();
            }
        };
        cad::SingleBendPreviewBuilder builder;
        auto result = builder.buildRoute(doc, q, stop.get_token());
        q.onProgress = {};
        check(triedPreferred, "Fallback bypassed the preferred tooling");
        check(resumed, "Second catalogue window did not resume at the next bend");
        return result;
    };
    const auto route = success(run(false));
    check(route->selectedToolVariant == 1 && route->steps.size() == 2 &&
              route->evaluatedOperations == q.maximumChecks &&
              route->statistics.confirmedTransitions == 2 &&
              route->statistics.reusedTransitions == 0,
          "Second catalogue window replayed or lost a checked transition");
    auto resolved = q;
    check(application::applyRouteToolVariant(resolved, *route->selectedToolVariant) &&
              application::applyRouteAssemblyResult(resolved, *route),
          "Continuation returned invalid per-bend tooling");
    pair.punchAssembly = core::ToolAssembly{{1, 1}, 0};
    pair.dieAssembly = core::ToolAssembly{{1}, 0};
    check(route->steps.back().assemblyAssignment &&
              *route->steps.back().assemblyAssignment == pair &&
              resolved.operations[route->steps.back().bendIndex].assignment == pair,
          "Continuation changed the previously checked sections");
    const auto cancelled = run(true);
    const auto *error = std::get_if<application::BendRouteError>(&cancelled);
    check(error && error->code == application::BendRouteErrorCode::Cancelled,
          "Cancellation in the second catalogue window published a route");
}
} // namespace
int main(int argc, char **argv) {
    const bool rotated = argc == 2 && std::string(argv[1]) == "--rotated";
    const auto folder =
        std::filesystem::temp_directory_path() /
        ("common-assembly-" +
         std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    try {
        std::filesystem::create_directories(folder);
        auto shape = fixtures::tray(false, rotated ? 260 : 200, rotated ? 150 : 100);
        if (rotated) {
            gp_Trsf tr;
            tr.SetRotation(gp_Ax1(gp_Pnt(), gp_Dir(1, 2, 3)), .63);
            tr.SetTranslationPart(gp_Vec(37, -19, 84));
            shape = BRepBuilderAPI_Transform(shape, tr, true).Shape();
        }
        STEPControl_Writer writer;
        const auto path = folder / "tray.step";
        check(writer.Transfer(shape, STEPControl_AsIs) == IFSelect_RetDone &&
                  writer.Write(path.string().c_str()) == IFSelect_RetDone,
              "STEP write failed");
        const auto doc = application::resultDocument(cad::StepImporter{}.load(path, {}, {}));
        check(doc && doc->metadata().bendAnalysis.bends.size() == 4, "Fixture recognition changed");
        const auto source = std::string(doc->sourceStep());
        auto q = request(doc);
        if (rotated)
            std::rotate(q.operations.begin(), q.operations.begin() + 1, q.operations.end());
        const auto original = q.operations;
        cad::SingleBendPreviewBuilder builder;
        const auto route = success(builder.buildRoute(doc, q, {}));
        std::cout << "common checks=" << route->evaluatedOperations
                  << " ranked=" << route->statistics.toolAccessRankedStates
                  << " plans=" << route->statistics.plannedAssemblies << std::endl;
        verify(doc, q, route);
        unchanged(route);
        check(route->statistics.commonAssemblyPasses == 1 && route->statistics.usedCommonAssembly &&
                  route->statistics.commonAssemblyChecks == route->evaluatedOperations &&
                  route->statistics.plannedAssemblies == 0 &&
                  route->statistics.toolAccessRankedStates > 0 && q.operations == original,
              "Common pass missing or mutating the request");
        const auto warm = success(builder.buildRoute(doc, q, {}));
        verify(doc, q, warm);
        unchanged(warm);
        check(warm->statistics.builtTransitions == 0 && warm->statistics.reusedTransitions >= 4 &&
                  warm->statistics.preparedOperations == 0,
              "Repeated common pass rebuilt checked transitions");
        auto reference = q;
        reference.preferCommonAssembly = reference.rankToolAccess = false;
        cad::SingleBendPreviewBuilder old;
        verify(doc, reference, success(old.buildRoute(doc, reference, {})));
        auto fixed = q;
        fixed.assemblySearch.reset();
        const auto fixedRoute = success(builder.buildRoute(doc, fixed, {}));
        unchanged(fixedRoute);
        check(fixedRoute->statistics.commonAssemblyPasses == 0, "Fixed request started planning");
        if (!rotated) {
            verifyCatalogueLengthTolerance(folder);
            verifyCatalogueContinuation(folder);
            // Longer than both closed spans: a common pair cannot finish. The
            // ordinary family must still be allowed to use the shorter stock rows.
            const auto flexible = request(doc, 40);
            const auto fallback = success(builder.buildRoute(doc, flexible, {}));
            std::cout << "fallback checks=" << fallback->evaluatedOperations
                      << " common-checks=" << fallback->statistics.commonAssemblyChecks
                      << " plans=" << fallback->statistics.plannedAssemblies << std::endl;
            verify(doc, flexible, fallback);
            check(fallback->statistics.commonAssemblyPasses == 1 &&
                      !fallback->statistics.usedCommonAssembly &&
                      fallback->statistics.commonAssemblyChecks <= 8 &&
                      fallback->statistics.plannedAssemblies > 0 &&
                      std::any_of(fallback->steps.begin(), fallback->steps.end(),
                                  [](const auto &s) { return bool(s.assemblyAssignment); }),
                  "Restricted-family rejection poisoned the fallback");
            auto resumable = request(doc, 20);
            resumable.maximumChecks = 18;
            resumable.continueAfterProgress = true;
            cad::SingleBendPreviewBuilder resumableBuilder;
            const auto resumed = success(resumableBuilder.buildRoute(doc, resumable, {}));
            verify(doc, resumable, resumed);
            check(resumed->statistics.commonAssemblyChecks == 6 &&
                      !resumed->statistics.usedCommonAssembly && resumed->evaluatedOperations <= 8,
                  "Ordinary search replayed the two exact steps of the restricted path");

            auto tiny = q;
            tiny.maximumChecks = 1;
            const auto limited = builder.buildRoute(doc, tiny, {});
            const auto *limit = std::get_if<application::BendRouteError>(&limited);
            check(limit && limit->code == application::BendRouteErrorCode::SearchLimit &&
                      limit->evaluatedOperations <= 1,
                  "Shared check budget bypassed or declared NoRoute");
            std::stop_source during;
            auto cancellable = q;
            cancellable.onProgress = [&](application::BendRouteProgress p) {
                if (p.checkedOperations >= 1)
                    during.request_stop();
            };
            check(std::get<application::BendRouteError>(
                      builder.buildRoute(doc, cancellable, during.get_token()))
                          .code == application::BendRouteErrorCode::Cancelled,
                  "Cancellation inside the common pass published a partial route");
            std::stop_source stop;
            stop.request_stop();
            check(
                std::get<application::BendRouteError>(builder.buildRoute(doc, q, stop.get_token()))
                        .code == application::BendRouteErrorCode::Cancelled,
                "Cancellation ignored");
        }
        check(doc->sourceStep() == source, "Source changed");
        std::filesystem::remove_all(folder);
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        std::filesystem::remove_all(folder);
        return 1;
    }
}
