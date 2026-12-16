#include "ToolFixtures.h"
#include "bending/application/BendRoute.h"
#include "bending/application/DocumentSession.h"
#include "bending/application/MeasurementDisplay.h"
#include "bending/application/SingleBendPreview.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace {
using namespace bending::application;
void require(bool value, const char *message) {
    if (!value) {
        throw std::runtime_error(message);
    }
}
class TestDocument final : public Document {
  public:
    explicit TestDocument(BendAnalysis analysis = {}, ThicknessAnalysis thickness = {},
                          std::optional<bending::core::SheetProfile> profile = {}) {
        metadata_.bendAnalysis = std::move(analysis);
        metadata_.thickness = std::move(thickness);
        metadata_.sheetProfile = std::move(profile);
    }
    const DocumentMetadata &metadata() const noexcept override {
        return metadata_;
    }
    const std::vector<FaceInfo> &faces() const noexcept override {
        return faces_;
    }

  private:
    DocumentMetadata metadata_{};
    std::vector<FaceInfo> faces_;
};
void testMeasurementDisplay() {
    require(formatMeasurement(27.4499, 0) == "27" && formatMeasurement(27.4499) == "27,4" &&
                formatMeasurement(27.4499, 2) == "27,45" &&
                formatMeasurement(27.4499, 3) == "27,45",
            "Measurement did not round once to the requested number of places");
    require(formatMeasurement(27.05) == "27,1" && formatMeasurement(-27.05) == "-27,1" &&
                formatMeasurement(1.15) == "1,2" && formatMeasurement(2.5, 0) == "3" &&
                formatMeasurement(2.675, 2) == "2,68" &&
                formatMeasurement(std::nextafter(1.15, 0.)) == "1,1",
            "Decimal halfway rounding is wrong");
    require(formatMeasurement(-.004, 2) == "0" && formatMeasurement(-0., 3) == "0" &&
                formatMeasurement(9.9995, 3) == "10" && formatMeasurement(1e-20, 0) == "0" &&
                formatMeasurement(1.e10, 1) == "10000000000" &&
                roundedMeasurement(2.675, 2) == 2.68 && !validDimensionDecimalPlaces(4),
            "Measurement zeros, carry or exponent handling is wrong");
    for (int decimals = 0; decimals <= 3; ++decimals)
        require(formatMeasurement(120, decimals) == "120",
                "Trimming fractional zeros removed an integer digit");
    require(formatMeasurement(12.05, 3) == "12,05" && formatMeasurement(12.005, 3) == "12,005",
            "Trimming removed an interior fractional zero");
}
void testAssemblyResult() {
    auto original = tool_fixture::pair(16);
    original.punch.segments = original.die.segments =
        std::vector<bending::core::ToolSegment>{{80, 1}, {40, 1}};
    original.punchAssembly = original.dieAssembly = bending::core::ToolAssembly{{0}, 0};
    auto fitted = original;
    fitted.punchAssembly = fitted.dieAssembly = bending::core::ToolAssembly{{0, 1}, 0};
    BendRouteRequest request;
    request.withTools = request.automatic = true;
    for (std::size_t i = 0; i < 2; ++i)
        request.operations.push_back({"bend-" + std::to_string(i),
                                      i,
                                      {1.57, 4},
                                      bending::core::toolParameters(original),
                                      original});
    request.assemblySearch = RouteAssemblySearch{{0, 1}, 3};
    BendRoute route;
    route.steps.push_back({"bend-0",
                           0,
                           false,
                           {},
                           {},
                           std::make_shared<const bending::core::ToolAssignment>(fitted)});
    auto member = request.operations[1];
    member.assignment = fitted;
    member.tools = bending::core::toolParameters(fitted);
    route.steps.front().additionalBends.push_back(member);
    auto resolved = request;
    require(validRouteAssemblySearch(request) && applyRouteAssemblyResult(resolved, route) &&
                resolved.operations[0].assignment == fitted &&
                resolved.operations[1].assignment == fitted &&
                request.operations[0].assignment == original,
            "Assembly result lost group scope or mutated the request");
    const auto rejected = [&](BendRouteRequest input, BendRoute broken) {
        const auto before = input.operations;
        require(!applyRouteAssemblyResult(input, broken) && input.operations == before,
                "Invalid derived tooling was accepted or partially applied");
    };
    auto locked = request;
    locked.assemblySearch.reset();
    rejected(locked, route);
    locked.assemblySearch = RouteAssemblySearch{{0}, 3};
    rejected(locked, route); // Primary authorized, additional member locked.
    locked = request;
    locked.assemblySearch->bendIndices = {0, 0};
    require(!validRouteAssemblySearch(locked), "Duplicate assembly scope accepted");
    auto broken = route;
    auto forged = fitted;
    forged.punch.drawing->edges[1].end.x += 1;
    broken.steps.front().assemblyAssignment =
        std::make_shared<const bending::core::ToolAssignment>(forged);
    rejected(request, broken);
    forged = fitted;
    forged.punchReversed = !forged.punchReversed;
    broken.steps.front().assemblyAssignment =
        std::make_shared<const bending::core::ToolAssignment>(forged);
    rejected(request, broken);
    forged = fitted;
    forged.punchAssembly->pieces = {0, 0}; // Two sections, only one in stock.
    broken.steps.front().assemblyAssignment =
        std::make_shared<const bending::core::ToolAssignment>(forged);
    rejected(request, broken);
    forged = fitted;
    forged.punchAssembly->gapMm = 4;
    broken.steps.front().assemblyAssignment =
        std::make_shared<const bending::core::ToolAssignment>(forged);
    rejected(request, broken);
    broken = route;
    broken.steps.front().additionalBends.clear();
    rejected(request, broken);
    broken = route;
    broken.steps.front().additionalBends.push_back(member);
    rejected(request, broken);
}
void testSession() {
    DocumentSession session;
    auto first = session.beginImport("first.step");
    auto snapshot = std::make_shared<TestDocument>();
    require(session.complete(first, DocumentPtr(snapshot)), "First result must be accepted");
    require(session.revision() == 1 && session.document() == snapshot,
            "First snapshot not committed");
    const auto second = session.beginImport("second.step");
    const auto third = session.beginImport("third.step");
    require(!session.updateProgress(second, ImportPhase::Preparing), "Old progress was accepted");
    require(!session.complete(second, DocumentPtr(std::make_shared<TestDocument>())),
            "Old result was accepted");
    require(session.updateProgress(third, ImportPhase::Reading), "Current progress was dropped");
    require(session.complete(third, ImportError{ImportErrorCode::InvalidStep, "broken", {}}),
            "Failure was dropped");
    require(session.error() && session.document() == snapshot && session.revision() == 1,
            "Failure replaced the snapshot");
    const auto cancelled = session.beginImport("cancelled.step");
    session.cancel();
    require(!session.complete(cancelled, DocumentPtr(std::make_shared<TestDocument>())),
            "Cancelled result was accepted");
    require(session.document() == snapshot && session.revision() == 1 && !session.error(),
            "Cancel changed the document");
    const auto nullResult = session.beginImport("null.step");
    require(session.complete(nullResult, DocumentPtr{}), "Null result completion not handled");
    require(session.error() && session.error()->code == ImportErrorCode::UnexpectedFailure &&
                session.document() == snapshot,
            "Null success must fail and preserve the snapshot");
    const auto closing = session.beginImport("closing.step");
    session.close();
    require(!session.document() && session.revision() == 2,
            "Close did not invalidate the snapshot");
    require(!session.complete(closing, DocumentPtr(snapshot)), "Closed document was resurrected");
    const auto reopened = session.beginImport("reopened.step");
    require(reopened.id > closing.id && reopened.baseRevision == 2,
            "Request IDs or revision were reused");
    require(session.complete(reopened, DocumentPtr(snapshot)) && session.revision() == 3,
            "Reopen failed");
    const auto failedCancel = session.beginImport("stopped.step");
    require(session.complete(failedCancel, ImportError{ImportErrorCode::Cancelled, "stop", {}}) &&
                !session.error(),
            "Cooperative cancellation was shown as an error");
}
void testProjectState() {
    DocumentSession session;
    auto snapshot = std::make_shared<TestDocument>();
    const auto request = session.beginImport("part.step");
    session.complete(request, DocumentPtr(snapshot));
    const auto geometryRevision = session.revision();
    require(session.setManualThickness(2.0) == ThicknessValidation::Unverified,
            "Manual input lost its unverified provenance");
    require(session.modified() && session.manualThicknessMm() == 2.0 &&
                session.revision() == geometryRevision,
            "Editing parameters changed geometry or lost dirty state");
    const auto edit = session.editRevision();
    require(session.setManualThickness(-1.0) == ThicknessValidation::Invalid,
            "Negative thickness was accepted");
    require(session.setManualThickness(std::numeric_limits<double>::quiet_NaN()) ==
                ThicknessValidation::Invalid,
            "NaN thickness was accepted");
    require(session.editRevision() == edit && session.manualThicknessMm() == 2.0,
            "Rejected edit changed project");
    session.useAutomaticThickness();
    require(!session.markSaved(edit, "stale.bend") && session.modified(),
            "Stale save cleared modified state");
    require(session.markSaved(session.editRevision(), "current.bend") && !session.modified(),
            "Save not recorded");
    const auto failed = session.beginImport("bad.bend");
    session.complete(failed, ImportError{ImportErrorCode::InvalidProject, "broken", {}});
    require(session.document() == snapshot && session.projectPath() == "current.bend",
            "Failed open lost project");
    const auto opened = session.beginImport("loaded.bend");
    session.complete(opened, OpenedProject{snapshot, 1.5, "loaded.bend"});
    require(session.manualThicknessMm() == 1.5 && !session.modified() &&
                session.projectPath() == "loaded.bend",
            "Project settings not restored");
    ThicknessAnalysis analysis;
    analysis.status = ThicknessStatus::Detected;
    analysis.thicknessMm = 2.0;
    require(validateThickness(2.0, analysis) == ThicknessValidation::Verified &&
                validateThickness(3.0, analysis) == ThicknessValidation::ConflictsWithGeometry,
            "Detected thickness conflict was not checked");
    require(suggestThickness(analysis) == 2.0, "Confirmed thickness was not proposed");
    analysis.status = ThicknessStatus::Unsupported;
    analysis.evidence = {{1, 2, 1.5}};
    require(validateThickness(1.5, analysis) == ThicknessValidation::LocalMatch,
            "Local measurement was treated as a global proof");
    analysis.evidence = {{1, 2, 6.0}, {3, 4, 6.0 + 1.0e-8}};
    require(suggestThickness(analysis) == 6.0 && analysis.status == ThicknessStatus::Unsupported,
            "Consistent local evidence must be proposed without claiming a global proof");
    analysis.evidence.push_back({5, 6, 4.0});
    require(!suggestThickness(analysis), "Conflicting distances were silently resolved");
    analysis.evidence.pop_back();
    analysis.evidence.push_back({5, 6, 6., ThicknessEvidenceKind::BendRadii});
    require(suggestThickness(analysis) == 6.0 &&
                validateThickness(6.0, analysis) == ThicknessValidation::LocalMatch,
            "Bend evidence was lost or promoted to a constant-thickness proof");
    analysis.evidence.push_back({7, 8, 3., ThicknessEvidenceKind::BendRadii});
    require(!suggestThickness(analysis), "A minority thickness was silently ignored");
    analysis.evidence.pop_back();
    for (const auto status :
         {ThicknessStatus::Ambiguous, ThicknessStatus::LimitReached, ThicknessStatus::Failed}) {
        analysis.status = status;
        require(!suggestThickness(analysis), "Incomplete analysis suggested a thickness");
    }
    analysis.status = ThicknessStatus::Unsupported;
    analysis.evidence.clear();
    require(!suggestThickness(analysis), "Missing geometry invented a default thickness");
}
void testPartInputs() {
    using namespace bending;
    DocumentSession s;
    ThicknessAnalysis thickness{ThicknessStatus::Detected, 6.00000004, 1.e-6, {}};
    auto doc = std::make_shared<TestDocument>(BendAnalysis{}, thickness);
    s.complete(s.beginImport("six.step"), DocumentPtr(doc));
    const auto rev = s.revision(), edit = s.editRevision();
    core::UnfoldSettings steel{core::SheetMaterial::MildSteel, {}, 1};
    require(!s.hasPartInputs(), "Missing material was silently filled");
    require(!s.setPartInputs(rev, edit, 3., steel) && !s.modified() && !s.manualThicknessMm() &&
                s.unfoldSettings().material == core::SheetMaterial::Unknown,
            "Conflicting transaction partially edited the session");
    auto badRule = steel;
    badRule.referenceVersion = 9;
    require(!s.setPartInputs(rev, edit, 6., badRule) && s.editRevision() == edit,
            "Invalid rule committed thickness");
    require(s.setPartInputs(rev, edit, {}, steel) && s.hasPartInputs() && !s.manualThicknessMm() &&
                s.editRevision() == edit + 1 &&
                suggestThickness(s.document()->metadata().thickness) == thickness.thicknessMm,
            "Auto origin/precision was lost or transaction was not atomic");
    require(!s.setPartInputs(rev, edit, 6., steel), "Stale edit was applied");
    auto current = s.editRevision();
    require(s.setPartInputs(rev, current, {}, steel) && s.editRevision() == current,
            "Unchanged form invalidates caches");
    ProjectDrawingSettings drawing;
    drawing.material = "St3";
    drawing.quantity = 7;
    require(s.setDrawingSettings(rev, drawing), "Cannot save drawing material");
    const auto drawingRevision = s.drawingRevision();
    steel.manualK = .43;
    require(s.setUnfoldSettings(steel) && s.drawingSettings()->material == "St3" &&
                s.drawingRevision() == drawingRevision,
            "Changing only K cleared the drawing grade");
    const core::UnfoldSettings stainless{core::SheetMaterial::StainlessSteel, {}, 1};
    require(s.setPartInputs(rev, s.editRevision(), {}, stainless) &&
                s.drawingSettings()->material.empty() && s.drawingSettings()->quantity == 7 &&
                s.drawingRevision() == drawingRevision + 1,
            "Changing material category retained its previous drawing grade");
    current = s.editRevision();
    const auto pending = s.beginImport("other.step");
    require(!s.setPartInputs(rev, current, 6., steel), "Edited during import");
    s.cancel();
    s.close();
    require(!s.setPartInputs(rev, current, 6., steel), "Closed document accepted a draft");
    s.complete(s.beginImport("unknown.step"), DocumentPtr(std::make_shared<TestDocument>()));
    require(!s.setPartInputs(s.revision(), s.editRevision(), {}, steel),
            "Missing thickness was filled with a default");
    core::UnfoldSettings expert{core::SheetMaterial::Unknown, .42, 1};
    current = s.editRevision();
    require(s.setPartInputs(s.revision(), current, 2., expert) && s.hasPartInputs() &&
                s.manualThicknessMm() == 2. && s.editRevision() == current + 1,
            "Expert mode or manual thickness was lost");
    require(!s.complete(pending, DocumentPtr(doc)), "Old request replaced edited part");
}
void testDrawnProfileSettings() {
    using namespace bending;
    DocumentSession session;
    const auto step = std::make_shared<TestDocument>();
    session.complete(session.beginImport("part.step"), DocumentPtr(step));
    const core::PreferredDieGroove v22{"test-profile", 22.};
    const core::PreferredDieGroove v16{"test-profile", 16.};
    const core::SheetProfileRadiusPolicy linked{2., true, {true}};
    const core::SheetProfileRadiusPolicy own{2., true, {false}};
    require(!session.setSheetProfileOrientationRadians(.5) && !session.setPreferredDieGroove(v22) &&
                !session.setSheetProfileRadiusPolicy(linked),
            "An imported STEP accepted a drawn profile's settings");

    const auto sketch =
        std::make_shared<TestDocument>(BendAnalysis{}, ThicknessAnalysis{},
                                       core::SheetProfile{2., 300., {30., 30.}, {{}}, linked});
    const core::UnfoldSettings steel{core::SheetMaterial::MildSteel, .5};
    session.complete(session.beginImport("sketch.step"), DocumentPtr(sketch),
                     SheetProfilePublication{steel, false, .6, v22});
    require(session.document() == sketch && session.sheetProfileOrientationRadians() == .6 &&
                session.preferredDieGroove() == v22 && session.sheetProfileRadiusPolicy() == linked,
            "The drawn profile's settings were not published with its document");
    const auto revision = session.revision();
    const auto edit = session.editRevision();
    require(
        !session.setSheetProfileOrientationRadians(.6) &&
            !session.setSheetProfileOrientationRadians(std::numeric_limits<double>::quiet_NaN()) &&
            !session.setPreferredDieGroove(v22) &&
            !session.setPreferredDieGroove(core::PreferredDieGroove{"test-profile", 0.}) &&
            session.editRevision() == edit,
        "Unchanged or invalid sketch settings advanced the edit revision");
    require(session.setSheetProfileOrientationRadians(-.6) && session.revision() == revision &&
                session.editRevision() == edit + 1 && session.modified() &&
                !session.markSaved(edit, "stale.bend"),
            "A view edit changed the source revision or accepted an obsolete save");
    require(session.setPreferredDieGroove(v16) && session.preferredDieGroove() == v16 &&
                session.revision() == revision && session.editRevision() == edit + 2,
            "Changing a tooling preference did not preserve the source revision");
    require(session.markSaved(edit + 2, "edited.bend") &&
                !session.setSheetProfileRadiusPolicy({3., true, {true}}) && !session.modified(),
            "Linking a radius inconsistent with the built geometry changed the saved state");
    require(
        session.setSheetProfileRadiusPolicy(own) && session.sheetProfileRadiusPolicy() == own &&
            session.modified() && session.document() == sketch && session.revision() == revision &&
            session.editRevision() == edit + 2,
        "An explicit equal radius must mark the project dirty and keep checked geometry current");

    const auto pending = session.beginImport("failed.step");
    require(!session.setPreferredDieGroove(v22), "A pending import accepted a tooling edit");
    session.complete(pending, DocumentPtr(sketch), SheetProfilePublication{steel, true, 4., v22});
    require(session.error() && session.document() == sketch && session.revision() == revision &&
                session.sheetProfileOrientationRadians() == -.6 &&
                session.preferredDieGroove() == v16 && session.sheetProfileRadiusPolicy() == own,
            "An invalid publication changed the drawn profile's settings");
    session.complete(session.beginImport("opened.bend"),
                     OpenedProject{sketch, {}, "opened.bend", {}, steel, {}, {}, .8, v22});
    require(!session.modified() && session.sheetProfileOrientationRadians() == .8 &&
                session.preferredDieGroove() == v22 && session.sheetProfileRadiusPolicy() == linked,
            "Opening a project did not restore its saved sketch settings");
    session.complete(session.beginImport("part.step"), DocumentPtr(step));
    require(session.sheetProfileOrientationRadians() == 0. && !session.preferredDieGroove() &&
                !session.sheetProfileRadiusPolicy(),
            "An imported STEP kept the previous drawn profile settings");
}
void testBendPreparation() {
    require(BendRouteToolLengthIssue{80, 835, 100}.coversBend() &&
                !BendRouteToolLengthIssue{100, 80, 835}.coversBend() &&
                !BendRouteToolLengthIssue{100, 835, 80}.coversBend() &&
                BendRouteToolLengthIssue{100, 99.9999999, 100}.coversBend(1.e-6),
            "Independent tool spans or geometric tolerance were lost");
    BendAnalysis analysis;
    analysis.status = BendRecognitionStatus::Completed;
    analysis.bends = {
        {{0, 0, 0}, {0, 0, 80}, std::numbers::pi / 2, 4, 2, 80, 1, 2, {3, 4, 5, 6}, false, 80},
        {{100, 0, 0},
         {100, 0, 80},
         std::numbers::pi / 2,
         4,
         2,
         80,
         7,
         8,
         {9, 10, 11, 12},
         false,
         80}};
    const auto document = std::make_shared<TestDocument>(analysis);
    DocumentSession session;
    session.complete(session.beginImport("part.step"), DocumentPtr(document));
    const auto geometryRevision = session.revision();
    const auto id = session.bend(0)->id;
    const bending::core::BendTarget target{std::numbers::pi * 2 / 3, 5.5};
    require(session.bends().size() == 2 && !session.modified() && !session.bend(0)->target,
            "New measurements became confirmed targets");
    require(session.bend(0)->review == BendReview::Automatic && session.bendTarget(0) &&
                session.bendTarget(0)->innerRadiusMm == 4,
            "Automatic CAD target unavailable");
    const auto sideEdit = session.editRevision();
    require(session.setBendWorkpieceOrientation(0, true) && session.bend(0)->workpieceReversed &&
                !session.bend(1)->workpieceReversed && session.editRevision() == sideEdit + 1,
            "Workpiece orientation changed another operation or missed its revision");
    const auto unchangedSideEdit = session.editRevision();
    require(session.setBendWorkpieceOrientation(0, true) &&
                !session.setBendWorkpieceOrientation(99, true) &&
                session.editRevision() == unchangedSideEdit,
            "Invalid/unchanged orientation edited the project");
    const auto placementEdit = session.editRevision();
    require(
        session.setBendWorkpieceOffset(0, 17.25) && session.bend(0)->workpieceOffsetMm == 17.25 &&
            session.bend(1)->workpieceOffsetMm == 0 && session.editRevision() == placementEdit + 1,
        "Axial placement changed another operation or missed its revision");
    require(session.setBendWorkpieceOffset(0, 17.25) && !session.setBendWorkpieceOffset(99, 0) &&
                !session.setBendWorkpieceOffset(0, 1000001.) &&
                session.editRevision() == placementEdit + 1,
            "Invalid/unchanged placement edited the session");
    const auto secondId = session.bend(1)->id;
    const auto orderEdit = session.editRevision();
    require(session.setBendOrder({secondId, id}) &&
                session.orderedBends() == std::vector<std::size_t>({1, 0}) &&
                session.bend(0)->id == id && session.bend(1)->id == secondId &&
                session.bend(0)->workpieceReversed && !session.bend(1)->workpieceReversed &&
                session.editRevision() == orderEdit + 1,
            "Preferred operation order broke geometric bindings");
    const auto stableOrderEdit = session.editRevision();
    require(!session.setBendOrder({id, id}) && !session.setBendOrder({"unknown", id}) &&
                !session.setBendOrder({id}) && session.setBendOrder({secondId, id}) &&
                session.editRevision() == stableOrderEdit,
            "Invalid or unchanged order edited the project");
    require(session.setBendOrder({id, secondId}), "Original order not restored");
    const bending::core::PressTools tools{16, std::numbers::pi / 3, std::numbers::pi / 6, .8, 100,
                                          10};
    auto anotherTool = tools;
    anotherTool.openingMm = 20;
    const auto toolsRevision = session.editRevision();
    const std::vector<BendToolUpdate> updates{{0, tools, {}}, {1, anotherTool, {}}};
    require(session.setBendToolAssignments(updates) &&
                session.editRevision() == toolsRevision + 1 && session.bend(0)->tools == tools &&
                session.bend(1)->tools == anotherTool && session.bend(0)->workpieceReversed,
            "Tool batch was not atomic or changed the workpiece installation");
    const auto stableToolsRevision = session.editRevision();
    require(session.setBendToolAssignments(updates) &&
                session.editRevision() == stableToolsRevision &&
                !session.setBendToolAssignments({{0, anotherTool, {}}, {99, tools, {}}}) &&
                !session.setBendToolAssignments({{0, anotherTool, {}}, {0, tools, {}}}) &&
                session.bend(0)->tools == tools && session.bend(1)->tools == anotherTool &&
                session.editRevision() == stableToolsRevision,
            "Invalid/no-op tool batch partially edited the session");
    require(session.setBendToolAssignments({{0, {}, {}}, {1, {}, {}}}),
            "Cannot clear tool assignments atomically");
    require(session.setBendReview(0, BendReview::Pending) && !session.bendTarget(0) &&
                !session.setBendTarget(0, target),
            "Pending zone accepted a target");
    require(session.setBendReview(0, BendReview::Confirmed) && session.setBendTarget(0, target),
            "Confirmed target not accepted");
    require(session.setBendReview(1, BendReview::Excluded), "Zone not excluded");
    const auto editRevision = session.editRevision();
    require(session.setBendTarget(0, target) && session.editRevision() == editRevision,
            "Unchanged target dirtied project again");
    require(!session.setBendTarget(0, bending::core::BendTarget{0, 4}) &&
                !session.setBendReview(99, BendReview::Confirmed) &&
                !session.setBendReview(0, static_cast<BendReview>(99)) &&
                session.editRevision() == editRevision,
            "Invalid edits changed state");
    require(session.document() == document && session.revision() == geometryRevision &&
                session.document()->metadata().bendAnalysis.bends[0].innerRadiusMm == 4 &&
                session.modified(),
            "User target changed the CAD measurement");
    require(!session.markSaved(editRevision - 1, "old.bend") && session.modified(),
            "Old save cleared new bend edits");
    auto entries = session.bends();
    auto reordered = analysis;
    std::reverse(reordered.bends.begin(), reordered.bends.end());
    std::swap(reordered.bends[1].axisStart, reordered.bends[1].axisEnd);
    reordered.bends[1].innerFace = 77;
    reordered.bends[1].axisStart.x += 1.0e-6;
    const auto reorderedDocument = std::make_shared<TestDocument>(reordered);
    session.complete(session.beginImport("saved.bend"),
                     OpenedProject{reorderedDocument, {}, "saved.bend", entries});
    require(session.bend(1)->id == id && session.bend(1)->workpieceReversed &&
                session.bend(1)->target == target &&
                session.bend(0)->review == BendReview::Excluded && !session.modified(),
            "Reordering/axis reversal/face renumbering lost user intent");
    session.setBendReview(1, BendReview::Excluded);
    require(!session.setBendTarget(1, {}) && session.bend(1)->target == target,
            "Excluding a zone destroyed its retained target");
    session.setBendReview(1, BendReview::Confirmed);
    require(session.setBendTarget(1, {}) && !session.bend(1)->target, "Explicit reset failed");
    auto invalid = entries;
    invalid[1].id = invalid[0].id;
    session.complete(session.beginImport("invalid.bend"),
                     OpenedProject{document, {}, "invalid.bend", invalid});
    require(session.error() && session.document() == reorderedDocument && session.modified(),
            "Invalid project replaced current edits");
    const auto active = session.beginImport("other.step");
    require(!session.setBendReview(0, BendReview::Confirmed), "Edit accepted during import");
    session.cancel();
    require(!session.complete(active, DocumentPtr(document)), "Stale import replaced preparations");

    auto ambiguous = analysis;
    ambiguous.bends.push_back(ambiguous.bends[0]);
    auto binding = restoreBendPreparations(ambiguous, entries);
    require(!binding.byRecognizedBend[0] && !binding.byRecognizedBend[2] &&
                binding.unresolved == std::vector<std::size_t>{0} && entries[0].target == target,
            "Ambiguous match silently reassigned a saved target");
    auto duplicate = std::vector<BendPreparation>{entries[0], entries[0]};
    duplicate[1].id = "other-id";
    binding = restoreBendPreparations(analysis, duplicate);
    require(!binding.byRecognizedBend[0] && binding.unresolved.size() == 2,
            "Two saved entries bound to the same zone");
    auto changed = analysis;
    changed.bends[0].axisStart.x += 10;
    changed.bends[0].axisEnd.x += 10;
    binding = restoreBendPreparations(changed, entries);
    require(binding.unresolved == std::vector<std::size_t>{0} && binding.byRecognizedBend[0] &&
                entries[0].target == target &&
                entries[*binding.byRecognizedBend[0]].review == BendReview::Automatic &&
                !entries[*binding.byRecognizedBend[0]].target,
            "Unmatched decision lost or applied to a new zone");
    session.close();
    require(session.bends().empty() && !session.bend(0), "Close retained preparations");
}

void testEndSupportReports() {
    struct Preview : SingleBendPreview {
        std::vector<BendSupportInterval> intervals{{0, {45, .46, 42}}, {65, {55, 1.25, 52.5}}};
        bending::simulation::SingleBend geometry{2, 4, 1.57, 120, 30, 30};
        bending::simulation::FlatToolSetup setup{};
        std::optional<double> limit = 3;
        std::optional<double> endSupportLimitMm() const noexcept override {
            return limit;
        }
        std::span<const BendSupportInterval> endSupportIntervals() const noexcept override {
            return intervals;
        }
        std::size_t activeBendCount() const noexcept override {
            return 2;
        }
        const bending::simulation::SingleBend &model() const noexcept override {
            return geometry;
        }
        const bending::simulation::FlatToolSetup *toolSetup() const noexcept override {
            return &setup;
        }
        std::size_t frameCount() const noexcept override {
            return 0;
        }
        BoundsMm bounds() const noexcept override {
            return {};
        }
    } preview;
    require(preview.hasPartialEndSupport() && validEndSupportIntervals(preview, 3, .001) &&
                !validEndSupportIntervals(preview, 2.9, .001),
            "Interval validation lost the per-end limit");
    for (const int invalid : {0, 1, 2, 3, 4, 5}) {
        Preview candidate;
        candidate.limit = 100;
        switch (invalid) {
        case 0:
            candidate.intervals.pop_back();
            break;
        case 1:
            candidate.intervals[1].fromMm = 44;
            break;
        case 2:
            candidate.intervals[1].fromMm = 66;
            break;
        case 3:
            candidate.intervals[0].fromMm = 1;
            break;
        case 4:
            candidate.intervals[1].material.supportedFromMm = 30;
            break;
        case 5:
            candidate.intervals[1].material.supportedToMm =
                std::numeric_limits<double>::quiet_NaN();
            break;
        }
        require(!validEndSupportIntervals(candidate, 100, .001),
                "Incomplete/overlapping/invalid joint support report was accepted");
    }
    preview.limit.reset();
    require(validEndSupportIntervals(preview, {}, .001) &&
                !validEndSupportIntervals(preview, 3, .001),
            "Unbounded warning report was accepted as a bounded check");
    const auto rank = endSupportLossRank(preview);
    require(std::abs(rank[0] - 3.46 / 45) < 1.e-9 && std::abs(rank[1] - 7.21 / 100) < 1.e-9,
            "Support rank lost a joint interval or diluted losses by the gap");
    Preview worse;
    worse.intervals[0].material.supportedFromMm = 5;
    require(rank < endSupportLossRank(worse), "Greater relative end loss ranked first");
    for (auto &interval : worse.intervals)
        interval.material = {interval.material.bendLengthMm, 0, interval.material.bendLengthMm};
    require(endSupportLossRank(worse) < rank, "Full support did not precede end reliefs");
}
} // namespace
int main() {
    try {
        testMeasurementDisplay();
        testAssemblyResult();
        testSession();
        testProjectState();
        testPartInputs();
        testDrawnProfileSettings();
        testBendPreparation();
        testEndSupportReports();
        require(withinEndSupportLimit({50, .46, 49.54}, 3) &&
                    withinEndSupportLimit({50, 3, 47}, 3) &&
                    !withinEndSupportLimit({50, 3.01, 47}, 3) &&
                    !withinEndSupportLimit({50, .46, 49.54}, 0) &&
                    !withinEndSupportLimit({4, 3, 3.5}, 3),
                "Per-end support allowance/central-strip boundaries failed");
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    std::cout
        << "Document session: revisions, stale replies, errors, cancellation and close passed\n";
}
