#include "BendFixtures.h"
#include "TrayFixtures.h"
#include "bending/application/DocumentSession.h"
#include "bending/cad/BendRadiusBuilder.h"
#include "bending/cad/FlatPatternBuilder.h"
#include "bending/cad/StepImporter.h"
#include "bending/cad/occt/DocumentAccess.h"
#include "bending/cad/occt/FlatPatternAccess.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <GProp_GProps.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <gp_Lin.hxx>
#include <iostream>
#include <iterator>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string_view>

namespace {
using namespace bending;

void require(bool condition, const char *detail) {
    if (!condition)
        throw std::runtime_error(detail);
}
bool equal(double a, double b, double tolerance = 1.e-5) {
    return std::abs(a - b) <= tolerance;
}
application::DocumentPtr writeAndRead(const TopoDS_Shape &shape,
                                      const std::filesystem::path &path) {
    STEPControl_Writer writer;
    require(writer.Transfer(shape, STEPControl_ManifoldSolidBrep) == IFSelect_RetDone &&
                writer.Write(path.string().c_str()) == IFSelect_RetDone,
            "Could not write radius-change STEP fixture");
    auto document = application::resultDocument(cad::StepImporter{}.load(path, {}, {}));
    require(document != nullptr, "Could not import radius-change STEP fixture");
    return document;
}
constexpr application::FlatPatternRequest request{
    {core::SheetMaterial::MildSteel, .5, 1}, {}, false};
application::BendRadiusVariant change(application::DocumentPtr document,
                                      const std::vector<std::optional<double>> &radii,
                                      application::FlatPatternRequest inputs = request,
                                      application::FlatPatternPtr prepared = {}) {
    auto result =
        cad::BendRadiusBuilder{}.build(std::move(document), radii, inputs, {}, std::move(prepared));
    if (const auto *error = std::get_if<application::ImportError>(&result))
        throw std::runtime_error(error->detail);
    return std::get<application::BendRadiusVariant>(std::move(result));
}
double flatWidth(const application::FlatPattern &pattern) {
    const auto &bounds = pattern.info().bounds;
    return std::max(bounds.maximum.x - bounds.minimum.x, bounds.maximum.y - bounds.minimum.y);
}
void equalBounds(const application::Document &original, const application::Document &changed) {
    const auto &a = original.metadata().bounds, &b = changed.metadata().bounds;
    require(equal(a.minimum.x, b.minimum.x) && equal(a.minimum.y, b.minimum.y) &&
                equal(a.minimum.z, b.minimum.z) && equal(a.maximum.x, b.maximum.x) &&
                equal(a.maximum.y, b.maximum.y) && equal(a.maximum.z, b.maximum.z),
            "Changing a radius moved exterior dimensions");
}
void regular(const std::filesystem::path &folder) {
    const auto document = writeAndRead(fixtures::channel(), folder / "channel.step");
    const auto &bends = document->metadata().bendAnalysis.bends;
    require(bends.size() == 2, "Fixture must have two parallel bends");
    const auto prepared = std::get<application::FlatPatternPtr>(
        cad::FlatPatternBuilder{}.build(document, request, {}));
    auto nonStrict = request;
    nonStrict.allowCrossBendCutouts = true;
    auto manual = request;
    manual.manualThicknessMm = prepared->info().thicknessMm;
    require(cad::OcctFlatPatternAccess::matchesRequest(*prepared, *document, request) &&
                !cad::OcctFlatPatternAccess::matchesRequest(*prepared, *document, nonStrict) &&
                !cad::OcctFlatPatternAccess::matchesRequest(*prepared, *document, manual),
            "The flat snapshot must retain the exact thickness source and cutout policy");
    auto wrongThickness = request;
    wrongThickness.manualThicknessMm = prepared->info().thicknessMm + 1.;
    require(std::holds_alternative<application::ImportError>(cad::BendRadiusBuilder{}.build(
                document, {6., std::nullopt}, wrongThickness, {}, prepared)),
            "A prepared flat must not bypass conflicting thickness validation");
    auto result = change(document, {6., std::nullopt});
    equalBounds(*document, *result.document);
    const auto &recipe = result.document->metadata().appliedBendRadius;
    require(!result.document->sourceStep().empty() &&
                result.document->sourceStep() != document->sourceStep() &&
                result.flat->info().bends.size() == 2 &&
                std::count_if(result.flat->info().bends.begin(), result.flat->info().bends.end(),
                              [](const auto &bend) { return equal(bend.radiusMm, 6.); }) == 1 &&
                std::count_if(result.flat->info().bends.begin(), result.flat->info().bends.end(),
                              [](const auto &bend) { return equal(bend.radiusMm, 4.); }) == 1,
            "Only the selected bend should change and export as new STEP");
    require(recipe && recipe->source == document &&
                recipe->mode == application::BendRadiusCutoutMode::PreserveContour &&
                result.flat->info().cutProfile->nominalCircles.empty(),
            "A radius change without crossed openings should preserve the contours");
    const std::vector<std::optional<double>> originalRadii(bends.size());
    const auto restored = change(document, originalRadii, request, prepared);
    require(restored.document == document && restored.flat == prepared,
            "Restoring the original radii must reuse the source and compatible flat");
    auto revised = request;
    revised.settings.manualK = .43;
    const auto restoredWithNewK = change(document, originalRadii, revised, prepared);
    require(restoredWithNewK.document == document && restoredWithNewK.flat != prepared &&
                restoredWithNewK.flat->info().settings == revised.settings,
            "Restoration must rebuild the flat for a different K");

    application::DocumentSession session;
    require(session.complete(session.beginImport(folder / "channel.step"), document) &&
                session.setUnfoldSettings(revised.settings) &&
                session.applyBendRadiusVariant(session.revision(), session.editRevision(),
                                               result.document),
            "Could not apply a radius variant before testing source restoration");
    const auto sameFile =
        application::resultDocument(cad::StepImporter{}.load(folder / "channel.step", {}, {}));
    const auto activeRevision = session.revision();
    require(sameFile && sameFile != document &&
                !session.applyBendRadiusVariant(activeRevision, session.editRevision(), sameFile) &&
                session.document() == result.document &&
                session.applyBendRadiusVariant(activeRevision, session.editRevision(),
                                               restoredWithNewK.document) &&
                session.document() == document && session.revision() == activeRevision + 1 &&
                session.unfoldSettings() == revised.settings &&
                !session.document()->metadata().appliedBendRadius,
            "Only the exact original can restore a radius variant");
    require(std::holds_alternative<application::ImportError>(
                cad::BendRadiusBuilder{}.build(document, {100., 100.}, request, {})),
            "Intersecting bend changes must be rejected");
    std::stop_source cancellation;
    cancellation.request_stop();
    const auto cancelled = cad::BendRadiusBuilder{}.build(document, {6., 6.}, request,
                                                          cancellation.get_token(), prepared);
    require(std::get<application::ImportError>(cancelled).code ==
                application::ImportErrorCode::Cancelled,
            "Cancelled geometry must not publish a variant");
}
void newlyCrossedOpening(const std::filesystem::path &folder) {
    const auto stem = fixtures::channel();
    const auto tool =
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-8., 14., 40.), gp_Dir(1, 0, 0)), 7.5, 5.).Shape();
    const auto document =
        writeAndRead(BRepAlgoAPI_Cut(stem, tool).Shape(), folder / "round-lip.step");
    require(document->metadata().bendAnalysis.bends.size() == 2,
            "Round opening must lie entirely on the source flange");
    const auto beforeResult = cad::FlatPatternBuilder{}.build(document, request, {});
    const auto before = std::get<application::FlatPatternPtr>(beforeResult);
    require(before->info().cutProfile && before->info().cutProfile->loops.size() == 2 &&
                equal(before->info().cutProfile->loops.back().radiusMm, 7.5),
            "Source cut profile must have the verified round opening");
    const auto result = change(document, {6.43, 6.43}, request, before);
    equalBounds(*document, *result.document);
    const auto &flat = result.flat->info();
    const auto &contour = *flat.cutProfile;
    require(flat.bends.size() == 2 && contour.loops.size() == 2 &&
                flat.ignoredCrossBendCutouts == 1 && contour.nominalCircles.size() == 1 &&
                equal(contour.nominalCircles.front().radiusMm, 7.5) &&
                cad::OcctFlatPatternAccess::restoredDrawingBend(*result.flat),
            "Changing radius must preserve and verify the opening entering the new bend");
    const auto &recipe = result.document->metadata().appliedBendRadius;
    require(recipe && recipe->source == document &&
                recipe->mode == application::BendRadiusCutoutMode::NominalCircles &&
                equal(contour.loops[contour.nominalCircles.front().loopIndex].radiusMm, 7.5) &&
                !cad::OcctFlatPatternAccess::drawingCutFace(*result.flat).IsNull(),
            "An original round opening newly crossing the bend must automatically stay circular");
    const auto &guide = contour.nominalCircles.front().centre;
    const auto &bounds = flat.bounds;
    require(equal(std::min({guide.x - bounds.minimum.x, bounds.maximum.x - guide.x,
                            guide.y - bounds.minimum.y, bounds.maximum.y - guide.y}),
                  26., .01),
            "The nominal opening center moved away from its original wall datum");
    require(equal(flatWidth(*before) - flatWidth(*result.flat),
                  2. * 2.43 * (2. - std::numbers::pi / 2.)),
            "The change in blank width must account for both tangent offsets and bend allowance");
    auto reimport = cad::StepImporter{}.readBytes(std::string(result.document->sourceStep()),
                                                  folder / "changed.step");
    require(std::holds_alternative<std::unique_ptr<const cad::CadDocument>>(reimport),
            "The crossed opening must survive a fresh import of the exact exported STEP");

    auto otherK = request;
    otherK.settings.manualK = .43;
    const auto foreign = writeAndRead(stem, folder / "plain-lip.step");
    auto foreignFlat = std::get<application::FlatPatternPtr>(
        cad::FlatPatternBuilder{}.build(foreign, request, {}));
    require(!cad::OcctFlatPatternAccess::matchesRequest(*foreignFlat, *document, request) &&
                !cad::OcctFlatPatternAccess::matchesRequest(*before, *document, otherK),
            "A different source or K must invalidate the prepared flat");
    const auto fallback = change(document, {6.43, 6.43}, request, std::move(foreignFlat));
    require(equal(flatWidth(*fallback.flat), flatWidth(*result.flat)) &&
                fallback.flat->info().cutProfile->loops.size() == contour.loops.size() &&
                fallback.flat->info().cutProfile->nominalCircles.size() ==
                    contour.nominalCircles.size(),
            "A foreign snapshot must fall back to the strict flat of the actual source");
    const application::DocumentPtr ordinary(
        std::move(std::get<std::unique_ptr<const cad::CadDocument>>(reimport)));
    const auto fixedStep = cad::FlatPatternBuilder{}.build(ordinary, otherK, {});
    if (const auto *error = std::get_if<application::FlatPatternError>(&fixedStep))
        throw std::runtime_error(error->detail);
    const auto &fixedProfile = *std::get<application::FlatPatternPtr>(fixedStep)->info().cutProfile;
    require(fixedProfile.nominalCircles.size() == 1 &&
                fixedProfile.loops[fixedProfile.nominalCircles.front().loopIndex].radiusMm == 0,
            "An ordinary STEP without a recipe keeps the computed noncircular contour");
    const auto k43 = change(document, {6.43, 6.43}, otherK, before);
    const auto &updatedCut = *k43.flat->info().cutProfile;
    const auto expectedDelta = 2 * .07 * flat.thicknessMm * std::numbers::pi / 2;
    require(result.document->sourceStep() != k43.document->sourceStep() &&
                equal(flatWidth(*result.flat) - flatWidth(*k43.flat), expectedDelta) &&
                updatedCut.nominalCircles.size() == 1 &&
                equal(updatedCut.loops[updatedCut.nominalCircles.front().loopIndex].radiusMm, 7.5),
            "Rebuilding for another K must update STEP and keep an analytic circle");
    require(std::holds_alternative<application::FlatPatternError>(
                cad::FlatPatternBuilder{}.build(result.document, otherK, {})),
            "A variant snapshot cannot publish round holes with the wrong K");
}

void slottedFlange(const std::filesystem::path &folder) {
    const auto channel = fixtures::channel();
    const auto slotted = [&](double y) {
        auto cutter = BRepPrimAPI_MakeBox(gp_Pnt(-8., y - 2., 30.), 5., 4., 20.).Shape();
        for (const double z : {30., 50.}) {
            const auto end =
                BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-8., y, z), gp_Dir(1, 0, 0)), 2., 5.)
                    .Shape();
            cutter = BRepAlgoAPI_Fuse(cutter, end).Shape();
        }
        return BRepAlgoAPI_Cut(channel, cutter).Shape();
    };
    const auto slotOnFlange = writeAndRead(slotted(25.), folder / "slot-flat.step");
    const auto preserved = change(slotOnFlange, {6.43, 6.43});
    const auto &profile = *preserved.flat->info().cutProfile;
    require(profile.loops.size() == 2 && profile.loops.back().radiusMm == 0 &&
                profile.nominalCircles.empty(),
            "A slot outside the changed bend must stay a slot");
    const auto slotNearBend = writeAndRead(slotted(8.9), folder / "slot-near-bend.step");
    const auto rejected = cad::BendRadiusBuilder{}.build(slotNearBend, {6.43, 6.43}, request, {});
    const auto *error = std::get_if<application::ImportError>(&rejected);
    require(error && error->sourceBendIndex &&
                *error->sourceBendIndex < slotNearBend->metadata().bendAnalysis.bends.size(),
            "A slot newly crossing a bend must never be treated as a circle");
}

struct OpeningCylinder {
    gp_Pnt middle;
    gp_Dir axis;
    double radius;
    double depth;
};

bool sameCylinder(const OpeningCylinder &a, const OpeningCylinder &b) {
    return equal(a.radius, b.radius) && equal(a.depth, b.depth) &&
           a.middle.Distance(b.middle) < 1.e-5 && a.axis.IsParallel(b.axis, 1.e-7);
}

std::vector<OpeningCylinder> openingCylinders(const application::Document &document,
                                              std::span<const double> radii,
                                              gp_Dir direction = gp_Dir(0, 0, 1)) {
    const auto &native = dynamic_cast<const cad::CadDocument &>(document);
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(cad::OcctDocumentAccess::shape(native), TopAbs_FACE, faces);
    std::vector<OpeningCylinder> cylinders;
    for (const auto id : document.metadata().closedCutouts.boundaryFaces) {
        const BRepAdaptor_Surface surface(TopoDS::Face(faces(static_cast<int>(id))));
        if (surface.GetType() != GeomAbs_Cylinder)
            continue;
        const auto cylinder = surface.Cylinder();
        if (!cylinder.Axis().Direction().IsParallel(direction, 1.e-7) ||
            std::ranges::none_of(radii,
                                 [&](double radius) { return equal(cylinder.Radius(), radius); }))
            continue;
        const auto first = surface.FirstVParameter(), last = surface.LastVParameter();
        const auto axis = cylinder.Axis().Direction();
        const OpeningCylinder opening{
            cylinder.Location().Translated(gp_Vec(axis) * ((first + last) / 2.)), axis,
            cylinder.Radius(), last - first};
        if (std::ranges::none_of(cylinders,
                                 [&](const auto &known) { return sameCylinder(known, opening); }))
            cylinders.push_back(opening);
    }
    return cylinders;
}

void checkExportedHoles(const application::Document &changed, const std::filesystem::path &path,
                        std::span<const double> radii,
                        std::span<const OpeningCylinder> originalHoles,
                        gp_Dir direction = gp_Dir(0, 0, 1)) {
    const auto result =
        cad::StepImporter{}.readBytes(std::string(changed.sourceStep()), path, {}, {});
    const auto *reopened = std::get_if<std::unique_ptr<const cad::CadDocument>>(&result);
    require(reopened && *reopened, "Could not reimport the exact radius-variant STEP");
    auto holes = openingCylinders(**reopened, radii, direction);
    require(holes.size() == originalHoles.size(),
            "The exported solid lost or gained a cylindrical opening");
    for (const auto &original : originalHoles) {
        const auto found = std::ranges::find_if(
            holes, [&](const auto &hole) { return sameCylinder(original, hole); });
        require(found != holes.end(),
                "Changing bend radii moved or resized an original cylindrical opening");
        holes.erase(found);
    }
}

application::FlatPatternPtr prepareFlat(const application::DocumentPtr &document,
                                        const application::FlatPatternRequest &inputs) {
    auto result = cad::FlatPatternBuilder{}.build(document, inputs, {});
    if (const auto *error = std::get_if<application::FlatPatternError>(&result))
        throw std::runtime_error(error->detail);
    return std::get<application::FlatPatternPtr>(std::move(result));
}

std::array<double, 2> flatSides(const application::FlatPattern &pattern) {
    const auto &bounds = pattern.info().bounds;
    std::array sides{bounds.maximum.x - bounds.minimum.x, bounds.maximum.y - bounds.minimum.y};
    std::ranges::sort(sides);
    return sides;
}

void checkTrayBindings(const application::Document &original, const application::Document &changed,
                       std::span<const std::optional<double>> targets) {
    const auto &before = original.metadata().bendAnalysis.bends;
    const auto &after = changed.metadata().bendAnalysis.bends;
    const auto &bindings = changed.metadata().radiusSourceBends;
    require(after.size() == before.size() && bindings.size() == before.size(),
            "The edited tray must have one source binding per recognised zone");
    const auto point = [](application::PointMm p) { return gp_Pnt(p.x, p.y, p.z); };
    std::vector<bool> used(before.size());
    for (std::size_t i = 0; i < after.size(); ++i) {
        require(bindings[i] && *bindings[i] < before.size() && !used[*bindings[i]],
                "Edited tray bends must link one-to-one to the source STEP");
        const auto source = *bindings[i];
        used[source] = true;
        const auto &former = before[source];
        const auto &current = after[i];
        const auto a = point(former.axisStart), b = point(former.axisEnd);
        const auto u = point(current.axisStart), v = point(current.axisEnd);
        const auto direction = gp_Vec(a, b).Normalized();
        const double radius = targets[source].value_or(former.innerRadiusMm);
        const double shift = std::sqrt(2.) * std::abs(radius - former.innerRadiusMm);
        const auto matches = [&](const gp_Pnt &from, const gp_Pnt &to) {
            const gp_Vec delta(from, to);
            return equal(delta.Dot(direction), 0.) && equal(delta.Magnitude(), shift);
        };
        require(equal(current.innerRadiusMm, radius) &&
                    ((matches(a, u) && matches(b, v)) || (matches(a, v) && matches(b, u))),
                "A tray source binding points to the wrong axis or radius");
    }
}

void checkTrayGroup(const application::DocumentPtr &document,
                    const application::FlatPatternPtr &before, double radius,
                    const std::filesystem::path &path) {
    const std::vector<std::optional<double>> targets(4, radius);
    const auto group = change(document, targets, request, before);
    checkTrayBindings(*document, *group.document, targets);
    equalBounds(*document, *group.document);
    const auto &info = group.flat->info();
    const auto sides = flatSides(*group.flat);
    const auto &recipe = group.document->metadata().appliedBendRadius;
    const auto flange =
        16. + 3. * std::numbers::pi / 2. - (radius - 2.) * (2. - std::numbers::pi / 2.);
    require(info.bends.size() == 4 &&
                std::ranges::all_of(
                    info.bends, [&](const auto &bend) { return equal(bend.radiusMm, radius); }) &&
                equal(sides[0], 100. + 2. * flange) && equal(sides[1], 200. + 2. * flange) &&
                info.cutProfile && info.cutProfile->loops.size() == 5 &&
                info.cutProfile->blindOpenings == 0 && recipe && recipe->source == document &&
                recipe->mode == application::BendRadiusCutoutMode::PreserveContour,
            "The common radius must unfold both directions and preserve all openings");
    const auto &bounds = info.bounds;
    const double offset = 12. + flange; // Fixture bores are 12 mm from the original base edges.
    for (double x : {bounds.minimum.x + offset, bounds.maximum.x - offset})
        for (double y : {bounds.minimum.y + offset, bounds.maximum.y - offset})
            require(std::ranges::count_if(info.cutProfile->loops,
                                          [=](const auto &loop) {
                                              return equal(loop.radiusMm, 1.5) &&
                                                     equal(loop.centre.x, x) &&
                                                     equal(loop.centre.y, y);
                                          }) == 1,
                    "A hole moved relative to the tray edges in the developed contour");
    constexpr std::array holeRadii{1.5};
    const auto sourceHoles = openingCylinders(*document, holeRadii);
    require(sourceHoles.size() == 4, "The source fixture must have four Ø3 holes");
    checkExportedHoles(*group.document, path, holeRadii, sourceHoles);
}

void mixedAxes(const std::filesystem::path &folder) {
    constexpr double targetRadius = 2.5;
    constexpr double setbackDelta = (targetRadius - 2.) * (2. - std::numbers::pi / 2.);
    const auto document = writeAndRead(fixtures::tray(), folder / "mixed-axes-tray.step");
    const auto &sourceBends = document->metadata().bendAnalysis.bends;
    require(sourceBends.size() == 4 &&
                std::ranges::all_of(sourceBends,
                                    [](const auto &bend) {
                                        return equal(bend.innerRadiusMm, 2.) && !bend.trimmedEnds;
                                    }),
            "The tray fixture must have four straight-ended R2 zones");
    const auto sourceBytes = std::string(document->sourceStep());
    const auto before = prepareFlat(document, request);
    require(before->info().cutProfile && before->info().cutProfile->loops.size() == 5,
            "The source tray must have four confirmed through-openings");
    const auto beforeSides = flatSides(*before);
    const double flangeExtension = 2 * (16 + 3 * std::numbers::pi / 2);
    require(equal(beforeSides[0], 100. + flangeExtension) &&
                equal(beforeSides[1], 200. + flangeExtension),
            "The tray fixture has unexpected unfolded dimensions");
    std::vector<std::optional<double>> targets(sourceBends.size());
    targets.front() = targetRadius;
    const auto single = change(document, targets, request, before);
    checkTrayBindings(*document, *single.document, targets);
    equalBounds(*document, *single.document);
    const auto singleSides = flatSides(*single.flat);
    const auto changedShortSide =
        std::abs(sourceBends.front().axisEnd.x - sourceBends.front().axisStart.x) > 1.;
    require(equal(singleSides[0], beforeSides[0] - (changedShortSide ? setbackDelta : 0.)) &&
                equal(singleSides[1], beforeSides[1] - (changedShortSide ? 0. : setbackDelta)) &&
                single.flat->info().bends.size() == 4 &&
                std::ranges::count_if(
                    single.flat->info().bends,
                    [](const auto &bend) { return equal(bend.radiusMm, targetRadius); }) == 1 &&
                std::ranges::count_if(single.flat->info().bends,
                                      [](const auto &bend) { return equal(bend.radiusMm, 2.); }) ==
                    3,
            "A single radius changed the perpendicular side or the unrelated bend radii");

    // Both perpendicular edits remove part of the same original corner.
    checkTrayGroup(document, before, targetRadius, folder / "mixed-axes-variant.step");

    // Decreasing all radii leaves disjoint edits. Rotation makes their global boxes overlap.
    gp_Trsf turn;
    turn.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), std::numbers::pi / 4.);
    const auto rotated =
        writeAndRead(BRepBuilderAPI_Transform(fixtures::tray(), turn, true).Shape(),
                     folder / "rotated-tray.step");
    checkTrayGroup(rotated, prepareFlat(rotated, request), 1.5,
                   folder / "rotated-tray-variant.step");
    require(document->sourceStep() == sourceBytes, "A mixed-axis edit changed the source STEP");
}

void preserveFlangePastBendEnd(const std::filesystem::path &folder) {
    // The leg continues past one end of the cylinder without an existing relief.
    const auto extension = BRepPrimAPI_MakeBox(gp_Pnt(4., -30., -15.), 2., 30., 15.).Shape();
    const auto body = BRepAlgoAPI_Fuse(fixtures::bentStrip(), extension).Shape();
    ShapeUpgrade_UnifySameDomain unify(body, true, true, false);
    unify.SetSafeInputMode(true);
    unify.Build();
    const auto source = writeAndRead(unify.Shape(), folder / "extended-flange.step");
    const auto &bends = source->metadata().bendAnalysis.bends;
    require(bends.size() == 1 && equal(bends.front().innerRadiusMm, 4.) &&
                equal(bends.front().lengthMm, 80.),
            "The fixture must have one R4 bend and an independent axial extension");

    const auto revised = change(source, {5.});
    const auto &flat = revised.flat->info();
    require(flat.cutProfile && flat.cutProfile->loops.size() == 1 && flat.bends.size() == 1 &&
                equal(flat.bends.front().radiusMm, 5.),
            "The extended flange did not produce the requested R5 cut contour");

    const auto beforeEnd = BRepPrimAPI_MakeBox(gp_Pnt(3., -31., -16.), gp_Pnt(7., 1., -.1)).Shape();
    const auto protectedStock = [&](const application::Document &document) {
        const auto &native = static_cast<const cad::CadDocument &>(document);
        BRepAlgoAPI_Common clipped(cad::OcctDocumentAccess::shape(native), beforeEnd);
        require(clipped.IsDone() && !clipped.HasErrors() &&
                    BRepCheck_Analyzer(clipped.Shape()).IsValid(),
                "Could not isolate the material past the bend end");
        return clipped.Shape();
    };
    const auto before = protectedStock(*source);
    const auto after = protectedStock(*revised.document);
    for (const bool reverse : {false, true}) {
        BRepAlgoAPI_Cut difference(reverse ? after : before, reverse ? before : after);
        require(difference.IsDone() && !difference.HasErrors() &&
                    BRepCheck_Analyzer(difference.Shape()).IsValid(),
                "Could not compare the retained material past the bend end");
        GProp_GProps properties;
        BRepGProp::VolumeProperties(difference.Shape(), properties);
        require(equal(properties.Mass(), 0.),
                "Changing the radius recut the independent flange extension");
    }
}

void coaxialOpenings(const std::filesystem::path &folder) {
    const auto bore =
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(100, -6, 5), gp_Dir(0, 1, 0)), .7, 112).Shape();
    const auto document =
        writeAndRead(BRepAlgoAPI_Cut(fixtures::tray(false), bore).Shape(), folder / "coaxial.step");
    constexpr std::array radii{.7};
    const gp_Dir axis(0, 1, 0);
    const auto before = openingCylinders(*document, radii, axis);
    require(before.size() == 2, "The coaxial fixture needs two separate through-hole cylinders");
    const auto &bends = document->metadata().bendAnalysis.bends;
    const auto entryBend = std::ranges::find_if(bends, [](const auto &bend) {
        return equal(bend.axisStart.y, 0.) && equal(bend.axisEnd.y, 0.);
    });
    require(entryBend != bends.end(), "Missing bend on the flange near the drilled entry");
    std::vector<std::optional<double>> targets(bends.size());
    targets[static_cast<std::size_t>(entryBend - bends.begin())] = 2.5;
    const auto changed = change(document, targets);
    const auto &profile = *changed.flat->info().cutProfile;
    require(profile.loops.size() == 3 && profile.nominalCircles.size() == 1 &&
                std::ranges::count_if(
                    profile.loops, [](const auto &loop) { return equal(loop.radiusMm, .7); }) == 2,
            "The two coaxial holes must stay separate analytic cut circles");
    const auto former =
        std::ranges::max_element(before, {}, [](const auto &hole) { return hole.middle.Y(); });
    const auto after = openingCylinders(*changed.document, radii, axis);
    require(
        std::ranges::any_of(after, [&](const auto &hole) { return sameCylinder(*former, hole); }),
        "Changing one coaxial opening affected the finite bore on the opposite flange");
}

void real4405(const std::filesystem::path &path) {
    const auto document = application::resultDocument(cad::StepImporter{}.load(path, {}, {}));
    require(document != nullptr, "Could not import the local 4405 STEP");
    const auto sourceBytes = std::string(document->sourceStep());
    const auto &sourceBends = document->metadata().bendAnalysis.bends;
    require(sourceBends.size() == 6, "The 4405 fixture must expose six source bends");
    const application::FlatPatternRequest catalogue{
        {core::SheetMaterial::MildSteel, {}, 1}, {}, false};
    const auto prepared = prepareFlat(document, catalogue);
    constexpr std::array holeRadii{8., 14.25, 21.5, 170.};
    const auto sourceHoles = openingCylinders(*document, holeRadii);
    require(sourceHoles.size() == 9, "Could not establish nine original 4405 hole axes");
    std::vector<std::optional<double>> targets(sourceBends.size(), 2.5);
    const auto changed = change(document, targets, catalogue, prepared);
    equalBounds(*document, *changed.document);
    const auto &info = changed.flat->info();
    require(info.cutProfile && info.cutProfile->loops.size() == 10 &&
                info.cutProfile->blindOpenings == 0 && info.bends.size() == 6 &&
                std::ranges::all_of(info.bends,
                                    [](const auto &bend) { return equal(bend.radiusMm, 2.5); }),
            "4405 R2.5 did not verify six changed bends and ten cut contours");
    const auto &variantBends = changed.document->metadata().bendAnalysis.bends;
    for (const auto &old : sourceBends) {
        const gp_Pnt start(old.axisStart.x, old.axisStart.y, old.axisStart.z);
        const gp_Pnt end(old.axisEnd.x, old.axisEnd.y, old.axisEnd.z);
        const gp_Lin former(start, gp_Dir(gp_Vec(start, end)));
        require(std::ranges::count_if(
                    variantBends,
                    [&](const auto &bend) {
                        const gp_Pnt first(bend.axisStart.x, bend.axisStart.y, bend.axisStart.z);
                        const gp_Pnt last(bend.axisEnd.x, bend.axisEnd.y, bend.axisEnd.z);
                        return equal(bend.innerRadiusMm, 2.5) &&
                               equal(bend.angleRadians, old.angleRadians) &&
                               equal(bend.lengthMm, old.lengthMm) &&
                               former.Direction().IsParallel(gp_Dir(gp_Vec(first, last)), 1.e-7) &&
                               former.Distance(first) < 1.;
                    }) == 1,
                "A 4405 bend lost its source direction, span or angle");
    }
    checkExportedHoles(*changed.document, path.parent_path() / "4405-variant.step", holeRadii,
                       sourceHoles);
    std::ranges::fill(targets, 4.);
    const auto rejected =
        cad::BendRadiusBuilder{}.build(document, targets, catalogue, {}, prepared);
    const auto *rejection = std::get_if<application::ImportError>(&rejected);
    require(rejection && rejection->sourceBendIndex &&
                *rejection->sourceBendIndex < sourceBends.size() &&
                equal(sourceBends[*rejection->sourceBendIndex].lengthMm, 600.) &&
                rejection->detail.find("касается соседней полки") != std::string::npos,
            "The common R4 rejection must identify the contact on a long bend");
    require(document->sourceStep() == sourceBytes, "The 4405 source STEP bytes changed");
    const auto sides = flatSides(*changed.flat);
    require(equal(sides[0], 990.2239983) && equal(sides[1], 1036.870795),
            "4405 R2.5 lost a checked flat dimension");
    std::cout << "4405 R2.5: 6 bends, 10 cut contours, " << sides[0] << " x " << sides[1]
              << " mm; 9 unchanged hole axes; R4 rejected\n";

    std::vector<std::optional<double>> independentTargets(sourceBends.size());
    std::size_t confirmedLongBends = 0;
    for (std::size_t i = 0; i < sourceBends.size(); ++i) {
        if (!equal(sourceBends[i].lengthMm, 600.))
            continue;
        std::ranges::fill(targets, std::nullopt);
        targets[i] = 3.6;
        independentTargets[i] = targets[i];
        const auto revised = change(document, targets, catalogue, prepared);
        equalBounds(*document, *revised.document);
        const auto revisedSides = flatSides(*revised.flat);
        require(equal(revisedSides[0], 990.2024774) && equal(revisedSides[1], 1035.990484) &&
                    revised.flat->info().cutProfile &&
                    revised.flat->info().cutProfile->loops.size() == 10,
                "The local radius edit did not preserve the checked flat and its cuts");
        const auto &metadata = revised.document->metadata();
        const auto bound = std::ranges::find(metadata.radiusSourceBends, std::optional{i});
        require(
            bound != metadata.radiusSourceBends.end() &&
                equal(
                    metadata.bendAnalysis
                        .bends[static_cast<std::size_t>(bound - metadata.radiusSourceBends.begin())]
                        .innerRadiusMm,
                    3.6),
            "The local edit did not change the selected long bend");
        checkExportedHoles(*revised.document, path.parent_path() / "4405-local-variant.step",
                           holeRadii, sourceHoles);
        targets[i] = 4.;
        require(std::holds_alternative<application::ImportError>(
                    cad::BendRadiusBuilder{}.build(document, targets, catalogue, {}, prepared)),
                "The local path accepted an unverified R4");
        ++confirmedLongBends;
    }
    require(confirmedLongBends == 2, "The local radius fixture did not verify both mirrored bends");
    const auto checkGroup = [&](const std::vector<std::optional<double>> &requested,
                                const std::array<double, 2> &expectedSides,
                                const std::filesystem::path &stepName) {
        const auto revised = change(document, requested, catalogue, prepared);
        equalBounds(*document, *revised.document);
        const auto &metadata = revised.document->metadata();
        for (std::size_t i = 0; i < requested.size(); ++i) {
            const auto bound = std::ranges::find(metadata.radiusSourceBends, std::optional{i});
            require(bound != metadata.radiusSourceBends.end(), "The joint edit lost a source bend");
            const auto bend = static_cast<std::size_t>(bound - metadata.radiusSourceBends.begin());
            require(equal(metadata.bendAnalysis.bends[bend].innerRadiusMm,
                          requested[i].value_or(sourceBends[i].innerRadiusMm)),
                    "The joint edit did not preserve the requested radii");
        }
        const auto actual = flatSides(*revised.flat);
        require(equal(actual[0], expectedSides[0]) && equal(actual[1], expectedSides[1]) &&
                    revised.flat->info().cutProfile &&
                    revised.flat->info().cutProfile->loops.size() == 10,
                "The joint edit did not preserve the checked flat and its cuts");
        checkExportedHoles(*revised.document, path.parent_path() / stepName, holeRadii,
                           sourceHoles);
    };
    checkGroup(independentTargets, {990.2024774, 1035.968582}, "4405-both-long-bends.step");
    const auto returnBend = std::ranges::find_if(
        sourceBends, [](const auto &bend) { return equal(bend.lengthMm, 570.); });
    require(returnBend != sourceBends.end(), "The 4405 fixture must contain the 570 mm bend");
    independentTargets[static_cast<std::size_t>(returnBend - sourceBends.begin())] = 4.;
    checkGroup(independentTargets, {990.2752044, 1035.968582}, "4405-independent-radii.step");
    require(document->sourceStep() == sourceBytes,
            "The joint edit changed the original STEP bytes");
    std::cout << "4405: R3.6 on both 600 mm bends and R4 on the 570 mm bend keep all 9 holes\n";
}

void real4405Relief(const std::filesystem::path &path, const std::filesystem::path &proposal) {
    const auto source = application::resultDocument(cad::StepImporter{}.load(path, {}, {}));
    const auto revised = application::resultDocument(cad::StepImporter{}.load(proposal, {}, {}));
    require(source && revised, "Could not import the source and 4405 relief proposal");
    equalBounds(*source, *revised);
    const auto &bends = revised->metadata().bendAnalysis.bends;
    require(bends.size() == 6 && std::ranges::all_of(bends,
                                                     [](const auto &bend) {
                                                         return equal(bend.innerRadiusMm, 4.) &&
                                                                equal(bend.thicknessMm, 3.);
                                                     }),
            "The 4405 relief proposal must retain all six R4 bends and sheet thickness");
    constexpr std::array holeRadii{8., 14.25, 21.5, 170.};
    const auto holes = openingCylinders(*source, holeRadii);
    require(holes.size() == 9, "Could not establish nine original 4405 hole axes");
    checkExportedHoles(*revised, proposal, holeRadii, holes);

    const application::FlatPatternRequest inputs{
        {core::SheetMaterial::MildSteel, {}, 1}, {}, false};
    const auto flat = prepareFlat(revised, inputs);
    const auto sides = flatSides(*flat);
    require(flat->info().bends.size() == 6 && flat->info().cutProfile &&
                flat->info().cutProfile->loops.size() == 10 && equal(sides[0], 990.34793127) &&
                equal(sides[1], 1035.2380503),
            "The 4405 relief proposal did not retain the verified developed contour");
    std::cout << "4405 relief: six R4 bends, nine original holes and ten cut contours\n";
}

void real4405PlannedRelief(const std::filesystem::path &path, const std::filesystem::path &folder) {
    const auto source = application::resultDocument(cad::StepImporter{}.load(path, {}, {}));
    require(source != nullptr, "Could not import the 4405 source STEP");
    const auto bytes = source->sourceStep();
    const auto &bends = source->metadata().bendAnalysis.bends;
    require(bends.size() == 6, "The 4405 source must have six bend zones");
    const application::FlatPatternRequest inputs{
        {core::SheetMaterial::MildSteel, {}, 1}, {}, false};
    const auto prepared = prepareFlat(source, inputs);
    const std::vector<std::optional<double>> targets(bends.size(), 4.);
    const cad::BendRadiusBuilder builder;
    const auto ordinary = builder.build(source, targets, inputs, {}, prepared);
    const auto *error = std::get_if<application::ImportError>(&ordinary);
    require(error && error->code == application::ImportErrorCode::BendRadiusAxialReliefAvailable,
            "Ordinary editing must offer a separate repair for the proved end contact");

    auto result =
        builder.buildWithAxialRelief(source, targets, inputs, {.05, .05, {}}, {}, prepared);
    if (const auto *failure = std::get_if<application::ImportError>(&result))
        throw std::runtime_error(failure->detail);
    const auto &variant = std::get<application::BendRadiusVariant>(result);
    const auto &recipe = variant.document->metadata().appliedBendRadius;
    require(recipe && recipe->source == source && recipe->axialRelief &&
                recipe->axialRelief->axialInsetsMm.size() == bends.size() &&
                variant.verifiedSourceFlat == prepared,
            "The candidate must retain its source, strict flat and measured axial insets");
    std::vector<double> insets;
    for (const auto &ends : recipe->axialRelief->axialInsetsMm)
        std::ranges::copy_if(ends, std::back_inserter(insets),
                             [](auto inset) { return inset > 0.; });
    std::ranges::sort(insets);
    require(insets.size() == 4 && std::abs(insets[0] - .575645) < 1.e-4 &&
                std::abs(insets[1] - .575645) < 1.e-4 && equal(insets[2], 1.10) &&
                equal(insets[3], 1.10),
            "Unexpected end cuts in the 4405 proposal");

    auto wrong = *recipe->axialRelief;
    auto changed = std::ranges::find_if(wrong.axialInsetsMm,
                                        [](const auto &ends) { return ends.front() > 0.; });
    require(changed != wrong.axialInsetsMm.end(), "Expected a changed start end");
    changed->front() += .01;
    const auto replay = builder.buildWithAxialRelief(source, targets, inputs, wrong, {}, prepared);
    require(std::holds_alternative<application::ImportError>(replay) &&
                source->sourceStep() == bytes,
            "A replay must refuse a changed cut and preserve the original source");
    const auto output = folder / "4405-planned.step";
    std::ofstream(output, std::ios::binary) << variant.document->sourceStep();
    real4405Relief(path, output);
}

void unsupportedTrimmedEnd(const std::filesystem::path &folder) {
    const auto source = writeAndRead(fixtures::trimmedBend(), folder / "oblique-trim.step");
    const auto &bends = source->metadata().bendAnalysis.bends;
    require(bends.size() == 1 && bends.front().trimmedEnds,
            "The oblique fixture must contain one trimmed bend");
    const auto prepared = prepareFlat(source, request);
    require(prepared->info().trimmedRadiusBends.empty() &&
                std::holds_alternative<application::ImportError>(
                    cad::BendRadiusBuilder{}.build(source, {5.}, request, {}, prepared)),
            "An oblique end was incorrectly treated as a supported ruled relief");
}

void unsupportedDoubleTrim(const std::filesystem::path &folder) {
    constexpr double angle = 70. * std::numbers::pi / 180.;
    const auto trim = [](const TopoDS_Shape &profile, const gp_Pnt &through, const gp_Dir &normal,
                         const gp_Pnt &remove) {
        const auto plane = BRepBuilderAPI_MakeFace(gp_Pln(through, normal)).Face();
        const auto halfspace = BRepPrimAPI_MakeHalfSpace(plane, remove).Solid();
        return BRepAlgoAPI_Cut(profile, halfspace).Shape();
    };
    const auto first =
        trim(fixtures::bentStrip(4., 2., angle), {0., 0., 0.}, {-1., 0., 1.}, {0., 0., -10.});
    const auto source = writeAndRead(trim(first, {0., 0., 80.}, {0., 1., 1.}, {0., 0., 90.}),
                                     folder / "double-oblique-70.step");
    const auto &bends = source->metadata().bendAnalysis.bends;
    require(bends.size() == 1 && bends.front().trimmedEnds &&
                equal(bends.front().angleRadians, angle),
            "The double oblique fixture must contain one 70 degree trimmed bend");
    const auto prepared = prepareFlat(source, request);
    require(prepared->info().cutProfile && prepared->info().cutProfile->loops.size() == 1 &&
                prepared->info().trimmedRadiusBends.empty(),
            "A cut profile with two oblique ends must remain exportable at the original radius");
    const auto rejected = cad::BendRadiusBuilder{}.build(source, {5.}, request, {}, prepared);
    const auto *error = std::get_if<application::ImportError>(&rejected);
    require(error && error->sourceBendIndex == 0,
            "Two ordinary oblique ends must not qualify as a compound ruled cap");
}

void checkHanRadius(const application::DocumentPtr &source, const std::filesystem::path &output,
                    const gp_Dir &holeDirection) {
    const application::FlatPatternRequest catalogue{
        {core::SheetMaterial::MildSteel, {}, 1}, {}, false};
    const auto prepared = prepareFlat(source, catalogue);
    const auto &bends = source->metadata().bendAnalysis.bends;
    const auto &editable = prepared->info().trimmedRadiusBends;
    require(bends.size() == 3 && editable.size() == bends.size() &&
                std::ranges::all_of(bends, &application::RecognizedBend::trimmedEnds),
            "Each Han trimmed end must pass its own radius eligibility check");
    constexpr std::array holeRadii{2.5};
    const auto holes = openingCylinders(*source, holeRadii, holeDirection);
    require(holes.size() == 2, "Han must contain two separate cylindrical Ø5 openings");
    const auto bytes = std::string(source->sourceStep());
    std::vector<std::optional<double>> targets(bends.size());
    std::optional<std::size_t> straightRelief, obtuseRelief, compoundRelief;
    const auto checkBendsAndOpenings = [&](const application::BendRadiusVariant &result) {
        const auto &info = result.flat->info();
        require(info.bends.size() == 3 && info.cutProfile && info.cutProfile->loops.size() == 3 &&
                    info.cutProfile->blindOpenings == 0,
                "Han radius edit moved the checked flat or lost a cut contour");
        const auto &after = result.document->metadata().bendAnalysis.bends;
        const auto &bindings = result.document->metadata().radiusSourceBends;
        require(after.size() == bends.size() && bindings.size() == bends.size(),
                "The rebuilt Han must retain all bend identities");
        std::vector<bool> used(bends.size());
        for (std::size_t i = 0; i < bindings.size(); ++i) {
            require(bindings[i] && *bindings[i] < bends.size() && !used[*bindings[i]],
                    "A rebuilt bend must map to exactly one source bend");
            const auto mapped = *bindings[i];
            used[mapped] = true;
            require(equal(after[i].innerRadiusMm, targets[mapped].value_or(2.58)) &&
                        equal(after[i].angleRadians, bends[mapped].angleRadians),
                    "A radius edit moved to another bend or changed an angle");
        }
        const auto &first = info.cutProfile->loops[1];
        const auto &second = info.cutProfile->loops[2];
        require(equal(first.radiusMm, 2.5) && equal(second.radiusMm, 2.5) &&
                    equal(std::hypot(first.centre.x - second.centre.x,
                                     first.centre.y - second.centre.y),
                          372.292893219),
                "Han radius edit moved or changed a flat hole");
        checkExportedHoles(*result.document, output, holeRadii, holes, holeDirection);
    };
    for (const auto edited : editable) {
        require(edited < bends.size() && equal(bends[edited].innerRadiusMm, 2.58),
                "Expected a confirmed source R2.58 trimmed bend");
        const auto &bend = bends[edited];
        const bool obtuseOpening = equal(bend.angleRadians, 70. * std::numbers::pi / 180.);
        const bool compound = equal(bend.lengthMm, 575.35110194);
        if (compound)
            compoundRelief = edited;
        else if (obtuseOpening)
            obtuseRelief = edited;
        else
            straightRelief = edited;
        const std::array expected{compound ? 595.977433287 : 596.243539564,
                                  obtuseOpening ? 628.19366641
                                  : compound    ? 628.304450884
                                                : 628.038344607};

        targets[edited] = 3.2;
        const auto result = change(source, targets, catalogue, prepared);
        const auto sides = flatSides(*result.flat);
        require(equal(sides[0], expected[0]) && equal(sides[1], expected[1]),
                "A single Han radius edit changed the expected flat size");
        checkBendsAndOpenings(result);

        targets[edited] = 4.;
        const auto rejected =
            cad::BendRadiusBuilder{}.build(source, targets, catalogue, {}, prepared);
        const auto *error = std::get_if<application::ImportError>(&rejected);
        require(error && error->sourceBendIndex == edited && source->sourceStep() == bytes,
                "Han accepted an interfering radius or modified its source STEP");
        targets[edited].reset();
    }
    require(straightRelief && obtuseRelief && compoundRelief,
            "The Han trimmed bend families were not identified");
    targets[*straightRelief] = 4.;
    const auto proposal =
        cad::BendRadiusBuilder{}.build(source, targets, catalogue, {}, prepared, true);
    if (const auto *error = std::get_if<application::ImportError>(&proposal))
        throw std::runtime_error(error->detail);
    const auto &proposed = std::get<application::BendRadiusVariant>(proposal);
    require(proposed.cornerChange && proposed.cornerChange->sourceBendIndex == straightRelief &&
                proposed.cornerChange->adjacentBendIndex == compoundRelief &&
                proposed.cornerChange->clearanceMm > .95 &&
                proposed.flat->info().bends.size() == 3 && proposed.flat->info().cutProfile &&
                proposed.flat->info().cutProfile->loops.size() == 3 &&
                source->sourceStep() == bytes,
            "The Han R4 corner proposal must identify the confirmed cut and preserve the source");
    checkBendsAndOpenings(proposed);

    targets[*obtuseRelief] = 2.7;
    const auto combined =
        cad::BendRadiusBuilder{}.build(source, targets, catalogue, {}, prepared, true);
    if (const auto *error = std::get_if<application::ImportError>(&combined))
        throw std::runtime_error(error->detail);
    const auto &withCorner = std::get<application::BendRadiusVariant>(combined);
    const auto cornerSides = flatSides(*withCorner.flat);
    require(withCorner.cornerChange && withCorner.cornerChange->sourceBendIndex == straightRelief &&
                withCorner.cornerChange->adjacentBendIndex == compoundRelief &&
                withCorner.cornerChange->clearanceMm > .95 && equal(cornerSides[0], 596.24353956) &&
                equal(cornerSides[1], 627.67353952),
            "The grouped corner must remain linked to the unchanged adjacent Han bend");
    checkBendsAndOpenings(withCorner);

    std::ranges::fill(targets, 3.2);
    const auto common = change(source, targets, catalogue, prepared);
    const auto commonSides = flatSides(*common.flat);
    require(equal(commonSides[0], 595.97743329) && equal(commonSides[1], 627.92756015),
            "The grouped Han radius edit changed the expected flat size");
    checkBendsAndOpenings(common);
    const auto &layout = cad::OcctFlatPatternAccess::layout(*common.flat);
    require(!layout.hasPresentationOnlyBends && layout.bends.size() == bends.size(),
            "The grouped trimmed bend edit must retain all physical sectors");
    for (const auto &region : layout.bends) {
        const auto middle = region.solidAtProgress(.5, {});
        require(!middle.IsNull() && BRepCheck_Analyzer(middle).IsValid(),
                "The grouped trimmed bend must have valid intermediate geometry");
    }
    require(common.document->metadata().appliedBendRadius->radii == targets &&
                source->sourceStep() == bytes,
            "The checked common radius must save all its original bend targets");

    targets[*obtuseRelief] = 3.1;
    const auto individual = change(source, targets, catalogue, prepared);
    checkBendsAndOpenings(individual);
    require(individual.document->metadata().appliedBendRadius->radii == targets &&
                individual.document->sourceStep() != common.document->sourceStep(),
            "Editing one grouped radius must keep the actual other radius targets");

    std::ranges::fill(targets, 2.5);
    const auto decreased = change(source, targets, catalogue, prepared);
    const auto decreasedSides = flatSides(*decreased.flat);
    require(equal(decreasedSides[0], 596.27787586) && equal(decreasedSides[1], 628.35308195),
            "The grouped Han radius decrease changed the expected flat size");
    checkBendsAndOpenings(decreased);

    std::ranges::fill(targets, std::nullopt);
    targets[*compoundRelief] = 2.5;
    checkBendsAndOpenings(change(source, targets, catalogue, prepared));

    std::ranges::fill(targets, 4.);
    require(std::holds_alternative<application::ImportError>(
                cad::BendRadiusBuilder{}.build(source, targets, catalogue, {}, prepared, true)) &&
                source->sourceStep() == bytes,
            "An unsupported grouped Han edit must never produce a partial variant");
}

void rejectHanOpenNotches(const application::DocumentPtr &source,
                          const std::filesystem::path &folder) {
    struct Notch {
        const char *file;
        gp_Pnt min, max;
        double bendLength, rejectedRadius;
        bool cornerProposal;
    };
    const std::array notches{
        Notch{"han-square-end-notch.step",
              {-287.6, 284.5, -2.1},
              {-287.2, 284.65, .1},
              572.2929,
              4.,
              true},
        Notch{"han-trimmed-end-notch.step",
              {281.9, 285., -2.1},
              {283.1, 285.15, .1},
              572.2929,
              3.2,
              false},
        Notch{"han-compound-end-notch.step",
              {285.4, 287., -4.95},
              {287.6, 287.5, -4.82},
              575.35110194,
              3.2,
              false},
    };
    const auto &native = dynamic_cast<const cad::CadDocument &>(*source);
    const auto &stock = cad::OcctDocumentAccess::shape(native);
    const application::FlatPatternRequest catalogue{
        {core::SheetMaterial::MildSteel, {}, 1}, {}, false};
    for (const auto &fixture : notches) {
        // An open notch entirely between the tangent planes would leave
        // both seams and the number of flat cut loops when swallowed.
        const auto tool = BRepPrimAPI_MakeBox(fixture.min, fixture.max).Shape();
        const auto carved =
            writeAndRead(BRepAlgoAPI_Cut(stock, tool).Shape(), folder / fixture.file);
        const auto &bends = carved->metadata().bendAnalysis.bends;
        const auto edited = std::ranges::find_if(
            bends, [&](const auto &bend) { return equal(bend.lengthMm, fixture.bendLength); });
        require(bends.size() == 3 && edited != bends.end(),
                "The open notch must preserve all three recognized bends");
        const auto index = static_cast<std::size_t>(edited - bends.begin());
        const auto flat = prepareFlat(carved, catalogue);
        require(flat->info().cutProfile && flat->info().cutProfile->loops.size() == 3 &&
                    std::ranges::find(flat->info().trimmedRadiusBends, index) !=
                        flat->info().trimmedRadiusBends.end(),
                "The notch must preserve the prepared contours and trimmed-bend eligibility");
        std::vector<std::optional<double>> targets(bends.size());
        if (fixture.cornerProposal) {
            targets[index] = 3.2;
            (void)change(carved, targets, catalogue, flat);
        }
        targets[index] = fixture.rejectedRadius;
        const auto candidate = cad::BendRadiusBuilder{}.build(carved, targets, catalogue, {}, flat,
                                                              fixture.cornerProposal);
        const auto *error = std::get_if<application::ImportError>(&candidate);
        require(error && error->sourceBendIndex == index &&
                    error->detail.find("вырез") != std::string::npos,
                "A radius edit must preserve the open notch or refuse the changed solid");
    }
}

void realHan(const std::filesystem::path &path, const std::filesystem::path &folder) {
    const auto source = application::resultDocument(cad::StepImporter{}.load(path, {}, {}));
    require(source != nullptr, "Could not import the local Han STEP");
    const gp_Dir holeDirection(0, 1, 0);
    checkHanRadius(source, folder / "han-variant.step", holeDirection);
    rejectHanOpenNotches(source, folder);
    gp_Trsf orientation;
    orientation.SetRotation(gp_Ax1(gp_Pnt(10, 12, 15), gp_Dir(1, 2, 3)), .41);
    orientation.SetTranslationPart(gp_Vec(30, -15, 6));
    const auto &original = dynamic_cast<const cad::CadDocument &>(*source);
    const auto rotated = writeAndRead(
        BRepBuilderAPI_Transform(cad::OcctDocumentAccess::shape(original), orientation, true)
            .Shape(),
        folder / "han-rotated.step");
    checkHanRadius(rotated, folder / "han-rotated-variant.step",
                   holeDirection.Transformed(orientation));
    std::cout << "Han: common R3.2 / R2.5 and the local R4 relief preserve both Ø5 holes\n";
}
} // namespace

int main(int argc, char **argv) {
    try {
        if (argc == 3 && std::string_view(argv[1]) == "--real-4405") {
            real4405(argv[2]);
            return 0;
        }
        if (argc == 4 && std::string_view(argv[1]) == "--real-4405-relief") {
            real4405Relief(argv[2], argv[3]);
            return 0;
        }
        const auto folder =
            std::filesystem::temp_directory_path() /
            ("bend-radius-tests-" +
             std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directory(folder);
        struct Cleanup {
            std::filesystem::path path;
            ~Cleanup() {
                std::error_code error;
                std::filesystem::remove_all(path, error);
            }
        } cleanup{folder};
        if (argc == 3 && std::string_view(argv[1]) == "--real-han") {
            realHan(argv[2], folder);
            return 0;
        }
        if (argc == 3 && std::string_view(argv[1]) == "--real-4405-planned-relief") {
            real4405PlannedRelief(argv[2], folder);
            return 0;
        }
        regular(folder);
        newlyCrossedOpening(folder);
        slottedFlange(folder);
        mixedAxes(folder);
        preserveFlangePastBendEnd(folder);
        coaxialOpenings(folder);
        unsupportedTrimmedEnd(folder);
        unsupportedDoubleTrim(folder);
        return 0;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
