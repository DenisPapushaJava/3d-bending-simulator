#include "BendFixtures.h"
#include "BendRailFixture.h"
#include "BendRecognizer.h"
#include "bending/cad/StepImporter.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Builder.hxx>
#include <Geom_Plane.hxx>
#include <Interface_Static.hxx>
#include <STEPControl_Controller.hxx>
#include <STEPControl_Writer.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace {
using namespace bending;
void require(bool value, const char *message) {
    if (!value) {
        throw std::runtime_error(message);
    }
}
void requireNear(double a, double b, double tolerance, const char *message) {
    require(std::isfinite(a) && std::abs(a - b) <= tolerance, message);
}
struct Temporary {
    std::filesystem::path path =
        std::filesystem::temp_directory_path() /
        ("bending-zones-" +
         std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    Temporary() {
        std::filesystem::create_directory(path);
    }
    ~Temporary() {
        std::error_code ignored;
        std::filesystem::remove_all(path, ignored);
    }
};
std::unique_ptr<const cad::CadDocument> read(const std::filesystem::path &path) {
    auto result = cad::StepImporter{}.read(path);
    require(std::holds_alternative<std::unique_ptr<const cad::CadDocument>>(result),
            "STEP import failed");
    return std::move(std::get<std::unique_ptr<const cad::CadDocument>>(result));
}
void write(const std::filesystem::path &path, const TopoDS_Shape &shape, const char *unit) {
    require(BRepCheck_Analyzer(shape).IsValid(), "Invalid recognition fixture");
    Interface_Static::SetCVal("write.step.unit", unit);
    STEPControl_Writer writer;
    require(writer.Transfer(shape, STEPControl_AsIs) == IFSelect_RetDone,
            "Fixture transfer failed");
    require(writer.Write(path.string().c_str()) == IFSelect_RetDone, "Fixture write failed");
}
void test(const std::filesystem::path &directory) {
    const auto check = [&](const TopoDS_Shape &shape, const char *name, std::size_t expected,
                           double angle = std::numbers::pi / 2.0, const char *unit = "MM",
                           bool trimmed = false) {
        const auto path = directory / name;
        write(path, shape, unit);
        const auto document = read(path);
        const auto &result = document->metadata().bendAnalysis;
        require(result.status == application::BendRecognitionStatus::Completed,
                "Recognition incomplete");
        std::cout << name << ": " << result.bends.size() << " bends, "
                  << result.unrecognizedCylindricalFaces << " unmatched cylinders\n";
        require(result.bends.size() == expected, "Unexpected bend count");
        require(result.interiorContourDiagnostics.empty(),
                "Plain geometry produced a false opening diagnostic");
        for (const auto &bend : result.bends) {
            requireNear(bend.angleRadians, angle, 1.0e-6, "Wrong bend angle");
            requireNear(bend.innerRadiusMm, 4.0, 1.0e-5, "Wrong inner radius");
            requireNear(bend.thicknessMm, 2.0, 1.0e-5, "Wrong bend thickness");
            requireNear(bend.lengthMm, 80.0, 1.0e-5, "Wrong bend length");
            require(bend.trimmedEnds == trimmed, "Wrong trimmed-end classification");
            requireNear(bend.minimumStraightLengthMm, trimmed ? 74.0 : 80.0, 1.0e-4,
                        "Wrong common straight span");
            require(bend.straightIntervalMm.has_value(), "Missing measured straight interval");
            const auto [from, to] = *bend.straightIntervalMm;
            requireNear(to - from, bend.minimumStraightLengthMm, 1.e-4,
                        "The measured interval disagrees with the straight length");
            requireNear(trimmed ? std::max(from, 80 - to) : from, trimmed ? 6.0 : 0.0, 1.e-4,
                        "The asymmetric relief lost its axial position");
            requireNear(std::hypot(bend.axisEnd.x - bend.axisStart.x,
                                   bend.axisEnd.y - bend.axisStart.y,
                                   bend.axisEnd.z - bend.axisStart.z),
                        80.0, 1.0e-5, "Wrong axis endpoints");
            for (const auto i : bend.flangeFaces) {
                require(i > 0 && i <= document->faces().size(), "Bad flange reference");
                require(document->faces()[i - 1].surface == application::SurfaceKind::Plane,
                        "Flange is not planar");
            }
            for (const auto i : {bend.innerFace, bend.outerFace}) {
                require(i > 0 && i <= document->faces().size(), "Bad cylinder reference");
                require(document->faces()[i - 1].surface == application::SurfaceKind::Cylinder,
                        "Bend is not cylindrical");
            }
        }
    };
    check(fixtures::bentStrip(), "right.step", 1);
    check(fixtures::bentStrip(), "inches.step", 1, std::numbers::pi / 2, "INCH");
    for (double degrees : {30.0, 60.0, 120.0, 150.0}) {
        const auto angle = degrees * std::numbers::pi / 180.0;
        check(fixtures::bentStrip(4, 2, angle), "angle.step", 1, angle);
    }
    gp_Trsf transform;
    transform.SetRotation(gp_Ax1(gp_Pnt(3, -8, 11), gp_Dir(1, 2, 3)), 1.1);
    check(BRepBuilderAPI_Transform(fixtures::bentStrip(), transform, true), "rotated.step", 1);
    gp_Trsf mirror;
    mirror.SetMirror(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)));
    check(BRepBuilderAPI_Transform(fixtures::bentStrip(), mirror, true), "mirrored.step", 1);
    check(fixtures::channel(), "channel.step", 2);
    check(fixtures::trimmedBend(), "trimmed.step", 1, std::numbers::pi / 2, "MM", true);
    check(fixtures::trimmedBend(), "trimmed-inch.step", 1, std::numbers::pi / 2, "INCH", true);
    check(BRepBuilderAPI_Transform(fixtures::trimmedBend(), transform, true),
          "trimmed-rotated.step", 1, std::numbers::pi / 2, "MM", true);
    const auto flangeHole =
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(2, -15, 40), gp_Dir(1, 0, 0)), 3, 6).Shape();
    check(BRepAlgoAPI_Cut(fixtures::bentStrip(), flangeHole), "flange-hole.step", 1);
    const auto notch = BRepPrimAPI_MakeBox(gp_Pnt(3.5, 3.5, 70), 2, 2, 15).Shape();
    check(BRepAlgoAPI_Cut(fixtures::bentStrip(), notch), "notched-bend.step", 0);
    check(BRepPrimAPI_MakeBox(100, 60, 2), "plate.step", 0);
    check(BRepPrimAPI_MakeCylinder(8, 80), "cylinder.step", 0);
    check(fixtures::bentStrip(4, 2, std::numbers::pi / 2, 80, false), "sector.step", 0);
    const auto hole =
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(30, 30, -1), gp_Dir(0, 0, 1)), 5, 4).Shape();
    check(BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(100, 60, 2), hole), "hole.step", 0);
    check(fixtures::bentStrip(4, 2, 0.5 * std::numbers::pi / 180), "near-flat.step", 0);
    check(fixtures::bentStrip(4, 2, std::numbers::pi), "hem.step", 0);
    BRepBuilderAPI_MakePolygon polygon;
    for (int i = 0; i < 520; ++i) {
        polygon.Add(fixtures::polar(1000.0, i * 2.0 * std::numbers::pi / 520.0));
    }
    polygon.Close();
    const auto manyFaces =
        BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(polygon.Wire()), gp_Vec(0, 0, 2)).Shape();
    const auto limitedPath = directory / "limited.step";
    write(limitedPath, manyFaces, "MM");
    const auto limited = read(limitedPath);
    require(limited->metadata().bendAnalysis.status ==
                    application::BendRecognitionStatus::LimitReached &&
                limited->metadata().bendAnalysis.bends.empty(),
            "Complexity limit reported a complete analysis");
    std::stop_source stop;
    auto cancelled = cad::StepImporter{}.read(
        limitedPath, stop.get_token(), [&](application::ImportPhase phase) {
            if (phase == application::ImportPhase::Analyzing) {
                stop.request_stop();
            }
        });
    require(std::get<cad::StepImportError>(cancelled).code == cad::StepImportErrorCode::Cancelled,
            "Cancelled analysis published a document");
}
void testInteriorContours(const std::filesystem::path &directory) {
    const auto check = [&](const TopoDS_Shape &shape, const char *unit = "MM") {
        const auto path = directory / "zone-opening.step";
        write(path, shape, unit);
        const auto document = read(path);
        const auto &analysis = document->metadata().bendAnalysis;
        require(analysis.status == application::BendRecognitionStatus::Completed &&
                    analysis.bends.size() == 1 && analysis.interiorContourDiagnostics.size() == 1 &&
                    document->metadata().closedCutouts.status ==
                        application::ClosedCutoutStatus::Filled,
                "Closed cutout approximation or source evidence was lost");
        const auto &diagnostic = analysis.interiorContourDiagnostics.front();
        const auto &candidate = diagnostic.candidate;
        requireNear(candidate.innerRadiusMm, 8, 1e-5, "Wrong diagnostic radius");
        requireNear(candidate.thicknessMm, 6, 1e-5, "Wrong diagnostic cylinder separation");
        requireNear(candidate.angleRadians, std::numbers::pi / 2, 1e-6, "Wrong diagnostic angle");
        requireNear(candidate.lengthMm, 80, 1e-5, "Wrong diagnostic extent");
        require(!diagnostic.boundaryFaces.empty(), "Opening boundary evidence is missing");
        for (const auto face : diagnostic.boundaryFaces) {
            require(face > 0 && face <= document->faces().size() && face != candidate.innerFace &&
                        face != candidate.outerFace,
                    "Invalid opening evidence face");
        }
    };
    check(fixtures::bendWithZoneOpening());
    check(fixtures::bendWithZoneOpening(false));
    constexpr double angle = std::numbers::pi / 6.0;
    const auto secondHole =
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(4 * std::cos(angle), 4 * std::sin(angle), 60),
                                        gp_Dir(std::cos(angle), std::sin(angle), 0)),
                                 2, 14)
            .Shape();
    check(BRepAlgoAPI_Cut(fixtures::bendWithZoneOpening(), secondHole).Shape());
    check(fixtures::bendWithZoneOpening(), "INCH");
    gp_Trsf transform;
    transform.SetRotation(gp_Ax1(gp_Pnt(3, -8, 11), gp_Dir(1, 2, 3)), 1.1);
    check(BRepBuilderAPI_Transform(fixtures::bendWithZoneOpening(), transform, true));
    gp_Trsf mirror;
    mirror.SetMirror(gp_Ax2(gp_Pnt(), gp_Dir(1, 0, 0)));
    check(BRepBuilderAPI_Transform(fixtures::bendWithZoneOpening(), mirror, true));
    const auto sector =
        BRepAlgoAPI_Cut(fixtures::bentStrip(8, 6, std::numbers::pi / 2, 80, false),
                        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(3, 3, 40), gp_Dir(1, 1, 0)), 2, 20))
            .Shape();
    const auto path = directory / "sector-opening.step";
    write(path, sector, "MM");
    require(read(path)->metadata().bendAnalysis.interiorContourDiagnostics.empty(),
            "An isolated round sector was called an interrupted bend");
    write(path, fixtures::channelWithZoneOpening(), "MM");
    const auto mixed = read(path);
    require(mixed->metadata().bendAnalysis.bends.size() == 2 &&
                mixed->metadata().bendAnalysis.interiorContourDiagnostics.size() == 1,
            "An interrupted zone hid the separate complete bend");
}
void testSplineRails() {
    const auto source = fixtures::bentStrip();
    const auto straight = fixtures::splineRails(source);
    require(BRepCheck_Analyzer(straight).IsValid(), "Straight spline-rail fixture is invalid");
    const auto result = cad::recognizeBends(straight, 1.e-7, {});
    require(result.status == application::BendRecognitionStatus::Completed &&
                result.bends.size() == 1,
            "Straight spline rails hid the analytic bend");
    requireNear(result.bends.front().lengthMm, 80., 1.e-5, "Wrong spline-rail bend length");
    // Keep the original pcurves and endpoints, but deliberately bow the 3D edges
    // on a separate copy. A matching pair of endpoints does not prove
    // straightness.
    const auto bowed = fixtures::splineRails(source, .05);
    require(cad::recognizeBends(bowed, 1.e-7, {}).bends.empty(),
            "Bowed spline rails were accepted from their aligned endpoints");
    // The displaced cubic pole gives a peak of 4/9 of its offset, below the local
    // tolerance.
    const auto marginal = fixtures::splineRails(source, .0015, .001);
    require(BRepCheck_Analyzer(marginal).IsValid(), "Marginal spline-rail fixture is invalid");
    const auto refined = cad::recognizeBends(marginal, .0001, {});
    require(refined.status == application::BendRecognitionStatus::Completed &&
                refined.bends.size() == 1,
            "The original control hull hid a straight rail within its local "
            "tolerance");
    requireNear(refined.bends.front().lengthMm, 80., 1.e-5, "Refinement changed the bend length");
    require(cad::recognizeBends(marginal, 1.e-7, {}).bends.empty(),
            "Spline refinement ignored the comparison tolerance");
    const auto tooFar = fixtures::splineRails(source, .0025, .001);
    require(cad::recognizeBends(tooFar, .001, {}).bends.empty(),
            "Spline refinement accepted a real deviation beyond its local tolerance");
}

void testSteppedEnd() {
    // Trim half of the cylindrical sector to leave an axial edge between
    // the two transverse caps. The radial cut face crosses the bend axis.
    const gp_Ax2 cutterAxes(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1), gp_Dir(1, 1, 0));
    const auto cutter = BRepPrimAPI_MakeBox(cutterAxes, 45, 45, 7).Shape();
    const auto shape = BRepAlgoAPI_Cut(fixtures::bentStrip(), cutter).Shape();
    require(BRepCheck_Analyzer(shape).IsValid(), "Stepped-end fixture is invalid");
    const auto analysis = cad::recognizeBends(shape, 1.e-7, {});
    require(analysis.bends.size() == 1, "The axial step hid the complete bend");
    const auto &bend = analysis.bends.front();
    require(bend.trimmedEnds, "The stepped end was categorized as a normal end");
    requireNear(bend.angleRadians, std::numbers::pi / 2, 1.e-5, "Wrong stepped bend angle");
    requireNear(bend.lengthMm, 80., 1.e-5, "Wrong stepped bend length");
    requireNear(bend.minimumStraightLengthMm, 74., 1.e-5, "Wrong stepped bend core length");
}

void testToleranceBounds() {
    // A tolerant BRep must not widen the analytic matching or the downstream
    // collision budget beyond the already supported 0.01 mm comparisons.
    const auto shape = fixtures::bentStrip();
    for (double raw : {.002, .006, .01}) {
        const auto analysis = cad::recognizeBends(shape, raw, {});
        require(analysis.status == application::BendRecognitionStatus::Completed &&
                    analysis.bends.size() == 1,
                "Bounded BRep tolerance blocked precise analytic geometry");
        requireNear(analysis.lengthToleranceMm, .01, 1e-12,
                    "Raw BRep tolerance inflated simulation comparisons");
    }
    for (double raw : {-.001, .010001, std::numeric_limits<double>::infinity(),
                       std::numeric_limits<double>::quiet_NaN()}) {
        const auto analysis = cad::recognizeBends(shape, raw, {});
        require(analysis.status == application::BendRecognitionStatus::Unsupported &&
                    analysis.bends.empty(),
                "Invalid or excessive BRep tolerance was accepted");
    }
    const auto drawing =
        cad::recognizeBends(shape, .006, {}, cad::BendRecognitionPurpose::DrawingMeasurements);
    requireNear(drawing.lengthToleranceMm, .012, 1e-12,
                "Simulation policy changed drawing measurements");
    // Deliberately inconsistent analytic wall on an owned copy. 0.03 mm would
    // pass an unbounded 10 * 0.006 comparison, but is outside the preserved cap.
    auto mismatch = BRepBuilderAPI_Copy(shape, true, false).Shape();
    bool changed = false;
    for (TopExp_Explorer ex(mismatch, TopAbs_FACE); ex.More(); ex.Next()) {
        const auto face = TopoDS::Face(ex.Current());
        BRepAdaptor_Surface surface(face);
        if (surface.GetType() != GeomAbs_Plane ||
            !surface.Plane().Axis().Direction().IsParallel(gp_Dir(1, 0, 0), 1e-8) ||
            std::abs(surface.Plane().Location().X() - 4) > 1e-8)
            continue;
        auto plane = surface.Plane();
        plane.Translate(gp_Vec(.03, 0, 0));
        BRep_Builder{}.UpdateFace(face, new Geom_Plane(plane), TopLoc_Location{}, .006);
        changed = true;
        break;
    }
    require(changed, "Missing analytic mismatch fixture");
    require(cad::recognizeBends(mismatch, .006, {}).bends.empty(),
            "High BRep tolerance hid a non-tangent wall");
    std::stop_source stop;
    stop.request_stop();
    require(cad::recognizeBends(shape, .006, stop.get_token()).bends.empty(),
            "Cancelled tolerant analysis published bends");
}
} // namespace
int main() {
    try {
        STEPControl_Controller::Init();
        Temporary temporary;
        test(temporary.path);
        testInteriorContours(temporary.path);
        testSplineRails();
        testSteppedEnd();
        testToleranceBounds();
        if (const auto *path = std::getenv("BENDING_RECOGNITION_STEP")) {
            const auto document = read(path);
            const auto &analysis = document->metadata().bendAnalysis;
            std::cout << "Local model: " << analysis.bends.size() << " bend zones, "
                      << analysis.unrecognizedCylindricalFaces << " unmatched cylindrical faces\n";
            if (const auto *expected = std::getenv("BENDING_RECOGNITION_COUNT")) {
                require(analysis.bends.size() == std::stoul(expected),
                        "Unexpected local-model bend count");
            }
            for (const auto &bend : analysis.bends) {
                std::cout << "  R=" << bend.innerRadiusMm << " t=" << bend.thicknessMm
                          << " angle=" << bend.angleRadians * 180 / std::numbers::pi
                          << " L=" << bend.lengthMm << " trimmed=" << bend.trimmedEnds
                          << " core=" << bend.minimumStraightLengthMm << '\n';
            }
        }
        return 0;
    } catch (const Standard_Failure &error) {
        std::cerr << error.GetMessageString() << '\n';
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
    }
    return 1;
}
