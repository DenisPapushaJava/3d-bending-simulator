#include "BendFixtures.h"
#include "BendRecognizer.h"
#include "ObliqueBendEnd.h"
#include "SheetGeometry.h"
#include "TrimmedBend.h"
#include "bending/cad/FlatPatternBuilder.h"
#include "bending/cad/SingleBendPreviewBuilder.h"
#include "bending/cad/StepImporter.h"
#include "bending/cad/occt/DocumentAccess.h"
#include "bending/cad/occt/FlatPatternAccess.h"
#include "bending/cad/occt/PreviewAccess.h"
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepFill.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GCE2d_MakeSegment.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <STEPControl_Writer.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColgp_Array1OfPnt2d.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Solid.hxx>
#include <chrono>
#include <iostream>
#include <sstream>
#include <stop_token>
#include <string_view>
using namespace bending;
namespace {
void require(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}
double volume(const TopoDS_Shape &shape) {
    GProp_GProps properties;
    BRepGProp::VolumeProperties(shape, properties);
    return std::abs(properties.Mass());
}
TopoDS_Shape trim(TopoDS_Shape source, bool compound) {
    const auto plane = BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0, 0, 3), gp_Dir(-.4, .2, 1))).Face();
    source = BRepAlgoAPI_Cut(source, BRepPrimAPI_MakeHalfSpace(plane, gp_Pnt(0, 0, -100)).Solid())
                 .Shape();
    if (compound) {
        const auto flat = BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0, 0, 4), gp_Dir(0, 0, 1))).Face();
        source =
            BRepAlgoAPI_Cut(source, BRepPrimAPI_MakeHalfSpace(flat, gp_Pnt(0, 0, -100)).Solid())
                .Shape();
    }
    require(BRepCheck_Analyzer(source).IsValid(), "Invalid independent oblique fixture");
    return source;
}
gp_Pnt deform(gp_Pnt point, double progress) {
    const double angle = std::atan2(point.Y(), point.X());
    const double radius = std::hypot(point.X(), point.Y());
    if (progress == 0)
        return {5 * angle, point.Z(), radius - 4};
    const double currentRadius = 5 / progress - 1 + radius - 4;
    return {currentRadius * std::cos(angle * progress), currentRadius * std::sin(angle * progress),
            point.Z()};
}
constexpr double endAngle = std::numbers::pi / 2;
constexpr double startAngularSlope = .08;

TopoDS_Solid sectorWithRuledEnd(const Handle(Geom2d_Curve) & endCurve) {
    const std::array<gp_Pnt2d, 4> corners{{endCurve->Value(endCurve->FirstParameter()),
                                           endCurve->Value(endCurve->LastParameter()),
                                           {endAngle, 80},
                                           {0, 80}}};
    BRepBuilderAPI_Sewing sew(1.e-5);
    std::array<std::array<TopoDS_Edge, 4>, 2> boundaries;
    for (std::size_t skin = 0; skin < boundaries.size(); ++skin) {
        const Handle(Geom_CylindricalSurface) surface = new Geom_CylindricalSurface(
            gp_Ax3(gp_Pnt(), gp_Dir(0, 0, 1)), 4. + 2. * static_cast<double>(skin));
        BRepBuilderAPI_MakeWire wire;
        for (std::size_t edge = 0; edge < corners.size(); ++edge) {
            Handle(Geom2d_Curve) curve;
            if (edge == 0)
                curve = endCurve;
            else
                curve =
                    GCE2d_MakeSegment(corners[edge], corners[(edge + 1) % corners.size()]).Value();
            auto &boundary = boundaries[skin][edge];
            boundary = BRepBuilderAPI_MakeEdge(curve, surface).Edge();
            require(BRepLib::BuildCurves3d(boundary, 1.e-8), "Cannot build fixture end boundary");
            wire.Add(boundary);
        }
        sew.Add(BRepBuilderAPI_MakeFace(surface, wire.Wire(), true).Face());
    }
    for (std::size_t edge = 0; edge < corners.size(); ++edge)
        sew.Add(BRepFill::Face(boundaries[0][edge], boundaries[1][edge]));
    sew.Perform();
    const auto shell = sew.SewedShape();
    require(shell.ShapeType() == TopAbs_SHELL && shell.Closed(), "Fixture shell is not closed");
    auto solid = BRepBuilderAPI_MakeSolid(TopoDS::Shell(shell)).Solid();
    require(BRepLib::OrientClosedSolid(solid) && BRepCheck_Analyzer(solid).IsValid(),
            "Invalid nonuniform end fixture");
    return solid;
}

TopoDS_Solid sectorWithNonuniformEnd() {
    // Its steep axial change near the first angle defeats a uniform angular
    // fit with the allowed sample count.
    TColgp_Array1OfPnt2d poles(1, 3);
    poles.SetValue(1, {0, 2});
    poles.SetValue(2, {startAngularSlope / 2, 2.5});
    poles.SetValue(3, {endAngle, 3});
    return sectorWithRuledEnd(new Geom2d_BezierCurve(poles));
}

TopoDS_Shape addTangentFlanges(TopoDS_Shape shape) {
    for (const auto &flange : {BRepPrimAPI_MakeBox(gp_Pnt(4, -30, 2), 2, 30, 78).Shape(),
                               BRepPrimAPI_MakeBox(gp_Pnt(-30, 4, 3), 30, 2, 77).Shape()})
        shape = BRepAlgoAPI_Fuse(shape, flange).Shape();
    require(BRepCheck_Analyzer(shape).IsValid(), "Invalid sheet with ruled end");
    return shape;
}

void splineEndRecognitionCheck() {
    TColStd_Array1OfReal knots(1, 2);
    knots.SetValue(1, 0.);
    knots.SetValue(2, 1.);
    TColStd_Array1OfInteger multiplicities(1, 2);
    multiplicities.Init(4);
    for (const bool reversing : {false, true}) {
        // Both pole polygons double back in U. Only the second cubic actually
        // reverses direction. V increases in both, keeping the boundary simple.
        TColgp_Array1OfPnt2d poles(1, 4);
        poles.SetValue(1, {0, 2});
        poles.SetValue(2, {(reversing ? 1.1 : .6) * endAngle, 2 + 1. / 3});
        poles.SetValue(3, {(reversing ? -.1 : .4) * endAngle, 2 + 2. / 3});
        poles.SetValue(4, {endAngle, 3});
        const auto shape = addTangentFlanges(
            sectorWithRuledEnd(new Geom2d_BSplineCurve(poles, knots, multiplicities, 3)));
        // A STEP round trip may reparameterize the pcurve being tested.
        for (const auto purpose :
             {cad::BendRecognitionPurpose::Simulation, cad::BendRecognitionPurpose::RouteState}) {
            const auto analysis = cad::recognizeBends(shape, 1.e-6, {}, purpose);
            if (reversing) {
                require(analysis.bends.empty() && analysis.unrecognizedCylindricalFaces == 2,
                        "Spline end with a genuine angular reversal was accepted");
                continue;
            }
            require(analysis.bends.size() == 1, "Monotone spline end lost its trimmed bend");
            const auto &bend = analysis.bends.front();
            require(bend.trimmedEnds && std::abs(bend.innerRadiusMm - 4.) < 1.e-7 &&
                        std::abs(bend.thicknessMm - 2.) < 1.e-7 &&
                        std::abs(bend.angleRadians - endAngle) < 1.e-7 &&
                        std::abs(bend.lengthMm - 78.) < 1.e-7,
                    "Monotone spline end changed the recovered bend");
        }
    }
}

void preservesMaterial(const TopoDS_Shape &source, const TopoDS_Shape &mapped) {
    for (bool reverse : {false, true}) {
        BRepAlgoAPI_Cut difference(
            BRepBuilderAPI_Copy(reverse ? mapped : source, true, false).Shape(),
            BRepBuilderAPI_Copy(reverse ? source : mapped, true, false).Shape());
        require(difference.IsDone() && !difference.HasErrors() &&
                    volume(difference.Shape()) < 1.e-4,
                "Oblique identity mapping lost or filled material");
    }
}

void axialCapClosureCheck() {
    constexpr double vertexTolerance = .0007;
    constexpr double comparisonTolerance = .001;
    const auto cap = BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(), gp_Dir(1, 0, 0)), 1, 2, 0, 1).Face();
    const auto skin = [](double radius) {
        const Handle(Geom_CylindricalSurface) surface =
            new Geom_CylindricalSurface(gp_Ax3(), radius);
        return BRepBuilderAPI_MakeFace(surface, 0, 1, 0, 1, 1.e-7).Face();
    };
    const std::array skins{skin(1), skin(2)};
    TopTools_IndexedMapOfShape edges, vertices;
    TopExp::MapShapes(cap, TopAbs_EDGE, edges);
    TopExp::MapShapes(cap, TopAbs_VERTEX, vertices);
    for (int i = 1; i <= vertices.Extent(); ++i)
        BRep_Builder{}.UpdateVertex(TopoDS::Vertex(vertices(i)), vertexTolerance);
    require(BRepCheck_Analyzer(cap).IsValid(), "Axial cap source is invalid");

    const std::function<gp_Pnt(gp_Pnt)> identity = [](gp_Pnt point) { return point; };
    for (double gap : {.0003, .0008}) {
        std::vector<TopoDS_Edge> mapped(edges.Extent() + 1);
        int edgeNumber = 0;
        // Both vertices of the last independent edge miss the first MakeWire
        // attempt.
        for (BRepTools_WireExplorer ex(BRepTools::OuterWire(cap), cap); ex.More(); ex.Next()) {
            const auto &edge = ex.Current();
            auto first = BRep_Tool::Pnt(TopExp::FirstVertex(edge));
            auto last = BRep_Tool::Pnt(TopExp::LastVertex(edge));
            if (++edgeNumber == edges.Extent()) {
                first.Translate(gp_Vec(0, 0, gap));
                last.Translate(gp_Vec(0, 0, gap));
            }
            mapped[edges.FindIndex(edge)] = BRepBuilderAPI_MakeEdge(first, last).Edge();
        }
        bool rejected = false;
        try {
            const auto result = cad::mapObliqueBendEnd(cap, edges, mapped, skins, identity,
                                                       comparisonTolerance, {}, &identity, false);
            require(BRepCheck_Analyzer(result).IsValid(),
                    "Axial cap retry produced an invalid face");
        } catch (const cad::TrimmedBendError &error) {
            require(std::string_view(error.what()) ==
                        "Spline bend end vertex exceeds source tolerance",
                    "Axial cap retry did not check the original vertex tolerance");
            rejected = true;
        }
        require(rejected == (gap > vertexTolerance), "Axial cap retry ignored the vertex gap");
    }
}

void oversizedSplineCapCheck() {
    TColgp_Array2OfPnt poles(1, 2, 1, 2);
    for (int i = 1; i <= 2; ++i)
        for (int j = 1; j <= 2; ++j)
            poles.SetValue(i, j, gp_Pnt(i - 1, j - 1, 0));
    TColStd_Array1OfReal knots(1, 2);
    knots.SetValue(1, 0);
    knots.SetValue(2, 1);
    TColStd_Array1OfInteger multiplicities(1, 2);
    multiplicities.Init(2);
    const Handle(Geom_BSplineSurface) surface =
        new Geom_BSplineSurface(poles, knots, knots, multiplicities, multiplicities, 1, 1);
    const std::array corners{gp_Pnt2d(0, 0), gp_Pnt2d(1, 0), gp_Pnt2d(1, 1), gp_Pnt2d(0, 1)};
    BRepBuilderAPI_MakeWire wire;
    for (std::size_t side = 0; side < corners.size(); ++side) {
        constexpr int edgesPerSide = 17;
        const gp_Vec2d direction(corners[side], corners[(side + 1) % corners.size()]);
        for (int i = 0; i < edgesPerSide; ++i) {
            const auto first = corners[side].Translated(direction * (double(i) / edgesPerSide));
            const auto last = corners[side].Translated(direction * (double(i + 1) / edgesPerSide));
            auto edge =
                BRepBuilderAPI_MakeEdge(GCE2d_MakeSegment(first, last).Value(), surface).Edge();
            require(BRepLib::BuildCurve3d(edge), "Cannot construct spline cap boundary edge");
            wire.Add(edge);
            require(wire.IsDone(), "Cannot join spline cap fixture edges");
        }
    }
    const auto face = BRepBuilderAPI_MakeFace(surface, wire.Wire(), true).Face();
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(face, TopAbs_EDGE, edges);
    require(edges.Extent() == 68 && BRepCheck_Analyzer(face).IsValid(),
            "Expected a valid spline cap with too many boundary edges");

    std::vector<TopoDS_Edge> mapped(edges.Extent() + 1);
    unsigned samples = 0;
    const std::function<gp_Pnt(gp_Pnt)> map = [&](gp_Pnt point) {
        ++samples;
        return point;
    };
    bool rejected = false;
    try {
        static_cast<void>(
            cad::mapObliqueBendEnd(face, edges, mapped, {}, map, 1.e-5, {}, &map, false));
    } catch (const cad::TrimmedBendError &error) {
        rejected = std::string_view(error.what()) == "Oblique bend end boundary limit reached";
    }
    require(rejected && samples == 0, "Excessive spline cap boundary reached the surface fit");
}

TopoDS_Shape sectorWithNonplanarEnd(bool piecewise) {
    Handle(Geom_Curve) end;
    if (piecewise) {
        // Two cubic spans meet with continuous tangent and different curvature.
        TColgp_Array1OfPnt poles(1, 7);
        const std::array<double, 7> z{2.1, 2. + .1 / 3, 2., 2., 2., 2.2, 2.6};
        for (int i = 1; i <= 7; ++i)
            poles.SetValue(i, {4. + (i - 1) / 3., 0, z[static_cast<std::size_t>(i - 1)]});
        TColStd_Array1OfReal knots(1, 3);
        knots.SetValue(1, 0.);
        knots.SetValue(2, .5);
        knots.SetValue(3, 1.);
        TColStd_Array1OfInteger mult(1, 3);
        mult.SetValue(1, 4);
        mult.SetValue(2, 3);
        mult.SetValue(3, 4);
        Handle(Geom_BSplineCurve) pieces = new Geom_BSplineCurve(poles, knots, mult, 3);
        require(pieces->RemoveKnot(2, 2, 1.e-10), "Could not make a C1 cap profile");
        end = pieces;
    } else {
        TColgp_Array1OfPnt poles(1, 3);
        poles.SetValue(1, {4, 0, 2});
        poles.SetValue(2, {5, 0, 2.2});
        poles.SetValue(3, {6, 0, 2});
        end = new Geom_BezierCurve(poles);
    }
    const double outerZ = piecewise ? 2.6 : 2.;
    const double innerZ = piecewise ? 2.1 : 2.;
    BRepBuilderAPI_MakeWire profile;
    profile.Add(BRepBuilderAPI_MakeEdge(end).Edge());
    profile.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(6, 0, outerZ), gp_Pnt(6, 0, 80)).Edge());
    profile.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(6, 0, 80), gp_Pnt(4, 0, 80)).Edge());
    profile.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(4, 0, 80), gp_Pnt(4, 0, innerZ)).Edge());
    const auto revolved = BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(profile.Wire()),
                                                gp_Ax1(gp_Pnt(), gp_Dir(0, 0, 1)), endAngle)
                              .Shape();
    BRepBuilderAPI_Sewing sewing(1.e-6);
    int converted = 0;
    for (TopExp_Explorer explorer(revolved, TopAbs_FACE); explorer.More(); explorer.Next()) {
        const auto cap = TopoDS::Face(explorer.Current());
        if (BRepAdaptor_Surface(cap).GetType() == GeomAbs_SurfaceOfRevolution) {
            sewing.Add(BRepBuilderAPI_NurbsConvert(cap, true).Shape());
            ++converted;
        } else {
            sewing.Add(cap);
        }
    }
    require(converted == 1, "Expected one genuinely curved spline fixture cap");
    sewing.Perform();
    const auto shell = sewing.SewedShape();
    require(shell.ShapeType() == TopAbs_SHELL && shell.Closed(), "Invalid nonplanar fixture shell");
    auto solid = BRepBuilderAPI_MakeSolid(TopoDS::Shell(shell)).Solid();
    require(BRepLib::OrientClosedSolid(solid) && BRepCheck_Analyzer(solid).IsValid(),
            "Invalid nonplanar fixture solid");
    // The plane cuts the outer skin over a shorter angle than the curved cap.
    const gp_Pln clip(gp_Pnt(0, 0, piecewise ? .95 : 1.7), gp_Dir(piecewise ? -.28 : -.06, 0, 1));
    const auto half = BRepPrimAPI_MakeHalfSpace(BRepBuilderAPI_MakeFace(clip), gp_Pnt(0, 0, -100));
    const auto source = BRepAlgoAPI_Cut(solid, half.Solid()).Shape();
    require(BRepCheck_Analyzer(source).IsValid(), "Invalid compound nonplanar fixture");
    return source;
}

void nonplanarEndCheck(bool piecewise = false) {
    constexpr double tolerance = 1.e-4;
    const auto source = sectorWithNonplanarEnd(piecewise);
    const cad::TrimmedBendMotion motion(source, tolerance, {});
    bool nonRadialEnd = false;
    preservesMaterial(source, motion.rebuildForUnfoldCheck({}, nonRadialEnd));
    require(nonRadialEnd, "Curved cap was not marked as nonradial");
    for (double progress : {0., .5, 1.}) {
        const auto mapped =
            motion.map([progress](gp_Pnt point) { return deform(point, progress); }, progress);
        require(mapped.ShapeType() == TopAbs_SOLID && BRepCheck_Analyzer(mapped).IsValid(),
                "Motion produced an invalid solid for the nonplanar end");
        for (double angle : {.12, .5, 1.2}) {
            for (double radius : {4.2, 4.8, 5.2, 5.8}) {
                const double x = radius * std::cos(angle), y = radius * std::sin(angle);
                const double z =
                    piecewise
                        ? std::max(2. + (radius <= 5. ? .1 : .6) * (radius - 5.) * (radius - 5.),
                                   .95 + .28 * x)
                        : std::max(2. + .1 * (radius - 4.) * (6. - radius), 1.7 + .06 * x);
                const auto p = deform({x, y, z}, progress);
                const auto vertex = BRepBuilderAPI_MakeVertex(p).Vertex();
                double nearest = tolerance;
                for (TopExp_Explorer face(mapped, TopAbs_FACE); face.More(); face.Next()) {
                    BRepExtrema_DistShapeShape distance(vertex, face.Current());
                    if (distance.IsDone())
                        nearest = std::min(nearest, distance.Value());
                }
                require(nearest < tolerance,
                        "Motion lost the actual interior of the nonplanar cap");
            }
        }
    }
}

void nonuniformEndCheck() {
    constexpr double tolerance = 1.e-4;
    const auto source = sectorWithNonuniformEnd();
    std::ostringstream before;
    BRepTools::Write(source, before);
    const cad::TrimmedBendMotion motion(source, tolerance, {});
    bool nonRadialEnd = false;
    preservesMaterial(source, motion.rebuildForUnfoldCheck({}, nonRadialEnd));
    std::stop_source cancellation;
    cancellation.request_stop();
    bool cancelled = false;
    try {
        static_cast<void>(motion.map([](gp_Pnt point) { return deform(point, .5); }, .5, nullptr,
                                     cancellation.get_token()));
    } catch (const cad::TrimmedBendError &) {
        cancelled = true;
    }
    require(cancelled, "Prepared motion ignored cancellation");
    // Integrate the axial extent 78 - s against u'(s) and the radial thickness.
    const double expected =
        10 * (78 * endAngle - startAngularSlope / 2 - 2 * (endAngle - startAngularSlope) / 3);
    for (const double progress : {0., .5, 1., .5}) {
        const auto mapped =
            motion.map([progress](gp_Pnt point) { return deform(point, progress); }, progress);
        require(mapped.ShapeType() == TopAbs_SOLID && BRepCheck_Analyzer(mapped).IsValid(),
                "Invalid motion solid for the nonuniform end");
        GProp_GProps properties;
        BRepGProp::VolumeProperties(mapped, properties, 1.e-8);
        require(std::abs(properties.Mass() - expected) < tolerance,
                "Motion changed the nonuniform end's volume");
        for (const double s : {.01, .1, .33, .79}) {
            const double angle = startAngularSlope * s + (endAngle - startAngularSlope) * s * s;
            const auto point = deform({5 * std::cos(angle), 5 * std::sin(angle), 2 + s}, progress);
            const auto vertex = BRepBuilderAPI_MakeVertex(point).Vertex();
            double nearest = tolerance;
            for (TopExp_Explorer face(mapped, TopAbs_FACE); face.More(); face.Next()) {
                BRepExtrema_DistShapeShape distance(vertex, face.Current());
                if (distance.IsDone())
                    nearest = std::min(nearest, distance.Value());
            }
            require(nearest < tolerance, "Motion lost the actual boundary of the nonuniform end");
        }
    }
    std::ostringstream after;
    BRepTools::Write(source, after);
    require(before.str() == after.str(), "Prepared motion mutated its source");
}

void nonuniformPartitionCheck(const std::filesystem::path &path) {
    const auto sourceSector = sectorWithNonuniformEnd();
    const auto shape = addTangentFlanges(sourceSector);
    STEPControl_Writer writer;
    require(writer.Transfer(shape, STEPControl_AsIs) == IFSelect_RetDone &&
                writer.Write(path.string().c_str()) == IFSelect_RetDone,
            "Nonuniform sheet export failed");
    const auto doc = application::resultDocument(cad::StepImporter{}.load(path, {}, {}));
    require(doc && doc->metadata().bendAnalysis.bends.size() == 1 &&
                doc->metadata().bendAnalysis.bends.front().trimmedEnds,
            "Nonuniform sheet lost its trimmed bend");
    const auto result = cad::prepareSheetGeometry(doc, {});
    if (const auto *error = std::get_if<application::FlatPatternError>(&result))
        throw std::runtime_error(error->detail);
    const auto &layout = *std::get<cad::VerifiedSheetGeometry>(result).layout;
    require(layout.walls.size() == 2 && layout.bends.size() == 1 &&
                !layout.hasPresentationOnlyBends,
            "The nonuniform end lost its complete sector in the simulation partition");
    const auto &sector = layout.bends.front().solid;
    TopExp_Explorer solids(sector, TopAbs_SOLID);
    require(solids.More() && BRepCheck_Analyzer(sector).IsValid(),
            "Partition did not return a valid sector");
    solids.Next();
    require(!solids.More(), "Partition returned multiple solids for the same sector");
    preservesMaterial(sourceSector, sector);
}

void sectorChecks(bool compound) {
    const auto source = trim(fixtures::bentStrip(4, 2, std::numbers::pi / 2, 80, false), compound);
    std::ostringstream before;
    BRepTools::Write(source, before);
    for (double progress : {1., .5, .1, 0.}) {
        std::cout << "sector compound=" << compound << " progress=" << progress << std::endl;
        const auto mapped = cad::mapTrimmedBend(
            source, [progress](gp_Pnt p) { return deform(p, progress); }, progress, 1e-4);
        require(BRepCheck_Analyzer(mapped).IsValid(), "Invalid mapped oblique sector");
        if (progress == 1)
            preservesMaterial(source, mapped);
        for (double angle : {.1, .5, 1.2})
            for (double radius : {4.1, 4.8, 5.9}) {
                const double x = radius * std::cos(angle), y = radius * std::sin(angle);
                double z = 3 + .4 * x - .2 * y;
                if (compound)
                    z = std::max(4., z);
                const auto expected = deform({x, y, z}, progress);
                BRepExtrema_DistShapeShape distance(BRepBuilderAPI_MakeVertex(expected), mapped);
                require(distance.IsDone() && distance.Value() < 1e-5,
                        "A mapped oblique cap does not follow its actual source surface");
            }
    }
    std::ostringstream after;
    BRepTools::Write(source, after);
    require(before.str() == after.str(), "Mapping mutated source topology or curves");
}
void sheetCheck(const std::filesystem::path &path, bool compound, const gp_Trsf &placement = {}) {
    auto shape = trim(fixtures::bentStrip(), compound);
    shape = BRepBuilderAPI_Transform(shape, placement, true).Shape();
    STEPControl_Writer writer;
    require(writer.Transfer(shape, STEPControl_AsIs) == IFSelect_RetDone &&
                writer.Write(path.string().c_str()) == IFSelect_RetDone,
            "Oblique fixture export failed");
    const auto doc = application::resultDocument(cad::StepImporter{}.load(path, {}, {}));
    require(doc && doc->metadata().bendAnalysis.bends.size() == 1,
            "Independent oblique bend was not recognized");
    const auto &bend = doc->metadata().bendAnalysis.bends.front();
    require(bend.trimmedEnds && bend.lengthMm >= bend.minimumStraightLengthMm &&
                std::abs(bend.thicknessMm - 2) < 1e-6,
            "Oblique recognition lost its full span or thickness");
    if (!compound) {
        const double sectorArea = 5 * std::numbers::pi;
        const double removed =
            480 + (std::pow(2.2, 3) - std::pow(1.8, 3)) / .48 + 3 * sectorArea + .2 * 152 / 3;
        const double expected = (120 + sectorArea) * 80 - removed;
        require(std::abs(doc->metadata().volumeMm3 - expected) < .001,
                "Oblique fixture disagrees with an independent volume integral");
    }
    const auto native = std::dynamic_pointer_cast<const cad::CadDocument>(doc);
    std::ostringstream before;
    BRepTools::Write(cad::OcctDocumentAccess::shape(*native), before);
    const auto result =
        cad::FlatPatternBuilder{}.build(doc, {{core::SheetMaterial::MildSteel, .5, 1}, {}}, {});
    if (const auto *error = std::get_if<application::FlatPatternError>(&result))
        throw std::runtime_error(error->detail);
    const auto flat = std::get<application::FlatPatternPtr>(result);
    require(flat->info().bends.size() == 1 &&
                BRepCheck_Analyzer(cad::OcctFlatPatternAccess::geometry(*flat)).IsValid(),
            "Oblique sheet lost its flat pattern");
    const auto &cuts = flat->info().cutProfile;
    require(cuts && cuts->midThickness && cuts->loops.size() == 1 &&
                cuts->loops.front().vertices.size() >= 4,
            "The oblique stock did not produce one marked mid-thickness cutting outline");
    const auto &layout = cad::OcctFlatPatternAccess::layout(*flat);
    require(layout.walls.size() == 2 && layout.bends.size() == 1, "Oblique layout is incomplete");
    if (!compound) {
        for (double x : {4.1, 5.9}) {
            const gp_Pnt cap = gp_Pnt(x, -10, 5 + .4 * x).Transformed(placement);
            double closest = 1e10;
            for (const auto &wall : layout.walls)
                for (TopExp_Explorer ex(wall.solid, TopAbs_FACE); ex.More(); ex.Next()) {
                    BRepExtrema_DistShapeShape distance(BRepBuilderAPI_MakeVertex(cap),
                                                        ex.Current());
                    require(distance.IsDone(), "Wall boundary distance failed");
                    closest = std::min(closest, distance.Value());
                }
            require(closest < 1e-5, "A beveled wall was replaced by a constant-outline prism");
        }
    }
    if (compound && placement.Form() == gp_Identity) {
        application::RouteDraftRequest request;
        request.operations.push_back(
            {"oblique", 0, {bend.angleRadians, bend.innerRadiusMm}, {}, {}});
        for (std::size_t step : {0, 1}) {
            request.step = step;
            const auto draftResult =
                cad::SingleBendPreviewBuilder{}.buildRouteDraft(doc, request, {});
            if (const auto *error = std::get_if<application::BendRouteError>(&draftResult))
                throw std::runtime_error(error->detail);
            const auto draft = std::get<application::RouteDraftPtr>(draftResult);
            for (std::size_t i = 0; i < draft->visual->frameCount(); ++i)
                require(BRepCheck_Analyzer(cad::OcctPreviewAccess::frame(*draft->visual, i).shape)
                            .IsValid(),
                        "Oblique manual preview published invalid geometry");
        }
    }
    std::ostringstream after;
    BRepTools::Write(cad::OcctDocumentAccess::shape(*native), after);
    require(before.str() == after.str(), "Unfolding mutated its imported source");
}
} // namespace
int main() {
    const auto folder =
        std::filesystem::temp_directory_path() /
        ("oblique-bend-" +
         std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(folder);
    int status = 0;
    try {
        axialCapClosureCheck();
        oversizedSplineCapCheck();
        sectorChecks(false);
        sectorChecks(true);
        nonuniformEndCheck();
        nonplanarEndCheck();
        nonplanarEndCheck(true);
        splineEndRecognitionCheck();
        nonuniformPartitionCheck(folder / "nonuniform.step");
        sheetCheck(folder / "single.step", false);
        sheetCheck(folder / "compound.step", true);
        gp_Trsf rotate;
        rotate.SetRotation(gp_Ax1(gp_Pnt(20, -30, 40), gp_Dir(1, 2, 3)), .71);
        sheetCheck(folder / "rotated.step", true, rotate);
        gp_Trsf mirror;
        mirror.SetMirror(gp_Ax2(gp_Pnt(30, 20, -10), gp_Dir(1, 2, 3)));
        sheetCheck(folder / "mirrored.step", true, mirror);
        for (bool boss : {false, true}) {
            auto shape = trim(fixtures::bentStrip(), true);
            shape = boss ? BRepAlgoAPI_Fuse(
                               shape, BRepPrimAPI_MakeBox(gp_Pnt(5.5, -20, 30), 2, 5, 5).Shape())
                               .Shape()
                         : BRepAlgoAPI_Cut(
                               shape, BRepPrimAPI_MakeBox(gp_Pnt(5.5, -35, 30), 2, 15, 10).Shape())
                               .Shape();
            const auto path = folder / (boss ? "boss.step" : "open-pocket.step");
            STEPControl_Writer writer;
            require(writer.Transfer(shape, STEPControl_AsIs) == IFSelect_RetDone &&
                        writer.Write(path.string().c_str()) == IFSelect_RetDone,
                    "Negative fixture export failed");
            const auto doc = application::resultDocument(cad::StepImporter{}.load(path, {}, {}));
            require(doc && doc->metadata().bendAnalysis.bends.size() == 1 &&
                        doc->metadata().closedCutouts.status !=
                            application::ClosedCutoutStatus::Filled,
                    "Negative oblique fixture did not retain its actual extra material/pocket");
            const auto result = cad::FlatPatternBuilder{}.build(
                doc, {{core::SheetMaterial::MildSteel, .5, 1}, {}}, {});
            const auto *error = std::get_if<application::FlatPatternError>(&result);
            require(
                error && error->code == application::FlatPatternErrorCode::UnsupportedGeometry,
                "Actual-wall fallback accepted a boss or variable-thickness pocket as sheet stock");
        }
        std::cout << "Oblique caps, full reconstruction and flat patterns passed\n";
    } catch (const Standard_Failure &error) {
        std::cerr << error.GetMessageString() << '\n';
        status = 1;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        status = 1;
    }
    std::filesystem::remove_all(folder);
    return status;
}
