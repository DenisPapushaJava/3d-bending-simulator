#include "FlatPatternDisplay.h"
#include "bending/application/FlatPattern.h"
#include "bending/cad/SingleBendPreviewBuilder.h"
#include "bending/cad/StepImporter.h"
#include "bending/cad/occt/DocumentAccess.h"
#include "bending/cad/occt/PreviewAccess.h"
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <cmath>
#include <gp_Pln.hxx>
#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
void require(bool value, const char *message) {
    if (!value)
        throw std::runtime_error(message);
}
double volume(const TopoDS_Shape &shape) {
    GProp_GProps props;
    BRepGProp::VolumeProperties(shape, props);
    return std::abs(props.Mass());
}
int displayTriangles(const bending::cad::PreviewFrame &frame, const TopoDS_Shape &source,
                     bool endpoint) {
    TopTools_IndexedMapOfShape displayed, original;
    for (const auto &region : frame.displayRegions) {
        TopExp::MapShapes(region, TopAbs_FACE, displayed);
    }
    TopExp::MapShapes(source, TopAbs_FACE, original);
    require(!frame.displayShape.IsNull() && displayed.Extent() == original.Extent(),
            "Visible surface lost cutout walls or added caps");
    int triangles = 0;
    for (int i = 1; i <= displayed.Extent(); ++i) {
        require(!original.Contains(displayed(i)), "Display shares mutable source face");
        TopLoc_Location location;
        const auto mesh = BRep_Tool::Triangulation(TopoDS::Face(displayed(i)), location);
        require(!mesh.IsNull() && mesh->NbTriangles() > 0, "Unmeshed visible cutout");
        triangles += mesh->NbTriangles();
        if (endpoint) {
            for (int n : {1, mesh->NbNodes() / 2 + 1, mesh->NbNodes()}) {
                const auto node = mesh->Node(n).Transformed(location.Transformation());
                BRepExtrema_DistShapeShape distance(BRepBuilderAPI_MakeVertex(node).Vertex(),
                                                    source);
                require(distance.IsDone() && distance.Value() < 1e-5,
                        "Final visible cutout vertex differs from original STEP");
            }
        }
    }
    return triangles;
}
void sourceFaceOwnership() {
    using namespace bending::cad;
    const auto plane = gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
    const auto face = BRepBuilderAPI_MakeFace(plane, 0, 1, 0, 1).Face();
    const auto spanning = BRepBuilderAPI_MakeFace(plane, 0, 2, 0, 1).Face();
    const std::array<TopoDS_Shape, 2> solids{BRepPrimAPI_MakeBox(1, 1, 1).Shape(),
                                             BRepPrimAPI_MakeBox(gp_Pnt(1, 0, 0), 1, 1, 1).Shape()};
    std::array<Bnd_Box, 2> boxes;
    boxes[0].Add(gp_Pnt(0, 0, 0));
    boxes[0].Add(gp_Pnt(1, 1, 1));
    boxes[1].Add(gp_Pnt(1, 0, 0));
    boxes[1].Add(gp_Pnt(2, 1, 1));
    std::size_t checks = 0;
    require(sourceFaceRegionOwner(face, solids, boxes, .001, checks, {}) == 0 && checks == 2,
            "Edge contact hid the full face owner");
    require(!sourceFaceRegionOwner(spanning, solids, boxes, .001, checks, {}),
            "A face crossing two bodies was assigned a single owner");
    checks = sourceFaceRegionQueryLimit;
    require(!sourceFaceRegionOwner(face, solids, boxes, .001, checks, {}),
            "Exhausting the ownership budget returned a guess");
    const auto display =
        flatCutoutDisplay(face,
                          {{solids[0], [](gp_Pnt p) { return p; }},
                           {solids[1], [](gp_Pnt p) { return p.Translated(gp_Vec(3, 0, 0)); }}},
                          {}, .001, {});
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(display.surface, TopAbs_FACE, faces);
    require(faces.Extent() == 1, "Ambiguous boundary duplicated the source face");
    TopLoc_Location location;
    const auto mesh = BRep_Tool::Triangulation(TopoDS::Face(faces(1)), location);
    require(!mesh.IsNull() && mesh->NbNodes() >= 4, "Missing remapped face mesh");
    for (int i = 1; i <= mesh->NbNodes(); ++i)
        require(mesh->Node(i).X() <= 1. + 1.e-7, "The adjacent transform moved a cap vertex");

    // A source boundary vertex just inside the second region is classified by
    // both in the fast path. Only the true shared edge maps continuously.
    BRepBuilderAPI_MakePolygon polygon;
    for (const auto &p :
         {gp_Pnt(0, 0, 0), gp_Pnt(1.005, 0, 0), gp_Pnt(2, 0, 0), gp_Pnt(2, 1, 0), gp_Pnt(0, 1, 0)})
        polygon.Add(p);
    polygon.Close();
    const auto cap = BRepBuilderAPI_MakeFace(polygon.Wire()).Face();
    const auto regions = [&](double gap) {
        return std::vector<FlatDisplayRegion>{{solids[0], [](gp_Pnt p) { return p; }},
                                              {solids[1], [gap](gp_Pnt p) {
                                                   p.SetY(p.Y() + 8 * (p.X() - 1) + gap);
                                                   return p;
                                               }}};
    };
    const auto split = flatCutoutDisplay(cap, regions(0), {}, .001, {});
    TopTools_IndexedMapOfShape fragments;
    TopExp::MapShapes(split.surface, TopAbs_FACE, fragments);
    require(fragments.Extent() == 2 && split.faceSides.size() == 3 && split.contours.empty(),
            "The split cap lost a piece or turned a generated seam into a cutout");
    for (auto use : {FlatDisplayUse::FlatPattern, FlatDisplayUse::RouteSkin}) {
        bool rejected = false;
        try {
            (void)flatCutoutDisplay(cap, regions(.03), {}, .001, {}, nullptr, use);
        } catch (const bending::application::FlatPatternError &error) {
            rejected = error.detail == "Split source surface has an open seam after unfolding";
        }
        require(rejected, "Disagreeing maps were accepted at a split source seam");
    }
}
void sourceNodeOwnership() {
    using namespace bending::cad;
    BRepBuilderAPI_MakePolygon polygon;
    for (const auto &point :
         {gp_Pnt(0, 0, 0), gp_Pnt(.995, 0, 0), gp_Pnt(1, 1, 0), gp_Pnt(0, 1, 0)})
        polygon.Add(point);
    polygon.Close();
    const auto face = BRepBuilderAPI_MakeFace(polygon.Wire()).Face();
    const std::vector<FlatDisplayRegion> regions{
        {BRepPrimAPI_MakeBox(1, 1, 1).Shape(), [](gp_Pnt p) { return p; }},
        {BRepPrimAPI_MakeBox(gp_Pnt(1, 0, 0), 1, 1, 1).Shape(),
         [](gp_Pnt p) { return p.Translated(gp_Vec(0, 0, 2 * (1 - p.X()))); }}};
    // The loose classifier reaches the near-rail vertex, where the maps differ by .01 mm.
    const auto display =
        flatCutoutDisplay(face, regions, {}, .001, {}, nullptr, FlatDisplayUse::RouteSkin);
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(display.surface, TopAbs_FACE, faces);
    require(faces.Extent() == 1, "A loose neighbour split a face owned by one region");
    TopLoc_Location location;
    const auto mesh = BRep_Tool::Triangulation(TopoDS::Face(faces(1)), location);
    require(!mesh.IsNull(), "Missing route skin mesh");
    bool nearRail = false, onRail = false;
    for (int i = 1; i <= mesh->NbNodes(); ++i) {
        const auto point = mesh->Node(i).Transformed(location.Transformation());
        require(std::abs(point.Z()) < 1.e-7, "The loose neighbour moved a source node");
        nearRail |= std::abs(point.X() - .995) < 1.e-7;
        onRail |= std::abs(point.X() - 1.) < 1.e-7;
    }
    require(nearRail && onRail, "The remapped mesh lost a near-rail or shared node");
}
void threeWaySourceNodeOwnership() {
    using namespace bending::cad;
    const gp_Pln plane(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
    const auto face = BRepBuilderAPI_MakeFace(plane, 0, 1, 0, 1).Face();
    const std::vector<FlatDisplayRegion> regions{
        {BRepPrimAPI_MakeBox(1, 1, 1).Shape(), [](gp_Pnt p) { return p; }},
        {BRepPrimAPI_MakeBox(gp_Pnt(1, 0, 0), 1, 1, 1).Shape(),
         [](gp_Pnt p) { return p.Translated(gp_Vec(0, 0, .015 * p.Y())); }},
        {BRepPrimAPI_MakeBox(gp_Pnt(0, 1, 0), 1, 1, 1).Shape(),
         [](gp_Pnt p) { return p.Translated(gp_Vec(0, 0, .03 * p.X())); }}};
    std::array order{0, 1, 2};
    do {
        const std::vector reordered{regions[order[0]], regions[order[1]], regions[order[2]]};
        for (auto use : {FlatDisplayUse::FlatPattern, FlatDisplayUse::RouteSkin}) {
            const auto display = flatCutoutDisplay(face, reordered, {}, .001, {}, nullptr, use);
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(display.surface, TopAbs_FACE, faces);
            require(faces.Extent() == 1, "A three-way seam changed the source face count");
            TopLoc_Location location;
            const auto mesh = BRep_Tool::Triangulation(TopoDS::Face(faces(1)), location);
            require(!mesh.IsNull() && mesh->NbNodes() >= 4, "Missing three-way seam mesh");
            for (int i = 1; i <= mesh->NbNodes(); ++i)
                require(std::abs(mesh->Node(i).Z()) < 1.e-7,
                        "An intermediate map hid the disagreement at a three-way seam");
        }
    } while (std::next_permutation(order.begin(), order.end()));
}
} // namespace
int main() {
    using namespace bending;
    try {
        sourceFaceOwnership();
        sourceNodeOwnership();
        threeWaySourceNodeOwnership();
        for (const auto *name : {"bend-zone-hole-6mm.step", "bend-zone-pocket-6mm.step",
                                 "profiled-bend-6mm.step", "channel-zone-hole-2mm.step"}) {
            const auto loaded =
                cad::StepImporter{}.load(std::filesystem::path(BENDING_EXAMPLE_DIR) / name, {}, {});
            const auto doc = application::resultDocument(loaded);
            require(doc != nullptr, "Cannot import cutout fixture");
            const auto &metadata = doc->metadata();
            const auto &cutouts = metadata.closedCutouts;
            std::cout << name << " status=" << static_cast<int>(cutouts.status)
                      << " walls=" << cutouts.boundaryFaces.size()
                      << " B=" << metadata.bendAnalysis.bends.size()
                      << " D=" << metadata.bendAnalysis.interiorContourDiagnostics.size()
                      << " added=" << cutouts.addedVolumeMm3 << std::endl;
            require(cutouts.status == application::ClosedCutoutStatus::Filled &&
                        !cutouts.boundaryFaces.empty(),
                    "Closed cutouts were not filled");
            const auto &native = dynamic_cast<const cad::CadDocument &>(*doc);
            const auto &source = cad::OcctDocumentAccess::shape(native);
            const auto &filled = cad::OcctDocumentAccess::simulationShape(native);
            const double modelVolume = volume(filled);
            require(std::abs(modelVolume - metadata.volumeMm3 - cutouts.addedVolumeMm3) < 1e-4,
                    "Incorrect added volume");
            const auto differenceVolume = [&](const TopoDS_Shape &left, const TopoDS_Shape &right) {
                BRepAlgoAPI_Cut cut;
                TopTools_ListOfShape arguments, tools;
                arguments.Append(left);
                tools.Append(right);
                cut.SetArguments(arguments);
                cut.SetTools(tools);
                cut.SetFuzzyValue(metadata.bendAnalysis.lengthToleranceMm);
                cut.SetNonDestructive(true);
                cut.Build();
                require(cut.IsDone() && !cut.HasErrors() &&
                            BRepCheck_Analyzer(cut.Shape()).IsValid(),
                        "Independent cutout difference failed");
                return volume(cut.Shape());
            };
            const double lost = differenceVolume(source, filled);
            require(lost < 1e-4, "Simplification lost source material");
            const double added = differenceVolume(filled, source);
            GProp_GProps sourceArea;
            BRepGProp::SurfaceProperties(source, sourceArea);
            const double budget =
                std::max(metadata.volumeMm3 * 1e-8,
                         sourceArea.Mass() * metadata.bendAnalysis.lengthToleranceMm * 2);
            require(added > 0 && std::abs(added - lost - cutouts.addedVolumeMm3) <= budget,
                    "Reverse difference does not account for the filled cutouts");
            const auto &bend = metadata.bendAnalysis.bends.front();
            const core::BendTarget target{bend.angleRadians, bend.innerRadiusMm};
            const cad::SingleBendPreviewBuilder builder;
            const auto kin = builder.build(doc, 0, target, false, {});
            if (const auto *error = std::get_if<application::BendPreviewError>(&kin))
                throw std::runtime_error(error->detail);
            const auto preview = std::get<application::BendPreviewPtr>(kin);
            require(preview->ignoresClosedCutouts(), "Preview did not report approximation");
            int topology = 0;
            for (std::size_t i = 0; i < preview->frameCount(); ++i) {
                require(std::abs(volume(cad::OcctPreviewAccess::frame(*preview, i).shape) -
                                 modelVolume) < 1e-4,
                        "Approximate volume changed during motion");
                const int triangles =
                    displayTriangles(cad::OcctPreviewAccess::frame(*preview, i), source, i == 20);
                if (i == 0) {
                    topology = triangles;
                }
                require(triangles == topology, "Animation changed cutout topology");
            }
            const core::PressTools tools{
                48, std::numbers::pi / 2, 85 * std::numbers::pi / 180, 2, 100, 10};
            const auto motion = builder.buildToolMotion(doc, 0, target, tools, {});
            if (const auto *error = std::get_if<application::BendPreviewError>(&motion)) {
                if (metadata.bendAnalysis.bends.size() > 1 &&
                    error->code == application::BendPreviewErrorCode::ToolIntersection) {
                    require(
                        error->diagnostic &&
                            error->diagnostic->otherFormedBends() ==
                                metadata.bendAnalysis.bends.size() - 1 &&
                            displayTriangles(cad::OcctPreviewAccess::frame(*error->diagnostic, 0),
                                             source, false) == topology,
                        "Whole-part collision diagnostic lost visible cutouts");
                    continue;
                }
                throw std::runtime_error(error->detail);
            }
            const auto moved = std::get<application::BendPreviewPtr>(motion);
            require(moved->ignoresClosedCutouts() && moved->frameCount() == 61 &&
                        moved->punchRetraction(),
                    "Missing approximate tool cycle/check");
            for (std::size_t i = 0; i < moved->frameCount(); ++i) {
                require(displayTriangles(cad::OcctPreviewAccess::frame(*moved, i), source, false) ==
                            topology,
                        "Tool cycle lost visible holes");
            }
            require(std::abs(volume(source) - metadata.volumeMm3) < 1e-4, "Source CAD changed");
        }
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
