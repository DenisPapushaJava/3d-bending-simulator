#pragma once
#include "bending/application/FlatPattern.h"
#include "bending/cad/occt/SheetOrientation.h"
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <functional>
#include <gp_Ax3.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <stop_token>

namespace bending::cad {
// Immutable decomposition in the unnormalised common flat frame. Used by the
// route builder; the drawing's final origin translation is deliberately separate.
struct SheetWallRegion {
    std::array<std::size_t, 2> faces;
    TopoDS_Shape solid;
    gp_Trsf toFlat;
};
struct SheetBendRegion {
    std::size_t bendIndex, parent, child;
    TopoDS_Shape solid, flatSolid;
    std::function<gp_Pnt(gp_Pnt)> toFlat;
    // Original coordinates -> partial bend, parent wall fixed. Same K=0.5 model as routes.
    std::function<gp_Pnt(gp_Pnt, double)> atProgress;
    std::function<gp_Trsf(double)> childAtProgress;
    std::function<TopoDS_Shape(double, std::stop_token)> solidAtProgress;
    gp_Ax3 sectionAxes;
};
struct SheetLayout {
    std::vector<SheetWallRegion> walls;
    std::vector<SheetBendRegion> bends;
    bool usesJoinedWallFaces = false;
    bool hasPresentationOnlyBends = false;
};
class OcctFlatPatternAccess final {
  public:
    [[nodiscard]] static bool belongsTo(const application::FlatPattern &,
                                        const application::Document &);
    [[nodiscard]] static bool matchesRequest(const application::FlatPattern &,
                                             const application::Document &,
                                             const application::FlatPatternRequest &);
    // Borrowed, independently built and meshed in the CAD worker.
    [[nodiscard]] static const TopoDS_Shape &shape(const application::FlatPattern &);
    // Verified calculation solid; closed cutouts may be filled, unlike the display skin.
    [[nodiscard]] static const TopoDS_Shape &geometry(const application::FlatPattern &);
    // Verified cut face of a restored cross-bend flat pattern for the drawing.
    [[nodiscard]] static const TopoDS_Face &drawingCutFace(const application::FlatPattern &);
    // Drawing-only bend, with face indices in the original STEP solid.
    [[nodiscard]] static const application::RecognizedBend *
    restoredDrawingBend(const application::FlatPattern &);
    [[nodiscard]] static const std::vector<std::vector<application::PointMm>> &
    openingContours(const application::FlatPattern &);
    // One pair of presentation edges per bend, above and below the sheet.
    [[nodiscard]] static const std::vector<std::array<TopoDS_Shape, 2>> &
    bendLines(const application::FlatPattern &);
    [[nodiscard]] static const SheetLayout &layout(const application::FlatPattern &);
    // Proven owner of the original STEP face, in the same frame as layout().
    [[nodiscard]] static const gp_Trsf *sourceWallToFlat(const application::FlatPattern &,
                                                         std::size_t faceId);
    [[nodiscard]] static const SheetOrientationVisual &
    orientation(const application::FlatPattern &);
};
} // namespace bending::cad
