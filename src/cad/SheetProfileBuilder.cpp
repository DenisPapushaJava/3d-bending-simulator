#include "bending/cad/SheetProfileBuilder.h"

#include "StepExchange.h"
#include "bending/cad/StepImporter.h"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Tool.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <STEPControl_Writer.hxx>
#include <Standard_Failure.hxx>
#include <StepData_Protocol.hxx>
#include <StepData_StepModel.hxx>
#include <StepData_StepWriter.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <XSControl_Controller.hxx>
#include <XSControl_WorkSession.hxx>

#include <gp_Pln.hxx>
#include <mutex>
#include <sstream>
#include <utility>

namespace bending::cad {
namespace {
using application::ImportError;
using application::ImportErrorCode;

std::string profileError(core::SheetProfileError error) {
    const auto number = std::to_string(error.index + 1);
    switch (error.code) {
    case core::SheetProfileErrorCode::InvalidInputs:
        return "Проверьте толщину, длину детали и размеры полок.";
    case core::SheetProfileErrorCode::InvalidBend:
        return "Проверьте угол и радиус гиба " + number + ".";
    case core::SheetProfileErrorCode::ShortFlange:
        return "Полка " + number + " слишком короткая для заданных радиусов.";
    case core::SheetProfileErrorCode::Intersection:
        return "Стороны профиля пересекаются или касаются.";
    }
    return "Проверьте размеры профиля.";
}

gp_Pnt point(core::ProfilePoint p) {
    return {p.x, p.y, 0.};
}

TopoDS_Edge makeEdge(const core::ProfileEdge &edge) {
    const auto start = point(edge.start);
    const auto end = point(edge.end);
    if (edge.arcMiddle) {
        const GC_MakeArcOfCircle arc(start, point(*edge.arcMiddle), end);
        if (!arc.IsDone())
            return {};
        BRepBuilderAPI_MakeEdge curve(arc.Value());
        return curve.IsDone() ? curve.Edge() : TopoDS_Edge{};
    }
    BRepBuilderAPI_MakeEdge segment(start, end);
    return segment.IsDone() ? segment.Edge() : TopoDS_Edge{};
}

TopoDS_Shape buildSolid(const core::SheetProfileGeometry &section, double length,
                        std::stop_token stop) {
    BRepBuilderAPI_MakeWire boundary;
    for (const auto &edge : section.boundary) {
        if (stop.stop_requested())
            return {};
        const auto shape = makeEdge(edge);
        if (shape.IsNull())
            return {};
        boundary.Add(shape);
        if (!boundary.IsDone())
            return {};
    }
    const auto wire = boundary.Wire();
    if (!BRep_Tool::IsClosed(wire))
        return {};
    const BRepBuilderAPI_MakeFace face(gp_Pln(gp_Pnt(), gp_Dir(0., 0., 1.)), wire);
    if (!face.IsDone() || !BRepCheck_Analyzer(face.Face()).IsValid())
        return {};
    BRepPrimAPI_MakePrism prism(face.Face(), gp_Vec(0., 0., length));
    const auto solid = prism.Shape();
    if (!prism.IsDone() || solid.IsNull() || solid.ShapeType() != TopAbs_SOLID ||
        !BRepCheck_Analyzer(solid).IsValid())
        return {};
    return solid;
}

std::string writeStep(const TopoDS_Shape &solid, std::stop_token stop) {
    if (stop.stop_requested())
        return {};
    std::lock_guard lock(stepExchangeMutex());
    if (stop.stop_requested())
        return {};
    STEPControl_Writer writer;
    const auto model = writer.Model();
    model->SetLocalLengthUnit(1.);
    model->SetWriteLengthUnit(1.);
    if (writer.Transfer(solid, STEPControl_ManifoldSolidBrep) != IFSelect_RetDone ||
        stop.stop_requested())
        return {};
    const auto protocol =
        Handle(StepData_Protocol)::DownCast(writer.WS()->NormAdaptor()->Protocol());
    if (protocol.IsNull())
        return {};
    StepData_StepWriter serializer(model);
    serializer.SendModel(protocol);
    std::ostringstream stream;
    if (!serializer.Print(stream))
        return {};
    return std::move(stream).str();
}
} // namespace

application::ImportResult
SheetProfileBuilder::build(const core::SheetProfile &profile,
                           const std::filesystem::path &logicalPath, std::stop_token stop,
                           const application::ImportProgress &progress) const {
    const auto cancelled = [] {
        return ImportError{ImportErrorCode::Cancelled, "Построение профиля отменено.", {}};
    };
    if (stop.stop_requested())
        return cancelled();
    const auto section = core::buildSheetProfile(profile);
    if (const auto *error = std::get_if<core::SheetProfileError>(&section))
        return ImportError{ImportErrorCode::InvalidGeometry, profileError(*error), {}};
    try {
        const auto solid =
            buildSolid(std::get<core::SheetProfileGeometry>(section), profile.lengthMm, stop);
        if (stop.stop_requested())
            return cancelled();
        if (solid.IsNull())
            return ImportError{ImportErrorCode::InvalidGeometry,
                               "Не удалось построить замкнутое тело профиля.",
                               {}};
        auto source = writeStep(solid, stop);
        if (stop.stop_requested())
            return cancelled();
        if (source.empty())
            return ImportError{
                ImportErrorCode::TransferFailed, "Не удалось подготовить геометрию профиля.", {}};
        auto result =
            StepImporter{}.readBytes(std::move(source), logicalPath, stop, progress, profile);
        if (auto *error = std::get_if<ImportError>(&result))
            return std::move(*error);
        return application::DocumentPtr(
            std::move(std::get<std::unique_ptr<const CadDocument>>(result)));
    } catch (const Standard_Failure &error) {
        return ImportError{ImportErrorCode::KernelFailure,
                           error.GetMessageString() ? error.GetMessageString()
                                                    : "Не удалось построить профиль.",
                           {}};
    }
}
} // namespace bending::cad
