#include "Backgauge.h"
#include "CollisionHighlight.h"
#include "CollisionReuse.h"
#include "GeometryCacheInternal.h"
#include "bending/cad/occt/DocumentAccess.h"
#include "bending/cad/occt/FlatPatternAccess.h"
#include "bending/cad/occt/MachineAssembly.h"
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <gp_Ax3.hxx>
#include <map>
#include <numeric>
#include <set>
#include <stdexcept>

namespace bending::cad {
namespace {
using Statistics = application::BackgaugeSearchStatistics;
class WorkTimer {
    using Clock = std::chrono::steady_clock;
    std::uint64_t *total_;
    Clock::time_point start_;

  public:
    explicit WorkTimer(std::uint64_t *total)
        : total_(total), start_(total ? Clock::now() : Clock::time_point{}) {}
    ~WorkTimer() {
        if (total_)
            *total_ += static_cast<std::uint64_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - start_)
                    .count());
    }
};
void cancelled(std::stop_token stop) {
    if (stop.stop_requested())
        throw std::runtime_error("Backgauge cancelled");
}
using Triangle = std::array<gp_Pnt, 3>;
struct Skin {
    std::vector<Triangle> triangles;
    std::vector<core::GaugeContactPatch> patches;
};
Skin contactSkin(const PreviewFrame &frame, bool filled, double thickness, std::stop_token stop) {
    Skin result;
    const bool source = std::any_of(frame.displayRegions.begin(), frame.displayRegions.end(),
                                    [](const auto &s) { return !s.IsNull(); });
    if (filled && !source)
        throw std::runtime_error("Physical source skin missing for backgauge contacts");
    const auto &regions = source ? frame.displayRegions : frame.regions;
    for (const auto &region : regions)
        for (TopExp_Explorer it(region, TopAbs_FACE); it.More(); it.Next()) {
            cancelled(stop);
            const auto face = TopoDS::Face(it.Current());
            TopLoc_Location location;
            const auto mesh = BRep_Tool::Triangulation(face, location);
            if (mesh.IsNull())
                throw std::runtime_error("Backgauge source triangulation missing");
            std::vector<Triangle> triangles;
            double xmin = 1.e100, xmax = -1.e100, ymin = 1.e100, ymax = -1.e100;
            for (int n = 1; n <= mesh->NbTriangles(); ++n) {
                int a, b, c;
                mesh->Triangle(n).Get(a, b, c);
                Triangle t{mesh->Node(a).Transformed(location.Transformation()),
                           mesh->Node(b).Transformed(location.Transformation()),
                           mesh->Node(c).Transformed(location.Transformation())};
                if (face.Orientation() == TopAbs_REVERSED)
                    std::swap(t[1], t[2]);
                for (const auto &p : t) {
                    xmin = std::min(xmin, p.X());
                    xmax = std::max(xmax, p.X());
                    ymin = std::min(ymin, p.Y());
                    ymax = std::max(ymax, p.Y());
                }
                triangles.push_back(t);
                result.triangles.push_back(t);
                if (result.triangles.size() > 250000)
                    throw std::runtime_error("Backgauge source triangle limit reached");
            }
            // Check the whole source face: a tangent facet of a curved bend
            // must not become a straight reference.
            if (xmax - xmin > 1.e-6 || triangles.empty())
                continue;
            const auto kind = ymax - ymin <= thickness + 1.e-5
                                  ? core::GaugeReferenceKind::StraightEdge
                                  : core::GaugeReferenceKind::RightAngleWall;
            for (const auto &t : triangles) {
                const auto n = gp_Vec(t[0], t[1]).Crossed(gp_Vec(t[0], t[2]));
                if (n.X() <= 1.e-9)
                    continue;
                result.patches.push_back(
                    {(xmin + xmax) / 2,
                     {{{t[0].Y(), t[0].Z()}, {t[1].Y(), t[1].Z()}, {t[2].Y(), t[2].Z()}}},
                     kind});
            }
        }
    return result;
}
struct Contacts {
    Skin skin;
    std::vector<core::BackgaugePlacement> candidates;
};
Contacts findContacts(const PreviewFrame &frame, bool filled, double thickness, double centre,
                      const core::BackgaugeSetup &setup, std::stop_token stop, Statistics *stats) {
    WorkTimer timer(stats ? &stats->contactTimeUs : nullptr);
    if (stats)
        ++stats->contactSearches;
    Contacts result;
    result.skin = contactSkin(frame, filled, thickness, stop);
    result.candidates =
        core::backgaugeCandidates(result.skin.patches, setup, thickness, centre, stop);
    if (stats)
        stats->candidates += result.candidates.size();
    cancelled(stop);
    return result;
}
// Reject a contact inside a closed cutout: its rearward ray reaches material.
bool exposed(const Skin &skin, const core::BackgaugePlacement &p, double tolerance,
             Statistics *stats) {
    WorkTimer timer(stats ? &stats->contactTimeUs : nullptr);
    if (stats)
        ++stats->exposureChecks;
    for (const auto z : p.contactZmm)
        for (const auto &t : skin.triangles) {
            const double ay = t[1].Y() - t[0].Y(), az = t[1].Z() - t[0].Z();
            const double by = t[2].Y() - t[0].Y(), bz = t[2].Z() - t[0].Z();
            const double det = ay * bz - az * by;
            if (std::abs(det) < 1.e-10)
                continue;
            const double y = p.contactYmm - t[0].Y(), v = z - t[0].Z();
            const double u = (y * bz - v * by) / det, w = (ay * v - az * y) / det;
            if (u < -1.e-8 || w < -1.e-8 || u + w > 1 + 1.e-8)
                continue;
            const double x = t[0].X() + u * (t[1].X() - t[0].X()) + w * (t[2].X() - t[0].X());
            if (x > p.contactXmm + tolerance)
                return false;
        }
    return true;
}
TopoDS_Shape fingerBody(double width, double sweep = 0) {
    const auto make = [&] {
        BRepBuilderAPI_MakePolygon polygon;
        // Every Y/Z slice has one X interval, so translation extends only its rear end.
        const std::array<std::array<double, 2>, 8> profile{{{0, 0},
                                                            {0, 10.5},
                                                            {28.8, 10.5},
                                                            {28.8, 21},
                                                            {65.9, 21},
                                                            {65.9, 25.5},
                                                            {150 + sweep, 25.5},
                                                            {150 + sweep, 0}}};
        for (const auto q : profile)
            polygon.Add(gp_Pnt(q[0], q[1], 0));
        polygon.Close();
        const auto body = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(polygon.Wire()).Face(),
                                                gp_Vec(0, 0, width))
                              .Shape();
        const auto holder = BRepPrimAPI_MakeBox(gp_Pnt(110, -50, 0), 40 + sweep, 50, width).Shape();
        BRep_Builder builder;
        TopoDS_Compound compound;
        builder.MakeCompound(compound);
        builder.Add(compound, body);
        builder.Add(compound, holder);
        if (!BRepCheck_Analyzer(compound).IsValid())
            throw std::runtime_error("Invalid simplified backgauge body");
        return compound;
    };
    if (sweep > 0)
        return make();
    auto key = geometryKey("backgauge-body-v1");
    key << width;
    return cachedToolShape(key.str(), make, .1);
}
std::vector<MachineDisplayComponent> fingers(const core::BackgaugePlacement &p,
                                             const core::BackgaugeSetup &setup,
                                             const TopoDS_Shape &prototype) {
    std::vector<MachineDisplayComponent> result;
    for (std::size_t i = 0; i < 2; ++i) {
        gp_Trsf position;
        position.SetTranslation(gp_Vec(p.xMm, p.rMm, p.zMm[i] - setup.fingerWidthMm / 2));
        result.push_back({"backgauge-" + std::to_string(i),
                          i ? "Правый палец упора" : "Левый палец упора",
                          prototype.Moved(TopLoc_Location(position)), false, false, false, true,
                          MachineDisplayRole::Backgauge});
    }
    return result;
}
TopoDS_Shape material(const PreviewFrame &frame) {
    BRep_Builder builder;
    TopoDS_Compound shape;
    builder.MakeCompound(shape);
    bool any = false;
    for (const auto &r : frame.regions)
        if (!r.IsNull()) {
            builder.Add(shape, r);
            any = true;
        }
    return any ? TopoDS_Shape(shape) : frame.shape;
}
PreviewFrame checkingFrame(const PreviewFrame &source) {
    PreviewFrame frame;
    frame.shape = material(source);
    frame.tools = source.tools;
    frame.machine = source.machine;
    frame.floor = source.floor;
    return frame;
}
std::vector<MachineCollisionEvidence> checkGauges(const PreviewFrame &frame, double tolerance,
                                                  std::stop_token stop, RigidClearanceCache *cache,
                                                  Statistics *stats) {
    WorkTimer timer(stats ? &stats->collisionTimeUs : nullptr);
    if (stats)
        ++stats->collisionChecks;
    return MachineAssembly::backgaugeCollisions(frame, tolerance, stop, cache);
}
// Estimate one sufficient X from the ready forming frames. Box overlap is only a hint.
std::optional<double> largerWithdrawal(const CadPreview &preview, std::size_t hold,
                                       const core::BackgaugePlacement &placement,
                                       const core::BackgaugeSetup &setup,
                                       const TopoDS_Shape &prototype, double tolerance,
                                       std::stop_token stop) {
    double limit = std::min(core::maximumBackgaugeRetractionMm, setup.xMaxMm - placement.xMm);
    // Reconstructing the endpoint can round past the configured X limit.
    if (placement.xMm + limit > setup.xMaxMm)
        limit = std::nextafter(limit, 0.);
    if (limit <= setup.retractMm)
        return {};

    const auto bodies = fingers(placement, setup, prototype);
    const auto left = conservativeGeometryBounds(bodies[0].shape, tolerance);
    const auto right = conservativeGeometryBounds(bodies[1].shape, tolerance);
    if (!left || !right)
        return {};
    auto distance = setup.retractMm;
    for (std::size_t i = hold + 1; i < preview.frames.size(); ++i) {
        cancelled(stop);
        const auto &frame = preview.frames[i];
        const auto consider = [&](const TopoDS_Shape &shape) {
            const auto part = conservativeGeometryBounds(shape, tolerance);
            if (!part)
                return false;
            const auto low = part->CornerMin(), high = part->CornerMax();
            for (const auto *finger : {&*left, &*right}) {
                const auto from = finger->CornerMin(), to = finger->CornerMax();
                if (low.Y() <= to.Y() && high.Y() >= from.Y() && low.Z() <= to.Z() &&
                    high.Z() >= from.Z())
                    distance = std::max(distance, high.X() - from.X());
            }
            return true;
        };
        bool hasRegions = false;
        for (const auto &region : frame.regions)
            if (!region.IsNull()) {
                hasRegions = true;
                if (!consider(region))
                    return {};
            }
        if (!hasRegions && !consider(frame.shape))
            return {};
    }
    if (distance <= setup.retractMm)
        return {};
    // Conservative bounds may overestimate travel. The caller checks the capped sweep.
    return std::min(distance, limit);
}
bool clearWithdrawalSweep(const PreviewFrame &hold, const core::BackgaugePlacement &placement,
                          const core::BackgaugeSetup &setup, double distance, double tolerance,
                          std::stop_token stop, Statistics *stats) {
    const auto sweptBodies = fingers(placement, setup, fingerBody(setup.fingerWidthMm, distance));
    auto frame = checkingFrame(hold);
    // The pair of fingers moves in sync. Their relative positions were checked at contact.
    frame.machine.push_back(sweptBodies.front());
    for (const auto &body : sweptBodies) {
        frame.machine.back() = body;
        if (!checkGauges(frame, tolerance, stop, nullptr, stats).empty())
            return false;
    }
    return true;
}
std::optional<BackgaugeRankingFace> rectangularGaugeFace(const TopoDS_Face &face,
                                                         std::size_t wall) {
    const BRepAdaptor_Surface surface(face);
    if (surface.GetType() != GeomAbs_Plane)
        return {};
    TopExp_Explorer wires(face, TopAbs_WIRE);
    if (!wires.More())
        return {};
    wires.Next();
    if (wires.More())
        return {};
    auto outward = surface.Plane().Axis().Direction();
    if (face.Orientation() == TopAbs_REVERSED)
        outward.Reverse();
    BackgaugeRankingFace result{wall, {}, outward};
    std::array<gp_Dir, 4> directions;
    std::size_t count = 0;
    for (BRepTools_WireExplorer it(BRepTools::OuterWire(face), face); it.More(); it.Next()) {
        const auto &edge = it.Current();
        const BRepAdaptor_Curve curve(edge);
        if (count == result.corners.size() || curve.GetType() != GeomAbs_Line)
            return {};
        result.corners[count] = curve.Value(
            edge.Orientation() == TopAbs_REVERSED ? curve.LastParameter() : curve.FirstParameter());
        const auto &p = result.corners[count];
        if (!std::isfinite(p.X()) || !std::isfinite(p.Y()) || !std::isfinite(p.Z()))
            return {};
        directions[count++] = curve.Line().Direction();
    }
    if (count != result.corners.size())
        return {};
    for (std::size_t i = 0; i < count; ++i)
        if (std::abs(directions[i].Dot(directions[(i + 1) % count])) > 1.e-7)
            return {};
    return result;
}
using RankingFaceCorners = std::array<std::array<double, 3>, 4>;
RankingFaceCorners rankingFaceCorners(const BackgaugeRankingFace &face) {
    RankingFaceCorners result;
    std::transform(face.corners.begin(), face.corners.end(), result.begin(),
                   [](const auto &p) { return std::array{p.X(), p.Y(), p.Z()}; });
    std::sort(result.begin(), result.end());
    return result;
}
} // namespace
std::vector<BackgaugeRankingFace> backgaugeRankingFaces(const CadDocument &document,
                                                        const SheetLayout &layout,
                                                        std::stop_token stop) try {
    if (stop.stop_requested())
        return {};
    const auto &source = OcctDocumentAccess::shape(document);
    const auto &calculation = OcctDocumentAccess::simulationShape(document);
    const bool filled = !source.IsSame(calculation);
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(calculation, TopAbs_FACE, faces);
    TopTools_IndexedDataMapOfShapeListOfShape adjacent;
    TopExp::MapShapesAndAncestors(calculation, TopAbs_EDGE, TopAbs_FACE, adjacent);
    struct Owner {
        std::size_t wall;
        unsigned rails = 0;
    };
    const auto ambiguous = layout.walls.size();
    std::map<int, Owner> owners;
    for (std::size_t w = 0; w < layout.walls.size(); ++w) {
        const auto &wall = layout.walls[w];
        for (std::size_t side = 0; side < wall.faces.size(); ++side) {
            if (stop.stop_requested())
                return {};
            auto claim = [&](int id, unsigned rails) {
                auto &owner = owners.try_emplace(id, Owner{w}).first->second;
                if (owner.wall == w)
                    owner.rails |= rails;
                else
                    owner.wall = ambiguous;
            };
            const auto id = wall.faces[side];
            if (id == 0 || id > static_cast<std::size_t>(faces.Extent()))
                return {};
            const auto face = TopoDS::Face(faces(static_cast<int>(id)));
            claim(static_cast<int>(id), 4);
            for (BRepTools_WireExplorer it(BRepTools::OuterWire(face), face); it.More();
                 it.Next()) {
                const auto edge = adjacent.FindIndex(it.Current());
                if (!edge)
                    continue;
                for (const auto &other : adjacent.FindFromIndex(edge))
                    if (const int otherId = faces.FindIndex(other);
                        otherId && otherId != static_cast<int>(id))
                        claim(otherId, 1u << side);
            }
        }
    }
    // Filled calculation geometry must not create a new physical stop surface.
    std::set<RankingFaceCorners> visible;
    if (filled)
        for (TopExp_Explorer it(source, TopAbs_FACE); it.More(); it.Next()) {
            if (stop.stop_requested())
                return {};
            if (auto face = rectangularGaugeFace(TopoDS::Face(it.Current()), 0))
                visible.insert(rankingFaceCorners(*face));
        }
    constexpr std::size_t maximumGaugeReferences = 128;
    std::vector<BackgaugeRankingFace> result;
    for (const auto &[id, owner] : owners) {
        if (stop.stop_requested())
            return {};
        // Caps qualify only through the outer wire of both wall skins.
        if (owner.wall == ambiguous || (owner.rails < 4 && owner.rails != 3))
            continue;
        auto face = rectangularGaugeFace(TopoDS::Face(faces(id)), owner.wall);
        if (face && (!filled || visible.contains(rankingFaceCorners(*face)))) {
            if (result.size() == maximumGaugeReferences)
                return {};
            result.push_back(*face);
        }
    }
    return result;
} catch (const Standard_Failure &) {
    return {};
}
std::optional<core::GaugeReferenceKind>
backgaugeContactRank(std::span<const BackgaugeRankingFace> references,
                     std::span<const gp_Trsf> walls, const gp_Trsf &machine,
                     const core::PressTools &tools, double thickness, std::stop_token stop) try {
    if (!tools.backgauge)
        return {};
    auto setup = *tools.backgauge;
    setup.xMaxMm -= setup.retractMm;
    std::vector<core::GaugeContactPatch> patches;
    patches.reserve(references.size() * 2);
    for (const auto &face : references) {
        if (stop.stop_requested() || face.wall >= walls.size())
            return {};
        const auto toMachine = machine * walls[face.wall];
        if (face.outward.Transformed(toMachine).X() < 1. - 1.e-7)
            continue;
        std::array<gp_Pnt, 4> points;
        std::transform(face.corners.begin(), face.corners.end(), points.begin(),
                       [&](const auto &p) { return p.Transformed(toMachine); });
        const auto [low, high] = std::ranges::minmax(points, {}, &gp_Pnt::X);
        const auto [bottom, top] = std::ranges::minmax(points, {}, &gp_Pnt::Y);
        if (high.X() - low.X() > 1.e-6 || low.X() <= 0)
            continue;
        const auto kind = top.Y() - bottom.Y() <= thickness + 1.e-5
                              ? core::GaugeReferenceKind::StraightEdge
                              : core::GaugeReferenceKind::RightAngleWall;
        const auto yz = [&](std::size_t i) {
            return core::GaugePointYZ{points[i].Y(), points[i].Z()};
        };
        const double x = std::midpoint(low.X(), high.X());
        patches.push_back({x, {yz(0), yz(1), yz(2)}, kind});
        patches.push_back({x, {yz(0), yz(2), yz(3)}, kind});
    }
    // This is a soft contact hint. Exposure and collisions belong to the exact check.
    const auto candidates =
        core::backgaugeCandidates(patches, setup, thickness, tools.lengthMm / 2, stop);
    if (candidates.empty())
        return {};
    return candidates.front().kind;
} catch (const Standard_Failure &) {
    // An unavailable numerical hint leaves both sides in the search.
    return {};
}
std::optional<double> backgaugeInvariantSpan(const CadDocument &doc, std::stop_token stop) {
    const auto &bends = OcctDocumentAccess::simulationBends(doc).bends;
    if (bends.empty())
        return {};
    const auto axis = [](const auto &b) {
        return gp_Vec(gp_Pnt(b.axisStart.x, b.axisStart.y, b.axisStart.z),
                      gp_Pnt(b.axisEnd.x, b.axisEnd.y, b.axisEnd.z));
    };
    auto direction = axis(bends.front());
    if (direction.SquareMagnitude() < 1.e-12)
        return {};
    direction.Normalize();
    for (const auto &b : bends) {
        cancelled(stop);
        auto next = axis(b);
        if (next.SquareMagnitude() < 1.e-12 ||
            direction.Crossed(next.Normalized()).Magnitude() > 1.e-12)
            return {}; // Other bends can change projection along this axis.
    }
    gp_Trsf basis;
    basis.SetTransformation(gp_Ax3(gp_Pnt(), gp_Dir(direction)));
    const auto projected =
        BRepBuilderAPI_Transform(OcctDocumentAccess::shape(doc), basis, false).Shape();
    Bnd_Box bounds;
    BRepBndLib::AddOptimal(projected, bounds, false, true);
    cancelled(stop);
    if (bounds.IsVoid() || bounds.IsOpen())
        return {};
    return bounds.CornerMax().Z() - bounds.CornerMin().Z();
}
std::optional<std::string> backgaugeContactIssue(const PreviewFrame &frame,
                                                 const core::BackgaugeSetup &setup,
                                                 double thickness, double centre, double withdrawal,
                                                 bool filled, double tolerance,
                                                 std::stop_token stop, Statistics *stats) {
    const auto contacts = findContacts(frame, filled, thickness, centre, setup, stop, stats);
    for (const auto &p : contacts.candidates)
        if (p.xMm + withdrawal <= setup.xMaxMm && exposed(contacts.skin, p, tolerance, stats))
            return {};
    return "В начальном положении не найдены два физических контакта упора "
           "в заданных пределах X/R/Z с учётом отвода. Проверьте настройки упора.";
}
void prepareBackgauge(CadPreview &preview, double tolerance, std::stop_token stop,
                      Statistics *stats) {
    if (!preview.setup || !preview.setup->tools.backgauge || preview.frames.empty())
        return;
    const auto setup = *preview.setup->tools.backgauge;
    preview.gauging = application::BackgaugeReport{setup};
    const auto contacts =
        findContacts(preview.frames.front(), preview.filledCutouts, preview.geometry.thicknessMm,
                     preview.setup->tools.lengthMm / 2, setup, stop, stats);
    const auto &candidates = contacts.candidates;
    const auto prototype = candidates.empty() ? TopoDS_Shape{} : fingerBody(setup.fingerWidthMm);
    std::size_t hold = 0;
    bool movement = preview.frames.size() > 1 && setup.retractMm > 0;
    const bool usesPressStates = preview.motion.has_value() || preview.draft;
    const bool hasCompleteStates =
        usesPressStates && preview.states.size() == preview.frames.size();
    if (movement && usesPressStates) {
        const auto it =
            std::find_if(preview.states.begin(), preview.states.end(), [](const auto &s) {
                return s.phase == simulation::PressPhase::Bending &&
                       std::abs(s.section.angleRadians) < 1.e-8;
            });
        // A diagnostic prefix can end before the punch touches. Do not withdraw
        // an unheld sheet merely to complete that prefix.
        movement = hasCompleteStates && it != preview.states.end();
        if (movement)
            hold = static_cast<std::size_t>(it - preview.states.begin());
    }
    struct Pose {
        std::size_t source;
        double fraction;
    };
    std::vector<Pose> poses;
    for (std::size_t i = 0; i < preview.frames.size(); ++i) {
        poses.push_back({i, movement && i > hold ? 1. : 0.});
        if (movement && i == hold)
            for (unsigned j = 1; j <= 4; ++j)
                poses.push_back({i, j / 4.});
    }
    struct Trial {
        core::BackgaugePlacement placement;
        double withdrawal;
        std::array<std::vector<MachineDisplayComponent>, 5> bodies;
        std::vector<std::vector<MachineCollisionEvidence>> hits;
        std::size_t prefix = 0;
    };
    const auto checkPlacement = [&](const core::BackgaugePlacement &p, double withdrawal,
                                    std::size_t firstChanged = 0) {
        if (stats)
            ++stats->placementTrials;
        Trial trial{p, withdrawal, {}, {}, firstChanged};
        trial.hits.reserve(poses.size());
        trial.hits.resize(firstChanged);
        for (std::size_t j = 0; j < trial.bodies.size(); ++j) {
            auto shifted = p;
            shifted.xMm += withdrawal * static_cast<double>(j) / 4;
            trial.bodies[j] = fingers(shifted, setup, prototype);
        }
        RigidClearanceCache cache;
        for (auto i = firstChanged; i < poses.size(); ++i) {
            cancelled(stop);
            const auto pose = poses[i];
            auto frame = checkingFrame(preview.frames[pose.source]);
            const auto &bodies = trial.bodies[static_cast<std::size_t>(pose.fraction * 4)];
            frame.machine.insert(frame.machine.end(), bodies.begin(), bodies.end());
            trial.hits.push_back(checkGauges(frame, tolerance, stop, &cache, stats));
            if (!trial.hits.back().empty())
                break;
            ++trial.prefix;
        }
        return trial;
    };
    std::optional<Trial> chosen;
    std::optional<core::BackgaugePlacement> retry;
    for (const auto &p : candidates) {
        cancelled(stop);
        if ((movement && p.xMm + setup.retractMm > setup.xMaxMm) ||
            !exposed(contacts.skin, p, tolerance, stats))
            continue;
        auto trial = checkPlacement(p, movement ? setup.retractMm : 0);
        if (trial.prefix == poses.size()) {
            chosen = std::move(trial);
            break;
        }
        if (!retry && movement && hasCompleteStates) {
            const auto source = poses[trial.prefix].source;
            const auto &state = preview.states[source];
            if (source > hold && state.phase == simulation::PressPhase::Bending &&
                state.section.angleRadians > 1.e-8 &&
                std::ranges::all_of(trial.hits.back(), [](const auto &hit) {
                    return hit.pair.firstId == "sheet" &&
                           hit.pair.secondId.starts_with("backgauge-");
                }))
                retry = p;
        }
        if (!chosen || trial.prefix > chosen->prefix)
            chosen = std::move(trial);
    }
    const auto hasConflict = [](const auto &conflicts) {
        return std::ranges::any_of(conflicts, [](const auto &hit) { return bool(hit); });
    };
    if (chosen && chosen->prefix < poses.size() && retry && !hasConflict(preview.frameConflicts) &&
        !hasConflict(preview.machineConflicts)) {
        try {
            const auto distance =
                largerWithdrawal(preview, hold, *retry, setup, prototype, tolerance, stop);
            if (distance && clearWithdrawalSweep(preview.frames[hold], *retry, setup, *distance,
                                                 tolerance, stop, stats)) {
                // Both trials share every position through punch contact.
                auto trial = checkPlacement(*retry, *distance, hold + 1);
                if (trial.prefix == poses.size())
                    chosen = std::move(trial);
            }
        } catch (const Standard_Failure &) {
            cancelled(stop);
        } catch (const std::runtime_error &) {
            cancelled(stop);
        }
    }
    auto &report = *preview.gauging;
    if (!chosen) {
        report.detail =
            "Не найдены два доступных контакта заднего упора в заданных пределах "
            "с учётом отвода. Поиск ограничен прямыми наружными гранями и стенками 90°.";
        return;
    }
    const auto &placement = chosen->placement;
    report.placement = placement;
    report.appliedRetractionMm = chosen->withdrawal;
    report.addedRetractionPositions = movement ? 4 : 0;
    report.status = chosen->prefix == poses.size() ? application::BackgaugeStatus::Checked
                                                   : application::BackgaugeStatus::Collision;
    report.detail =
        "Упрощённые пальцы: отвод X после геометрического касания пуансона, затем гибка. "
        "Проверены подготовленные положения, включая 4 положения отвода. "
        "Непрерывное движение, физическое удержание и перенос детали не проверены. "
        "Координаты кинематические, не для ЧПУ.";
    if (!movement)
        report.detail =
            "Неподвижные упрощённые пальцы; проверены подготовленные положения. "
            "Отвод, физическое удержание и перенос не проверены. Координаты не для ЧПУ.";
    if (placement.kind == core::GaugeReferenceKind::StraightEdge)
        report.detail +=
            " Нижняя кромка рабочей площадки упора на 0,1 мм выше матрицы; лист не наклоняется.";
    auto oldFrames = std::move(preview.frames);
    auto oldStates = std::move(preview.states);
    auto oldConflicts = std::move(preview.machineConflicts);
    auto oldToolConflicts = std::move(preview.frameConflicts);
    const auto heldFrame = oldFrames[hold];
    preview.frames.reserve(poses.size());
    preview.machineConflicts.resize(poses.size());
    if (!oldToolConflicts.empty())
        preview.frameConflicts.resize(poses.size());
    RigidClearanceCache cache;
    for (std::size_t i = 0; i < poses.size(); ++i) {
        cancelled(stop);
        const auto pose = poses[i];
        auto frame = pose.source == hold && pose.fraction > 0 ? heldFrame
                                                              : std::move(oldFrames[pose.source]);
        if (!oldStates.empty())
            preview.states.push_back(oldStates[pose.source]);
        if (pose.source < oldConflicts.size())
            preview.machineConflicts[i] = oldConflicts[pose.source];
        if (pose.source < oldToolConflicts.size())
            preview.frameConflicts[i] = oldToolConflicts[pose.source];
        if (i == 0)
            for (const auto z : placement.contactZmm)
                frame.backgaugeContacts.emplace_back(placement.contactXmm, placement.contactYmm, z);
        const auto &bodies = chosen->bodies[static_cast<std::size_t>(pose.fraction * 4)];
        frame.machine.insert(frame.machine.end(), bodies.begin(), bodies.end());
        const auto hits = i < chosen->hits.size()
                              ? std::move(chosen->hits[i])
                              : checkGauges(checkingFrame(frame), tolerance, stop, &cache, stats);
        ++report.checkedPositions;
        if (!hits.empty()) {
            if (!preview.machineConflicts[i])
                preview.machineConflicts[i] = hits.front().pair;
            std::vector<CollisionEvidence> evidence;
            for (const auto &h : hits)
                evidence.push_back({h.pair.firstId, h.pair.secondId, h.overlap});
            auto previous = std::move(frame.collisionHighlights);
            buildCollisionHighlights(frame, evidence, preview.geometry.thicknessMm, stop);
            frame.collisionHighlights.insert(frame.collisionHighlights.end(), previous.begin(),
                                             previous.end());
        }
        preview.frames.push_back(std::move(frame));
    }
    // Prepared working bounds include the gauges, without fitting the whole press.
    expandBackgaugeEnvelope(preview);
}
void expandBackgaugeEnvelope(CadPreview &preview) {
    if (!preview.gauging || !preview.gauging->placement)
        return;
    const auto &placement = preview.gauging->placement;
    const auto &setup = preview.gauging->setup;
    preview.envelope.minimum.x = std::min(preview.envelope.minimum.x, placement->xMm);
    preview.envelope.maximum.x = std::max(
        preview.envelope.maximum.x, placement->xMm + preview.gauging->appliedRetractionMm + 150);
    preview.envelope.minimum.y = std::min(preview.envelope.minimum.y, placement->rMm - 50);
    preview.envelope.maximum.y = std::max(preview.envelope.maximum.y, placement->rMm + 25.5);
    preview.envelope.minimum.z =
        std::min(preview.envelope.minimum.z,
                 std::min(placement->zMm[0], placement->zMm[1]) - setup.fingerWidthMm / 2);
    preview.envelope.maximum.z =
        std::max(preview.envelope.maximum.z,
                 std::max(placement->zMm[0], placement->zMm[1]) + setup.fingerWidthMm / 2);
}
void truncateCollisionPreview(CadPreview &preview, std::size_t failed) {
    preview.frames.resize(failed + 1);
    if (!preview.states.empty())
        preview.states.resize(failed + 1);
    preview.machineConflicts.resize(failed + 1);
    if (!preview.frameConflicts.empty()) {
        preview.frameConflicts.resize(failed + 1);
        preview.conflict = preview.frameConflicts.back();
    }
    preview.retraction.reset();
    preview.sweep.Nullify();
}
} // namespace bending::cad
