#include "CrossBendCutouts.h"

#include <BOPAlgo_PaveFiller.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Curve.hxx>
#include <ShapeFix_Edge.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
#include <gp_Vec2d.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <vector>

namespace bending::cad {
namespace {
constexpr double angularTolerance = 1e-5;
constexpr std::size_t maximumHoles = 64;

struct Topology {
    TopTools_IndexedMapOfShape faces, edges;
    TopTools_IndexedDataMapOfShapeListOfShape adjacent;

    explicit Topology(const TopoDS_Shape &shape) {
        TopExp::MapShapes(shape, TopAbs_FACE, faces);
        TopExp::MapShapes(shape, TopAbs_EDGE, edges);
        TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, adjacent);
    }

    int other(const TopoDS_Edge &edge, int face) const {
        if (!adjacent.Contains(edge))
            return 0;
        const auto &owners = adjacent.FindFromKey(edge);
        if (owners.Extent() != 2)
            return 0;
        const int first = faces.FindIndex(owners.First()), second = faces.FindIndex(owners.Last());
        return first == face && second != face   ? second
               : second == face && first != face ? first
                                                 : 0;
    }

    bool seam(const TopoDS_Edge &edge, const TopoDS_Face &face) const {
        if (!adjacent.Contains(edge))
            return false;
        const auto &owners = adjacent.FindFromKey(edge);
        return owners.Extent() == 2 && owners.First().IsSame(face) && owners.Last().IsSame(face) &&
               BRep_Tool::IsClosed(edge, face);
    }
};

struct CylinderSide {
    int face;
    TopoDS_Edge edge;
    gp_Cylinder surface;
};

bool coaxial(const gp_Cylinder &a, const gp_Cylinder &b, double tolerance) {
    return a.Axis().Direction().IsParallel(b.Axis().Direction(), angularTolerance) &&
           gp_Lin(a.Axis()).Distance(b.Location()) <= tolerance;
}

int tangentFlange(const Topology &topology, const CylinderSide &side, double tolerance) {
    auto forward = TopoDS::Face(topology.faces(side.face));
    forward.Orientation(TopAbs_FORWARD);
    const auto outer = BRepTools::OuterWire(forward);
    if (outer.IsNull())
        return 0;
    const auto a = BRep_Tool::Pnt(TopExp::FirstVertex(side.edge));
    const auto b = BRep_Tool::Pnt(TopExp::LastVertex(side.edge));
    bool onOuter = false;
    int flange = 0;
    int fragments = 0;
    for (BRepTools_WireExplorer scan(outer, forward); scan.More(); scan.Next()) {
        const auto &edge = scan.Current();
        if (edge.IsSame(side.edge))
            onOuter = true;
        const BRepAdaptor_Curve curve(edge);
        if (curve.GetType() != GeomAbs_Line)
            continue;
        const auto line = curve.Line();
        if (!line.Direction().IsParallel(side.surface.Axis().Direction(), angularTolerance) ||
            line.Distance(a) > tolerance || line.Distance(b) > tolerance)
            continue;
        const auto other = topology.other(edge, side.face);
        if (other <= 0 || (flange && flange != other))
            return 0;
        const BRepAdaptor_Surface surface(TopoDS::Face(topology.faces(other)), false);
        if (surface.GetType() != GeomAbs_Plane)
            return 0;
        const auto plane = surface.Plane();
        if (!plane.Axis().Direction().IsNormal(side.surface.Axis().Direction(), angularTolerance) ||
            std::abs(plane.Distance(side.surface.Location()) - side.surface.Radius()) > tolerance)
            return 0;
        flange = other;
        ++fragments;
    }
    return onOuter && fragments >= 2 ? flange : 0;
}

struct Hole {
    std::array<std::pair<int, int>, 2> tangencies;
    std::array<TopoDS_Edge, 2> bendRims;
    std::set<int> walls;
    Bnd_Box bounds;
};

std::optional<Hole> enclosedHole(const Topology &topology, int seed, double tolerance) {
    const auto face = TopoDS::Face(topology.faces(seed));
    const BRepAdaptor_Surface seedSurface(face, false);
    const bool fullCylinder = seedSurface.GetType() == GeomAbs_Cylinder;
    const auto outer = BRepTools::OuterWire(face);
    if (outer.IsNull())
        return {};
    TopTools_IndexedMapOfShape edges, wires;
    TopExp::MapShapes(face, TopAbs_WIRE, wires);
    TopExp::MapShapes(outer, TopAbs_EDGE, edges);
    if (wires.Extent() != 1 || (fullCylinder ? edges.Extent() > 12 : edges.Extent() != 4))
        return {};
    std::vector<CylinderSide> neighbours;
    std::set<int> directFlanges;
    bool repeatedCylindricalNeighbour = false;
    for (int i = 1; i <= edges.Extent(); ++i) {
        const auto edge = TopoDS::Edge(edges(i));
        const int id = topology.other(edge, seed);
        if (fullCylinder && !id && topology.seam(edge, face))
            continue;
        if (id <= 0)
            return {};
        const BRepAdaptor_Surface surface(TopoDS::Face(topology.faces(id)), false);
        if (fullCylinder && surface.GetType() == GeomAbs_Plane) {
            directFlanges.insert(id);
            continue;
        }
        if (surface.GetType() != GeomAbs_Cylinder)
            return {};
        const bool seen = std::any_of(neighbours.begin(), neighbours.end(),
                                      [id](const auto &side) { return side.face == id; });
        if (fullCylinder && seen)
            return {};
        repeatedCylindricalNeighbour |= seen;
        neighbours.push_back({id, edge, surface.Cylinder()});
    }
    if (fullCylinder && (neighbours.size() != 2 || directFlanges.size() != 2))
        return {};
    // The pair of different radii forms the bend. The other edges lead to the drill wall.
    std::optional<Hole> matched;
    for (std::size_t i = 0; i < neighbours.size(); ++i) {
        for (std::size_t j = i + 1; j < neighbours.size(); ++j) {
            const auto &a = neighbours[i], &b = neighbours[j];
            const double thickness = std::abs(a.surface.Radius() - b.surface.Radius());
            if (thickness <= 20 * tolerance || !coaxial(a.surface, b.surface, tolerance))
                continue;
            const auto first = tangentFlange(topology, a, tolerance);
            const auto second = tangentFlange(topology, b, tolerance);
            if (!first || !second || first == second)
                continue;
            const auto planeA = BRepAdaptor_Surface(TopoDS::Face(topology.faces(first))).Plane();
            const auto planeB = BRepAdaptor_Surface(TopoDS::Face(topology.faces(second))).Plane();
            if (!planeA.Axis().Direction().IsParallel(planeB.Axis().Direction(),
                                                      angularTolerance) ||
                std::abs(planeA.Distance(planeB.Location()) - thickness) > tolerance)
                continue;
            std::vector<int> pending;
            for (std::size_t k = 0; k < neighbours.size(); ++k)
                if (k != i && k != j)
                    pending.push_back(neighbours[k].face);
            // Both junction edges of the blend can belong to one cylindrical drill face.
            const bool singleDrillWall = !fullCylinder && pending.front() == pending.back();
            if (repeatedCylindricalNeighbour != singleDrillWall)
                continue;
            if (singleDrillWall && (pending.front() == a.face || pending.front() == b.face))
                continue;
            // Periodic drill walls may have a different number of fragments after STEP
            // exchange. Walk the full connected boundary and cap the number of faces.
            const std::size_t maximumWalls = singleDrillWall ? 2 : 4;
            const auto drill =
                fullCylinder
                    ? seedSurface.Cylinder()
                    : BRepAdaptor_Surface(TopoDS::Face(topology.faces(pending.front()))).Cylinder();
            if (!drill.Axis().Direction().IsParallel(planeA.Axis().Direction(), angularTolerance))
                continue;
            const std::set<int> hosts{a.face, first, b.face, second};
            std::set<int> observed;
            Hole result{{{{a.face, first}, {b.face, second}}}, {a.edge, b.edge}, {seed}, {}};
            if (a.surface.Radius() > b.surface.Radius()) {
                std::swap(result.tangencies[0], result.tangencies[1]);
                std::swap(result.bendRims[0], result.bendRims[1]);
            }
            bool valid = true;
            for (std::size_t cursor = 0; cursor < pending.size() && valid; ++cursor) {
                const auto id = pending[cursor];
                if (!result.walls.insert(id).second)
                    continue;
                if (result.walls.size() > maximumWalls) {
                    valid = false;
                    break;
                }
                const auto wall = TopoDS::Face(topology.faces(id));
                const BRepAdaptor_Surface surface(wall, false);
                if (surface.GetType() != GeomAbs_Cylinder ||
                    !coaxial(drill, surface.Cylinder(), tolerance) ||
                    std::abs(drill.Radius() - surface.Cylinder().Radius()) > tolerance) {
                    valid = false;
                    break;
                }
                TopTools_IndexedMapOfShape cutEdges;
                TopExp::MapShapes(wall, TopAbs_EDGE, cutEdges);
                for (int n = 1; n <= cutEdges.Extent(); ++n) {
                    const auto edge = TopoDS::Edge(cutEdges(n));
                    const auto next = topology.other(edge, id);
                    if (singleDrillWall && !next && topology.seam(edge, wall))
                        continue;
                    if (next <= 0) {
                        valid = false;
                        break;
                    }
                    if (hosts.contains(next))
                        observed.insert(next);
                    else if (!result.walls.contains(next))
                        pending.push_back(next);
                }
            }
            if (!valid || (fullCylinder ? directFlanges != std::set<int>{first, second}
                                        : !observed.contains(first) || !observed.contains(second) ||
                                              (singleDrillWall && observed.size() != 2)))
                continue;
            for (const int wall : result.walls)
                BRepBndLib::AddOptimal(topology.faces(wall), result.bounds, false, false);
            if (matched)
                return {};
            matched = std::move(result);
        }
    }
    return matched;
}

struct Patch {
    std::vector<TopoDS_Edge> retained;
    std::vector<TopoDS_Wire> innerWires;
    TopoDS_Edge rail;
    TopoDS_Vertex first, last;
};

std::optional<Patch> patchFor(const Topology &topology, int host, int partner,
                              const std::set<int> &removed) {
    const auto original = TopoDS::Face(topology.faces(host));
    auto forward = original;
    forward.Orientation(TopAbs_FORWARD);
    const auto outer = BRepTools::OuterWire(forward);
    if (outer.IsNull())
        return {};
    std::vector<TopoDS_Wire> innerWires;
    for (TopoDS_Iterator scan(forward); scan.More(); scan.Next()) {
        if (scan.Value().ShapeType() != TopAbs_WIRE)
            return {};
        const auto wire = TopoDS::Wire(scan.Value());
        if (wire.IsSame(outer))
            continue;
        for (TopoDS_Iterator edges(wire); edges.More(); edges.Next()) {
            const auto other = topology.other(TopoDS::Edge(edges.Value()), host);
            if (!other || other == partner || removed.contains(other))
                return {};
        }
        innerWires.push_back(wire);
    }
    std::vector<std::pair<TopoDS_Edge, bool>> ordered;
    TopoDS_Edge rail;
    for (BRepTools_WireExplorer scan(outer, forward); scan.More(); scan.Next()) {
        const auto &edge = scan.Current();
        const int other = topology.other(edge, host);
        if (!other)
            return {};
        if (other == partner && rail.IsNull())
            rail = edge;
        ordered.emplace_back(edge, other == partner || removed.contains(other));
    }
    TopTools_IndexedMapOfShape outerEdges;
    TopExp::MapShapes(outer, TopAbs_EDGE, outerEdges);
    if (rail.IsNull() || ordered.size() < 4 || ordered.size() > 512 ||
        ordered.size() != static_cast<std::size_t>(outerEdges.Extent()))
        return {};
    // The section replaced by a single tangent is one contiguous path.
    auto start = ordered.end();
    int transitions = 0;
    bool previous = ordered.back().second;
    for (auto item = ordered.begin(); item != ordered.end(); ++item) {
        if (item->second && !previous) {
            start = item;
            ++transitions;
        }
        previous = item->second;
    }
    if (transitions != 1)
        return {};
    std::rotate(ordered.begin(), start, ordered.end());
    const auto retained =
        std::find_if(ordered.begin(), ordered.end(), [](const auto &item) { return !item.second; });
    if (retained == ordered.end() || std::distance(retained, ordered.end()) < 2)
        return {};
    Patch result{{},
                 std::move(innerWires),
                 rail,
                 TopExp::FirstVertex(ordered.front().first, Standard_True),
                 TopExp::LastVertex(std::prev(retained)->first, Standard_True)};
    for (auto item = retained; item != ordered.end(); ++item)
        result.retained.push_back(item->first);
    return result;
}

bool addBridgePCurve(const TopoDS_Edge &bridge, const TopoDS_Face &face, const TopoDS_Edge &rail,
                     double tolerance) {
    ShapeFix_Edge fix;
    fix.FixAddPCurve(bridge, face, Standard_False, tolerance);
    double low = 0, high = 0;
    const auto curve = BRep_Tool::CurveOnSurface(bridge, face, low, high);
    if (curve.IsNull())
        return false;
    const BRepAdaptor_Surface surface(face, false);
    if (surface.GetType() != GeomAbs_Cylinder)
        return true;

    // At a periodic seam the new line can project onto the opposite UV branch.
    // Keep the branch used by the original tangent segment on this face.
    double railLow = 0, railHigh = 0;
    const auto reference = BRep_Tool::CurveOnSurface(rail, face, railLow, railHigh);
    if (reference.IsNull())
        return false;
    const double period = surface.UPeriod();
    const double referenceU = reference->Value(railLow).X();
    const double delta = referenceU - curve->Value(low).X();
    const double shift = period * std::round(delta / period);
    const double radius = surface.Cylinder().Radius();
    if (std::abs(delta - shift) * radius > tolerance ||
        std::abs(referenceU - curve->Value(high).X() - shift) * radius > tolerance)
        return false;
    if (shift != 0) {
        const auto shifted = Handle(Geom2d_Curve)::DownCast(curve->Translated(gp_Vec2d(shift, 0)));
        BRep_Builder().UpdateEdge(bridge, shifted, face, BRep_Tool::Tolerance(bridge));
    }
    return true;
}

double volume(const TopoDS_Shape &shape) {
    GProp_GProps properties;
    BRepGProp::VolumeProperties(shape, properties, 1.e-8);
    return std::abs(properties.Mass());
}

bool contains(const Bnd_Box &outer, const Bnd_Box &inner, double tolerance) {
    if (outer.IsVoid() || inner.IsVoid())
        return false;
    const auto a = outer.CornerMin(), b = outer.CornerMax();
    const auto c = inner.CornerMin(), d = inner.CornerMax();
    return c.X() >= a.X() - tolerance && c.Y() >= a.Y() - tolerance && c.Z() >= a.Z() - tolerance &&
           d.X() <= b.X() + tolerance && d.Y() <= b.Y() + tolerance && d.Z() <= b.Z() + tolerance;
}

std::vector<TopoDS_Solid> verifiedPlugs(const TopoDS_Shape &source, const TopoDS_Shape &repaired,
                                        const std::vector<Hole> &holes, double tolerance,
                                        std::stop_token stop) {
    Bnd_Box originalBox, repairedBox;
    BRepBndLib::AddOptimal(source, originalBox, false, false);
    BRepBndLib::AddOptimal(repaired, repairedBox, false, false);
    if (!contains(originalBox, repairedBox, tolerance) ||
        !contains(repairedBox, originalBox, tolerance) || stop.stop_requested())
        return {};
    TopTools_ListOfShape originals, repairs, inputs;
    originals.Append(source);
    repairs.Append(repaired);
    inputs.Append(source);
    inputs.Append(repaired);
    BOPAlgo_PaveFiller filler;
    filler.SetArguments(inputs);
    filler.SetNonDestructive(true);
    filler.Perform();
    if (filler.HasErrors() || stop.stop_requested())
        return {};
    BRepAlgoAPI_Cut missing(filler);
    missing.SetArguments(originals);
    missing.SetTools(repairs);
    missing.SetNonDestructive(true);
    missing.Build();
    if (!missing.IsDone() || missing.HasErrors() || stop.stop_requested() ||
        !BRepCheck_Analyzer(missing.Shape()).IsValid())
        return {};
    TopTools_IndexedMapOfShape lost;
    TopExp::MapShapes(missing.Shape(), TopAbs_SOLID, lost);
    if (lost.Extent() != 0)
        return {};
    BRepAlgoAPI_Cut added(filler);
    added.SetArguments(repairs);
    added.SetTools(originals);
    added.SetNonDestructive(true);
    added.Build();
    if (!added.IsDone() || added.HasErrors() || stop.stop_requested() ||
        !BRepCheck_Analyzer(added.Shape()).IsValid())
        return {};
    TopTools_IndexedMapOfShape plugs;
    TopExp::MapShapes(added.Shape(), TopAbs_SOLID, plugs);
    if (static_cast<std::size_t>(plugs.Extent()) != holes.size())
        return {};
    std::vector<TopoDS_Solid> matched(holes.size());
    double addedVolume = 0;
    for (int i = 1; i <= plugs.Extent(); ++i) {
        if (stop.stop_requested())
            return {};
        Bnd_Box box;
        BRepBndLib::AddOptimal(plugs(i), box, false, false);
        const auto amount = volume(plugs(i));
        if (!std::isfinite(amount) || amount <= 1.e-6)
            return {};
        addedVolume += amount;
        int local = -1;
        for (std::size_t h = 0; h < holes.size(); ++h) {
            if (contains(holes[h].bounds, box, tolerance)) {
                if (local >= 0 || !matched[h].IsNull())
                    return {};
                local = static_cast<int>(h);
            }
        }
        if (local < 0)
            return {};
        matched[static_cast<std::size_t>(local)] = TopoDS::Solid(plugs(i));
    }
    GProp_GProps properties;
    BRepGProp::SurfaceProperties(source, properties);
    const double originalVolume = volume(source), repairedVolume = volume(repaired);
    const double budget = std::max(originalVolume * 1e-8, properties.Mass() * tolerance * 2);
    if (stop.stop_requested() || !std::isfinite(originalVolume) || !std::isfinite(repairedVolume) ||
        !std::isfinite(addedVolume) || !std::isfinite(budget) || repairedVolume <= originalVolume ||
        std::abs(repairedVolume - originalVolume - addedVolume) > budget)
        return {};
    return matched;
}

CrossBendOpening describeOpening(const Topology &topology, const Hole &hole, TopoDS_Solid plug) {
    CrossBendOpening result;
    result.plug = std::move(plug);
    result.bendRims = hole.bendRims;
    for (std::size_t i = 0; i < hole.tangencies.size(); ++i) {
        const auto [bend, flange] = hole.tangencies[i];
        result.bendSkins[i] = TopoDS::Face(topology.faces(bend));
        result.flangeSkins[i] = TopoDS::Face(topology.faces(flange));
    }
    for (const int index : hole.walls) {
        const auto wall = TopoDS::Face(topology.faces(index));
        result.cutWalls.push_back(wall);
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(wall, TopAbs_EDGE, edges);
        for (int i = 1; i <= edges.Extent(); ++i) {
            const auto edge = TopoDS::Edge(edges(i));
            const int host = topology.other(edge, index);
            for (std::size_t skin = 0; skin < hole.tangencies.size(); ++skin) {
                if (host == hole.tangencies[skin].second)
                    result.flangeRims[skin].push_back(edge);
            }
        }
    }
    return result;
}
} // namespace

CrossBendCutouts prepareCrossBendCutouts(const TopoDS_Shape &source, double tolerance,
                                         std::stop_token stop, bool repair) {
    if (source.IsNull() || stop.stop_requested() || !(tolerance > 0) || tolerance > .01)
        return {};
    try {
        TopTools_IndexedMapOfShape solids;
        TopExp::MapShapes(source, TopAbs_SOLID, solids);
        if (solids.Extent() != 1)
            return {};
        const Topology topology(source);
        if (topology.faces.Extent() > 4096 || topology.edges.Extent() > 16384)
            return {};
        std::vector<Hole> holes;
        std::set<int> removed;
        std::map<int, int> partners;
        for (int id = 1; id <= topology.faces.Extent(); ++id) {
            if (stop.stop_requested())
                return {};
            const BRepAdaptor_Surface surface(TopoDS::Face(topology.faces(id)), false);
            if (surface.GetType() != GeomAbs_BSplineSurface &&
                surface.GetType() != GeomAbs_Cylinder)
                continue;
            auto hole = enclosedHole(topology, id, tolerance);
            if (!hole)
                continue;
            for (const auto &[bend, flange] : hole->tangencies) {
                if ((partners.contains(bend) && partners.at(bend) != flange) ||
                    (partners.contains(flange) && partners.at(flange) != bend))
                    return {};
                partners[bend] = flange;
                partners[flange] = bend;
            }
            for (const int wall : hole->walls)
                if (!removed.insert(wall).second)
                    return {};
            if (holes.size() >= maximumHoles)
                return {};
            holes.push_back(std::move(*hole));
        }
        if (holes.empty())
            return {};
        std::map<int, Patch> patches;
        for (const auto &[host, partner] : partners) {
            auto patch = patchFor(topology, host, partner, removed);
            if (!patch)
                return {};
            patches.emplace(host, std::move(*patch));
        }
        for (const auto &[id, patch] : patches) {
            if (stop.stop_requested())
                return {};
            const auto &paired = patches.at(partners.at(id));
            if ((!patch.first.IsSame(paired.last) || !patch.last.IsSame(paired.first)) &&
                (!patch.first.IsSame(paired.first) || !patch.last.IsSame(paired.last)))
                return {};
        }
        CrossBendCutouts result{{}, holes.size(), {}};
        if (stop.stop_requested())
            return {};
        if (!repair)
            return result;

        BRepBuilderAPI_Copy copy(source, true, false);
        BRepBuilderAPI_Sewing sew(tolerance);
        std::map<int, TopoDS_Edge> bridges;
        BRep_Builder builder;
        for (int id = 1; id <= topology.faces.Extent(); ++id) {
            if (stop.stop_requested())
                return {};
            if (removed.contains(id))
                continue;
            auto face = TopoDS::Face(copy.ModifiedShape(topology.faces(id)));
            if (const auto found = patches.find(id); found != patches.end()) {
                const auto &patch = found->second;
                const auto first = TopoDS::Vertex(copy.ModifiedShape(patch.first));
                const auto last = TopoDS::Vertex(copy.ModifiedShape(patch.last));
                auto &bridge = bridges[std::min(id, partners.at(id))];
                if (bridge.IsNull())
                    bridge = BRepBuilderAPI_MakeEdge(first, last).Edge();
                const auto rail = TopoDS::Edge(copy.ModifiedShape(patch.rail));
                if (!addBridgePCurve(bridge, face, rail, tolerance))
                    return result;
                auto oriented = bridge;
                if (!TopExp::FirstVertex(oriented, Standard_True).IsSame(first))
                    oriented.Reverse();
                TopoDS_Wire wire;
                builder.MakeWire(wire);
                builder.Add(wire, oriented);
                for (const auto &edge : patch.retained) {
                    auto copied = TopoDS::Edge(copy.ModifiedShape(edge));
                    copied.Orientation(edge.Orientation());
                    builder.Add(wire, copied);
                }
                TopLoc_Location location;
                const auto surface = BRep_Tool::Surface(face, location);
                TopoDS_Face reformed;
                builder.MakeFace(reformed, surface, location, BRep_Tool::Tolerance(face));
                builder.Add(reformed, wire);
                for (const auto &inner : patch.innerWires) {
                    auto copied = TopoDS::Wire(copy.ModifiedShape(inner));
                    copied.Orientation(inner.Orientation());
                    builder.Add(reformed, copied);
                }
                reformed.Orientation(face.Orientation());
                if (!BRepCheck_Analyzer(reformed).IsValid())
                    return result;
                face = reformed;
            }
            sew.Add(face);
        }
        sew.Perform();
        TopTools_IndexedMapOfShape shells;
        TopExp::MapShapes(sew.SewedShape(), TopAbs_SHELL, shells);
        if (stop.stop_requested() || shells.Extent() != 1 || sew.NbFreeEdges() != 0)
            return result;
        auto solid = BRepBuilderAPI_MakeSolid(TopoDS::Shell(shells(1))).Solid();
        if (!BRepLib::OrientClosedSolid(solid) || !BRepCheck_Analyzer(solid).IsValid())
            return result;
        auto plugs = verifiedPlugs(source, solid, holes, tolerance, stop);
        if (plugs.empty())
            return result;
        result.shape = std::move(solid);
        result.openings.reserve(holes.size());
        for (std::size_t i = 0; i < holes.size(); ++i) {
            if (stop.stop_requested())
                return {};
            result.openings.push_back(describeOpening(topology, holes[i], std::move(plugs[i])));
        }
        return result;
    } catch (const Standard_Failure &) {
        return {};
    }
}
} // namespace bending::cad
