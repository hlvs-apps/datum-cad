// The volume a solid passes through on a straight move, with the solid's own surfaces.
//
// Move a solid along +z by `travel`. Over every point of the plane below, the space it passes
// through reaches from the lowest place of the solid there to its highest place plus the travel (as
// long as the travel closes every gap the solid has along z). So its boundary is known without a
// single boolean:
//
//   - what is seen of the solid from below, where it is;
//   - what is seen of it from above, moved up by the travel;
//   - upright walls where one of the two ends or jumps: at the outline, and where a part of the
//     solid stands in front of another.
//
// The seen parts lie on the solid's own surfaces, untouched: a B-spline face stays that B-spline
// face, with a new border. A wall is ruled along z over its border curve: a plane, a cylinder or a
// B-spline of degree one along z. Nothing is triangulated in the result. (A mesh of the solid is
// made, but only to know where to start looking for points on the exact surfaces.)
//
// The steps, one header each:
//
//   sweep_source.h  The curves where what is seen can change: the solid's edges, and the folds of
//                   its faces, where the normal is horizontal. A fold is split at its cusps.
//   sweep_map.h     These curves seen along z, cut at their crossings: a map of the plane. For
//   every
//                   region of the map, the faces above it in order.
//   sweep_chains.h  Which stretches of the curves are borders of what is seen from below, from
//   above
//                   or of both, joined to chains from one branching point to the next.
//   sweep_fit.h     For each chain the exact points on the surfaces to its left and right, and the
//                   curves and parameter curves through them (to 2e-5 mm).
//   sweep_solid.h   Faces, walls and their edges, each edge shared by its two faces.
//   sweep_check.h   The result against the part, at places all over both.
//
// With a clearance the part is grown first (sweep_grow.h): a sweep of a larger part, nothing else.
//
// Where a surface stands nearly upright, a step of 1e-8 mm sideways can be a tenth of a millimetre
// in height. Several curves then run into each other in the map though they are far apart in space.
// Which of them come out as one depends on how close points are taken as one. So a sweep that does
// not come out as a valid solid is made again with another such distance; it never passes
// unchecked.

#include "src/sweep_volume.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Ax3.hxx>
#include <gp_Trsf.hxx>

#include "src/sweep_check.h"
#include "src/sweep_grow.h"

namespace datum_occt {

namespace {

constexpr size_t MANY = 6000000;  // places on the curves of a scan

struct Source {
  TopoDS_Shape shape;
  bool grown = false;  // by sweep_grow.h: its faces may fold over themselves
};

// The kernel's own offset.
TopoDS_Shape offset(const TopoDS_Shape& solid, double by) {
  BRepOffsetAPI_MakeOffsetShape make;
  make.PerformByJoin(solid, by, 1.0e-3, BRepOffset_Skin, false, false, GeomAbs_Arc);
  make.Build();
  if (!make.IsDone() || make.Shape().IsNull()) return {};
  const TopoDS_Shape r = make.Shape();
  if (!TopExp_Explorer(r, TopAbs_SOLID).More() || !BRepCheck_Analyzer(r).IsValid()) return {};
  GProp_GProps was, is;
  BRepGProp::VolumeProperties(solid, was);
  BRepGProp::VolumeProperties(r, is);
  if (!(is.Mass() > was.Mass())) return {};
  return r;
}

// What the border of a face without a mesh encloses in the meshes of its neighbours (mm2). Between
// two arcs that are one straight line there, nothing is missing.
double hole(const TopoDS_Face& face, const TopTools_IndexedDataMapOfShapeListOfShape& around) {
  gp_XYZ area(0, 0, 0);
  for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
    const TopoDS_Edge edge = TopoDS::Edge(e.Current());
    if (BRep_Tool::Degenerated(edge)) continue;
    bool found = false;
    for (const TopoDS_Shape& f : around.FindFromKey(edge)) {
      TopLoc_Location at;
      const auto t = BRep_Tool::Triangulation(TopoDS::Face(f), at);
      const auto p = t.IsNull() ? Handle(Poly_PolygonOnTriangulation)()
                                : BRep_Tool::PolygonOnTriangulation(edge, t, at);
      if (p.IsNull()) continue;
      const double way = edge.Orientation() == TopAbs_REVERSED ? -1 : 1;
      for (int i = 1; i < p->NbNodes(); i++)
        area += t->Node(p->Node(i)).XYZ().Crossed(t->Node(p->Node(i + 1)).XYZ()) * way;
      found = true;
      break;
    }
    if (!found) return 1e300;
  }
  return area.Modulus() / 2;
}

// Whether the mesh of the solid is closed: splinters can be valid and still be of no use.
bool meshes(const TopoDS_Shape& s) {
  TopTools_IndexedDataMapOfShapeListOfShape around;
  TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, around);
  bool all = false;
  for (const double angle : {0.5, 0.2}) {
    BRepMesh_IncrementalMesh mesh(s, 0.05, false, angle, false);
    all = true;
    for (TopExp_Explorer f(s, TopAbs_FACE); f.More() && all; f.Next()) {
      TopLoc_Location at;
      const TopoDS_Face face = TopoDS::Face(f.Current());
      all = !BRep_Tool::Triangulation(face, at).IsNull() || hole(face, around) < 1e-5;
    }
    BRepTools::Clean(s);
    if (all) break;
  }
  return all;
}

struct Attempt {
  double snap;    // how close is one place
  bool spread;    // how tangent curves are kept in order
  size_t places;  // give up beyond that many
};

// A part to sweep and what is left to try with it.
struct Trial {
  TopoDS_Shape source;  // seen along the move, which is +z
  bool grown = false, few = false;
  double loose = 0;
  std::vector<Attempt> left;
};

// The part seen along the move.
Trial trial(const Source& part, const gp_Trsf* turn) {
  Trial t;
  t.source = turn ? BRepBuilderAPI_Transform(part.shape, *turn, true).Shape() : part.shape;
  t.grown = part.grown;
  // The kernel calls a solid valid however loose an edge says it is. What the source leaves loose
  // cannot be tighter here; beyond that a loose place is a wrong one.
  t.loose = std::max(5e-3, 4 * sweep::loosest(t.source));
  // Which way of keeping tangent curves in order goes first. Spreading them is the exact one, but
  // it looks for company along every curve: not first for a scan.
  int faces = 0;
  for (TopExp_Explorer f(t.source, TopAbs_FACE); f.More(); f.Next()) faces++;
  t.few = faces <= 1000;
  // Grown patches meet only as exactly as they are fitted: there the finer distance does better.
  const std::array<double, 5> snaps = part.grown
                                          ? std::array<double, 5>{1e-9, 1e-8, 3e-8, 1e-7, 1e-6}
                                          : std::array<double, 5>{1e-8, 1e-9, 3e-8, 1e-7, 1e-6};
  // Two curves that nearly coincide, such as a rounding's edge and its outline, can take 100,000
  // places to tell apart at the finest distance and none at a coarser one. So all are tried with
  // few places first.
  for (const double snap : snaps)
    for (const bool spread : {t.few, !t.few})
      t.left.push_back({snap, spread, t.few ? 40000u : MANY});
  return t;
}

// The next `count` attempts; nothing if none comes out, and `why`.
TopoDS_Shape attempt(Trial& t, size_t count, double travel, int threads, std::string& why) {
  for (; count > 0 && !t.left.empty(); count--) {
    const Attempt now = t.left.front();
    t.left.erase(t.left.begin());
    try {
      sweep::Sweeper sweeper;
      sweeper.options_.snap = now.snap;
      sweeper.options_.spread = now.spread;
      sweeper.options_.places = now.places;
      sweeper.options_.threads = threads;
      sweeper.options_.grown = t.grown;
      TopoDS_Shape result = sweeper.run(t.source, travel);
      if (!sweep::settle(result)) {
        why = "the result is not a valid solid";
        continue;
      }
      if (sweep::loosest(result) > t.loose) {
        why = "an edge of the result does not lie on its faces";
        continue;
      }
      if (const std::string d = sweep::difference(sweeper, result, travel); !d.empty()) {
        why = d;
        continue;
      }
      BRepTools::Clean(result);
      if (t.few && !meshes(result)) {
        why = "a face of the result cannot be meshed";
        continue;
      }
      return result;
    } catch (const sweep::Gap& gap) {
      char text[160];
      std::snprintf(
          text, sizeof text,
          "the part has a gap of %.4g mm along the move; it must travel at least that far",
          gap.width);
      throw std::runtime_error(text);
    } catch (const sweep::TooFine& e) {
      why = e.what();
      if (now.places < MANY) t.left.push_back({now.snap, now.spread, MANY});
    } catch (const sweep::Unusable& e) {
      why = e.what();
      t.left.clear();
    } catch (const Standard_Failure& e) {
      why = e.GetMessageString();
    } catch (const std::exception& e) {
      why = e.what();
    }
  }
  return {};
}

}  // namespace

TopoDS_Shape sweep_volume(const TopoDS_Shape& solid, const gp_Dir& direction, double travel,
                          double clearance) {
  const int threads = static_cast<int>(std::clamp(std::thread::hardware_concurrency(), 1u, 16u));
  std::vector<std::function<Source()>> ways;
  size_t last = size_t(-1);  // the way that is not tried before the others are through
  if (!(clearance > 0.0)) {
    ways.push_back([&] { return Source{solid, false}; });
  } else {
    auto kernel = [&] { return Source{offset(solid, clearance), false}; };
    auto exact = [&] { return Source{sweep::Grower(solid, clearance, threads).grow(), true}; };
    // Seen along a flat side a round border runs into it without an angle. Splines, a hair off, can
    // come through where a true torus does not.
    auto splines = [&] {
      return Source{sweep::Grower(solid, clearance, threads, true).grow(), true};
    };
    int faces = 0;
    for (TopExp_Explorer f(solid, TopAbs_FACE); f.More(); f.Next()) faces++;
    ways.push_back(exact);
    if (faces <= 1000) ways.push_back(splines);
    if (faces <= 300) {  // it can take minutes: only when nothing else is left
      ways.push_back(kernel);
      last = ways.size() - 1;
    }
  }
  // Look along the move: turn it onto +z, and the result back.
  gp_Trsf turn;
  const bool turned = direction.Z() < 1.0 - 1e-15;
  if (turned) turn.SetTransformation(gp_Ax3(gp::Origin(), direction));
  std::string cannot, why;
  std::vector<Trial> trials(ways.size());
  // What fails with one distance mostly fails with the next: go through the ways before that.
  for (const size_t count : {size_t(2), size_t(-1)})
    for (size_t i = 0; i < ways.size(); i++) {
      if (i == last && count == 2) continue;
      if (count == 2 || i == last) try {
          if (const Source part = ways[i](); !part.shape.IsNull())
            trials[i] = trial(part, turned ? &turn : nullptr);
        } catch (const std::runtime_error& e) {
          cannot = e.what();
        } catch (const Standard_Failure& e) {
          cannot = e.GetMessageString();
        }
      std::string here;
      TopoDS_Shape r = attempt(trials[i], count, travel, threads, here);
      if (!r.IsNull())
        return turned ? BRepBuilderAPI_Transform(r, turn.Inverted(), true).Shape() : r;
      if (why.empty()) why = here;
    }
  if (why.empty())
    throw std::runtime_error("the clearance cannot be added to this part: " + cannot);
  throw std::runtime_error("the swept volume could not be built exactly: " + why);
}

}  // namespace datum_occt
