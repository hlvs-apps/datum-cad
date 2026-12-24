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

#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Ax3.hxx>
#include <gp_Trsf.hxx>

#include "src/sweep_check.h"
#include "src/sweep_grow.h"

namespace datum_occt {

namespace {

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

// Whether every face gets a mesh: splinters can be valid and still be of no use.
bool meshes(const TopoDS_Shape& s) {
  BRepMesh_IncrementalMesh mesh(s, 0.1, false, 0.5, false);
  bool all = true;
  for (TopExp_Explorer f(s, TopAbs_FACE); f.More() && all; f.Next()) {
    TopLoc_Location at;
    all = !BRep_Tool::Triangulation(TopoDS::Face(f.Current()), at).IsNull();
  }
  BRepTools::Clean(s);
  return all;
}

// `part` swept, or why it could not be.
TopoDS_Shape sweep_part(const Source& part, const gp_Dir& direction, double travel, int threads,
                        std::string& why) {
  // Look along the move: turn it onto +z, and the result back.
  gp_Trsf turn;
  const bool turned = direction.Z() < 1.0 - 1e-15;
  if (turned) turn.SetTransformation(gp_Ax3(gp::Origin(), direction));
  const TopoDS_Shape source =
      turned ? BRepBuilderAPI_Transform(part.shape, turn, true).Shape() : part.shape;

  // The kernel calls a solid valid however loose an edge says it is. What the source leaves loose
  // cannot be tighter here; beyond that a loose place is a wrong one.
  const double loose = std::max(5e-3, 4 * sweep::loosest(source));
  // Which way of keeping tangent curves in order goes first. Spreading them is the exact one, but
  // it looks for company along every curve: not first for a scan.
  int faces = 0;
  for (TopExp_Explorer f(source, TopAbs_FACE); f.More(); f.Next()) faces++;
  const bool few = faces <= 1000;
  // Grown patches meet only as exactly as they are fitted: there the finer distance does better.
  const std::array<double, 5> snaps = part.grown
                                          ? std::array<double, 5>{1e-9, 1e-8, 3e-8, 1e-7, 1e-6}
                                          : std::array<double, 5>{1e-8, 1e-9, 3e-8, 1e-7, 1e-6};
  // Two curves that nearly coincide, such as a rounding's edge and its outline, can take 100,000
  // places to tell apart at the finest distance and none at a coarser one. So all are tried with
  // few places first.
  struct Attempt {
    double snap;
    bool spread;
    size_t places;
  };
  std::vector<Attempt> attempts;
  for (const double snap : snaps)
    for (const bool spread : {few, !few})
      attempts.push_back({snap, spread, few ? 40000u : 6000000u});
  for (size_t i = 0; i < attempts.size(); i++) {
    try {
      sweep::Sweeper sweeper;
      sweeper.options_.snap = attempts[i].snap;
      sweeper.options_.spread = attempts[i].spread;
      sweeper.options_.places = attempts[i].places;
      sweeper.options_.threads = threads;
      sweeper.options_.grown = part.grown;
      TopoDS_Shape result = sweeper.run(source, travel);
      if (!sweep::settle(result)) {
        why = "the result is not a valid solid";
        continue;
      }
      if (sweep::loosest(result) > loose) {
        why = "an edge of the result does not lie on its faces";
        continue;
      }
      if (const std::string d = sweep::difference(sweeper, result, travel); !d.empty()) {
        why = d;
        continue;
      }
      BRepTools::Clean(result);
      if (few && !meshes(result)) {
        why = "a face of the result cannot be meshed";
        continue;
      }
      if (turned) result = BRepBuilderAPI_Transform(result, turn.Inverted(), true).Shape();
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
      if (Attempt again = attempts[i]; again.places < 6000000) {
        again.places = 6000000;
        attempts.push_back(again);
      }
    } catch (const sweep::Unusable& e) {
      why = e.what();
      break;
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
    bool simple = true;  // planes, cylinders and their like, for which the kernel is good
    for (TopExp_Explorer f(solid, TopAbs_FACE); f.More(); f.Next(), faces++)
      simple &= BRepAdaptor_Surface(TopoDS::Face(f.Current())).GetType() <= GeomAbs_Torus;
    ways.push_back(exact);
    if (faces <= 300) ways.insert(simple ? ways.begin() : ways.end(), kernel);
    if (faces <= 1000) ways.push_back(splines);
  }
  std::string cannot, why;
  for (auto& way : ways) {
    Source part;
    try {
      part = way();
    } catch (const std::runtime_error& e) {
      cannot = e.what();
    } catch (const Standard_Failure& e) {
      cannot = e.GetMessageString();
    }
    if (part.shape.IsNull()) continue;
    std::string here;
    const TopoDS_Shape r = sweep_part(part, direction, travel, threads, here);
    if (!r.IsNull()) return r;
    if (why.empty()) why = here;
  }
  if (why.empty())
    throw std::runtime_error("the clearance cannot be added to this part: " + cannot);
  throw std::runtime_error("the swept volume could not be built exactly: " + why);
}

}  // namespace datum_occt
