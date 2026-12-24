// The triangles of a shape that is written as a mesh.
//
// The kernel's mesher leaves a face it cannot mesh without triangles, and its STL writer passes over
// such a face. Neither says a word. Mostly nothing is missing: the face is a sliver between two edges
// that meet within their tolerance. But it may as well be the floor of a small hole, or one of many
// small faces that make a wall. How large it is does not tell. So the edge of the gap is looked at, the
// sides of the triangles around all the faces that lie together there: it is no gap where each side has
// another one beside it that runs the other way.

#include "src/meshed.h"

#include <algorithm>
#include <map>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

#include <BRepBuilderAPI_Copy.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_XYZ.hxx>

#include "src/measure.h"
#include "src/shim.h"

namespace datum_occt {

namespace {

// A gap no wider than this (mm) is none.
constexpr double GAP = 1.0e-4;

std::size_t triangles_on(const TopoDS_Shape& face) {
  TopLoc_Location at;
  const Handle(Poly_Triangulation)& mesh = BRep_Tool::Triangulation(TopoDS::Face(face), at);
  return mesh.IsNull() ? 0 : static_cast<std::size_t>(mesh->NbTriangles());
}

// A side of a triangle, as it runs round that.
struct Side {
  gp_XYZ from, to;
  double length() const { return (to - from).Modulus(); }
  double distance(const gp_XYZ& p) const {
    const gp_XYZ along = to - from;
    const double size = along.SquareModulus();
    const double t = size > 0.0 ? std::clamp((p - from).Dot(along) / size, 0.0, 1.0) : 0.0;
    return (from + along * t - p).Modulus();
  }
};

// Adds the sides that the triangles of `face` have on `edge`, where it runs the way it does in `face`.
// False where they have none.
bool add_sides(const TopoDS_Edge& edge, const TopoDS_Face& face, std::vector<Side>& sides) {
  TopLoc_Location at;
  const Handle(Poly_Triangulation) mesh = BRep_Tool::Triangulation(face, at);
  const Handle(Poly_PolygonOnTriangulation) line =
      BRep_Tool::PolygonOnTriangulation(edge, mesh, at);
  if (line.IsNull()) {
    return false;
  }
  const auto corner = [&](int k) {
    return mesh->Node(line->Node(k)).Transformed(at.Transformation()).XYZ();
  };
  for (int k = 1; k < line->NbNodes(); ++k) {
    Side side{corner(k), corner(k + 1)};
    if (edge.Orientation() == TopAbs_REVERSED) {
      std::swap(side.from, side.to);
    }
    sides.push_back(side);
  }
  return true;
}

// Whether all of `part` has one of `sides` beside it that does not run its way.
bool is_met(const Side& part, const std::vector<Side>& sides) {
  // (How far a point is from a side has no greatest value between two points.)
  for (const Side& other : sides) {
    const double way = (part.to - part.from).Dot(other.to - other.from);
    if (way <= 1e-6 * part.length() * other.length() && other.distance(part.from) <= GAP &&
        other.distance(part.to) <= GAP) {
      return true;
    }
  }
  const gp_XYZ middle = (part.from + part.to) / 2.0;
  return part.length() > 0.01 * GAP && is_met({part.from, middle}, sides) &&
         is_met({middle, part.to}, sides);
}

// Whether nothing is missing where the faces `bare`, which lie side by side, have no triangles. `on`:
// the faces on each edge.
bool closes_without(const std::vector<TopoDS_Face>& bare,
                    const TopTools_IndexedDataMapOfShapeListOfShape& on) {
  constexpr std::size_t MANY = 4000;
  std::vector<Side> sides;
  TopTools_IndexedMapOfShape edges;
  double area = 0.0;
  for (const TopoDS_Face& face : bare) {
    area += area_integral(face).value;
    TopExp::MapShapes(face, TopAbs_EDGE, edges);
  }
  for (int k = 1; k <= edges.Extent(); ++k) {
    const TopoDS_Edge& edge = TopoDS::Edge(edges(k));
    if (BRep_Tool::Degenerated(edge)) {
      continue;
    }
    std::size_t uses = 0;
    for (const TopoDS_Shape& face : on.FindFromKey(edge)) {
      const bool meshed = triangles_on(face) > 0;
      for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
        if (ex.Current().IsSame(edge)) {
          ++uses;
          if (meshed && !add_sides(TopoDS::Edge(ex.Current()), TopoDS::Face(face), sides)) {
            return false;
          }
        }
      }
    }
    if (uses < 2) {
      return false;  // the end of a sheet
    }
  }
  const double around = std::accumulate(sides.begin(), sides.end(), 0.0,
                                        [](double sum, const Side& s) { return sum + s.length(); });
  // (A ball without triangles on a point of something has hardly an edge, but it is there.)
  return sides.size() <= MANY && area <= GAP * (around + GAP) &&
         std::all_of(sides.begin(), sides.end(), [&](const Side& s) { return is_met(s, sides); });
}

}  // namespace

std::size_t faces_without_triangles(const TopoDS_Shape& shape) {
  TopTools_IndexedMapOfShape bare;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    if (triangles_on(ex.Current()) == 0) {
      bare.Add(ex.Current());
    }
  }
  if (bare.IsEmpty()) {
    return 0;
  }
  TopTools_IndexedDataMapOfShapeListOfShape on;
  TopExp::MapShapesAndUniqueAncestors(shape, TopAbs_EDGE, TopAbs_FACE, on);
  // Those that share an edge are one gap.
  std::vector<int> first(static_cast<std::size_t>(bare.Extent()) + 1);
  std::iota(first.begin(), first.end(), 0);
  const auto root = [&](int k) {
    while (first[static_cast<std::size_t>(k)] != k) {
      k = first[static_cast<std::size_t>(k)] =
          first[static_cast<std::size_t>(first[static_cast<std::size_t>(k)])];
    }
    return k;
  };
  for (int k = 1; k <= bare.Extent(); ++k) {
    for (TopExp_Explorer ex(bare(k), TopAbs_EDGE); ex.More(); ex.Next()) {
      for (const TopoDS_Shape& face : on.FindFromKey(ex.Current())) {
        if (const int other = bare.FindIndex(face); other != 0) {
          first[static_cast<std::size_t>(root(other))] = root(k);
        }
      }
    }
  }
  std::map<int, std::vector<TopoDS_Face>> gaps;
  for (int k = 1; k <= bare.Extent(); ++k) {
    gaps[root(k)].push_back(TopoDS::Face(bare(k)));
  }
  std::size_t missing = 0;
  for (const auto& [_, faces] : gaps) {
    missing += closes_without(faces, on) ? 0 : faces.size();
  }
  return missing;
}

std::size_t missing_without_small_faces(const OcctCtx& ctx, std::size_t h, double deflection,
                                        double area) {
  const TopoDS_Shape shape = BRepBuilderAPI_Copy(ctx.at(h), Standard_False, Standard_False).Shape();
  BRepMesh_IncrementalMesh mesher(shape, deflection);
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    if (area_integral(ex.Current()).value < area) {
      BRep_Builder().UpdateFace(TopoDS::Face(ex.Current()), Handle(Poly_Triangulation)());
    }
  }
  return faces_without_triangles(shape);
}

std::size_t triangle_count(const TopoDS_Shape& shape) {
  std::size_t triangles = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    triangles += triangles_on(ex.Current());
  }
  return triangles;
}

std::size_t triangles_of(const TopoDS_Shape& shape) {
  const std::size_t triangles = triangle_count(shape);
  std::size_t faces = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    ++faces;
  }
  if (triangles == 0) {
    throw std::runtime_error("the shape has no triangles, so there is nothing to write");
  }
  if (const std::size_t bare = faces_without_triangles(shape); bare > 0) {
    throw std::runtime_error("the kernel could not mesh " + std::to_string(bare) + " of " +
                             std::to_string(faces) + " faces: the mesh would have holes there");
  }
  return triangles;
}

}  // namespace datum_occt
