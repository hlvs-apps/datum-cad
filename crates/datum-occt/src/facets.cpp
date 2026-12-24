// Surfaces for bodies that a STEP file holds as triangles only.
//
// The faces of such a body (a tessellated STEP) have neither a surface nor an edge. The kernel's
// booleans, distances, rays, fillets and moves work on surfaces and edges, and pass over these faces
// without a word: a part inside such a body shares nothing with it, and a move leaves it where it is.
// But nothing about the body is unknown. Its triangles are exact, each a plane face. So it gets those
// where the file is read, and from there on it is a body like any other.

#include "src/facets.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <utility>
#include <vector>

#include <BRepBuilderAPI_MakeShapeOnMesh.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepTools_History.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_XYZ.hxx>

#include "src/measure.h"

namespace datum_occt {
namespace {

// Corners no further apart than this (mm) are one: each face of the file has a list of its own.
constexpr double SAME_CORNER = 1e-6;

bool lacks_surface(const TopoDS_Shape& face) {
  return !BRep_Tool::IsGeometric(TopoDS::Face(face));
}

bool any_lacks_surface(const TopoDS_Shape& shape) {
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    if (lacks_surface(ex.Current())) {
      return true;
    }
  }
  return false;
}

using Triangle = std::array<std::size_t, 3>;

// Triangles by their corners, counterclockwise seen from outside, each corner once.
struct Mesh {
  std::vector<gp_XYZ> corners;
  std::vector<Triangle> triangles;
};

// Finds the corners of a mesh by where they are.
class Corners {
 public:
  explicit Corners(std::vector<gp_XYZ>& corners) : corners_(corners) {}

  std::size_t at(const gp_XYZ& p) {
    // One near the border of its cell may have been put into the next.
    std::array<std::array<std::int64_t, 2>, 3> near;
    for (int k = 0; k < 3; ++k) {
      const double c = p.Coord(k + 1);
      near[k] = {cell(c - SAME_CORNER), cell(c + SAME_CORNER)};
    }
    for (int k = 0; k < 8; ++k) {
      const auto found = by_cell_.find({near[0][k & 1], near[1][(k >> 1) & 1], near[2][k >> 2]});
      if (found == by_cell_.end()) {
        continue;
      }
      for (const std::size_t i : found->second) {
        if ((corners_[i] - p).Modulus() <= SAME_CORNER) {
          return i;
        }
      }
    }
    corners_.push_back(p);
    by_cell_[{cell(p.X()), cell(p.Y()), cell(p.Z())}].push_back(corners_.size() - 1);
    return corners_.size() - 1;
  }

 private:
  static std::int64_t cell(double c) { return static_cast<std::int64_t>(std::floor(c * 1e3)); }

  std::vector<gp_XYZ>& corners_;
  std::map<std::array<std::int64_t, 3>, std::vector<std::size_t>> by_cell_;
};

// `triangles` without each one that lies back to back with another: nothing is between the two. A mesh
// has such a flap where two faces meet in an edge as sharp as a knife, and its edges have more than
// two triangles, though the body is closed.
std::vector<Triangle> without_flaps(const std::vector<Triangle>& triangles) {
  std::vector<char> kept(triangles.size(), 1);
  std::map<Triangle, std::vector<std::size_t>> open;
  for (std::size_t i = 0; i < triangles.size(); ++i) {
    Triangle t = triangles[i];
    std::rotate(t.begin(), std::min_element(t.begin(), t.end()), t.end());
    const auto back = open.find({t[0], t[2], t[1]});
    if (back != open.end() && !back->second.empty()) {
      kept[i] = kept[back->second.back()] = 0;
      back->second.pop_back();
    } else {
      open[t].push_back(i);
    }
  }
  std::vector<Triangle> out;
  for (std::size_t i = 0; i < triangles.size(); ++i) {
    if (kept[i] != 0) {
      out.push_back(triangles[i]);
    }
  }
  return out;
}

// The triangles of the faces of `body` that have no surface.
Mesh mesh_of(const TopoDS_Shape& body) {
  Mesh mesh;
  Corners corners(mesh.corners);
  for (TopExp_Explorer ex(body, TopAbs_FACE); ex.More(); ex.Next()) {
    TopLoc_Location at;
    const Handle(Poly_Triangulation)& own =
        BRep_Tool::Triangulation(TopoDS::Face(ex.Current()), at);
    if (!lacks_surface(ex.Current()) || own.IsNull()) {
      continue;
    }
    const gp_Trsf place = at.Transformation();
    std::vector<std::size_t> corner;
    for (int k = 1; k <= own->NbNodes(); ++k) {
      corner.push_back(corners.at(own->Node(k).Transformed(place).XYZ()));
    }
    const bool turned = (ex.Current().Orientation() == TopAbs_REVERSED) != place.IsNegative();
    for (int k = 1; k <= own->NbTriangles(); ++k) {
      std::array<int, 3> n;
      own->Triangle(k).Get(n[0], n[1], n[2]);
      if (turned) {
        std::swap(n[1], n[2]);
      }
      Triangle t;
      std::transform(n.begin(), n.end(), t.begin(),
                     [&](int i) { return corner.at(static_cast<std::size_t>(i) - 1); });
      if (t[0] != t[1] && t[1] != t[2] && t[2] != t[0]) {
        mesh.triangles.push_back(t);
      }
    }
  }
  mesh.triangles = without_flaps(mesh.triangles);
  return mesh;
}

// A closed surface: some triangles of a mesh, and the volume in it, negative where it faces inwards.
struct Skin {
  std::vector<Triangle> triangles;
  double volume = 0.0;
};

// The closed surfaces the triangles of `mesh` form, in the order of their first ones. None unless
// every edge has a triangle on each side, turned the same way round.
std::vector<Skin> skins_of(const Mesh& mesh) {
  struct Side {
    std::size_t low, high, triangle;
    bool forward;
  };
  std::vector<Side> sides;
  for (std::size_t i = 0; i < mesh.triangles.size(); ++i) {
    for (std::size_t k = 0; k < 3; ++k) {
      const std::size_t a = mesh.triangles[i][k], b = mesh.triangles[i][(k + 1) % 3];
      sides.push_back({std::min(a, b), std::max(a, b), i, a < b});
    }
  }
  const auto edge = [](const Side& s) { return std::pair(s.low, s.high); };
  std::stable_sort(sides.begin(), sides.end(),
                   [&](const Side& x, const Side& y) { return edge(x) < edge(y); });
  std::vector<std::size_t> joined(mesh.triangles.size());
  std::iota(joined.begin(), joined.end(), std::size_t{0});
  const auto first = [&](std::size_t i) {
    while (joined[i] != i) {
      i = joined[i] = joined[joined[i]];
    }
    return i;
  };
  for (std::size_t k = 0; k < sides.size(); k += 2) {
    const bool pair = k + 1 < sides.size() && edge(sides[k]) == edge(sides[k + 1]) &&
                      sides[k].forward != sides[k + 1].forward;
    if (!pair || (k + 2 < sides.size() && edge(sides[k]) == edge(sides[k + 2]))) {
      return {};
    }
    const std::size_t a = first(sides[k].triangle), b = first(sides[k + 1].triangle);
    joined[std::max(a, b)] = std::min(a, b);
  }
  std::vector<Skin> skins;
  std::map<std::size_t, std::size_t> skin_of;
  for (std::size_t i = 0; i < mesh.triangles.size(); ++i) {
    const auto [found, is_new] = skin_of.emplace(first(i), skins.size());
    if (is_new) {
      skins.emplace_back();
    }
    skins[found->second].triangles.push_back(mesh.triangles[i]);
  }
  for (Skin& skin : skins) {
    const gp_XYZ& from = mesh.corners[skin.triangles.front()[0]];
    for (const Triangle& t : skin.triangles) {
      const auto at = [&](std::size_t k) { return mesh.corners[t[k]] - from; };
      skin.volume += at(0).Dot(at(1).Crossed(at(2))) / 6.0;
    }
  }
  return skins;
}

// Whether `inner` lies inside `outer`, two surfaces that do not cross: by how often `outer` goes
// round a corner of `inner`. (On `outer` that is no whole number: then the next corner tells.)
bool inside(const Mesh& mesh, const Skin& inner, const Skin& outer) {
  for (const Triangle& corner : inner.triangles) {
    const gp_XYZ& p = mesh.corners[corner[0]];
    double turns = 0.0;
    for (const Triangle& t : outer.triangles) {
      const gp_XYZ a = mesh.corners[t[0]] - p, b = mesh.corners[t[1]] - p,
                   c = mesh.corners[t[2]] - p;
      const double la = a.Modulus(), lb = b.Modulus(), lc = c.Modulus();
      const double seen = std::atan2(a.Dot(b.Crossed(c)), la * lb * lc + a.Dot(b) * lc +
                                                              b.Dot(c) * la + c.Dot(a) * lb);
      turns += seen / (2.0 * M_PI);
    }
    if (std::abs(turns - std::round(turns)) < 0.01) {
      return std::abs(turns) > 0.5;
    }
  }
  return false;
}

// `triangles` (at least one) as plane faces that share their edges and corners.
TopoDS_Shape plane_faces(const Mesh& mesh, const std::vector<Triangle>& triangles) {
  std::vector<int> number(mesh.corners.size(), 0);
  std::vector<gp_XYZ> used;
  for (const Triangle& t : triangles) {
    for (const std::size_t i : t) {
      if (number[i] == 0) {
        used.push_back(mesh.corners[i]);
        number[i] = static_cast<int>(used.size());
      }
    }
  }
  const Handle(Poly_Triangulation) one = new Poly_Triangulation(
      static_cast<int>(used.size()), static_cast<int>(triangles.size()), Standard_False);
  for (std::size_t k = 0; k < used.size(); ++k) {
    one->SetNode(static_cast<int>(k + 1), gp_Pnt(used[k]));
  }
  for (std::size_t k = 0; k < triangles.size(); ++k) {
    const auto& [a, b, c] = triangles[k];
    one->SetTriangle(static_cast<int>(k + 1), Poly_Triangle(number[a], number[b], number[c]));
  }
  BRepBuilderAPI_MakeShapeOnMesh made(one);
  made.Build();
  return made.Shape();
}

// Whether the edges that only one of `faces` has run round it in as many outlines as `merged` has. (Where
// two of them meet in a corner that is not told.)
bool has_outlines_of(const TopoDS_Shape& merged, const TopoDS_Shape& faces) {
  TopTools_IndexedDataMapOfShapeListOfShape edges;
  TopExp::MapShapesAndAncestors(faces, TopAbs_EDGE, TopAbs_FACE, edges);
  // From each corner of an outline to the two beside it.
  TopTools_IndexedMapOfShape corners;
  std::vector<std::vector<int>> beside;
  for (int k = 1; k <= edges.Extent(); ++k) {
    if (edges(k).Extent() != 1) {
      continue;
    }
    TopoDS_Vertex ends[2];
    TopExp::Vertices(TopoDS::Edge(edges.FindKey(k)), ends[0], ends[1]);
    const int from = corners.Add(ends[0]), to = corners.Add(ends[1]);
    beside.resize(static_cast<std::size_t>(corners.Extent()));
    beside[static_cast<std::size_t>(from) - 1].push_back(to - 1);
    beside[static_cast<std::size_t>(to) - 1].push_back(from - 1);
  }
  std::size_t outlines = 0;
  std::vector<char> seen(beside.size(), 0);
  for (std::size_t first = 0; first < beside.size(); ++first) {
    if (beside[first].size() != 2) {
      return false;
    }
    outlines += seen[first] == 0 ? 1 : 0;
    for (std::size_t k = first; seen[k] == 0;) {
      seen[k] = 1;
      const auto [one, other] = std::pair(beside[k][0], beside[k][1]);
      k = static_cast<std::size_t>(seen[static_cast<std::size_t>(one)] == 0 ? one : other);
    }
  }
  std::size_t has = 0;
  for (TopExp_Explorer ex(merged, TopAbs_WIRE); ex.More(); ex.Next()) {
    ++has;
  }
  return has == outlines;
}

// Whether `merged`, a face the kernel made of the plane `faces`, is what they are together.
bool is_together(const TopoDS_Shape& merged, const TopoDS_Shape& faces) {
  const Integral was = area_integral(faces), is = area_integral(merged);
  if (!(std::abs(is.value - was.value) <= is.error + was.error + 1e-9 * was.value)) {
    return false;
  }
  // The kernel's own check compares each edge with every other: of a wall with 1600 holes it takes
  // 20 s. There, an outline that is lost or crosses another shows in their number and in the area.
  constexpr int MANY = 1000;
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(merged, TopAbs_EDGE, edges);
  return edges.Extent() > MANY ? has_outlines_of(merged, faces)
                               : static_cast<bool>(BRepCheck_Analyzer(merged).IsValid());
}

// `solid` with one plane face where several lie side by side in one plane: a flat wall is one face
// again, without edges across it. `solid` itself where the kernel gets a face wrong.
TopoDS_Shape without_seams(const TopoDS_Shape& solid) {
  try {
    ShapeUpgrade_UnifySameDomain unify(solid);
    unify.Build();
    const TopoDS_Shape& merged = unify.Shape();
    TopTools_IndexedMapOfShape after;
    TopExp::MapShapes(merged, TopAbs_FACE, after);
    // What each new face was made of.
    std::vector<TopoDS_Compound> parts(static_cast<std::size_t>(after.Extent()));
    BRep_Builder builder;
    for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next()) {
      const TopTools_ListOfShape& now = unify.History()->Modified(ex.Current());
      const int k = after.FindIndex(now.IsEmpty() ? ex.Current() : now.First());
      if (k == 0 || now.Extent() > 1) {
        return solid;
      }
      TopoDS_Compound& of = parts[static_cast<std::size_t>(k) - 1];
      if (of.IsNull()) {
        builder.MakeCompound(of);
      }
      builder.Add(of, ex.Current());
    }
    for (std::size_t k = 0; k < parts.size(); ++k) {
      const TopoDS_Shape& face = after(static_cast<int>(k) + 1);
      if (parts[k].IsNull() || (parts[k].NbChildren() > 1 && !is_together(face, parts[k]))) {
        return solid;
      }
    }
    return merged;
  } catch (const Standard_Failure&) {
    // As it was, then.
  }
  return solid;
}

// The solid that the closed surfaces `skins` of a body bound, with its hollows; several where they
// are apart. Null where the kernel leaves a triangle out, or a hollow is in nothing.
TopoDS_Shape solid_of(const Mesh& mesh, std::vector<Skin> skins) {
  const double sum = std::accumulate(skins.begin(), skins.end(), 0.0,
                                     [](double v, const Skin& s) { return v + s.volume; });
  if (sum < 0.0) {  // the file has all its triangles the wrong way round
    for (Skin& skin : skins) {
      skin.volume = -skin.volume;
      for (Triangle& t : skin.triangles) {
        std::swap(t[1], t[2]);
      }
    }
  }
  BRep_Builder builder;
  std::vector<TopoDS_Shape> solids(skins.size());
  for (const bool hollows : {false, true}) {
    for (std::size_t k = 0; k < skins.size(); ++k) {
      if ((skins[k].volume <= 0.0) != hollows) {
        continue;
      }
      // Itself, or the smallest around a hollow.
      std::size_t in = k;
      for (std::size_t o = 0; hollows && o < skins.size(); ++o) {
        if (skins[o].volume > -skins[k].volume &&
            (in == k || skins[o].volume < skins[in].volume) && inside(mesh, skins[k], skins[o])) {
          in = o;
        }
      }
      if (hollows && in == k) {
        return {};
      }
      const TopoDS_Shape faces = plane_faces(mesh, skins[k].triangles);
      if (faces.IsNull() ||
          faces.NbChildren() != static_cast<int>(skins[k].triangles.size())) {
        return {};
      }
      TopoDS_Shell shell;
      builder.MakeShell(shell);
      for (TopoDS_Iterator it(faces); it.More(); it.Next()) {
        builder.Add(shell, it.Value());
      }
      shell.Closed(Standard_True);
      if (!hollows) {
        TopoDS_Solid solid;
        builder.MakeSolid(solid);
        solids[k] = solid;
      }
      builder.Add(solids[in], shell);
    }
  }
  solids.erase(std::remove_if(solids.begin(), solids.end(),
                              [](const TopoDS_Shape& s) { return s.IsNull(); }),
               solids.end());
  if (solids.size() <= 1) {
    return solids.empty() ? TopoDS_Shape() : without_seams(solids.front());
  }
  TopoDS_Compound all;
  builder.MakeCompound(all);
  for (const TopoDS_Shape& solid : solids) {
    builder.Add(all, without_seams(solid));
  }
  return all;
}

// `body`, a solid or loose faces, with surfaces.
TopoDS_Shape with_surfaces(const TopoDS_Shape& body, bool is_solid) {
  const Mesh mesh = mesh_of(body);
  BRep_Builder builder;
  TopoDS_Compound faces;
  builder.MakeCompound(faces);
  for (TopExp_Explorer ex(body, TopAbs_FACE); ex.More(); ex.Next()) {
    if (!lacks_surface(ex.Current())) {
      builder.Add(faces, ex.Current());
    }
  }
  if (is_solid && faces.NbChildren() == 0) {
    const TopoDS_Shape solid = solid_of(mesh, skins_of(mesh));
    if (!solid.IsNull()) {
      return solid;
    }
  }
  if (!mesh.triangles.empty()) {
    const TopoDS_Shape flat = plane_faces(mesh, mesh.triangles);
    for (TopoDS_Iterator it(flat); it.More(); it.Next()) {
      builder.Add(faces, it.Value());
    }
  }
  return faces;
}

}  // namespace

TopoDS_Shape Facets::of(const TopoDS_Shape& read) {
  if (read.IsNull() || !any_lacks_surface(read)) {
    return read;
  }
  const TopoDS_Shape own = read.Located(TopLoc_Location()).Oriented(TopAbs_FORWARD);
  TopoDS_Shape made;
  if (const auto known = made_.find(own); known != made_.end()) {
    made = known->second;
  } else if (own.ShapeType() >= TopAbs_SOLID) {
    made = with_surfaces(own, own.ShapeType() == TopAbs_SOLID);
  } else {
    // Each solid and group on its own; faces that stand loose beside them may close together.
    BRep_Builder builder;
    TopoDS_Compound group, loose;
    builder.MakeCompound(group);
    builder.MakeCompound(loose);
    for (TopoDS_Iterator it(own); it.More(); it.Next()) {
      const bool faces = it.Value().ShapeType() > TopAbs_SOLID && any_lacks_surface(it.Value());
      builder.Add(faces ? loose : group, faces ? it.Value() : of(it.Value()));
    }
    if (loose.NbChildren() > 0) {
      builder.Add(group, with_surfaces(loose, false));
    }
    made = group;
  }
  made_.emplace(own, made);
  return made.Located(read.Location()).Oriented(read.Orientation());
}

}  // namespace datum_occt
