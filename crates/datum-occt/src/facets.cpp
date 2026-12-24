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
#include <stdexcept>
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
#include "src/nested.h"

namespace datum_occt {
namespace {

// Corners no further apart than this (mm) are one: each face of the file has a list of its own.
constexpr double SAME_CORNER = 1e-6;

bool lacks_surface(const TopoDS_Shape& face) {
  return !BRep_Tool::IsGeometric(TopoDS::Face(face));
}

// The faces of `shape` that have no surface, and those that have one.
struct Lacking {
  bool any = false, all = true;
  explicit Lacking(const TopoDS_Shape& shape) {
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
      const bool lacks = lacks_surface(ex.Current());
      any = any || lacks;
      all = all && lacks;
    }
  }
};

using Triangle = ClosedMesh::Triangle;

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
  static std::int64_t cell(double c) {
    if (!(std::fabs(c) < 9e15)) {  // (nor a number, nor one that a cell can have)
      throw std::runtime_error("a corner of a triangle has a coordinate that is no place");
    }
    return static_cast<std::int64_t>(std::floor(c * 1e3));
  }

  std::vector<gp_XYZ>& corners_;
  std::map<std::array<std::int64_t, 3>, std::vector<std::size_t>> by_cell_;
};

// `triangles` with one of the two where one lies back to back with another. Nothing is between them: that
// is how a sheet is written, a label or a membrane, with a front and a back.
std::vector<Triangle> without_backs(const std::vector<Triangle>& triangles) {
  std::vector<Triangle> out;
  std::map<Triangle, int> open;
  for (const Triangle& triangle : triangles) {
    Triangle t = triangle;
    std::rotate(t.begin(), std::min_element(t.begin(), t.end()), t.end());
    const auto front = open.find({t[0], t[2], t[1]});
    if (front != open.end() && front->second > 0) {
      --front->second;
    } else {
      ++open[t];
      out.push_back(triangle);
    }
  }
  return out;
}

// Adds the triangles of the faces of `body` that have no surface to `mesh`. False where that body has
// neither a triangle nor a surface.
bool add_triangles(const TopoDS_Shape& body, Mesh& mesh, Corners& corners) {
  const std::size_t before = mesh.triangles.size();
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
  return mesh.triangles.size() > before || !Lacking(body).all;
}

// The closed surfaces that `mesh` is made of, each as its triangles, in the order of their first ones.
// None unless every edge has a triangle on each side, turned the same way round.
std::vector<std::vector<Triangle>> skins_of(const Mesh& mesh) {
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
  std::vector<std::vector<Triangle>> skins;
  std::map<std::size_t, std::size_t> skin_of;
  for (std::size_t i = 0; i < mesh.triangles.size(); ++i) {
    const auto [found, is_new] = skin_of.emplace(first(i), skins.size());
    if (is_new) {
      skins.emplace_back();
    }
    skins[found->second].push_back(mesh.triangles[i]);
  }
  return skins;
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

// `triangles` with corners of their own, so that no two of their faces share an edge. What is no solid must
// not look like the closed surface of one, or whoever measures it finds a volume.
Mesh apart(const Mesh& mesh, const std::vector<Triangle>& triangles) {
  Mesh out;
  for (const Triangle& t : triangles) {
    const std::size_t n = out.corners.size();
    out.triangles.push_back({n, n + 1, n + 2});
    for (const std::size_t i : t) {
      out.corners.push_back(mesh.corners[i]);
    }
  }
  return out;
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

// A solid, or why the triangles of a body make none.
struct Solid {
  TopoDS_Shape shape;
  const char* why = nullptr;
};

constexpr const char* NO_THICKNESS = "a part of it has no thickness";

// The solid that the triangles of `mesh` bound, with its hollows; several where they are apart.
Solid solid_of(const Mesh& mesh) {
  const auto none = [](const char* why) { return Solid{{}, why}; };
  // (Also the tip of an edge as sharp as a knife: without it the solid would end too early.)
  if (without_backs(mesh.triangles).size() < mesh.triangles.size()) {
    return none(NO_THICKNESS);
  }
  std::vector<std::vector<Triangle>> skins = skins_of(mesh);
  if (skins.empty()) {
    return none("its triangles do not close");
  }
  std::vector<ClosedMesh> closed;
  double sum = 0.0;
  for (const std::vector<Triangle>& skin : skins) {
    closed.emplace_back(mesh.corners, skin);
    if (closed.back().is_flat()) {
      return none(NO_THICKNESS);
    }
    if (closed.back().runs_through_itself()) {
      return none("one of its surfaces runs through itself");
    }
    sum += closed.back().volume();
  }
  // (Or the file has all its triangles the wrong way round.)
  const double out = sum < 0.0 ? -1.0 : 1.0;
  // The smallest surface around each one.
  std::vector<std::size_t> around(skins.size(), skins.size());
  const auto holds = [&](std::size_t outer, std::size_t k) {
    if (around[k] == skins.size() ||
        std::fabs(closed[outer].volume()) < std::fabs(closed[around[k]].volume())) {
      around[k] = outer;
    }
  };
  const auto is_hollow = [&](std::size_t k) { return out * closed[k].volume() < 0.0; };
  for (std::size_t k = 0; k < skins.size(); ++k) {
    for (std::size_t o = k + 1; o < skins.size(); ++o) {
      bool touching = false;
      const Stand stand = closed[k].to(closed[o], touching);
      if (stand == Stand::Unclear) {
        return none("two of its surfaces run through one another");
      }
      if (stand == Stand::Inside) {
        holds(o, k);
      } else if (stand == Stand::Around) {
        holds(k, o);
      }
      // There is no wall between a hollow and what it touches. (A body that stands in one may do so.)
      const std::size_t inner = stand == Stand::Inside ? k : stand == Stand::Around ? o : skins.size();
      const bool body = inner < skins.size() && !is_hollow(inner);
      if (touching && (is_hollow(k) || is_hollow(o)) && !body) {
        return none(NO_THICKNESS);
      }
    }
  }
  BRep_Builder builder;
  std::vector<TopoDS_Shape> solids(skins.size());
  for (const bool hollows : {false, true}) {
    for (std::size_t k = 0; k < skins.size(); ++k) {
      if (is_hollow(k) != hollows) {
        continue;
      }
      const std::size_t in = hollows ? around[k] : k;
      if (in == skins.size() || is_hollow(in)) {
        return none("one of its surfaces faces inwards and is no hollow in it");
      }
      if (out < 0.0) {
        for (Triangle& t : skins[k]) {
          std::swap(t[1], t[2]);
        }
      }
      const TopoDS_Shape faces = plane_faces(mesh, skins[k]);
      if (faces.IsNull() || faces.NbChildren() != static_cast<int>(skins[k].size())) {
        return none("one of its triangles has its corners in a line");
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
  if (solids.size() == 1) {
    return {without_seams(solids.front())};
  }
  TopoDS_Compound all;
  builder.MakeCompound(all);
  for (const TopoDS_Shape& solid : solids) {
    builder.Add(all, without_seams(solid));
  }
  return {all};
}

}  // namespace

// `body`, a solid or a group of loose surfaces, with surfaces.
TopoDS_Shape Facets::with_surfaces(const TopoDS_Shape& body) {
  constexpr const char* NOTHING = "it has no triangle larger than 1e-6 mm";
  BRep_Builder builder;
  TopoDS_Compound faces;
  builder.MakeCompound(faces);
  for (TopExp_Explorer ex(body, TopAbs_FACE); ex.More(); ex.Next()) {
    if (!lacks_surface(ex.Current())) {
      builder.Add(faces, ex.Current());
    }
  }
  Mesh mesh;
  Corners corners(mesh.corners);
  const bool is_solid = body.ShapeType() == TopAbs_SOLID;
  if (is_solid) {
    if (!add_triangles(body, mesh, corners)) {
      lost_.push_back({body, NOTHING, true});
      return faces;
    }
    const Solid solid = faces.NbChildren() == 0
                            ? solid_of(mesh)
                            : Solid{{}, "some of its faces have a surface, and some only triangles"};
    if (!solid.shape.IsNull()) {
      return solid.shape;
    }
    lost_.push_back({body, solid.why, false});
  } else {
    for (TopoDS_Iterator it(body); it.More(); it.Next()) {
      if (!add_triangles(it.Value(), mesh, corners)) {
        lost_.push_back({it.Value(), NOTHING, true});
      }
    }
  }
  if (!mesh.triangles.empty()) {
    // (A closed surface that the file calls one stays closed, but for one with a front and a back.)
    const std::vector<Triangle> once = without_backs(mesh.triangles);
    if (is_solid || once.size() < mesh.triangles.size()) {
      mesh = apart(mesh, once);
    }
    const TopoDS_Shape flat = plane_faces(mesh, mesh.triangles);
    for (TopoDS_Iterator it(flat); it.More(); it.Next()) {
      builder.Add(faces, it.Value());
    }
  }
  return faces;
}

TopoDS_Shape Facets::of(const TopoDS_Shape& read) {
  if (read.IsNull() || !Lacking(read).any) {
    return read;
  }
  const TopoDS_Shape own = read.Located(TopLoc_Location()).Oriented(TopAbs_FORWARD);
  TopoDS_Shape made;
  if (const auto known = made_.find(own); known != made_.end()) {
    made = known->second;
  } else if (own.ShapeType() == TopAbs_SOLID) {
    made = with_surfaces(own);
  } else {
    // Each solid and group on its own; faces that stand loose beside them may close together.
    BRep_Builder builder;
    TopoDS_Compound group, loose;
    builder.MakeCompound(group);
    builder.MakeCompound(loose);
    const auto add = [&](const TopoDS_Shape& part) {
      const bool faces = part.ShapeType() > TopAbs_SOLID && Lacking(part).any;
      builder.Add(faces ? loose : group, faces ? part : of(part));
    };
    if (own.ShapeType() > TopAbs_SOLID) {
      add(own);
    } else {
      for (TopoDS_Iterator it(own); it.More(); it.Next()) {
        add(it.Value());
      }
    }
    if (loose.NbChildren() > 0) {
      builder.Add(group, with_surfaces(loose));
    }
    made = group;
  }
  made_.emplace(own, made);
  return made.Located(read.Location()).Oriented(read.Orientation());
}

}  // namespace datum_occt
