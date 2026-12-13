// `closest_points`: the exact distance between two sub-shapes, and where it is taken.
//
// The closest places of the two MESHES are looked up and each is polished on the exact
// surfaces. BRepExtrema alone is not enough: between two curved walls its solver starts from
// a coarse grid and can settle beside the closest place (two spheres 0.02 mm apart read 0.07),
// and between two threads it takes many seconds. It is asked only when the polished places
// are farther apart than the meshes allow. Every candidate is a pair of points on the two
// shapes, so looking further can only correct the distance downwards.

#include "src/viewer.h"

#include "datum-occt/src/viewer.rs.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <tuple>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistanceSS.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>

namespace datum_occt {

namespace {

// A sub-shape's vertices, edges and faces, each with a box that encloses it.
struct Atoms {
  std::vector<TopoDS_Shape> shapes;
  std::vector<int> kinds;  // 0 vertex, 1 edge, 2 face
  std::vector<std::array<double, 6>> boxes;

  explicit Atoms(const TopoDS_Shape& s) {
    const double inf = std::numeric_limits<double>::infinity();
    const TopAbs_ShapeEnum types[3] = {TopAbs_VERTEX, TopAbs_EDGE, TopAbs_FACE};
    for (int kind = 0; kind < 3; ++kind) {
      TopTools_IndexedMapOfShape map;
      TopExp::MapShapes(s, types[kind], map);
      for (int i = 1; i <= map.Extent(); ++i) {
        if (kind == 1 && BRep_Tool::Degenerated(TopoDS::Edge(map(i)))) {
          continue;  // a point: its vertex is an atom already
        }
        // No proven bound: the box that rules nothing out.
        std::array<double, 6> box{};
        if (!sound_atom_box(map(i), kind, box)) {
          box = {-inf, -inf, -inf, inf, inf, inf};
        }
        shapes.push_back(map(i));
        kinds.push_back(kind);
        boxes.push_back(box);
      }
    }
  }
};

// The diagonal of the box around the atoms in reach (0.0 when one has no bound).
double size_of(const Atoms& a, const std::vector<bool>& in_reach) {
  Bnd_Box box;
  for (std::size_t i = 0; i < a.shapes.size(); ++i) {
    if (in_reach[i] && std::isfinite(a.boxes[i][0])) {
      const std::array<double, 6>& b = a.boxes[i];
      box.Update(b[0], b[1], b[2], b[3], b[4], b[5]);
    }
  }
  return box.IsVoid() ? 0.0 : std::sqrt(box.SquareExtent());
}

TopoDS_Shape resolve(const OcctCtx& ctx, const SubShapeRaw& s) {
  if (s.kind == SubKindRaw::Point) {
    for (double v : s.point) {
      if (!std::isfinite(v)) {
        throw std::runtime_error("the point is not finite");
      }
    }
    return BRepBuilderAPI_MakeVertex(gp_Pnt(s.point[0], s.point[1], s.point[2])).Vertex();
  }
  const TopoDS_Shape& shape = ctx.at(s.handle);
  if (shape.IsNull()) {
    throw std::runtime_error("the shape is null");
  }
  if (s.kind == SubKindRaw::Whole) {
    return shape;
  }
  const bool face = s.kind == SubKindRaw::Face;
  TopTools_IndexedMapOfShape map;
  TopExp::MapShapes(shape, face ? TopAbs_FACE : TopAbs_EDGE, map);
  if (s.ordinal >= static_cast<std::uint32_t>(map.Extent())) {
    throw std::runtime_error("the shape has " + std::to_string(map.Extent()) +
                             (face ? " faces" : " edges") + ", none with number " +
                             std::to_string(s.ordinal));
  }
  return map(static_cast<int>(s.ordinal) + 1);
}

// ---- the closest places of two meshes --------------------------------------------------

// A mesh triangle, or a segment or point (corners repeated), of one atom of a side, with the
// atom's parameters at its corners.
struct Cell {
  std::array<gp_XYZ, 3> p;
  std::array<gp_XY, 3> uv;
  int atom;
};

// A pair of cells and their closest points, as weights of the corners.
struct Near {
  double dist;
  int a, b;  // cells
  std::array<double, 3> wa, wb;
};

// The closest points of the segments a0 a1 and b0 b1, as fractions.
void segments(const gp_XYZ& a0, const gp_XYZ& a1, const gp_XYZ& b0, const gp_XYZ& b1, double& s,
              double& t) {
  const gp_XYZ u = a1 - a0, v = b1 - b0, w = a0 - b0;
  const double a = u.Dot(u), b = u.Dot(v), c = v.Dot(v), d = u.Dot(w), e = v.Dot(w);
  const double det = a * c - b * b;
  s = det > 1e-14 * a * c ? std::clamp((b * e - c * d) / det, 0.0, 1.0) : 0.0;
  t = c > 0.0 ? std::clamp((b * s + e) / c, 0.0, 1.0) : 0.0;
  s = a > 0.0 ? std::clamp((b * t - d) / a, 0.0, 1.0) : 0.0;
}

// `p` over the inside of the triangle `c` (its foot's weights), or false beside it.
bool over(const gp_XYZ& p, const std::array<gp_XYZ, 3>& c, std::array<double, 3>& w) {
  const gp_XYZ u = c[1] - c[0], v = c[2] - c[0], q = p - c[0];
  const gp_XYZ n = u.Crossed(v);
  const double nn = n.Dot(n);
  if (!(nn > 0.0)) {
    return false;
  }
  w[1] = q.Crossed(v).Dot(n) / nn;
  w[2] = u.Crossed(q).Dot(n) / nn;
  w[0] = 1.0 - w[1] - w[2];
  return w[0] >= 0.0 && w[1] >= 0.0 && w[2] >= 0.0;
}

gp_XYZ weighted(const std::array<gp_XYZ, 3>& c, const std::array<double, 3>& w) {
  return c[0] * w[0] + c[1] * w[1] + c[2] * w[2];
}

Near cell_distance(const std::vector<Cell>& as, int i, const std::vector<Cell>& bs, int j) {
  const std::array<gp_XYZ, 3>&a = as[i].p, &b = bs[j].p;
  Near out{std::numeric_limits<double>::infinity(), i, j, {1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}};
  auto offer = [&](const std::array<double, 3>& wa, const std::array<double, 3>& wb) {
    const double d = (weighted(a, wa) - weighted(b, wb)).Modulus();
    if (d < out.dist) {
      out.dist = d;
      out.wa = wa;
      out.wb = wb;
    }
  };
  for (int k = 0; k < 3; ++k) {
    std::array<double, 3> corner{0.0, 0.0, 0.0}, w;
    corner[k] = 1.0;
    if (over(a[k], b, w)) {
      offer(corner, w);
    }
    if (over(b[k], a, w)) {
      offer(w, corner);
    }
    for (int l = 0; l < 3; ++l) {
      double s = 0.0, t = 0.0;
      segments(a[k], a[(k + 1) % 3], b[l], b[(l + 1) % 3], s, t);
      std::array<double, 3> wa{0.0, 0.0, 0.0}, wb{0.0, 0.0, 0.0};
      wa[k] = 1.0 - s;
      wa[(k + 1) % 3] = s;
      wb[l] = 1.0 - t;
      wb[(l + 1) % 3] = t;
      offer(wa, wb);
    }
  }
  // Crossing triangles: an edge of one pierces the other.
  for (int side = 0; side < 2; ++side) {
    const std::array<gp_XYZ, 3>&c = side == 0 ? a : b, &o = side == 0 ? b : a;
    const gp_XYZ n = (o[1] - o[0]).Crossed(o[2] - o[0]);
    for (int k = 0; k < 3; ++k) {
      const double d0 = n.Dot(c[k] - o[0]), d1 = n.Dot(c[(k + 1) % 3] - o[0]);
      if (d0 * d1 < 0.0) {
        const double s = d0 / (d0 - d1);
        std::array<double, 3> w, on{0.0, 0.0, 0.0};
        on[k] = 1.0 - s;
        on[(k + 1) % 3] = s;
        if (over(weighted(c, on), o, w)) {
          side == 0 ? offer(on, w) : offer(w, on);
        }
      }
    }
  }
  return out;
}

// A tree of boxes over the cells of one side.
struct CellTree {
  struct Node {
    std::array<double, 6> box;
    int first, count;  // of `order`, for a leaf
    int left, right;   // -1 for a leaf
  };
  const std::vector<Cell>& cells;
  std::vector<int> order;
  std::vector<Node> nodes;

  explicit CellTree(const std::vector<Cell>& c) : cells(c), order(c.size()) {
    for (std::size_t i = 0; i < c.size(); ++i) {
      order[i] = static_cast<int>(i);
    }
    build(0, static_cast<int>(c.size()));
  }

  int build(int first, int count) {
    const double inf = std::numeric_limits<double>::infinity();
    Node n{{inf, inf, inf, -inf, -inf, -inf}, first, count, -1, -1};
    for (int i = first; i < first + count; ++i) {
      for (const gp_XYZ& p : cells[order[i]].p) {
        for (int k = 0; k < 3; ++k) {
          n.box[k] = std::min(n.box[k], p.Coord(k + 1));
          n.box[k + 3] = std::max(n.box[k + 3], p.Coord(k + 1));
        }
      }
    }
    const int at = static_cast<int>(nodes.size());
    nodes.push_back(n);
    if (count > 4) {
      int axis = 0;
      for (int k = 1; k < 3; ++k) {
        if (n.box[k + 3] - n.box[k] > n.box[axis + 3] - n.box[axis]) {
          axis = k;
        }
      }
      std::stable_sort(order.begin() + first, order.begin() + first + count, [&](int x, int y) {
        const auto mid = [&](int c) {
          const std::array<gp_XYZ, 3>& p = cells[c].p;
          return p[0].Coord(axis + 1) + p[1].Coord(axis + 1) + p[2].Coord(axis + 1);
        };
        return mid(x) < mid(y);
      });
      const int half = count / 2;
      const int left = build(first, half);
      const int right = build(first + half, count - half);
      nodes[at].left = left;
      nodes[at].right = right;
    }
    return at;
  }
};

// Hand every pair of cells closer than `limit()` to `take`, near boxes first.
template <typename Limit, typename Take>
void near_cells(const CellTree& a, int i, const CellTree& b, int j, const Limit& limit,
                const Take& take) {
  const CellTree::Node &na = a.nodes[i], &nb = b.nodes[j];
  if (box_distance(na.box, nb.box) >= limit()) {
    return;
  }
  if (na.left < 0 && nb.left < 0) {
    for (int k = na.first; k < na.first + na.count; ++k) {
      for (int l = nb.first; l < nb.first + nb.count; ++l) {
        const Near n = cell_distance(a.cells, a.order[k], b.cells, b.order[l]);
        if (n.dist < limit()) {
          take(n);
        }
      }
    }
    return;
  }
  // Split the side with more cells.
  const bool split_a = nb.left < 0 || (na.left >= 0 && na.count >= nb.count);
  std::array<std::pair<int, int>, 2> kids =
      split_a ? std::array<std::pair<int, int>, 2>{{{na.left, j}, {na.right, j}}}
              : std::array<std::pair<int, int>, 2>{{{i, nb.left}, {i, nb.right}}};
  const auto gap = [&](const std::pair<int, int>& k) {
    return box_distance(a.nodes[k.first].box, b.nodes[k.second].box);
  };
  if (gap(kids[1]) < gap(kids[0])) {
    std::swap(kids[0], kids[1]);
  }
  for (const auto& k : kids) {
    near_cells(a, k.first, b, k.second, limit, take);
  }
}

// ---- polishing a place on the exact geometry -------------------------------------------

// A point, curve or surface with its parameters' range.
struct Carrier {
  int dim = 0;
  gp_Pnt point;
  BRepAdaptor_Curve curve;
  BRepAdaptor_Surface surface;
  TopoDS_Face face;
  std::array<double, 2> lo{0.0, 0.0}, hi{0.0, 0.0};
  // A closed parameter runs on past its range.
  std::array<double, 2> period{0.0, 0.0};

  explicit Carrier(const TopoDS_Shape& s) {
    if (s.ShapeType() == TopAbs_VERTEX) {
      point = BRep_Tool::Pnt(TopoDS::Vertex(s));
    } else if (s.ShapeType() == TopAbs_EDGE) {
      dim = 1;
      curve.Initialize(TopoDS::Edge(s));
      lo[0] = curve.FirstParameter();
      hi[0] = curve.LastParameter();
    } else {
      dim = 2;
      face = TopoDS::Face(s);
      surface.Initialize(face, Standard_False);
      BRepTools::UVBounds(face, lo[0], hi[0], lo[1], hi[1]);
      period[0] = surface.IsUPeriodic() ? surface.UPeriod() : 0.0;
      period[1] = surface.IsVPeriodic() ? surface.VPeriod() : 0.0;
    }
  }

  // The point, its first derivatives and its second ones (uu, vv, uv).
  void at(const double* x, gp_XYZ& p, std::array<gp_XYZ, 2>& d, std::array<gp_XYZ, 3>& dd) const {
    gp_Pnt q = point;
    gp_Vec du, dv, duu, dvv, duv;
    if (dim == 1) {
      curve.D2(x[0], q, du, duu);
    } else if (dim == 2) {
      surface.D2(x[0], x[1], q, du, dv, duu, dvv, duv);
    }
    p = q.XYZ();
    d = {du.XYZ(), dv.XYZ()};
    dd = {duu.XYZ(), dvv.XYZ(), duv.XYZ()};
  }

  void keep_in_range(double* x) const {
    for (int k = 0; k < dim; ++k) {
      if (!(period[k] > 0.0)) {
        x[k] = std::clamp(x[k], lo[k], hi[k]);
      }
    }
  }

  // Whether parameter `k` sits at an end of its range and downhill leads out of it.
  bool pushed_out(const double* x, int k, double slope) const {
    return !(period[k] > 0.0) && ((x[k] <= lo[k] && slope > 0.0) || (x[k] >= hi[k] && slope < 0.0));
  }

  // Whether the point at `x` belongs to the sub-shape (a face is only part of its surface).
  bool holds(const double* x) const {
    if (dim < 2) {
      return true;
    }
    gp_Pnt2d uv(x[0], x[1]);
    for (int k = 0; k < 2; ++k) {
      if (period[k] > 0.0) {
        const double turns = std::floor((uv.Coord(k + 1) - lo[k]) / period[k] + 1e-9);
        uv.SetCoord(k + 1, uv.Coord(k + 1) - turns * period[k]);
      }
    }
    const BRepClass_FaceClassifier in(face, uv, Precision::Confusion());
    return in.State() == TopAbs_IN || in.State() == TopAbs_ON;
  }
};

// Walk from the parameters `x` of `a` and `y` of `b` to the nearest place where their distance
// is smallest (Newton, damped until a step helps). The points there.
std::pair<gp_XYZ, gp_XYZ> polish(const Carrier& a, double* x, const Carrier& b, double* y) {
  const int n = a.dim + b.dim;
  a.keep_in_range(x);
  b.keep_in_range(y);
  gp_XYZ p, q;
  std::array<gp_XYZ, 2> da, db;
  std::array<gp_XYZ, 3> dda, ddb;
  a.at(x, p, da, dda);
  b.at(y, q, db, ddb);
  double damp = 1e-3;
  for (int round = 0; round < 60 && n > 0; ++round) {
    const gp_XYZ r = p - q;
    std::array<gp_XYZ, 4> col;
    for (int k = 0; k < a.dim; ++k) {
      col[k] = da[k];
    }
    for (int k = 0; k < b.dim; ++k) {
      col[a.dim + k] = db[k].Reversed();
    }
    double grad[4], hess[4][4];
    bool still = true;  // the line between the points is square to both
    std::array<bool, 4> held{};
    for (int i = 0; i < n; ++i) {
      grad[i] = col[i].Dot(r);
      held[i] = i < a.dim ? a.pushed_out(x, i, grad[i]) : b.pushed_out(y, i - a.dim, grad[i]);
      still = still && (held[i] || std::fabs(grad[i]) <=
                                       1e-13 * col[i].Modulus() * (1.0 + r.Modulus()));
      for (int j = 0; j < n; ++j) {
        hess[i][j] = col[i].Dot(col[j]);
      }
    }
    if (still) {
      break;
    }
    for (int i = 0; i < a.dim; ++i) {
      for (int j = 0; j < a.dim; ++j) {
        hess[i][j] += r.Dot(i == j ? dda[i] : dda[2]);
      }
    }
    for (int i = 0; i < b.dim; ++i) {
      for (int j = 0; j < b.dim; ++j) {
        hess[a.dim + i][a.dim + j] -= r.Dot(i == j ? ddb[i] : ddb[2]);
      }
    }
    // The others move as if a held parameter were a constant.
    for (int i = 0; i < n; ++i) {
      if (held[i]) {
        grad[i] = 0.0;
        for (int j = 0; j < n; ++j) {
          hess[i][j] = hess[j][i] = i == j ? 1.0 : 0.0;
        }
      }
    }
    bool moved = false;
    for (; damp < 1e12 && !moved; damp *= 8.0) {
      // Cholesky of the damped matrix: it exists only where the step goes downhill.
      double l[4][4] = {}, step[4];
      bool ok = true;
      for (int i = 0; i < n && ok; ++i) {
        for (int j = 0; j <= i; ++j) {
          double v = hess[i][j] + (i == j ? damp * (col[i].Dot(col[i]) + 1e-30) : 0.0);
          for (int k = 0; k < j; ++k) {
            v -= l[i][k] * l[j][k];
          }
          if (i == j) {
            ok = v > 0.0;
            l[i][i] = ok ? std::sqrt(v) : 1.0;
          } else {
            l[i][j] = v / l[j][j];
          }
        }
      }
      if (!ok) {
        continue;
      }
      for (int i = 0; i < n; ++i) {
        double v = -grad[i];
        for (int k = 0; k < i; ++k) {
          v -= l[i][k] * step[k];
        }
        step[i] = v / l[i][i];
      }
      for (int i = n - 1; i >= 0; --i) {
        for (int k = i + 1; k < n; ++k) {
          step[i] -= l[k][i] * step[k];
        }
        step[i] /= l[i][i];
      }
      double x2[2] = {x[0], x[1]}, y2[2] = {y[0], y[1]};
      for (int k = 0; k < a.dim; ++k) {
        x2[k] += step[k];
      }
      for (int k = 0; k < b.dim; ++k) {
        y2[k] += step[a.dim + k];
      }
      a.keep_in_range(x2);
      b.keep_in_range(y2);
      gp_XYZ p2, q2;
      std::array<gp_XYZ, 2> da2, db2;
      std::array<gp_XYZ, 3> dda2, ddb2;
      a.at(x2, p2, da2, dda2);
      b.at(y2, q2, db2, ddb2);
      if ((p2 - q2).SquareModulus() < r.SquareModulus()) {
        std::copy(x2, x2 + 2, x);
        std::copy(y2, y2 + 2, y);
        p = p2, q = q2, da = da2, db = db2, dda = dda2, ddb = ddb2;
        moved = true;
        damp /= 64.0;
      }
    }
    if (!moved) {
      break;  // no better point within rounding
    }
  }
  return {p, q};
}

// Whether a mesh of the face or edge `s` only comes near it.
bool is_round(const TopoDS_Shape& s) {
  if (s.ShapeType() == TopAbs_FACE &&
      BRepAdaptor_Surface(TopoDS::Face(s), Standard_False).GetType() != GeomAbs_Plane) {
    return true;
  }
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(s, TopAbs_EDGE, edges);
  for (int i = 1; i <= edges.Extent(); ++i) {
    const TopoDS_Edge& e = TopoDS::Edge(edges(i));
    if (!BRep_Tool::Degenerated(e) && BRepAdaptor_Curve(e).GetType() != GeomAbs_Line) {
      return true;
    }
  }
  return false;
}

// One side of the search by mesh: the cells of the atoms in reach, and their borders.
struct Side {
  std::vector<TopoDS_Shape> atoms;
  std::vector<Cell> cells;
  // How far the mesh may lie from the exact shape. Twice what it was asked for, because the
  // mesher checks its chords at samples only. A flat face counts too: its round borders are
  // chords. 0 where every cell is exact.
  double deviation = 0.0;
  // Per atom, made when a place on it is polished: the atom itself, then its borders.
  struct Parts {
    Carrier self;
    std::vector<std::unique_ptr<Carrier>> borders;
    std::vector<std::vector<std::pair<double, gp_XYZ>>> samples;  // along each border
  };
  std::map<int, std::unique_ptr<Parts>> parts;

  Side(const Atoms& all, const std::vector<bool>& in_reach, double deflection) {
    BRep_Builder builder;
    TopoDS_Compound faces;
    builder.MakeCompound(faces);
    TopTools_IndexedMapOfShape borders;
    bool round = false;
    for (std::size_t i = 0; i < all.shapes.size(); ++i) {
      if (in_reach[i] && all.kinds[i] == 2) {
        builder.Add(faces, all.shapes[i]);
        round = round || is_round(all.shapes[i]);
        atoms.push_back(all.shapes[i]);
        TopExp::MapShapes(all.shapes[i], borders);
      }
    }
    if (!atoms.empty()) {
      const TopoDS_Shape copy = private_operand(faces, "the mesh to measure on");
      mesh_for_export(copy, deflection);
      int k = 0;
      for (TopExp_Explorer ex(copy, TopAbs_FACE); ex.More(); ex.Next(), ++k) {
        add_face(TopoDS::Face(ex.Current()), k);
      }
    }
    // Edges and vertices that bound no face in reach stand for themselves.
    for (std::size_t i = 0; i < all.shapes.size(); ++i) {
      if (in_reach[i] && all.kinds[i] < 2 && !borders.Contains(all.shapes[i])) {
        atoms.push_back(all.shapes[i]);
        const int k = static_cast<int>(atoms.size()) - 1;
        if (all.kinds[i] == 0) {
          const gp_XYZ p = BRep_Tool::Pnt(TopoDS::Vertex(all.shapes[i])).XYZ();
          cells.push_back({{p, p, p}, {}, k});
        } else {
          add_edge(TopoDS::Edge(all.shapes[i]), k, deflection);
          round = round || is_round(all.shapes[i]);
        }
      }
    }
    deviation = round ? 2.0 * deflection : 0.0;
  }

  void add_face(const TopoDS_Face& face, int atom) {
    TopLoc_Location loc;
    const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
    if (tri.IsNull() || tri->NbTriangles() == 0 || !tri->HasUVNodes()) {
      throw std::runtime_error("a face could not be meshed");
    }
    for (int i = 1; i <= tri->NbTriangles(); ++i) {
      Cell c;
      c.atom = atom;
      for (int k = 0; k < 3; ++k) {
        const int n = tri->Triangle(i).Value(k + 1);
        c.p[k] = tri->Node(n).Transformed(loc.Transformation()).XYZ();
        c.uv[k] = tri->UVNode(n).XY();
      }
      cells.push_back(c);
    }
  }

  void add_edge(const TopoDS_Edge& edge, int atom, double deflection) {
    const BRepAdaptor_Curve curve(edge);
    const GCPnts_QuasiUniformDeflection samples(curve, deflection);
    if (!samples.IsDone() || samples.NbPoints() < 2) {
      throw std::runtime_error("an edge could not be sampled");
    }
    for (int i = 1; i < samples.NbPoints(); ++i) {
      const gp_XYZ p = samples.Value(i).XYZ(), q = samples.Value(i + 1).XYZ();
      const gp_XY s(samples.Parameter(i), 0.0), t(samples.Parameter(i + 1), 0.0);
      cells.push_back({{p, q, q}, {s, t, t}, atom});
    }
  }

  const Parts& parts_of(int atom) {
    std::unique_ptr<Parts>& slot = parts[atom];
    if (!slot) {
      slot.reset(new Parts{Carrier(atoms[atom]), {}, {}});
      if (atoms[atom].ShapeType() == TopAbs_FACE) {
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(atoms[atom], TopAbs_EDGE, edges);
        for (int i = 1; i <= edges.Extent(); ++i) {
          if (BRep_Tool::Degenerated(TopoDS::Edge(edges(i)))) {
            continue;
          }
          slot->borders.push_back(std::make_unique<Carrier>(edges(i)));
          const Carrier& c = *slot->borders.back();
          std::vector<std::pair<double, gp_XYZ>> along;
          for (int k = 0; k <= 32; ++k) {
            const double t = c.lo[0] + (c.hi[0] - c.lo[0]) * k / 32.0;
            along.emplace_back(t, c.curve.Value(t).XYZ());
          }
          slot->samples.push_back(std::move(along));
        }
      }
    }
    return *slot;
  }

  // Where to start from for a place `w` on `cell`: on its atom, and on the borders of the atom
  // closest to it, where the closest point lies when it is not inside the face.
  std::vector<std::pair<const Carrier*, gp_XY>> starts(int cell, const std::array<double, 3>& w) {
    const Cell& c = cells[cell];
    const Parts& p = parts_of(c.atom);
    std::vector<std::pair<const Carrier*, gp_XY>> out;
    out.emplace_back(&p.self, c.uv[0] * w[0] + c.uv[1] * w[1] + c.uv[2] * w[2]);
    const gp_XYZ here = weighted(c.p, w);
    std::vector<std::tuple<double, std::size_t, double>> near;
    for (std::size_t i = 0; i < p.borders.size(); ++i) {
      std::pair<double, double> best{std::numeric_limits<double>::infinity(), 0.0};
      for (std::size_t k = 0; k + 1 < p.samples[i].size(); ++k) {
        const auto& [t0, q0] = p.samples[i][k];
        const auto& [t1, q1] = p.samples[i][k + 1];
        const gp_XYZ along = q1 - q0;
        const double l2 = along.SquareModulus();
        const double s = l2 > 0.0 ? std::clamp((here - q0).Dot(along) / l2, 0.0, 1.0) : 0.0;
        best = std::min(best, {(q0 + along * s - here).SquareModulus(), t0 + (t1 - t0) * s});
      }
      near.emplace_back(best.first, i, best.second);
    }
    std::sort(near.begin(), near.end());
    for (std::size_t i = 0; i < std::min<std::size_t>(near.size(), 4); ++i) {
      out.emplace_back(p.borders[std::get<1>(near[i])].get(), gp_XY(std::get<2>(near[i]), 0.0));
    }
    return out;
  }
};

// Offer every closest place of the two sides that their meshes show and that could beat
// `best()`. Returns a distance the true one does not exceed, by the meshes.
template <typename Best, typename Offer>
double search_by_mesh(Side& a, Side& b, const Best& best, const Offer& offer) {
  if (a.cells.empty() || b.cells.empty()) {
    return best();
  }
  const double slack = a.deviation + b.deviation;
  const CellTree ta(a.cells), tb(b.cells);
  const auto try_at = [&](const Near& n) {
    for (const auto& [ca, ua] : a.starts(n.a, n.wa)) {
      for (const auto& [cb, ub] : b.starts(n.b, n.wb)) {
        double x[2] = {ua.X(), ua.Y()}, y[2] = {ub.X(), ub.Y()};
        const auto [p, q] = polish(*ca, x, *cb, y);
        if ((p - q).Modulus() < best() && ca->holds(x) && cb->holds(y)) {
          offer(gp_Pnt(p), gp_Pnt(q));
        }
      }
    }
  };
  Near closest{best() + slack, -1, -1, {}, {}};
  near_cells(ta, 0, tb, 0, [&] { return closest.dist; }, [&](const Near& n) { closest = n; });
  if (closest.a < 0) {
    return best();
  }
  try_at(closest);
  // Other places the meshes cannot tell from the closest one: the nearest of each
  // neighbourhood.
  std::vector<Near> rest;
  const double limit = best() + slack;
  const std::size_t enough = 200000;
  near_cells(
      ta, 0, tb, 0, [&] { return rest.size() < enough ? limit : 0.0; },
      [&](const Near& n) { rest.push_back(n); });
  std::stable_sort(rest.begin(), rest.end(),
                   [](const Near& x, const Near& y) { return x.dist < y.dist; });
  const auto diagonal = [](const CellTree& t) {
    const std::array<double, 6>& r = t.nodes[0].box;
    return gp_XYZ(r[3] - r[0], r[4] - r[1], r[5] - r[2]).Modulus();
  };
  const double apart = 0.05 * std::min(diagonal(ta), diagonal(tb));
  std::vector<std::tuple<int, int, gp_XYZ, gp_XYZ>> tried;
  for (const Near& n : rest) {
    if (tried.size() >= 64 || best() <= Precision::Confusion()) {
      break;
    }
    const Cell &ca = a.cells[n.a], &cb = b.cells[n.b];
    const gp_XYZ p = weighted(ca.p, n.wa), q = weighted(cb.p, n.wb);
    const bool known = std::any_of(tried.begin(), tried.end(), [&](const auto& t) {
      return std::get<0>(t) == ca.atom && std::get<1>(t) == cb.atom &&
             (std::get<2>(t) - p).Modulus() <= apart && (std::get<3>(t) - q).Modulus() <= apart;
    });
    if (!known) {
      tried.emplace_back(ca.atom, cb.atom, p, q);
      try_at(n);
    }
  }
  return closest.dist + slack;
}

// A point of `inner` inside a solid of `outer`, once their boundaries are known to be apart.
bool point_inside(const TopoDS_Shape& outer, const TopoDS_Shape& inner, gp_Pnt& where) {
  if (!holds_inside(outer, inner, nullptr)) {
    return false;
  }
  std::vector<gp_Pnt> probes;
  collect_piece_probes(inner, probes);
  for (const gp_Pnt& p : probes) {
    if (holds_inside(outer, BRepBuilderAPI_MakeVertex(p).Vertex(), nullptr)) {
      where = p;
      return true;
    }
  }
  return false;
}

// Offer the closest points of every pair of atoms nearer than `best()` as BRepExtrema finds
// them, nearest boxes first. It is handed no boxes of its own: BRepBndLib's are samples that
// can fall short of a curved wall, and then it drops the pair that is closest.
template <typename Best, typename Offer>
void search_by_kernel(const Atoms& as, const Atoms& bs, const Best& best, const Offer& offer) {
  struct Pair {
    double apart;
    int kinds;
    std::size_t i, j;
  };
  std::vector<Pair> pairs;
  for (std::size_t i = 0; i < as.shapes.size(); ++i) {
    for (std::size_t j = 0; j < bs.shapes.size(); ++j) {
      const double apart = box_distance(as.boxes[i], bs.boxes[j]);
      if (apart < best()) {
        pairs.push_back({apart, as.kinds[i] + bs.kinds[j], i, j});
      }
    }
  }
  std::sort(pairs.begin(), pairs.end(), [](const Pair& x, const Pair& y) {
    return std::tie(x.apart, x.kinds, x.i, x.j) < std::tie(y.apart, y.kinds, y.i, y.j);
  });
  const Bnd_Box same(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(1.0, 1.0, 1.0));
  for (const Pair& p : pairs) {
    if (p.apart >= best()) {
      break;
    }
    const BRepExtrema_DistanceSS tool(as.shapes[p.i], bs.shapes[p.j], same, same, best(),
                                      Precision::Confusion());
    const BRepExtrema_SeqOfSolution &on_a = tool.Seq1Value(), &on_b = tool.Seq2Value();
    for (int k = 1; k <= std::min(on_a.Length(), on_b.Length()); ++k) {
      // On long spline walls its distance may not be that of its points: theirs counts.
      offer(on_a.Value(k).Point(), on_b.Value(k).Point());
    }
  }
}

}  // namespace

// The smallest distance between a point of `a` and one of `b`. A body wholly inside a solid
// has distance 0 (as `separation` says it). One thread, in a fixed order: of several equally
// close places the same one is named.
ClosestRaw closest_points(const OcctCtx& ctx, const SubShapeRaw& a, const SubShapeRaw& b) {
  try {
    const TopoDS_Shape sa = resolve(ctx, a), sb = resolve(ctx, b);
    const Atoms as(sa), bs(sb);
    double distance = std::numeric_limits<double>::infinity();
    gp_Pnt pa, pb;
    const auto best = [&] { return distance; };
    const auto offer = [&](const gp_Pnt& p, const gp_Pnt& q) {
      const double d = p.Distance(q);
      // A gain within rounding would let the place named depend on the last bit.
      if (d < distance - 1e-12) {
        distance = d;
        pa = p;
        pb = q;
      }
    };
    for (std::size_t i = 0; i < as.shapes.size() && as.kinds[i] == 0; ++i) {
      for (std::size_t j = 0; j < bs.shapes.size() && bs.kinds[j] == 0; ++j) {
        offer(BRep_Tool::Pnt(TopoDS::Vertex(as.shapes[i])),
              BRep_Tool::Pnt(TopoDS::Vertex(bs.shapes[j])));
      }
    }
    if (!std::isfinite(distance)) {
      throw std::runtime_error("a shape without a vertex cannot be measured");
    }
    // Only what is nearer than the nearest vertices is meshed.
    std::vector<bool> near_a(as.shapes.size(), false), near_b(bs.shapes.size(), false);
    for (std::size_t i = 0; i < as.shapes.size(); ++i) {
      for (std::size_t j = 0; j < bs.shapes.size(); ++j) {
        if (box_distance(as.boxes[i], bs.boxes[j]) < distance) {
          near_a[i] = true;
          near_b[j] = true;
        }
      }
    }
    // Coarse: the meshes only say where to look.
    const auto deflection = [](double size) { return std::clamp(5e-3 * size, 0.005, 0.5); };
    Side side_a(as, near_a, deflection(size_of(as, near_a)));
    Side side_b(bs, near_b, deflection(size_of(bs, near_b)));
    const double at_most =
        search_by_mesh(side_a, side_b, best, offer) + Precision::Confusion();
    if (distance > at_most) {
      search_by_kernel(as, bs, best, offer);
      if (distance > at_most) {
        throw std::runtime_error("the closest place could not be found exactly");
      }
    }
    if (distance > Precision::Confusion()) {
      gp_Pnt inside;
      if ((a.kind == SubKindRaw::Whole && point_inside(sa, sb, inside)) ||
          (b.kind == SubKindRaw::Whole && point_inside(sb, sa, inside))) {
        distance = 0.0;
        pa = inside;
        pb = inside;
      }
    }
    ClosestRaw out{};
    out.distance = distance;
    out.a = {pa.X(), pa.Y(), pa.Z()};
    out.b = {pb.X(), pb.Y(), pb.Z()};
    return out;
  } catch (...) {
    throw std::runtime_error(std::string("closest_points: ") + kernel_error("closest_points"));
  }
}

}  // namespace datum_occt
