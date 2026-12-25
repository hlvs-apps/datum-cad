// `closest_points`: the exact distance between two sub-shapes, and where it is taken.
//
// Both sides are meshed coarsely. The closest place of the two meshes is polished on the exact
// surfaces, which gives a first distance. Every pair of triangles that may hide a shorter one is
// then followed up: "may" is a bound, because a piece of a surface lies no farther from its
// triangle than its second derivatives allow. Such a pair is divided on the exact surfaces until
// the pieces are near enough to parabolas for one walk to find their closest place, and that
// walk is made. Nothing is passed over for lying beside a place already tried (a wavy surface
// has many closest places side by side), and a search that does not come to an end is an error.
//
// BRepExtrema is not asked. Between two curved walls its solver starts from a coarse grid and
// can settle beside the closest place (two spheres 0.02 mm apart read 0.07), and between two
// threads it takes many seconds.

#include "src/viewer.h"

#include "datum-occt/src/viewer.rs.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <tuple>
#include <utility>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Curve2d.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>

namespace datum_occt {

TopoDS_Shape sub_shape(const OcctCtx& ctx, const SubShapeRaw& s) {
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

// ---- what a piece of exact geometry can do between its corners -------------------------

// Bounds on the second and third derivatives over a box of parameters.
struct Bend {
  std::array<double, 3> second{0.0, 0.0, 0.0};      // uu, uv, vv
  std::array<double, 4> third{0.0, 0.0, 0.0, 0.0};  // uuu, uuv, uvv, vvv

  void widen(const Bend& o) {
    for (std::size_t i = 0; i < second.size(); ++i) {
      second[i] = std::max(second[i], o.second[i]);
    }
    for (std::size_t i = 0; i < third.size(); ++i) {
      third[i] = std::max(third[i], o.third[i]);
    }
  }

  // The most a piece `a` by `b` in the parameters can lie from the segment or triangle through
  // corners of it: linear interpolation over a range `a` is off by at most a^2/8 times the
  // second derivative.
  double off(double a, double b) const {
    return (second[0] * a * a + 2.0 * second[1] * a * b + second[2] * b * b) / 8.0;
  }

  // The most it can lie from its best parabola: what is left of Taylor's series after the
  // second derivative, from the middle of the piece.
  double rest(double a, double b) const {
    return (third[0] * a * a * a + 3.0 * third[1] * a * a * b + 3.0 * third[2] * a * b * b +
            third[3] * b * b * b) /
           48.0;
  }
};

// The exact geometry of an atom: a point, a curve or a surface.
struct Form {
  int dim = 0;
  gp_Pnt point;
  BRepAdaptor_Curve curve;
  BRepAdaptor_Surface surface;

  explicit Form(const TopoDS_Shape& s) {
    if (s.ShapeType() == TopAbs_VERTEX) {
      point = BRep_Tool::Pnt(TopoDS::Vertex(s));
    } else if (s.ShapeType() == TopAbs_EDGE) {
      dim = 1;
      curve.Initialize(TopoDS::Edge(s));
    } else {
      dim = 2;
      surface.Initialize(TopoDS::Face(s), Standard_False);
    }
  }

  gp_XYZ value(const gp_XY& x) const {
    return (dim == 0 ? point : dim == 1 ? curve.Value(x.X()) : surface.Value(x.X(), x.Y())).XYZ();
  }

  // How much it bends inside the box [lo, hi].
  Bend bend(const gp_XY& lo, const gp_XY& hi) const {
    if (dim == 0) {
      return {};
    }
    if (dim == 1) {
      switch (curve.GetType()) {
        case GeomAbs_Line:
          return {};
        case GeomAbs_Circle: {
          const double r = curve.Circle().Radius();
          return {{r, 0.0, 0.0}, {r, 0.0, 0.0, 0.0}};
        }
        default:
          return sampled(lo, hi);
      }
    }
    switch (surface.GetType()) {
      case GeomAbs_Plane:
        return {};
      case GeomAbs_Cylinder: {
        const double r = surface.Cylinder().Radius();
        return {{r, 0.0, 0.0}, {r, 0.0, 0.0, 0.0}};
      }
      case GeomAbs_Cone: {
        const gp_Cone c = surface.Cone();
        const double slope = std::fabs(std::sin(c.SemiAngle()));
        const double r = std::max(std::fabs(c.RefRadius() + lo.Y() * std::sin(c.SemiAngle())),
                                  std::fabs(c.RefRadius() + hi.Y() * std::sin(c.SemiAngle())));
        return {{r, slope, 0.0}, {r, slope, 0.0, 0.0}};
      }
      case GeomAbs_Sphere: {
        // Going round a ball is short near its poles.
        const double r = surface.Sphere().Radius();
        const double from = std::min(std::fabs(lo.Y()), std::fabs(hi.Y()));
        const double round = lo.Y() * hi.Y() <= 0.0 ? r : r * std::cos(from);
        const double twist = r * std::sin(std::max(std::fabs(lo.Y()), std::fabs(hi.Y())));
        return {{round, twist, r}, {round, twist, round, r}};
      }
      case GeomAbs_Torus: {
        const double r = surface.Torus().MinorRadius(), all = surface.Torus().MajorRadius() + r;
        return {{all, r, r}, {all, r, r, r}};
      }
      default:
        return sampled(lo, hi);
    }
  }

 private:
  // The derivatives of a free form, looked up once per span: between two knots it is one
  // polynomial (or a quotient of two), which a few samples and a margin bound.
  struct Spans {
    std::array<std::vector<double>, 2> ends;
    std::vector<std::unique_ptr<Bend>> most;  // of each span; null: not looked at yet
    // Where a derivative jumps, and how far at most: the first one, the second one.
    struct Jump {
      double at, first, second;
    };
    std::array<std::vector<Jump>, 2> jumps;
  };
  mutable std::unique_ptr<Spans> spans_;

  static constexpr double kMargin = 1.5;

  // The ends of the pieces along parameter `k` that are smooth to `kind`, within the atom only:
  // the surface below a face may be much longer.
  std::vector<double> pieces(int k, GeomAbs_Shape kind) const {
    if (dim == 1) {
      TColStd_Array1OfReal t(1, curve.NbIntervals(kind) + 1);
      curve.Intervals(t, kind);
      return {t.begin(), t.end()};
    }
    const BRepAdaptor_Surface s(surface.Face(), Standard_True);
    TColStd_Array1OfReal t(1, (k == 0 ? s.NbUIntervals(kind) : s.NbVIntervals(kind)) + 1);
    k == 0 ? s.UIntervals(t, kind) : s.VIntervals(t, kind);
    return {t.begin(), t.end()};
  }

  // Few knots say little about a curve that is no spline: at least eight spans.
  static std::vector<double> divided(const std::vector<double>& ends) {
    const int parts = static_cast<int>(8 / std::max<std::size_t>(1, ends.size() - 1)) + 1;
    std::vector<double> out{ends.front()};
    for (std::size_t i = 0; i + 1 < ends.size(); ++i) {
      for (int k = 1; k <= parts; ++k) {
        out.push_back(ends[i] + (ends[i + 1] - ends[i]) * k / parts);
      }
    }
    return out;
  }

  // Three places inside [lo, hi], the outer ones a hair from its ends: at a knot the
  // derivatives of the next span would be read.
  static std::array<double, 3> places(double lo, double hi) {
    const double hair = 1e-6 * (hi - lo);
    return {lo + hair, 0.5 * (lo + hi), hi - hair};
  }

  Spans& spans() const {
    if (spans_) {
      return *spans_;
    }
    auto out = std::make_unique<Spans>();
    out->ends = {std::vector<double>{0.0, 0.0}, std::vector<double>{0.0, 0.0}};
    for (int k = 0; k < dim; ++k) {
      out->ends[k] = divided(pieces(k, GeomAbs_CN));
    }
    for (int k = 0; k < dim; ++k) {
      const std::vector<double> smooth = pieces(k, GeomAbs_C2);
      for (std::size_t i = 1; i + 1 < smooth.size(); ++i) {
        const double at = smooth[i];
        const double hair = 1e-6 * std::min(at - smooth[i - 1], smooth[i + 1] - at);
        typename Spans::Jump jump{at, 0.0, 0.0};
        for (std::size_t j = 0; j + 1 < out->ends[1 - k].size(); ++j) {
          for (const double across : places(out->ends[1 - k][j], out->ends[1 - k][j + 1])) {
            const auto [d1, dd1] = along(k, at - hair, across);
            const auto [d2, dd2] = along(k, at + hair, across);
            jump.first = std::max(jump.first, kMargin * (d2 - d1).Magnitude());
            jump.second = std::max(jump.second, kMargin * (dd2 - dd1).Magnitude());
          }
        }
        out->jumps[k].push_back(jump);
      }
    }
    out->most.resize((out->ends[0].size() - 1) * (out->ends[1].size() - 1));
    spans_ = std::move(out);
    return *spans_;
  }

  // The first two derivatives along parameter `k` at `x`, the other one being `y`.
  std::pair<gp_Vec, gp_Vec> along(int k, double x, double y) const {
    gp_Pnt p;
    gp_Vec du, dv, duu, dvv, duv;
    if (dim == 1) {
      curve.D2(x, p, du, duu);
      return {du, duu};
    }
    k == 0 ? surface.D2(x, y, p, du, dv, duu, dvv, duv)
           : surface.D2(y, x, p, du, dv, duu, dvv, duv);
    return k == 0 ? std::make_pair(du, duu) : std::make_pair(dv, dvv);
  }

  Bend sampled(const gp_XY& lo, const gp_XY& hi) const {
    Spans& s = spans();
    std::array<std::size_t, 2> first{0, 0}, last{0, 0};
    for (int k = 0; k < dim; ++k) {
      const std::vector<double>& e = s.ends[k];
      const auto span = [&](double x) {
        const auto after = std::upper_bound(e.begin() + 1, e.end() - 1, x);
        return static_cast<std::size_t>(after - e.begin()) - 1;
      };
      first[k] = span(lo.Coord(k + 1));
      last[k] = span(hi.Coord(k + 1));
    }
    Bend most;
    const std::size_t row = s.ends[1].size() - 1;
    for (std::size_t i = first[0]; i <= last[0]; ++i) {
      for (std::size_t j = first[1]; j <= last[1]; ++j) {
        std::unique_ptr<Bend>& m = s.most[i * row + j];
        if (!m) {
          m = std::make_unique<Bend>(look(s, i, j));
        }
        most.widen(*m);
      }
    }
    // A jump of the first derivative inside a range `a` puts a chord off by a/4 times the jump,
    // and one of the second derivative a parabola by a^2/8 times it: as much as these
    // derivatives would.
    for (int k = 0; k < dim; ++k) {
      const double a = hi.Coord(k + 1) - lo.Coord(k + 1);
      for (const typename Spans::Jump& j : s.jumps[k]) {
        if (j.at > lo.Coord(k + 1) && j.at < hi.Coord(k + 1)) {
          most.second[2 * k] += 2.0 * j.first / a;
          most.third[3 * k] += 12.0 * j.first / (a * a) + 6.0 * j.second / a;
        }
      }
    }
    return most;
  }

  Bend look(const Spans& s, std::size_t i, std::size_t j) const {
    Bend most;
    gp_Pnt p;
    gp_Vec du, dv, duu, dvv, duv, duuu, dvvv, duuv, duvv;
    const auto size = [](const gp_Vec& v) { return kMargin * v.Magnitude(); };
    for (const double u : places(s.ends[0][i], s.ends[0][i + 1])) {
      if (dim == 1) {
        curve.D3(u, p, du, duu, duuu);
        most.widen({{size(duu), 0.0, 0.0}, {size(duuu), 0.0, 0.0, 0.0}});
        continue;
      }
      for (const double v : places(s.ends[1][j], s.ends[1][j + 1])) {
        surface.D3(u, v, p, du, dv, duu, dvv, duv, duuu, dvvv, duuv, duvv);
        most.widen({{size(duu), size(duv), size(dvv)},
                    {size(duuu), size(duuv), size(duvv), size(dvvv)}});
      }
    }
    return most;
  }
};

// A distance two spherical faces keep from each other: a ball and its socket run side by side
// over an area, and following up all of it takes a second. 0 for anything else.
double between_balls(const Form& a, const Form& b) {
  if (a.dim < 2 || b.dim < 2 || a.surface.GetType() != GeomAbs_Sphere ||
      b.surface.GetType() != GeomAbs_Sphere) {
    return 0.0;
  }
  const gp_Sphere s = a.surface.Sphere(), t = b.surface.Sphere();
  const double d = s.Location().Distance(t.Location());
  return std::max(
      {0.0, d - s.Radius() - t.Radius(), std::fabs(s.Radius() - t.Radius()) - d});
}

// ---- the closest places of two meshes --------------------------------------------------

// A piece of the border of a face between two corners of a cell. Where a border is curved the
// face reaches past the cell's side, or not as far.
struct Rim {
  int border = -1;  // of the atom, in the order its edges are explored
  double from = 0.0, to = 0.0;
};

// A mesh triangle, or a segment or point (corners repeated), of one atom of a side, with the
// atom's parameters at its corners.
struct Cell {
  std::array<gp_XYZ, 3> p;
  std::array<gp_XY, 3> uv;
  int atom;
  std::array<Rim, 3> rims{};  // from corner k to corner k + 1
  // How much the exact piece it stands for bends, the most it can lie from the cell, and the
  // most from its best parabola.
  Bend bend{};
  double off = 0.0, rest = 0.0;
  // A ball around the exact piece.
  gp_XYZ middle;
  double reach = 0.0;
  std::array<int, 2> halves{-1, -1};  // once it was divided
};

// A distance the exact pieces of two cells keep, found at a glance.
double at_least(const Cell& a, const Cell& b) {
  return (a.middle - b.middle).Modulus() - a.reach - b.reach;
}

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
    const double d = (weighted(a, wa) - weighted(b, wb)).SquareModulus();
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
  out.dist = std::sqrt(out.dist);
  return out;
}

// A tree of boxes over the cells of one side.
struct CellTree {
  struct Node {
    std::array<double, 6> box;
    double off;  // the most of its cells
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
    Node n{{inf, inf, inf, -inf, -inf, -inf}, 0.0, first, count, -1, -1};
    for (int i = first; i < first + count; ++i) {
      n.off = std::max(n.off, cells[order[i]].off);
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

// Hand every pair of cells closer than `limit()` to `take`, near boxes first. `exact`: the
// pairs whose exact pieces may be closer than that.
template <typename Limit, typename Take>
void near_cells(const CellTree& a, int i, const CellTree& b, int j, bool exact,
                const Limit& limit, const Take& take) {
  const CellTree::Node &na = a.nodes[i], &nb = b.nodes[j];
  const auto gap = [&](int k, int l) {
    const CellTree::Node &x = a.nodes[k], &y = b.nodes[l];
    return box_distance(x.box, y.box) - (exact ? x.off + y.off : 0.0);
  };
  if (gap(i, j) >= limit()) {
    return;
  }
  if (na.left < 0 && nb.left < 0) {
    for (int k = na.first; k < na.first + na.count; ++k) {
      for (int l = nb.first; l < nb.first + nb.count; ++l) {
        if (exact && at_least(a.cells[a.order[k]], b.cells[b.order[l]]) >= limit()) {
          continue;
        }
        const Near n = cell_distance(a.cells, a.order[k], b.cells, b.order[l]);
        if (n.dist - (exact ? a.cells[n.a].off + b.cells[n.b].off : 0.0) < limit()) {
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
  if (gap(kids[1].first, kids[1].second) < gap(kids[0].first, kids[0].second)) {
    std::swap(kids[0], kids[1]);
  }
  for (const auto& k : kids) {
    near_cells(a, k.first, b, k.second, exact, limit, take);
  }
}

// ---- polishing a place on the exact geometry -------------------------------------------

// A point, curve or surface with its parameters' range.
struct Carrier : Form {
  struct Range {
    std::array<double, 2> lo{0.0, 0.0}, hi{0.0, 0.0};
    // A closed parameter runs on past its range.
    std::array<double, 2> period{0.0, 0.0};
  };

  explicit Carrier(const TopoDS_Shape& s) : Form(s) {}

  // Made when a place on it is polished: a face has to ask all of its borders.
  const Range& range() const {
    if (!range_) {
      range_ = std::make_unique<Range>();
      Range& r = *range_;
      if (dim == 1) {
        r.lo[0] = curve.FirstParameter();
        r.hi[0] = curve.LastParameter();
      } else if (dim == 2) {
        BRepTools::UVBounds(surface.Face(), r.lo[0], r.hi[0], r.lo[1], r.hi[1]);
        r.period[0] = surface.IsUPeriodic() ? surface.UPeriod() : 0.0;
        r.period[1] = surface.IsVPeriodic() ? surface.VPeriod() : 0.0;
      }
    }
    return *range_;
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
    const Range& r = range();
    for (int k = 0; k < dim; ++k) {
      if (!(r.period[k] > 0.0)) {
        x[k] = std::clamp(x[k], r.lo[k], r.hi[k]);
      }
    }
  }

  // Whether parameter `k` sits at an end of its range and downhill leads out of it.
  bool pushed_out(const double* x, int k, double slope) const {
    const Range& r = range();
    return !(r.period[k] > 0.0) &&
           ((x[k] <= r.lo[k] && slope > 0.0) || (x[k] >= r.hi[k] && slope < 0.0));
  }

  // Whether the point at `x` belongs to the sub-shape (a face is only part of its surface).
  bool holds(const double* x) const {
    if (dim < 2) {
      return true;
    }
    const Range& r = range();
    gp_Pnt2d uv(x[0], x[1]);
    for (int k = 0; k < 2; ++k) {
      if (r.period[k] > 0.0) {
        const double turns = std::floor((uv.Coord(k + 1) - r.lo[k]) / r.period[k] + 1e-9);
        uv.SetCoord(k + 1, uv.Coord(k + 1) - turns * r.period[k]);
      }
    }
    if (!inside_) {
      inside_ = std::make_unique<BRepTopAdaptor_FClass2d>(surface.Face(), Precision::Confusion());
    }
    return inside_->Perform(uv) != TopAbs_OUT;
  }

 private:
  mutable std::unique_ptr<Range> range_;
  mutable std::unique_ptr<BRepTopAdaptor_FClass2d> inside_;
};

// The parabola that stands for a small piece of a carrier, inside the piece's box of
// parameters: walking on it costs nothing next to the kernel's evaluations.
struct Parabola {
  int dim;
  std::array<double, 2> lo, hi, middle;
  gp_XYZ p;
  std::array<gp_XYZ, 2> d;
  std::array<gp_XYZ, 3> dd;

  Parabola(const Carrier& of, const std::array<double, 2>& low, const std::array<double, 2>& high)
      : dim(of.dim), lo(low), hi(high) {
    middle = {0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])};
    of.at(middle.data(), p, d, dd);
  }

  void at(const double* x, gp_XYZ& q, std::array<gp_XYZ, 2>& e, std::array<gp_XYZ, 3>& ee) const {
    const double u = x[0] - middle[0], v = x[1] - middle[1];
    q = p + d[0] * u + d[1] * v + dd[0] * (0.5 * u * u) + dd[1] * (0.5 * v * v) + dd[2] * (u * v);
    e = {d[0] + dd[0] * u + dd[2] * v, d[1] + dd[1] * v + dd[2] * u};
    ee = dd;
  }

  void keep_in_range(double* x) const {
    for (int k = 0; k < dim; ++k) {
      x[k] = std::clamp(x[k], lo[k], hi[k]);
    }
  }

  bool pushed_out(const double* x, int k, double slope) const {
    return (x[k] <= lo[k] && slope > 0.0) || (x[k] >= hi[k] && slope < 0.0);
  }
};

// Walk from the parameters `x` of `a` and `y` of `b` to the nearest place where their distance
// is smallest (Newton, damped until a step helps). The points there. `enough(distance, gain)`
// is asked before every step, with what the step should gain, and ends the walk.
template <typename A, typename B, typename Enough>
std::pair<gp_XYZ, gp_XYZ> polish(const A& a, double* x, const B& b, double* y,
                                 const Enough& enough) {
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
    bool moved = false, asked = false;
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
      if (!asked) {
        asked = true;
        double less = 0.0;  // half the square of the distance, by the model
        for (int i = 0; i < n; ++i) {
          less -= 0.5 * grad[i] * step[i];
        }
        const double now = r.Modulus();
        if (enough(now, now > 0.0 ? less / now : 0.0)) {
          return {p, q};
        }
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

// One side of the search by mesh: the cells of the atoms in reach, and their borders.
struct Side {
  std::vector<Cell> cells;
  // Per atom: its exact geometry and, for a face, its borders in space and in its parameters.
  struct Border {
    std::unique_ptr<Carrier> curve;
    std::unique_ptr<BRepAdaptor_Curve2d> in_face;
  };
  struct Exact {
    std::unique_ptr<Carrier> form;
    std::vector<Border> borders;
  };
  std::vector<Exact> exact;

  Side(const Atoms& all, const std::vector<bool>& in_reach, double deflection) {
    BRep_Builder builder;
    TopoDS_Compound faces;
    builder.MakeCompound(faces);
    TopTools_IndexedMapOfShape borders;
    bool any = false;
    for (std::size_t i = 0; i < all.shapes.size(); ++i) {
      if (in_reach[i] && all.kinds[i] == 2) {
        builder.Add(faces, all.shapes[i]);
        any = true;
        TopExp::MapShapes(all.shapes[i], borders);
      }
    }
    if (any) {
      const TopoDS_Shape copy = private_operand(faces, "the mesh to measure on");
      mesh_for_export(copy, deflection);
      for (TopExp_Explorer ex(copy, TopAbs_FACE); ex.More(); ex.Next()) {
        add_face(TopoDS::Face(ex.Current()));
      }
    }
    // Edges and vertices that bound no face in reach stand for themselves.
    for (std::size_t i = 0; i < all.shapes.size(); ++i) {
      if (in_reach[i] && all.kinds[i] < 2 && !borders.Contains(all.shapes[i])) {
        exact.push_back({std::make_unique<Carrier>(all.shapes[i]), {}});
        const int k = static_cast<int>(exact.size()) - 1;
        if (all.kinds[i] == 0) {
          const gp_XYZ p = exact[k].form->point.XYZ();
          Cell c{{p, p, p}, {}, k};
          add(c);
        } else {
          add_edge(k, deflection);
        }
      }
    }
  }

  // The cells of the next atom, a face whose meshed copy is `face`.
  void add_face(const TopoDS_Face& face) {
    const int atom = static_cast<int>(exact.size());
    exact.push_back({std::make_unique<Carrier>(face), {}});
    const Form& form = *exact.back().form;
    TopLoc_Location loc;
    const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
    if (tri.IsNull() || tri->NbTriangles() == 0 || !tri->HasUVNodes()) {
      throw std::runtime_error("a face could not be meshed");
    }
    // The sides of triangles that follow a border, by their nodes.
    std::map<std::pair<int, int>, Rim> rims;
    bool poles = false;
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge& edge = TopoDS::Edge(ex.Current());
      if (BRep_Tool::Degenerated(edge)) {
        poles = true;
        continue;
      }
      const Handle(Poly_PolygonOnTriangulation) line =
          BRep_Tool::PolygonOnTriangulation(edge, tri, loc);
      if (line.IsNull() || !line->HasParameters()) {
        throw std::runtime_error("a border of a face was not meshed");
      }
      std::vector<Border>& borders = exact.back().borders;
      // A seam has two lines in the parameters. The kernel tells them apart by the direction of
      // the edge, for the mesh and for the curve in different ways: the nodes decide.
      auto in_face = std::make_unique<BRepAdaptor_Curve2d>(edge, face);
      if (BRep_Tool::IsClosed(edge, face)) {
        auto other = std::make_unique<BRepAdaptor_Curve2d>(TopoDS::Edge(edge.Reversed()), face);
        const auto beside = [&](const BRepAdaptor_Curve2d& c) {
          double sum = 0.0;
          for (int i = 1; i <= line->NbNodes(); ++i) {
            sum += (c.Value(line->Parameter(i)).XY() - tri->UVNode(line->Node(i)).XY()).Modulus();
          }
          return sum;
        };
        if (beside(*other) < beside(*in_face)) {
          in_face = std::move(other);
        }
      }
      borders.push_back({std::make_unique<Carrier>(edge), std::move(in_face)});
      const int border = static_cast<int>(borders.size()) - 1;
      for (int i = 1; i < line->NbNodes(); ++i) {
        const int m = line->Node(i), n = line->Node(i + 1);
        const double s = line->Parameter(i), t = line->Parameter(i + 1);
        rims[{m, n}] = {border, s, t};
        rims[{n, m}] = {border, t, s};
      }
    }
    const auto corner = [&](Cell& c, int k, const gp_XY& uv) {
      c.uv[k] = uv;
      c.p[k] = form.value(uv);
    };
    for (int i = 1; i <= tri->NbTriangles(); ++i) {
      Cell c;
      c.atom = atom;
      std::array<int, 3> nodes;
      tri->Triangle(i).Get(nodes[0], nodes[1], nodes[2]);
      for (int k = 0; k < 3; ++k) {
        corner(c, k, tri->UVNode(nodes[k]).XY());
        const auto rim = rims.find({nodes[k], nodes[(k + 1) % 3]});
        c.rims[k] = rim == rims.end() ? Rim{} : rim->second;
      }
      if (!poles) {
        add(c);
        continue;
      }
      // At a pole one parameter means nothing, and the mesh has any value there. The triangle
      // stands for the sector between its other two corners: two cells, both up to the pole.
      int at = -1, free = 0;
      for (int k = 0; k < 3; ++k) {
        const int along = pole(form, c.uv[k]);
        if (along != 0) {
          if (at >= 0 && (c.p[k] - c.p[at]).Modulus() > Precision::Confusion()) {
            throw std::runtime_error("a face was meshed from pole to pole");
          }
          free = at < 0 ? along : 0;
          at = k;
        }
      }
      if (at < 0) {
        add(c);
      } else if (free != 0) {  // with two corners at the pole it has no area
        const int x = (at + 1) % 3, y = (at + 2) % 3;
        const auto top = [&](int side) {
          gp_XY uv = c.uv[at];
          uv.SetCoord(free, c.uv[side].Coord(free));
          return uv;
        };
        Cell one, two;
        one.atom = two.atom = atom;
        one.rims[0] = c.rims[x];
        corner(one, 0, c.uv[x]);
        corner(one, 1, c.uv[y]);
        corner(one, 2, top(y));
        corner(two, 0, c.uv[x]);
        corner(two, 1, top(y));
        corner(two, 2, top(x));
        add(one);
        add(two);
      }
    }
  }

  // The parameter (1 or 2) that moves nothing at `uv`, or 0.
  static int pole(const Form& form, const gp_XY& uv) {
    gp_Pnt p;
    gp_Vec du, dv;
    form.surface.D1(uv.X(), uv.Y(), p, du, dv);
    const double u = du.Magnitude(), v = dv.Magnitude();
    return u < 1e-9 * v ? 1 : v < 1e-9 * u ? 2 : 0;
  }

  void add_edge(int atom, double deflection) {
    const BRepAdaptor_Curve& curve = exact[atom].form->curve;
    const GCPnts_QuasiUniformDeflection samples(curve, deflection);
    if (!samples.IsDone() || samples.NbPoints() < 2) {
      throw std::runtime_error("an edge could not be sampled");
    }
    for (int i = 1; i < samples.NbPoints(); ++i) {
      const gp_XYZ p = samples.Value(i).XYZ(), q = samples.Value(i + 1).XYZ();
      const gp_XY s(samples.Parameter(i), 0.0), t(samples.Parameter(i + 1), 0.0);
      Cell c{{p, q, q}, {s, t, t}, atom};
      add(c);
    }
  }

  // How much the border on side `k` of `c` bends in space, for a piece `length` long: nothing
  // where it is straight in the parameters, because the side lies on it then.
  Bend along(const Cell& c, int k, double& length) const {
    const Rim& r = c.rims[k];
    length = std::fabs(r.to - r.from);
    if (r.border < 0 ||
        exact[c.atom].borders[r.border].in_face->GetType() == GeomAbs_Line) {
      return {};
    }
    const auto [lo, hi] = std::minmax(r.from, r.to);
    return exact[c.atom].borders[r.border].curve->bend(gp_XY(lo, 0.0), gp_XY(hi, 0.0));
  }

  // How unlike a parabola the exact piece is along side `k` of `c`.
  double rest_along(const Cell& c, int k) const {
    const gp_XY way = c.uv[(k + 1) % 3] - c.uv[k];
    double length = 0.0;
    const Bend rim = along(c, k, length);
    return std::max(c.bend.rest(std::fabs(way.X()), std::fabs(way.Y())), rim.rest(length, 0.0));
  }

  int add(Cell& c) {
    gp_XY lo = c.uv[0], hi = c.uv[0];
    for (int k = 1; k < 3; ++k) {
      for (int x = 1; x <= 2; ++x) {
        lo.SetCoord(x, std::min(lo.Coord(x), c.uv[k].Coord(x)));
        hi.SetCoord(x, std::max(hi.Coord(x), c.uv[k].Coord(x)));
      }
    }
    const gp_XY size = hi - lo;
    c.bend = exact[c.atom].form->bend(lo, hi);
    c.off = c.bend.off(size.X(), size.Y());
    c.rest = c.bend.rest(size.X(), size.Y());
    double past = 0.0;
    for (int k = 0; k < 3; ++k) {
      double length = 0.0;
      const Bend rim = along(c, k, length);
      past = std::max(past, rim.off(length, 0.0));
      c.rest = std::max(c.rest, rim.rest(length, 0.0));
    }
    if (past > 0.0) {
      // Between the border and the side the surface runs on.
      c.off = 2.0 * c.off + past;
    }
    c.middle = (c.p[0] + c.p[1] + c.p[2]) / 3.0;
    c.reach = c.off + std::sqrt(std::max({(c.p[0] - c.middle).SquareModulus(),
                                          (c.p[1] - c.middle).SquareModulus(),
                                          (c.p[2] - c.middle).SquareModulus()}));
    cells.push_back(c);
    return static_cast<int>(cells.size()) - 1;
  }

  // The two halves of cell `i`, divided where it is least like a parabola.
  std::array<int, 2> halves(int i) {
    if (cells[i].halves[0] >= 0) {
      return cells[i].halves;
    }
    const Cell c = cells[i];
    const Exact& e = exact[c.atom];
    int x = 0;
    if (e.form->dim == 2) {
      std::array<std::pair<double, double>, 3> sides;
      for (int k = 0; k < 3; ++k) {
        sides[k] = {rest_along(c, k), (c.p[(k + 1) % 3] - c.p[k]).Modulus()};
      }
      x = static_cast<int>(std::max_element(sides.begin(), sides.end()) - sides.begin());
    }
    const int y = (x + 1) % 3, z = (x + 2) % 3;
    gp_XY uv = (c.uv[x] + c.uv[y]) * 0.5;
    const Rim rim = c.rims[x];
    const double middle = 0.5 * (rim.from + rim.to);
    if (rim.border >= 0) {
      uv = e.borders[rim.border].in_face->Value(middle).XY();
    }
    const gp_XYZ p = e.form->value(uv);
    const Rim first{rim.border, rim.from, middle}, last{rim.border, middle, rim.to};
    Cell one, two;
    if (e.form->dim == 2) {
      one = {{c.p[x], p, c.p[z]}, {c.uv[x], uv, c.uv[z]}, c.atom, {first, {}, c.rims[z]}};
      two = {{p, c.p[y], c.p[z]}, {uv, c.uv[y], c.uv[z]}, c.atom, {last, c.rims[y], {}}};
    } else {
      one = {{c.p[0], p, p}, {c.uv[0], uv, uv}, c.atom};
      two = {{p, c.p[1], c.p[1]}, {uv, c.uv[1], c.uv[1]}, c.atom};
    }
    const std::array<int, 2> out{add(one), add(two)};
    cells[i].halves = out;
    return out;
  }

  // What a place on a cell may lie on: its atom, or a border along the cell.
  struct Piece {
    const Carrier* on;
    int side;  // of the cell, for a border; -1 for the atom
    Parabola like;

    // Where the place `w` of cell `c` is on it.
    std::array<double, 2> at(const Cell& c, const std::array<double, 3>& w) const {
      if (side < 0) {
        const gp_XY uv = c.uv[0] * w[0] + c.uv[1] * w[1] + c.uv[2] * w[2];
        return {uv.X(), uv.Y()};
      }
      const Rim& r = c.rims[side];
      const double both = w[side] + w[(side + 1) % 3];
      const double part = both > 0.0 ? w[(side + 1) % 3] / both : 0.5;
      return {r.from + (r.to - r.from) * part, 0.0};
    }

    // Whether a walk left it and the pieces beside it.
    bool left(const double* x) const {
      bool out = false;
      for (int k = 0; k < on->dim; ++k) {
        const double beside = like.hi[k] - like.lo[k];
        out = out || x[k] < like.lo[k] - beside || x[k] > like.hi[k] + beside;
      }
      return out;
    }
  };
  std::map<int, std::vector<Piece>> pieces;  // of the cells that were tried

  const std::vector<Piece>& pieces_of(int cell) {
    std::vector<Piece>& out = pieces[cell];
    if (out.empty()) {
      const Cell& c = cells[cell];
      const Exact& e = exact[c.atom];
      std::array<double, 2> lo, hi;
      for (int k = 0; k < 2; ++k) {
        std::tie(lo[k], hi[k]) = std::minmax(
            {c.uv[0].Coord(k + 1), c.uv[1].Coord(k + 1), c.uv[2].Coord(k + 1)});
      }
      out.push_back({e.form.get(), -1, Parabola(*e.form, lo, hi)});
      for (int k = 0; k < 3; ++k) {
        const Rim& r = c.rims[k];
        if (r.border >= 0) {
          const Carrier& border = *e.borders[r.border].curve;
          const auto [from, to] = std::minmax(r.from, r.to);
          out.push_back({&border, k, Parabola(border, {from, 0.0}, {to, 0.0})});
        }
      }
    }
    return out;
  }
};

// How unlike a parabola a piece may be, mm, for one walk to tell its closest place: two pieces
// this close to parabolas that turn little have one place where they are closest, or their
// neighbours have it. Twice this is the most the distance can be too long.
constexpr double kPlain = 5e-5;
// A gain too small to look for, mm.
constexpr double kExact = 1e-7;

// Find the smallest distance of the two sides by way of their meshes (see the top of the file).
template <typename Best, typename Offer>
void search_by_mesh(Side& a, Side& b, const Best& best, const Offer& offer) {
  if (a.cells.empty() || b.cells.empty()) {
    return;
  }
  // `far`: walk to the end wherever it leads, not only within the two pieces.
  const auto try_at = [&](const Near& n, bool far) {
    const Cell &ca = a.cells[n.a], &cb = b.cells[n.b];
    const double like = ca.rest + cb.rest;
    const auto whole = [](double, double) { return false; };
    for (const Side::Piece& s : a.pieces_of(n.a)) {
      for (const Side::Piece& t : b.pieces_of(n.b)) {
        const auto from_a = s.at(ca, n.wa), from_b = t.at(cb, n.wb);
        auto x = from_a, y = from_b;
        // A walk ends when ten times what its next step should gain would not do: near its end
        // each step gains far less than the one before.
        const double enough = best() - kExact;
        if (!far) {
          bool ruled_out = false;
          polish(s.like, x.data(), t.like, y.data(), [&](double now, double gain) {
            ruled_out = now - 10.0 * gain - like >= enough;
            return ruled_out || now - like < enough;
          });
          if (ruled_out) {
            continue;
          }
          x = from_a, y = from_b;
        }
        auto [p, q] = polish(*s.on, x.data(), *t.on, y.data(), [&](double now, double gain) {
          return !far && (now - 10.0 * gain > enough || s.left(x.data()) || t.left(y.data()));
        });
        const auto better = [&] {
          return (p - q).Modulus() < best() && s.on->holds(x.data()) && t.on->holds(y.data());
        };
        if (!far) {
          if ((p - q).Modulus() >= enough || !better()) {
            continue;
          }
          std::tie(p, q) = polish(*s.on, x.data(), *t.on, y.data(), whole);
        }
        if (better()) {
          offer(gp_Pnt(p), gp_Pnt(q));
        }
      }
    }
  };
  // The pairs of cells whose exact pieces may be closer than the best place so far, and how
  // close they may be.
  struct Open {
    double least;
    int a, b;
  };
  std::vector<Open> open;
  const auto keep = [&](const Near& n, double least) {
    const Cell &ca = a.cells[n.a], &cb = b.cells[n.b];
    least = std::max({least, n.dist - ca.off - cb.off,
                      between_balls(*a.exact[ca.atom].form, *b.exact[cb.atom].form)});
    if (least < best() - kExact) {
      open.push_back({least, n.a, n.b});
    }
  };
  {
    const CellTree ta(a.cells), tb(b.cells);
    Near closest{std::numeric_limits<double>::infinity(), -1, -1, {}, {}};
    near_cells(ta, 0, tb, 0, false, [&] { return closest.dist; },
               [&](const Near& n) { closest = n; });
    try_at(closest, true);
    near_cells(ta, 0, tb, 0, true, [&] { return best() - kExact; },
               [&](const Near& n) { keep(n, 0.0); });
  }
  // The most promising pair first, for a short distance early on. Then each one to its end
  // before the next: neighbours are evaluated from the same polynomials.
  std::stable_sort(open.begin(), open.end(),
                   [](const Open& x, const Open& y) { return x.least > y.least; });
  const std::size_t most = 3000000 + 100 * open.size();
  for (std::size_t looked = 0; !open.empty(); ++looked) {
    const Open top = open.back();
    open.pop_back();
    if (top.least >= best() - kExact) {
      continue;
    }
    if (looked >= most) {
      throw std::runtime_error("the closest place could not be found to 0.001 mm");
    }
    const double rest_a = a.cells[top.a].rest, rest_b = b.cells[top.b].rest;
    if (std::max(rest_a, rest_b) <= kPlain) {
      try_at(cell_distance(a.cells, top.a, b.cells, top.b), false);
      continue;
    }
    const bool first = rest_a >= rest_b;
    for (const int half : first ? a.halves(top.a) : b.halves(top.b)) {
      const int i = first ? half : top.a, j = first ? top.b : half;
      if (at_least(a.cells[i], b.cells[j]) < best() - kExact) {
        keep(cell_distance(a.cells, i, b.cells, j), top.least);
      }
    }
  }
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

}  // namespace

// The smallest distance between a point of `a` and one of `b`. A body wholly inside a solid
// has distance 0 (as `separation` says it). One thread, in a fixed order: of several equally
// close places the same one is named.
ClosestRaw closest_points(const OcctCtx& ctx, const SubShapeRaw& a, const SubShapeRaw& b) {
  try {
    const TopoDS_Shape sa = sub_shape(ctx, a), sb = sub_shape(ctx, b);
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
    search_by_mesh(side_a, side_b, best, offer);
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
