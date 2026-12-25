// Whole calls of BRepFilletAPI_MakeFillet and MakeChamfer in all their ways, on bodies that are hard for them: radii that
// change along the edge, by two values, by pairs and at vertices; other shapes and continuities of the section; two
// distances, distance and angle, constant throats; bodies moved, mirrored, scaled, turned inside out, far from the origin and
// made of splines; bodies that were rounded before; seams and poles across the edges; tangent and coincident faces; letters,
// threads, gears, housings with ribs. Some bodies come with the volume that the answer must have, by a formula that needs no
// kernel. A law for the radius is not tried: OCCT forgets the one it is given and crashes.
//
// Arguments: bodies by their numbers, 600+80 for 80 of them from 600, 653:13,16 for one with these calls only. Below 100000:
// all kinds; from 100000: rims of smooth lines; from 200000: builders used again; from 300000: large parts with small rounds.
// NOFORK=1 stays in one process, KEEP=<file> keeps the shape.
//
// For each call: OCCT's shape as a hash, volume, area, soundness, the history of all shapes of the body, and what the
// operation says about its contours.
#include "chfi3d_compute.hxx"
#include "chfi3d_corner_bodies.hxx"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <GCE2d_MakeSegment.hxx>
#include <GProp_GProps.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BezierCurve.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <array>
#include <sys/prctl.h>

using namespace cf;

struct Pick {
  oracle::Rng g;
  int n(int a, int b) { return a + int(g.next() % (b - a + 1)); }
  double half(int a, int b) { return 0.5 * n(2 * a, 2 * b); }
  double fine(double a, double b) { return std::round(g.uniform(a, b) * 100) / 100; }
  double u(double a, double b) { return g.uniform(a, b); }
  bool one(int of) { return n(1, of) == 1; }
};

// ---------------------------------------------------------------------------------------------------- outlines and bodies

static TopoDS_Face flat(const TopoDS_Wire &w) { return BRepBuilderAPI_MakeFace(w, true).Face(); }
static TopoDS_Shape up(const TopoDS_Shape &f, double h) { return BRepPrimAPI_MakePrism(f, gp_Vec(0, 0, h)).Shape(); }

/// A line of straight and curved pieces. A curved one has one or two points between its ends, as fonts write them.
struct Outline {
  BRepBuilderAPI_MakeWire w;
  gp_Pnt first, at;
  double z;
  Outline(double x, double y, double z) : first(x, y, z), at(first), z(z) {}
  Outline &line(double x, double y) {
    gp_Pnt p(x, y, z);
    if (p.Distance(at) > 1e-7) w.Add(BRepBuilderAPI_MakeEdge(at, p).Edge());
    at = p;
    return *this;
  }
  Outline &bend(std::vector<std::pair<double, double>> q) {
    NCollection_Array1<gp_Pnt> p(1, int(q.size()) + 1);
    p(1) = at;
    for (size_t i = 0; i < q.size(); ++i) p(int(i) + 2) = gp_Pnt(q[i].first, q[i].second, z);
    w.Add(BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(p)).Edge());
    at = p(p.Upper());
    return *this;
  }
  Outline &arc(double mx, double my, double x, double y) {
    gp_Pnt p(x, y, z);
    w.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(at, gp_Pnt(mx, my, z), p).Value()).Edge());
    at = p;
    return *this;
  }
  TopoDS_Wire close() {
    line(first.X(), first.Y());
    return w.Wire();
  }
};

/// A face of the first wire with the others as holes.
static TopoDS_Shape withHoles(const TopoDS_Wire &out, const std::vector<TopoDS_Wire> &in) {
  BRepBuilderAPI_MakeFace f(out, true);
  for (const TopoDS_Wire &w : in) f.Add(TopoDS::Wire(w.Reversed()));
  return f.Face();
}

static TopoDS_Shape rounded(double x, double y, double z, double a, double b, double r, double h) {
  Outline o(x - a + r, y - b, z);
  double c = r * (1 - std::sqrt(0.5));
  o.line(x + a - r, y - b).arc(x + a - c, y - b + c, x + a, y - b + r);
  o.line(x + a, y + b - r).arc(x + a - c, y + b - c, x + a - r, y + b);
  o.line(x - a + r, y + b).arc(x - a + c, y + b - c, x - a, y + b - r);
  o.line(x - a, y - b + r).arc(x - a + c, y - b + c, x - a + r, y - b);
  return up(flat(o.close()), h);
}

/// A cylinder whose seam lies at the angle `seam`.
static TopoDS_Shape rod(double x, double y, double z, double r, double h, double seam) {
  return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z), gp_Dir(0, 0, 1), gp_Dir(std::cos(seam), std::sin(seam), 0)), r, h).Shape();
}

static TopoDS_Shape letter(int which, double x, double y, double z, double h, double s) {
  auto X = [=](double a) { return x + a * s; };
  auto Y = [=](double b) { return y + b * s; };
  auto ring = [&](double cx, double cy, double a, double b) {
    Outline o(X(cx + a), Y(cy), z);
    o.bend({{X(cx + a), Y(cy + b)}, {X(cx), Y(cy + b)}}).bend({{X(cx - a), Y(cy + b)}, {X(cx - a), Y(cy)}});
    o.bend({{X(cx - a), Y(cy - b)}, {X(cx), Y(cy - b)}}).bend({{X(cx + a), Y(cy - b)}, {X(cx + a), Y(cy)}});
    return o.close();
  };
  switch (which) {
    case 0: return up(withHoles(ring(0, 0, 3, 4), {ring(0, 0, 1.8, 2.8)}), h);
    case 1: {
      Outline o(X(-2), Y(-4), z);
      o.line(X(0), Y(-4)).bend({{X(3), Y(-4)}, {X(3), Y(0)}}).bend({{X(3), Y(4)}, {X(0), Y(4)}}).line(X(-2), Y(4));
      return up(flat(o.close()), h);
    }
    case 2: {  // S
      Outline o(X(2.5), Y(2.5), z);
      o.bend({{X(2), Y(4)}, {X(0), Y(4)}}).bend({{X(-2.6), Y(4)}, {X(-2.6), Y(2)}}).bend({{X(-2.6), Y(0.4)}, {X(0), Y(0)}});
      o.bend({{X(1.5), Y(-0.4)}, {X(1.5), Y(-1.6)}}).bend({{X(1.5), Y(-3)}, {X(0), Y(-3)}}).bend({{X(-1.6), Y(-3)}, {X(-1.8), Y(-1.8)}});
      o.line(X(-2.8), Y(-2)).bend({{X(-2.6), Y(-4)}, {X(0), Y(-4)}}).bend({{X(2.6), Y(-4)}, {X(2.6), Y(-1.7)}});
      o.bend({{X(2.6), Y(0.3)}, {X(0), Y(0.9)}}).bend({{X(-1.5), Y(1.2)}, {X(-1.5), Y(2.1)}}).bend({{X(-1.5), Y(3)}, {X(0), Y(3)}});
      o.bend({{X(1.3), Y(3)}, {X(1.6), Y(2.2)}});
      return up(flat(o.close()), h);
    }
    case 3: {  // A
      Outline o(X(-3), Y(-4), z), i(X(-0.8), Y(-0.6), z);
      o.line(X(-1.9), Y(-4)).line(X(-1.2), Y(-1.8)).line(X(1.2), Y(-1.8)).line(X(1.9), Y(-4)).line(X(3), Y(-4)).line(X(0.6), Y(4)).line(X(-0.6), Y(4));
      i.line(X(0.8), Y(-0.6)).line(X(0), Y(2.2));
      return up(withHoles(o.close(), {i.close()}), h);
    }
    default: {  // a drop: cubic, with one corner
      Outline o(X(0), Y(-4), z);
      o.bend({{X(6), Y(4)}, {X(-6), Y(4)}, {X(0), Y(-4)}});
      return up(flat(o.w.Wire()), h);
    }
  }
}

static TopoDS_Shape thread(double r, double pitch, double turns, double depth) {
  occ::handle<Geom_CylindricalSurface> c = new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(0, 0, 2), gp_Dir(0, 0, 1)), r);
  occ::handle<Geom2d_TrimmedCurve> g = GCE2d_MakeSegment(gp_Pnt2d(0, 0), gp_Pnt2d(2 * M_PI * turns, pitch * turns)).Value();
  TopoDS_Edge way = BRepBuilderAPI_MakeEdge(g, c).Edge();
  BRepLib::BuildCurves3d(way);
  BRepBuilderAPI_MakePolygon p;
  double w = 0.35 * pitch;
  p.Add(gp_Pnt(r - 0.2, 0, 2 - w)), p.Add(gp_Pnt(r + depth, 0, 2 - w * 0.4)), p.Add(gp_Pnt(r + depth, 0, 2 + w * 0.4)), p.Add(gp_Pnt(r - 0.2, 0, 2 + w));
  p.Close();
  BRepOffsetAPI_MakePipeShell m(BRepBuilderAPI_MakeWire(way).Wire());
  m.SetMode(gp_Dir(0, 0, 1));
  m.Add(p.Wire());
  m.Build();
  m.MakeSolid();
  return fused(cyl(0, 0, 0, r, 4 + pitch * turns), m.Shape());
}

// ------------------------------------------------------------------------------------------ volumes that need no kernel

/// A convex body between planes n.p <= d.
struct Convex {
  std::vector<gp_XYZ> n;
  std::vector<double> d;
  struct Side { std::vector<gp_XYZ> p; std::vector<int> next; };  // next[i]: the plane beyond the edge from p[i]
  std::vector<Side> sides() const {
    std::vector<Side> r;
    for (size_t i = 0; i < n.size(); ++i) {
      gp_Ax2 a(gp_Pnt(n[i] * d[i]), gp_Dir(n[i]));
      gp_XYZ x = a.XDirection().XYZ(), y = a.YDirection().XYZ(), o = n[i] * d[i];
      double big = 1e4;
      Side s{{o - x * big - y * big, o + x * big - y * big, o + x * big + y * big, o - x * big + y * big}, {-1, -1, -1, -1}};
      for (size_t j = 0; j < n.size(); ++j) {
        if (i == j) continue;
        Side t;
        for (size_t k = 0; k < s.p.size(); ++k) {
          const gp_XYZ &p = s.p[k], &q = s.p[(k + 1) % s.p.size()];
          double a = n[j].Dot(p) - d[j], b = n[j].Dot(q) - d[j];
          if (a <= 0) t.p.push_back(p), t.next.push_back(s.next[k]);
          if ((a <= 0) != (b <= 0)) {
            t.p.push_back(p + (q - p) * (a / (a - b)));
            t.next.push_back(a <= 0 ? int(j) : s.next[k]);
          }
        }
        s = t;
        if (s.p.empty()) break;
      }
      r.push_back(s);
    }
    return r;
  }
  static double area(const Side &s) {
    gp_XYZ a(0, 0, 0);
    for (size_t k = 2; k < s.p.size(); ++k) a += (s.p[k - 1] - s.p[0]).Crossed(s.p[k] - s.p[0]);
    return a.Modulus() / 2;
  }
  double volume() const {
    double v = 0;
    auto s = sides();
    for (size_t i = 0; i < s.size(); ++i) v += area(s[i]) * d[i] / 3;
    return v;
  }
  double shortest() const {
    double m = 1e9;
    for (auto &s : sides())
      for (size_t k = 0; k < s.p.size(); ++k) m = std::min(m, (s.p[k] - s.p[(k + 1) % s.p.size()]).Modulus());
    return m;
  }
  std::vector<std::pair<int, int>> edges() const {
    std::vector<std::pair<int, int>> r;
    auto s = sides();
    for (size_t i = 0; i < s.size(); ++i)
      for (int j : s[i].next) if (int(i) < j) r.push_back({int(i), j});
    std::sort(r.begin(), r.end());
    return r;
  }
  /// The body with a round of radius r on every edge: a ball that rolls inside. Less than 0 where a side gets lost.
  double roundedVolume(double r) const {
    Convex c = *this;
    for (double &x : c.d) x -= r;
    if (c.edges() != edges() || c.shortest() < 0.05) return -1;
    auto s = c.sides();
    double v = 0, a = 0, m = 0;
    for (size_t i = 0; i < s.size(); ++i) {
      v += area(s[i]) * c.d[i] / 3, a += area(s[i]);
      for (size_t k = 0; k < s[i].p.size(); ++k)
        if (int(i) < s[i].next[k]) m += (s[i].p[k] - s[i].p[(k + 1) % s[i].p.size()]).Modulus() * std::acos(n[i].Dot(n[s[i].next[k]]));
    }
    return v + a * r + m * r * r / 2 + 4 * M_PI / 3 * r * r * r;
  }
  /// The body with a chamfer on every edge that takes `t` from both sides: what is gone are a prism with slanted ends for
  /// each edge, and a pyramid for each corner. Less than 0 where a side gets lost.
  double chamferedVolume(double t) const {
    auto s = sides();
    // The line at the distance t from the edge between i and j, in side i, crosses that of the edge between i and k.
    auto corner = [&](int i, int j, int k) {
      auto in = [&](int o) { return (n[o] - n[i] * n[i].Dot(n[o])).Normalized(); };
      auto off = [&](int o) { gp_XYZ u = n[o] - n[i] * n[i].Dot(n[o]); return (d[o] - d[i] * n[i].Dot(n[o])) / u.Modulus() - t; };
      gp_XYZ a = in(j), b = in(k);
      double g = a.Dot(b), x = (off(j) - g * off(k)) / (1 - g * g), y = (off(k) - g * off(j)) / (1 - g * g);
      return n[i] * d[i] + a * x + b * y;
    };
    auto pyramid = [](const gp_XYZ &o, const gp_XYZ &a, const gp_XYZ &b, const gp_XYZ &c) { return std::abs((a - o).Dot((b - o).Crossed(c - o))) / 6; };
    double gone = 0;
    for (int i = 0; i < int(s.size()); ++i) {
      const Side &f = s[i];
      size_t m = f.p.size();
      // Corner k of the side lies between the edges k - 1 and k.
      auto at = [&](size_t k) { return corner(i, f.next[(k + m - 1) % m], f.next[k % m]); };
      for (size_t k = 0; k < m; ++k) {
        int j = f.next[k], before = f.next[(k + m - 1) % m], after = f.next[(k + 1) % m];
        gp_XYZ v = f.p[k], w = f.p[(k + 1) % m], a = at(k), b = at(k + 1);
        if ((b - a).Dot(w - v) < 0.05 * (w - v).Modulus()) return -1;
        if (i < j) {
          gp_XYZ c = corner(j, i, before), e = corner(j, i, after);
          // The wedge from v to w with a, b in side i and c, e in side j, as three pyramids.
          gone += pyramid(v, a, b, c) + pyramid(v, b, c, e) + pyramid(v, b, e, w);
        }
        if (i < j && i < before) gone += pyramid(v, a, corner(j, i, before), corner(before, i, j));
      }
    }
    return volume() - gone;
  }
  TopoDS_Shape body() const {
    TopoDS_Shape s = box(-60, -60, -60, 120, 120, 120);
    for (size_t i = 0; i < n.size(); ++i) {
      gp_Ax2 a(gp_Pnt(n[i] * d[i]), gp_Dir(n[i]));
      gp_Trsf t;
      t.SetTransformation(gp_Ax3(a), gp_Ax3());
      s = cut(s, BRepBuilderAPI_Transform(box(-300, -300, 0, 600, 600, 300), t, true).Shape());
    }
    return s;
  }
};

/// Between random planes about a ball, three at every corner.
static Convex convex(Pick &k) {
  for (;;) {
    Convex c;
    int nb = k.n(4, 9);
    if (k.one(3)) {  // a prism that leans
      double a = k.u(-0.3, 0.3), b = k.u(-0.3, 0.3);
      c.n.push_back(gp_XYZ(a, b, 1).Normalized()), c.d.push_back(k.u(6, 12));
      c.n.push_back(gp_XYZ(0, 0, -1)), c.d.push_back(k.u(4, 9));
    }
    while (int(c.n.size()) < nb) {
      gp_XYZ v(k.u(-1, 1), k.u(-1, 1), k.u(-1, 1));
      if (v.Modulus() > 1 || v.Modulus() < 0.1) continue;
      v.Normalize();
      bool far = true;
      for (auto &o : c.n) far = far && o.Dot(v) < 0.85;
      if (far) c.n.push_back(v), c.d.push_back(k.u(8, 15));
    }
    bool good = true;
    for (auto &s : c.sides()) {
      good = good && s.p.size() >= 3;
      for (auto &p : s.p) good = good && p.Modulus() < 50;
      for (int j : s.next) good = good && j >= 0;
    }
    if (good && c.shortest() > 1.5) return c;
  }
}

/// A turned body: its outline goes from the axis round to the axis.
struct Turned {
  std::vector<gp_XY> p;  // the first and the last lie on the axis
  TopoDS_Shape body() const {
    BRepBuilderAPI_MakePolygon w;
    for (auto &q : p) w.Add(gp_Pnt(q.X(), 0, q.Y()));
    w.Close();
    return BRepPrimAPI_MakeRevol(flat(w.Wire()), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))).Shape();
  }
  /// The volume with every corner beside the axis rounded, or cut off at the distance `r`; less than 0 where it does not fit.
  double volume(double r, bool chamfer) const {
    double v = 0;
    std::vector<double> used(p.size(), 0);  // of the piece from p[i] to p[i + 1]
    gp_XY at = p[0];
    auto line = [&](const gp_XY &q) { v += M_PI * (q.Y() - at.Y()) * (q.X() * q.X() + q.X() * at.X() + at.X() * at.X()) / 3; at = q; };
    for (size_t i = 1; i + 1 < p.size(); ++i) {
      gp_XY a = p[i - 1] - p[i], b = p[i + 1] - p[i];
      double la = a.Modulus(), lb = b.Modulus();
      a /= la, b /= lb;
      double half = std::acos(std::max(-1., std::min(1., a.Dot(b)))) / 2;
      if (std::abs(half - M_PI / 2) < 0.08) return -1;
      double t = r == 0 ? 0 : chamfer ? r : r / std::tan(half);
      used[i - 1] += t, used[i] += t;
      gp_XY s = p[i] + a * t, e = p[i] + b * t;
      line(s);
      if (chamfer || r == 0) { line(e); continue; }
      gp_XY m = (a + b).Normalized(), c = p[i] + m * (r / std::sin(half));
      double f = std::atan2(s.Y() - c.Y(), s.X() - c.X()), w = std::remainder(std::atan2(e.Y() - c.Y(), e.X() - c.X()) - f, 2 * M_PI);
      const int N = 2000;
      for (int j = 0; j <= N; ++j) {  // Simpson
        double q = f + w * j / N, x = c.X() + r * std::cos(q);
        v += M_PI * x * x * r * std::cos(q) * (w / N / 3) * (j == 0 || j == N ? 1 : j % 2 ? 4 : 2);
      }
      at = e;
      if (c.X() < r * 1.02) return -1;
    }
    line(p.back());
    for (size_t i = 0; i + 1 < p.size(); ++i) {
      double l = (p[i + 1] - p[i]).Modulus();
      if (used[i] > l - 0.05) return -1;
      if (r != 0 && i == 0 && p[1].X() - used[0] < 0.3) return -1;
    }
    return std::abs(v);
  }
};
static Turned turned(Pick &k) {
  Turned t;
  double z = 0;
  t.p.push_back(gp_XY(0, 0));
  double last = -1;
  for (int i = 0, n = k.n(1, 4); i < n; ++i) {
    double a = k.half(4, 14);
    if (std::abs(a - last) < 0.9) a = last + 2;
    double b = k.one(2) ? a : std::max(3., a + k.half(-3, 3)), h = k.half(4, 10);
    t.p.push_back(gp_XY(a, z)), t.p.push_back(gp_XY(b, z += h));
    last = b;
  }
  t.p.push_back(gp_XY(0, z));
  return t;
}

/// A right prism over a random simple polygon, with its area.
struct Prism {
  std::vector<gp_XY> p;
  double h, area = 0;
  TopoDS_Shape body() const {
    BRepBuilderAPI_MakePolygon w;
    for (auto &q : p) w.Add(gp_Pnt(q.X(), q.Y(), 0));
    w.Close();
    return up(flat(w.Wire()), h);
  }
  /// What a round of radius r at corner i takes away, or adds where it is negative; and the length it uses of its sides.
  double round(int i, double r, double &t) const { return shape(i, t = 0, r, 0, 0, t); }
  double angle(int i, bool &hollow) const {
    int n = int(p.size());
    gp_XY a = p[(i + n - 1) % n] - p[i], b = p[(i + 1) % n] - p[i];
    hollow = b.Crossed(a) < 0;
    return std::acos(a.Dot(b) / a.Modulus() / b.Modulus());
  }
  double shape(int i, double, double r, double, double, double &t) const {
    bool hollow;
    double w = angle(i, hollow);
    t = r / std::tan(w / 2);
    double a = r * t - r * r * (M_PI - w) / 2;
    return hollow ? -a : a;
  }
};
static Prism prismOver(Pick &k) {
  Prism r;
  int n = k.n(3, 9);
  double turn = k.u(0, 1);
  for (int i = 0; i < n; ++i) {
    double a = turn + 2 * M_PI * (i + k.u(-0.2, 0.2)) / n, d = k.u(9, 22);
    r.p.push_back(gp_XY(d * std::cos(a), d * std::sin(a)));
  }
  r.h = k.half(3, 12);
  for (int i = 0; i < n; ++i) r.area += r.p[i].Crossed(r.p[(i + 1) % n]) / 2;
  return r;
}

/// The rim of a prism over one smooth closed line: its length, and the least radius it bends with to either side.
struct Rim {
  double length = 0, inner = 0, outer = 0, height = 0, area = 0;
  bool hole = false;  // the line bounds a hole in a plate
  bool foot = false;  // the prism stands on a plate, and its foot is the rim
  Rim() = default;
  explicit Rim(const TopoDS_Wire &w) {
    // Sums of so many short pieces are right to a part in a million times a million.
    inner = outer = 1e9;
    for (BRepTools_WireExplorer x(w); x.More(); x.Next()) {
      BRepAdaptor_Curve c(x.Current());
      const bool back = x.Orientation() == TopAbs_REVERSED;
      NCollection_Array1<double> k(1, c.NbIntervals(GeomAbs_CN) + 1);
      c.Intervals(k, GeomAbs_CN);
      for (int i = 1; i < k.Upper(); ++i) {
        const int N = 2000;
        const double a = k(i), h = (k(i + 1) - a) / N;
        for (int j = 0; j <= N; ++j) {
          gp_Pnt p;
          gp_Vec d, e;
          c.D2(a + h * j, p, d, e);
          double v = d.Magnitude(), weigh = h / 3 * (j == 0 || j == N ? 1 : j % 2 ? 4 : 2);
          length += v * weigh;
          area += (back ? -1 : 1) * (p.X() * d.Y() - p.Y() * d.X()) / 2 * weigh;
          double bend = (back ? -1 : 1) * (d.X() * e.Y() - d.Y() * e.X()) / (v * v * v);
          if (bend > 1e-9) inner = std::min(inner, 1 / bend);
          if (bend < -1e-9) outer = std::min(outer, -1 / bend);
        }
      }
    }
    if (area < 0) area = -area, std::swap(inner, outer);
  }
  /// How far the body changes when the rim gets a round of radius `a`, or a chamfer that takes `a` from the wall and `b`
  /// from the flat side. 0 where the rim bends too sharply for that.
  double change(bool chamfer, double a, double b) const {
    const double out = chamfer ? b : a;  // how far the cut goes into the flat side
    // Material lies inside the line, or outside of it for a hole and at a foot.
    const bool away = hole || foot;
    if (out * 1.05 > (away ? outer : inner)) return 0;
    if (out > 0.4 * std::sqrt(area)) return 0;
    const double turn = away ? 2 * M_PI : -2 * M_PI;  // the line at the distance x is this much longer, times x
    return chamfer ? length * a * b / 2 + turn * a * b * b / 6 : length * a * a * (1 - M_PI / 4) + turn * a * a * a * (5. / 6 - M_PI / 4);
  }
};

// --------------------------------------------------------------------------------------------------------------- bodies

struct Design {
  std::string name;
  TopoDS_Shape s;
  double scale = 1, volume = -1;
  std::function<double(bool, double)> all;  // The volume with all edges treated.
  std::vector<Prism> prism;
  int corners = 0;
  bool hollow = false;  // Only the edges of the cavity get treated.
  Rim rim;
};

static TopoDS_Shape house(Pick &k) {
  double a = k.half(12, 24), b = k.half(10, 18), h = k.half(8, 16), r = k.half(2, 5), t = k.half(1, 2);
  TopoDS_Shape s = rounded(0, 0, 0, a, b, r, h);
  double in = r > t ? r - t : 0.5;
  s = cut(s, rounded(0, 0, t, a - t, b - t, k.one(3) ? 0.7 : in, h));
  for (int i = 0, n = k.n(0, 3); i < n; ++i) {
    double x = (i % 2 ? 1 : -1) * (a - t - k.half(2, 5)), y = (i / 2 ? 1 : -1) * (b - t - k.half(2, 5)), q = k.half(1, 3) + 0.5;
    s = fused(s, rod(x, y, t / 2, q, h - 3, k.u(0, 6)));
    if (k.one(2)) s = cut(s, rod(x, y, t, q / 2, h, k.u(0, 6)));
  }
  if (k.one(2)) s = fused(s, box(-a + t / 2, -0.75, t / 2, 2 * a - t, 1.5, h / 2));
  if (k.one(2)) s = cut(s, cyl(-a - 1, k.half(-4, 4), h / 2 + 1, k.fine(1, 2.5), 2 * t + 2, gp_Dir(1, 0, 0)));
  if (k.one(3)) s = cut(s, rounded(0, 0, -1, 4, 3, 3, 5));
  return s;
}

static TopoDS_Shape flange(Pick &k) {
  double r = k.half(14, 24), h = k.half(3, 6), q = k.half(5, 9), H = k.half(6, 14);
  TopoDS_Shape s = fused(rod(0, 0, 0, r, h, k.u(0, 6)), rod(0, 0, h - (k.one(2) ? 0 : 1), q, H, k.u(0, 6)));
  if (k.one(2)) s = cut(s, rod(0, 0, -1, q - k.half(1, 3), 40, k.u(0, 6)));
  int n = k.n(2, 6);
  double w = k.fine(0.8, 2.4), at = k.one(3) ? r - w : (r + q) / 2;
  for (int i = 0; i < n; ++i) {
    double a = 2 * M_PI * i / n + 0.1;
    s = cut(s, rod(at * std::cos(a), at * std::sin(a), -1, w, h + 2, k.u(0, 6)));
    if (n < 5) s = cut(s, rod(at * std::cos(a), at * std::sin(a), h - 1, w + 0.8, 3, a));
  }
  if (k.one(3))
    for (int i = 0; i < 3; ++i) s = fused(s, moved(TopoDS_Shape(prism({{0, -0.8, 0}, {r - 2, -0.8, 0}, {0, -0.8, H - 2}}, gp_Vec(0, 1.6, 0))), 0, 0, h, 0).Moved([&] {
      gp_Trsf t;
      t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 2 * M_PI * i / 3);
      return TopLoc_Location(t);
    }()));
  return s;
}

static TopoDS_Shape splinePlate(Pick &k) {
  auto ring = [&](double x, double y, double r, double wild, int n, double z) {
    occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, n);
    for (int i = 1; i <= n; ++i) {
      double a = 2 * M_PI * i / n, d = r * (1 + k.u(-wild, wild));
      p->SetValue(i, gp_Pnt(x + d * std::cos(a), y + d * std::sin(a), z));
    }
    GeomAPI_Interpolate g(p, true, 1e-7);
    g.Perform();
    return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(g.Curve()).Edge()).Wire();
  };
  double h = k.half(3, 9);
  TopoDS_Shape s = up(flat(ring(0, 0, 16, 0.25, k.n(5, 10), 0)), h);
  if (k.one(2)) s = cut(s, up(flat(ring(k.half(-3, 3), 0, 5, 0.2, k.n(4, 7), h / 2)), h));
  if (k.one(2)) s = cut(s, moved(box(-40, -40, 0, 80, 80, 40), 0, 0, h - 1, k.u(-0.15, 0.15)));
  if (k.one(3)) s = fused(s, rod(2, 3, h / 2, 3, h, k.u(0, 6)));
  return s;
}

static TopoDS_Shape gear(Pick &k) {
  int n = k.n(5, 12);
  double r = 12, d = k.half(1, 3), h = k.half(3, 7), w = M_PI / n;
  Outline o(r * std::cos(-w * 0.5), r * std::sin(-w * 0.5), 0);
  auto at = [&](double q, double a) { return std::make_pair(q * std::cos(a), q * std::sin(a)); };
  for (int i = 0; i < n; ++i) {
    double a = 2 * w * i;
    auto p1 = at(r + d, a - w * 0.3), m = at(r + d, a), p2 = at(r + d, a + w * 0.3), p3 = at(r, a + w * 0.5), m2 = at(r, a + w), p4 = at(r, a + w * 1.5);
    o.line(p1.first, p1.second).arc(m.first, m.second, p2.first, p2.second).line(p3.first, p3.second).arc(m2.first, m2.second, p4.first, p4.second);
  }
  TopoDS_Shape s = up(flat(o.w.Wire()), h);
  if (k.one(2)) s = cut(s, rod(0, 0, -1, k.half(2, 6), 20, k.u(0, 6)));
  return s;
}

static TopoDS_Shape touching(Pick &k) {
  TopoDS_Shape s = box(-15, -12, 0, 30, 24, 8);
  double r = k.half(2, 5);
  switch (k.n(0, 8)) {
    case 0: return fused(s, rod(15 - r, 0, 4, r, 10, k.u(0, 6)));                       // it touches the side
    case 1: return cut(s, rod(15 - r, 0, 4, r, 10, k.u(0, 6)));
    case 2: return fused(fused(s, rod(-r, 0, 8, r, 5, 0)), rod(r, 0, 8, r, 7, k.half(0, 3)));  // two that touch in a line
    case 3: return fused(s, rounded(0, 0, 8, 15, 12, 4, 6));                            // level with all sides
    case 4: return fused(s, box(-15, -12, 8, 10, 24, 5));
    case 5: return cut(s, cyl(-20, 0, 8, r, 40, gp_Dir(1, 0, 0)));                      // a groove, half a cylinder deep
    case 6: return fused(rod(0, 0, 0, 10, 8, k.u(0, 6)), box(0, -10, 0, 20, 20, 8));    // tangent walls
    case 7: return cut(fused(rod(0, 0, 0, 10, 8, k.u(0, 6)), box(0, -10, 0, 20, 20, 8)), rod(0, 0, -1, r, 20, k.u(0, 6)));
    default: return fused(s, BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 8), r + 2).Shape());
  }
}

static TopoDS_Shape balls(Pick &k) {
  gp_Dir d(k.u(-1, 1), k.u(-1, 1), k.u(0.2, 1));
  double r = k.half(7, 11);
  TopoDS_Shape s;
  switch (k.n(0, 4)) {
    case 0: s = BRepPrimAPI_MakeSphere(gp_Ax2(gp_Pnt(0, 0, 0), d), r).Shape(); break;
    case 1: s = BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(0, 0, 0), d), r, k.half(2, 4)).Shape(); break;
    case 2: s = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, -6), d), r, k.one(2) ? 0 : 3, 14).Shape(); break;
    case 3: s = fused(BRepPrimAPI_MakeSphere(gp_Ax2(gp_Pnt(0, 0, 0), d), r).Shape(), cyl(0, 0, 0, r / 2, 16)); break;
    default: s = fused(cyl(0, 0, -10, r / 2 + 1, 20), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-14, 0, 0), gp_Dir(1, 0, 0.0001 * k.n(0, 3000))), r / 3, 28).Shape());
  }
  for (int i = 0, n = k.n(1, 2); i < n; ++i) {
    double x = k.half(-3, 3), z = k.half(-3, 4);
    switch (k.n(0, 3)) {
      case 0: s = cut(s, box(-30, -30, z, 60, 60, 60)); break;
      case 1: s = cut(s, box(x, -30, -30, 60, 60, 60)); break;
      case 2: s = cut(s, rod(x, 0, -30, k.half(1, 3), 60, k.u(0, 6))); break;
      default: s = cut(s, moved(box(-30, -30, 0, 60, 60, 60), 0, 0, z, k.u(-0.5, 0.5)));
    }
  }
  return s;
}

static TopoDS_Shape skewLoft(Pick &k) {
  auto ring = [&](double z, double a) {
    BRepBuilderAPI_MakePolygon p;
    double t = k.u(-0.25, 0.25), e = k.u(0.7, 1.3);
    for (int i = 0; i < 4; ++i) p.Add(gp_Pnt(e * a * std::cos(t + i * M_PI / 2 + 0.3), a * std::sin(t + i * M_PI / 2 + 0.3), z));
    p.Close();
    return p.Wire();
  };
  return k.one(2) ? loft({ring(0, 10), ring(9, k.half(6, 13))}, true, true) : loft({ring(0, 10), ring(7, k.half(8, 12)), ring(14, k.half(6, 11))}, true, false);
}

/// A smooth closed line about the origin.
static TopoDS_Wire smoothLine(Pick &k, int kind, double z, double s) {
  switch (kind) {
    case 0: {  // through points
      int n = k.n(5, 12);
      occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, n);
      double wild = k.u(0.02, 0.25);
      for (int i = 1; i <= n; ++i) {
        double a = 2 * M_PI * i / n, d = s * (1 + k.u(-wild, wild));
        p->SetValue(i, gp_Pnt(d * std::cos(a), d * std::sin(a), z));
      }
      GeomAPI_Interpolate g(p, true, 1e-7);
      g.Perform();
      return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(g.Curve()).Edge()).Wire();
    }
    case 1: case 2: {  // a polygon with rounded corners; as fonts write it, too
      int n = k.n(3, 6);
      std::vector<gp_XY> p;
      double turn = k.u(0, 6), q = k.u(0.6, 1);
      for (int i = 0; i < n; ++i) {
        double a = turn + 2 * M_PI * (i + k.u(-0.15, 0.15)) / n;
        p.push_back(gp_XY(s * std::cos(a), q * s * std::sin(a)));
      }
      std::vector<std::array<gp_XY, 3>> c;
      for (int i = 0; i < n; ++i) {
        gp_XY a = p[(i + n - 1) % n] - p[i], b = p[(i + 1) % n] - p[i];
        double t = k.u(0.1, 0.45) * std::min(a.Modulus(), b.Modulus());
        c.push_back({p[i] + a.Normalized() * t, p[i], p[i] + b.Normalized() * t});
      }
      Outline o(c[0][2].X(), c[0][2].Y(), z);
      for (int i = 1; i <= n; ++i) {
        auto &x = c[i % n];
        o.line(x[0].X(), x[0].Y());
        if (kind == 2) o.bend({{x[1].X(), x[1].Y()}, {x[2].X(), x[2].Y()}});
        else {
          gp_XY m = (x[0] + x[2]) / 2 - x[1], at = x[0] - x[1];
          double half = std::acos(m.Normalized().Dot(at.Normalized())), r = at.Modulus() * std::tan(half);
          gp_XY mid = x[1] + m.Normalized() * (r / std::sin(half) - r);
          o.arc(mid.X(), mid.Y(), x[2].X(), x[2].Y());
        }
      }
      return o.w.Wire();
    }
    case 3: {  // the letter O: eight parabolas
      double a = s, b = s * k.u(0.6, 1.4), g = std::tan(M_PI / 8);
      Outline o(a, 0, z);
      double sx[] = {1, -1, -1, 1}, sy[] = {1, 1, -1, -1};
      for (int i = 0; i < 4; ++i) {
        double x = sx[i] * a, y = sy[i] * b, w = std::sqrt(0.5);
        if (i % 2 == 0) o.bend({{x, y * g}, {x * w, y * w}}).bend({{x * g, y}, {0, y}});
        else o.bend({{x * g, y}, {x * w, y * w}}).bend({{x, y * g}, {x, 0}});
      }
      return o.w.Wire();
    }
    case 4: return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Elips(gp_Ax2(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1)), s, s * k.u(0.4, 0.95))).Edge()).Wire();
    default: {  // a slot that bends: arcs only, or a slot
      double r = s * 0.35, l = s * 0.7;
      Outline o(-l, -r, z);
      o.line(l, -r).arc(l + r, 0, l, r).line(-l, r).arc(-l - r, 0, -l, -r);
      return o.w.Wire();
    }
  }
}

/// Numbers from 100000: a prism, a hole or a boss over a smooth closed line, and its rim.
static Design rimDesign(int number) {
  Pick k{oracle::Rng(610000 + number)};
  Design d;
  int kind = number % 6;
  double s = k.half(6, 16), h = k.half(4, 10);
  TopoDS_Wire w = smoothLine(k, kind, 0, s);
  d.rim = Rim(w);
  d.rim.height = h;
  static const char *NAMES[] = {"points", "arcs", "parabolas", "O", "ellipse", "slot"};
  d.name = std::string("rim ") + NAMES[kind];
  TopoDS_Shape p = up(flat(w), h);
  if (k.one(3)) p = nurbs(p), d.name += " splines";
  switch (number / 6 % 3) {
    case 0: d.s = p, d.volume = d.rim.area * h; break;
    case 1: d.s = cut(box(-40, -40, 0, 80, 80, h - 1), p), d.rim.hole = true, d.rim.height = h - 1, d.volume = (6400 - d.rim.area) * (h - 1), d.name += " hole"; break;
    default: d.s = fused(box(-40, -40, -3, 80, 80, 3), p), d.rim.foot = true, d.volume = 19200 + d.rim.area * h, d.name += " foot";
  }
  return d;
}

/// The rim of a rim design at the height z: its edges.
static std::vector<int> rimEdges(const TopoDS_Shape &s, double z) {
  IMap es;
  TopExp::MapShapes(s, TopAbs_EDGE, es);
  std::vector<int> r;
  for (int i = 1; i <= es.Extent(); ++i) {
    BRepAdaptor_Curve c(TopoDS::Edge(es(i)));
    bool on = true;
    for (int j = 0; j <= 4; ++j) {
      gp_Pnt p = c.Value(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * j / 4);
      on = on && std::abs(p.Z() - z) < 1e-5 && std::hypot(p.X(), p.Y()) < 39;
    }
    if (on) r.push_back(i);
  }
  return r;
}

static Design design(int number);
/// Numbers from 200000: two bodies in one, a hollow one, or one of the others, for calls that use a builder again.
static Design reusedDesign(int number) {
  Pick k{oracle::Rng(710000 + number)};
  if (number % 5 == 0) {
    Design a = design(k.n(2000, 9000)), b = design(k.n(2000, 9000));
    gp_Trsf t;
    t.SetTranslation(gp_Vec(120, 0, 0));
    TopoDS_Compound c;
    BRep_Builder B;
    B.MakeCompound(c);
    B.Add(c, a.s), B.Add(c, b.s.Moved(TopLoc_Location(t)));
    Design d;
    d.name = "two: " + a.name + " and " + b.name, d.s = c;
    return d;
  }
  if (number % 5 == 1) {  // a cavity: rounding its edges leaves less of it
    Convex c = convex(k);
    Design d;
    d.name = "cavity", d.s = cut(box(-70, -70, -70, 140, 140, 140), c.body()), d.volume = 140. * 140 * 140 - c.volume(), d.hollow = true;
    d.all = [c](bool ch, double r) { return ch ? -1 : 140. * 140 * 140 - c.roundedVolume(r); };
    return d;
  }
  Design d = design(k.n(2000, 9000));
  d.all = nullptr, d.volume = -1, d.prism.clear();
  return d;
}

static Design design(int number) {
  if (number >= 300000) {
    // Parts of 200 to 500 mm, whose rounds are not larger than those of the others.
    Pick k{oracle::Rng(810000 + number)};
    Design d = design(16 * k.n(200, 900) + number % 13 + 3);
    gp_Trsf t;
    t.SetScale(gp_Pnt(0, 0, 0), k.half(4, 12));
    d.s = BRepBuilderAPI_Transform(d.s, t, true).Shape(), d.name += " of a hand's length and more";
    return d;
  }
  if (number >= 200000) return reusedDesign(number);
  if (number >= 100000) return rimDesign(number);
  Pick k{oracle::Rng(510000 + number)};
  Design d;
  switch (number % 16) {
    case 0: {
      Convex c = convex(k);
      d.name = "polyhedron", d.s = c.body(), d.volume = c.volume();
      for (auto &x : c.sides()) d.corners += int(x.p.size());
      d.corners /= 3;
      d.all = [c](bool ch, double r) { return ch ? c.chamferedVolume(r) : c.roundedVolume(r); };
      break;
    }
    case 1: {
      Turned t = turned(k);
      d.name = "turned", d.s = t.body(), d.volume = t.volume(0, false);
      d.all = [t](bool ch, double r) { return t.volume(r, ch); };
      break;
    }
    case 2: {
      Prism p = prismOver(k);
      d.name = "prism", d.s = p.body(), d.volume = p.area * p.h, d.prism = {p};
      break;
    }
    case 3: d.name = "housing", d.s = house(k); break;
    case 4: d.name = "flange", d.s = flange(k); break;
    case 5: d.name = "spline plate", d.s = splinePlate(k); break;
    case 6: d.name = "gear", d.s = gear(k); break;
    case 7: d.name = "touching", d.s = touching(k); break;
    case 8: d.name = "balls", d.s = balls(k); break;
    case 9: d.name = "loft", d.s = skewLoft(k); break;
    case 10: {
      d.name = "letter";
      int w = k.n(0, 4);
      double s = k.half(1, 3) + 0.5;
      TopoDS_Shape plate = box(-14, -16, 0, 28, 32, 4);
      d.s = k.one(3) ? letter(w, 0, 0, 0, 4, s) : k.one(2) ? fused(plate, letter(w, 0, 0, 4, 1.5, s)) : cut(plate, letter(w, 0, 0, 2.5, 5, s));
      break;
    }
    case 11: {
      d.name = "thread";
      d.s = number % 64 == 11 ? thread(6, k.half(2, 4), k.half(1, 3), k.fine(0.6, 1.2)) : fused(flange(k), box(-3, -3, 0, 6, 6, 30));
      break;
    }
    case 12: case 13: {
      d.name = "rounded before";
      Pick q = k;
      TopoDS_Shape s = number % 2 ? touching(k) : number % 3 ? box(0, 0, 0, 20, 16, 10) : prismOver(q).body();
      IMap es;
      TopExp::MapShapes(s, TopAbs_EDGE, es);
      double r = k.fine(0.5, 3);
      std::vector<int> at;
      for (int i = 0, n = k.n(1, 5); i < n; ++i) at.push_back(k.n(1, es.Extent()));
      s = k.one(3) ? chamfer(s, r, at) : fillet(s, r, at);
      if (k.one(3)) s = cut(s, rod(4, 4, -1, k.half(1, 3), 40, k.u(0, 6)));
      d.s = s;
      break;
    }
    case 14: {
      d.name = "ribs";
      TopoDS_Shape s = fused(box(-20, -10, 0, 40, 20, 3), box(-20, -10, 0, 3, 20, 18));
      for (int i = 0, n = k.n(1, 3); i < n; ++i) {
        double y = -9 + 7 * i, a = k.half(8, 30), b = k.half(6, 14);
        s = fused(s, prism({{-18, y, 2}, {-18 + a, y, 2}, {-18 + a, y, 3 + k.half(0, 1)}, {-18, y, 3 + b}}, gp_Vec(0, k.half(1, 3), 0)));
      }
      if (k.one(2)) s = cut(s, rod(10, 0, -1, 3, 10, k.u(0, 6)));
      d.s = s;
      break;
    }
    default: {
      d.name = "bent";
      double r = k.half(14, 30), a = k.u(0.4, 1.5);
      gp_Circ c(gp_Ax2(gp_Pnt(r, 0, 0), gp_Dir(0, -1, 0), gp_Dir(-1, 0, 0)), r);
      BRepBuilderAPI_MakeWire way(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, -8), gp_Pnt(0, 0, 0)).Edge());
      way.Add(BRepBuilderAPI_MakeEdge(c, 0, a).Edge());
      TopoDS_Shape f = k.one(2) ? TopoDS_Shape(flat(circle(-8, k.half(3, 6)))) : TopoDS_Shape(flat(square(-8, k.half(4, 7), k.u(0, 1))));
      d.s = BRepOffsetAPI_MakePipe(way.Wire(), f).Shape();
      if (k.one(2)) d.s = fused(d.s, box(-10, -10, -11, 20, 20, 4));
    }
  }
  if (!d.prism.empty() || d.all) return d;
  if (number % 5 == 1) {
    ShapeUpgrade_UnifySameDomain u(d.s, true, true, false);
    u.Build();
    d.s = u.Shape();
  }
  return d;
}

/// The body elsewhere, in another size, as its mirror image, inside out, or as splines.
static void treat(Design &d, Pick &k) {
  gp_Trsf t;
  auto by = [&] { d.s = BRepBuilderAPI_Transform(d.s, t, true).Shape(); };
  gp_Ax1 a(gp_Pnt(k.u(-9, 9), 1, 2), gp_Dir(k.u(-1, 1), k.u(-1, 1), 1));
  switch (k.n(0, 13)) {
    case 0: t.SetRotation(a, k.u(0, 6)), d.s = d.s.Moved(TopLoc_Location(t)), d.name += ", moved"; break;
    case 1: t.SetRotation(a, k.u(0, 6)), by(), d.name += ", turned"; break;
    case 2: t.SetMirror(gp_Ax2(gp_Pnt(1, 2, 3), a.Direction())), by(), d.name += ", mirrored"; break;
    case 3: t.SetScale(gp_Pnt(0, 0, 0), d.scale = 0.02), by(), d.name += ", small"; break;
    case 4: t.SetScale(gp_Pnt(0, 0, 0), d.scale = 100), by(), d.name += ", large"; break;
    case 5: d.s = nurbs(d.s), d.name += ", splines"; break;
    case 6: t.SetTranslation(gp_Vec(20000, -30000, 5000)), by(), d.name += ", far"; break;
    case 7:
      if (d.volume > 0) break;
      {
        gp_GTrsf g;
        g.SetValue(1, 1, 1.3), g.SetValue(2, 2, 0.8), g.SetValue(1, 3, 0.2);
        d.s = BRepBuilderAPI_GTransform(d.s, g, true).Shape(), d.name += ", stretched";
      }
      break;
    case 8:
      if (d.volume > 0) break;
      d.s.Reverse(), d.name += ", inside out";
      break;
    default:;
  }
  if (d.volume > 0) d.volume *= std::pow(d.scale, 3);
}

// ---------------------------------------------------------------------------------------------------------------- calls

/// One step: what is done, the edge and other shapes by their places in the maps, and numbers.
struct Op {
  std::string what;
  int e, other;
  std::vector<double> v;
  std::string str() const { return "[\"" + what + "\"," + std::to_string(e) + "," + std::to_string(other) + "," + oracle::arr(v) + "]"; }
};
struct Call {
  bool chamfer = false;
  int mode = 0, cont = 0;
  std::vector<Op> ops;
  double right = -1, tol = 0;  // the volume, and how far off it a right answer may be
  std::string str() const {
    std::string s = "[" + std::to_string(int(chamfer)) + "," + std::to_string(mode) + "," + std::to_string(cont) + ",[";
    for (size_t i = 0; i < ops.size(); ++i) s += (i ? "," : "") + ops[i].str();
    return s + "]," + oracle::arr({right, tol}) + ",";
  }
};

static std::string hashOf(const TopoDS_Shape &s) { return s.IsNull() ? "\"null\"" : brep(s); }

static std::string answer(const std::string &text, const Call &c) {
  const TopoDS_Shape s = fromText(text);
  IMap es, fs, vs, all;
  TopExp::MapShapes(s, TopAbs_EDGE, es);
  TopExp::MapShapes(s, TopAbs_FACE, fs);
  TopExp::MapShapes(s, TopAbs_VERTEX, vs);
  TopExp::MapShapes(s, all);
  BRepFilletAPI_MakeFillet f(s, ChFi3d_FilletShape(c.chamfer ? 0 : c.mode));
  BRepFilletAPI_MakeChamfer b(s);
  if (c.chamfer) b.SetMode(ChFiDS_ChamfMode(c.mode));
  if (!c.chamfer && c.cont) f.SetContinuity(c.cont == 1 ? GeomAbs_C0 : GeomAbs_C2, 0.01);
  std::string said;
  int i = 0;
  try {
    for (const Op &o : c.ops) {
      const TopoDS_Edge e = o.e > 0 ? TopoDS::Edge(es(o.e)) : o.e < 0 ? TopoDS::Edge(es(-o.e).Reversed()) : TopoDS_Edge();
      const std::vector<double> &v = o.v;
      BRepFilletAPI_LocalOperation &m = c.chamfer ? static_cast<BRepFilletAPI_LocalOperation &>(b) : f;
      if (o.what == "build") {
        m.Build();
        if (m.IsDone()) said += "+";
      }
      if (o.what == "reset") m.Reset();
      if (o.what == "contour" && m.NbContours() >= o.other) m.ResetContour(o.other);
      if (o.what == "simulate")
        for (int j = 1; j <= m.NbContours(); ++j) {
          m.Simulate(j);
          said += std::to_string(m.NbSurf(j)) + ".";
        }
      if (o.what == "r") f.Add(v[0], e);
      else if (o.what == "rr") f.Add(v[0], v[1], e);
      else if (o.what == "ur") {
        NCollection_Array1<gp_Pnt2d> a(1, int(v.size() / 2));
        for (size_t j = 0; j + 1 < v.size(); j += 2) a(int(j / 2) + 1) = gp_Pnt2d(v[j], v[j + 1]);
        f.Add(a, e);
      } else if ((o.what == "vertex" || o.what == "edge" || o.what == "remove") && f.Contour(e) == 0) {
      } else if (o.what == "vertex") f.SetRadius(v[0], f.Contour(e), TopoDS::Vertex(vs(o.other)));
      else if (o.what == "edge") f.SetRadius(v[0], f.Contour(e), e);
      else if (o.what == "remove") f.Remove(e);
      else if (o.what == "d") b.Add(v[0], e);
      else if (o.what == "dd") b.Add(v[0], v[1], e, TopoDS::Face(fs(o.other)));
      else if (o.what == "da") b.AddDA(v[0], v[1], e, TopoDS::Face(fs(o.other)));
      else if (o.what == "cremove") b.Remove(e);
      ++i;
    }
  } catch (const Standard_Failure &) {
    return "[\"add throws\"," + std::to_string(i) + "]";
  }
  BRepFilletAPI_LocalOperation &m = c.chamfer ? static_cast<BRepFilletAPI_LocalOperation &>(b) : f;
  m.Build();
  for (int j = 1; j <= m.NbContours(); ++j) {
    said += std::to_string(m.NbEdges(j)) + (m.Closed(j) ? "c" : "") + (m.ClosedAndTangent(j) ? "t" : "");
    if (!c.chamfer) said += "/" + std::to_string(f.NbComputedSurfaces(j)) + "/" + std::to_string(int(f.StripeStatus(j)));
    said += " ";
  }
  if (!c.chamfer) {
    said += "f";
    for (int j = 1; j <= f.NbFaultyContours(); ++j) said += std::to_string(f.FaultyContour(j)) + ",";
    said += "v" + std::to_string(f.NbFaultyVertices());
  }
  if (!m.IsDone()) {
    std::string bad = "\"\"";
    if (!c.chamfer && f.HasResult()) bad = hashOf(f.BadShape());
    return "[\"not done\",\"" + said + "\"," + bad + "]";
  }
  const TopoDS_Shape r = m.Shape();
  IMap rm;
  TopExp::MapShapes(r, rm);
  std::string h;
  auto list = [&](const List &l) {
    h += "[";
    for (const TopoDS_Shape &x : l) h += std::to_string(rm.FindIndex(x)) + ",";
    h += "]";
  };
  for (int i = 1; i <= all.Extent(); ++i) {
    list(m.Generated(all(i)));
    list(m.Modified(all(i)));
    h += m.IsDeleted(all(i)) ? "x" : "o";
  }
  GProp_GProps v, a;
  BRepGProp::VolumeProperties(r, v);
  BRepGProp::SurfaceProperties(r, a);
  if (const char *keep = std::getenv("KEEP")) BRepTools::Write(r, keep);
  return "[\"done\",\"" + said + "\"," + hashOf(r) + "," + oracle::num(v.Mass()) + "," + oracle::num(a.Mass()) + "," + (BRepCheck_Analyzer(r).IsValid() ? "1" : "0") + ",\"" + h + "\"]";
}

static std::vector<Call> callsFor(const Design &d, const TopoDS_Shape &s, int number) {
  Pick k{oracle::Rng(990000 + number)};
  IMap es, fs, vs;
  TopExp::MapShapes(s, TopAbs_EDGE, es);
  TopExp::MapShapes(s, TopAbs_FACE, fs);
  TopExp::MapShapes(s, TopAbs_VERTEX, vs);
  NCollection_IndexedDataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> of;
  TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, of);
  auto faceAt = [&](int e, int which) {
    const List &l = of.FindFromKey(es(e));
    return fs.FindIndex(which && l.Extent() > 1 ? l.Last() : l.First());
  };
  // As datum gives them: every edge as often as a face has it.
  std::vector<int> every, sharp;
  for (TopExp_Explorer x(s, TopAbs_EDGE); x.More(); x.Next()) {
    if (d.hollow) {
      TopoDS_Vertex a, b;
      TopExp::Vertices(TopoDS::Edge(x.Current()), a, b);
      if (BRep_Tool::Pnt(a).XYZ().Modulus() > 60 || BRep_Tool::Pnt(b).XYZ().Modulus() > 60) continue;
    }
    every.push_back(es.FindIndex(x.Current()));
  }
  for (int i = 1; i <= es.Extent(); ++i) {
    const List &l = of.FindFromKey(es(i));
    if (!BRep_Tool::Degenerated(TopoDS::Edge(es(i))) && l.Extent() == 2 && !l.First().IsSame(l.Last())) sharp.push_back(i);
  }
  static const double SIZES[] = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1, 1.2, 1.5, 2, 2.5, 3, 4};
  if (d.rim.length > 0) {
    std::vector<Call> r;
    const std::vector<int> low = rimEdges(s, 0), high = d.rim.foot ? low : rimEdges(s, d.rim.height);
    for (int i = 0; i < 12 && !low.empty() && !high.empty(); ++i) {
      Call c;
      c.chamfer = i % 2;
      double a = SIZES[k.n(0, 12)], b = i % 4 == 3 ? SIZES[k.n(0, 12)] : a;
      bool both = i % 3 == 0 && !d.rim.foot;
      if (std::max(a, b) * (both ? 2 : 1) > d.rim.height - 0.3) a = b = 0.5;
      for (int side = 0; side < (both ? 2 : 1); ++side)
        for (int e : side ? low : high) {
          if (!c.chamfer) c.ops.push_back({"r", e, 0, {a}});
          else if (a == b) c.ops.push_back({"d", e, 0, {a}});
          else {
            // The wall is the face that is not level.
            int f = faceAt(e, 0);
            BRepAdaptor_Surface g(TopoDS::Face(fs(f)));
            if (g.GetType() == GeomAbs_Plane && std::abs(g.Plane().Axis().Direction().Z()) > 0.9) f = faceAt(e, 1);
            gp_Pnt p, q;
            BRepAdaptor_Surface g2(TopoDS::Face(fs(f)));
            if (g2.GetType() != GeomAbs_Plane) {
              gp_Vec du, dv;
              g2.D1((g2.FirstUParameter() + g2.LastUParameter()) / 2, (g2.FirstVParameter() + g2.LastVParameter()) / 2, p, du, dv);
              if (std::abs(du.Crossed(dv).Normalized().Z()) > 0.9) f = f == faceAt(e, 0) ? faceAt(e, 1) : faceAt(e, 0);
            }
            c.ops.push_back({"dd", e, f, {a, b}});
          }
        }
      double by = d.rim.change(c.chamfer, a, b) * (both ? 2 : 1);
      if (by > 0) c.right = d.volume + (d.rim.foot ? by : -by), c.tol = 1e-3 * d.rim.length * std::max(a, b) * (both ? 2 : 1);
      r.push_back(c);
    }
    return r;
  }
  const double u = d.scale;
  auto size = [&](int most = 13) { return u * SIZES[k.n(0, most)]; };
  auto any = [&] { return sharp[k.n(0, int(sharp.size()) - 1)]; };
  std::vector<Call> r;
  if (sharp.empty()) return r;
  for (int i = 0; i < 4; ++i) {  // all edges
    Call c;
    c.chamfer = i % 2;
    double t = size(d.all ? 12 : 9);
    for (int e : every) c.ops.push_back({c.chamfer ? "d" : "r", e, 0, {t}});
    if (d.all) {
      c.right = d.all(c.chamfer, t / u);
      c.tol = c.right * 1e-5;
      // A corner of three chamfers is a flat triangle here. OCCT cuts it off with one side more unless that is short.
      if (c.chamfer && number % 16 == 0) c.tol += d.corners * 0.3 * std::pow(t / u, 3);
      // A distance of some tolerances is not kept at the corners.
      if (c.chamfer && u < 1) c.right = -1;
      if (c.right > 0) c.right *= u * u * u, c.tol *= u * u * u;
    }
    r.push_back(c);
  }
  if (!d.prism.empty()) {
    // Upright edges of a prism, each with a size of its own.
    const Prism &p = d.prism[0];
    const int n = int(p.p.size());
    std::vector<int> at(n, 0);
    // The corner of an edge, by its place in the prism before it was moved: the edges keep their order.
    TopoDS_Shape plain = fromText(o3::text(p.body()));
    IMap ps;
    TopExp::MapShapes(plain, TopAbs_EDGE, ps);
    for (int i = 1; i <= ps.Extent(); ++i) {
      TopoDS_Vertex a, b;
      TopExp::Vertices(TopoDS::Edge(ps(i)), a, b);
      gp_Pnt x = BRep_Tool::Pnt(a), y = BRep_Tool::Pnt(b);
      if (std::abs(x.Z() - y.Z()) < 1e-6) continue;
      for (int j = 0; j < n; ++j) if (std::hypot(x.X() - p.p[j].X(), x.Y() - p.p[j].Y()) < 1e-6) at[j] = i;
    }
    for (int turn = 0; turn < 8 && ps.Extent() == es.Extent(); ++turn) {
      Call c;
      c.chamfer = turn % 2;
      std::vector<double> used(n, 0);
      double taken = 0;
      bool fits = true;
      for (int j = 0; j < n; ++j) {
        if (k.one(3) || !at[j]) continue;
        bool hollow;
        double w = p.angle(j, hollow), t1, t2, area;
        if (std::abs(w - M_PI) < 0.15) continue;
        if (!c.chamfer) {
          double q = size() / u;
          t1 = t2 = q / std::tan(w / 2);
          area = q * t1 - q * q * (M_PI - w) / 2;
          c.ops.push_back({"r", at[j], 0, {q * u}});
        } else {
          t1 = size() / u, t2 = turn % 4 == 1 ? size() / u : t1;
          // The side that lies before the corner, or behind it: told by the face that holds the middle of that side.
          int f = 0;
          gp_XY m = (p.p[j] + p.p[(j + n - 1) % n]) / 2;
          for (int q = 0; q < 2; ++q) {
            const TopoDS_Shape &e0 = ps(at[j]);
            NCollection_IndexedDataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> po;
            TopExp::MapShapesAndAncestors(plain, TopAbs_EDGE, TopAbs_FACE, po);
            const List &l = po.FindFromKey(e0);
            IMap pf;
            TopExp::MapShapes(plain, TopAbs_FACE, pf);
            const TopoDS_Shape &face = q ? l.Last() : l.First();
            BRepAdaptor_Surface a(TopoDS::Face(face));
            if (a.Plane().Distance(gp_Pnt(m.X(), m.Y(), 1)) < 1e-6) f = pf.FindIndex(face);
          }
          area = t1 * t2 * std::sin(w) / 2;
          if (turn % 4 == 3) {  // by an angle: the chamfer makes it with the first side
            double g = 0.3 + 0.1 * k.n(0, 6);
            if (g + w > 2.9) g = (M_PI - w) / 2;
            t2 = t1 * std::sin(g) / std::sin(M_PI - w - g);
            area = t1 * t2 * std::sin(w) / 2;
            c.ops.push_back({"da", at[j], f, {t1 * u, g}});
          } else c.ops.push_back({"dd", at[j], f, {t1 * u, t2 * u}});
        }
        used[(j + n - 1) % n] += t1, used[j] += t2;
        taken += hollow ? -area : area;
      }
      for (int j = 0; j < n; ++j) fits = fits && used[j] < (p.p[(j + 1) % n] - p.p[j]).Modulus() - 0.05;
      if (c.ops.empty()) continue;
      c.right = fits ? (p.area - taken) * p.h * u * u * u : -1;
      c.tol = c.right * 1e-5;
      r.push_back(c);
    }
  }
  auto some = [&](int most) {
    std::vector<int> l;
    for (int i = 0, n = k.n(1, most); i < n; ++i) l.push_back(any());
    return l;
  };
  for (int i = 0; i < 14; ++i) {
    Call c;
    std::vector<int> l = some(i % 3 ? 3 : 8);
    if (i % 3 == 2) {
      c.chamfer = true;
      c.mode = i % 2 ? 0 : k.n(0, 2);
      for (int e : l) {
        int f = faceAt(e, k.n(0, 1));
        double a = size(9), b = size(9);
        // A constant throat takes one distance, one with penetration two.
        if (c.mode == 1) c.ops.push_back({"d", e, 0, {a}});
        else if (c.mode == 2) c.ops.push_back({"dd", e, f, {std::max(a, b), std::min(a, b) * 0.4}});
        else if (k.one(2)) c.ops.push_back({"dd", e, f, {a, b}});
        else if (k.one(2)) c.ops.push_back({"da", e, f, {a, 0.2 + 0.1 * k.n(0, 11)}});
        else c.ops.push_back({"d", e, 0, {a}});
      }
      if (k.one(8)) c.ops.push_back({"cremove", l[0], 0, {}});
    } else {
      c.mode = k.one(3) ? k.n(1, 2) : 0;
      c.cont = k.one(4) ? k.n(1, 2) : 0;
      for (int e : l) {
        double a = size(9), b = size(9);
        switch (i < 3 ? 0 : k.n(0, 5)) {
          case 0: case 1: c.ops.push_back({"r", e, 0, {a}}); break;
          case 2: c.ops.push_back({"rr", e, 0, {a, b}}); break;
          case 3: c.ops.push_back({"ur", e, 0, {0, a, 0.3 + 0.1 * k.n(0, 4), b, 1, size(9)}}); break;
          case 4: {
            c.ops.push_back({"r", e, 0, {a}});
            TopoDS_Vertex p, q;
            TopExp::Vertices(TopoDS::Edge(es(e)), p, q);
            c.ops.push_back({"vertex", e, vs.FindIndex(k.one(2) ? p : q), {b}});
            break;
          }
          default: c.ops.push_back({"rr", e, 0, {a, b}}), c.ops.push_back({"edge", e, 0, {b}});
        }
      }
      if (k.one(8)) c.ops.push_back({"remove", l[0], 0, {}});
    }
    r.push_back(c);
  }
  if (number >= 200000 && number < 300000) {
    // Edges in the other direction, and the builder used again after a build or a simulation.
    for (Call &c : r) {
      for (Op &o : c.ops) if (k.one(3)) o.e = -o.e;
      if (c.right > 0 || c.ops.empty()) continue;
      const std::vector<Op> first = c.ops;
      switch (k.n(0, 5)) {
        case 0: c.ops.push_back({"build", 0, 0, {}}); break;
        case 1: c.ops.push_back({"build", 0, 0, {}}), c.ops.push_back({"reset", 0, 0, {}}); break;
        case 2: {
          c.ops.push_back({"build", 0, 0, {}}), c.ops.push_back({"reset", 0, 0, {}});
          c.ops.push_back({c.chamfer ? "d" : "r", any(), 0, {size(9)}});
          break;
        }
        case 3: c.ops.push_back({"simulate", 0, 0, {}}); break;
        case 4: c.ops.push_back({"simulate", 0, 0, {}}), c.ops.push_back({"reset", 0, 0, {}}); break;
        default: c.ops.push_back({"contour", 0, 1, {}}), c.ops.insert(c.ops.end(), first.begin(), first.end());
      }
    }
  }
  return r;
}

static std::string limited(const std::function<std::string()> &f, int seconds) {
  return cf::apart([&](L &o) {
    prctl(PR_SET_DUMPABLE, 0);  // no report of a crash: it takes longer than the call
    o.raw(f());
  }, seconds);
}

int main(int argc, char **argv) {
  hashes = true;
  // What to make: bodies, each with the calls that are asked for; all calls where the list is empty.
  std::vector<std::pair<int, std::vector<int>>> jobs;
  for (int a = 1; a < argc; ++a) {
    std::string s = argv[a];
    const size_t plus = s.find('+'), colon = s.find(':');
    const int first = std::atoi(s.c_str());
    std::vector<int> calls;
    if (colon != std::string::npos)
      for (std::istringstream in(s.substr(colon + 1)); std::getline(in, s, ',');) calls.push_back(std::atoi(s.c_str()));
    for (int i = 0, n = plus == std::string::npos ? 1 : std::atoi(argv[a] + plus + 1); i < n; ++i) jobs.push_back({first + i, calls});
  }
  oracle::Out out;
  out.begin("fchk_calls");
  std::fflush(stdout);
  for (const auto &[number, some] : jobs) {
    std::string told = limited([&, number = number, some = some] {
      Design d = design(number);
      Pick k{oracle::Rng(870000 + number)};
      if (number < 100000 || (number >= 200000 && number < 300000 && number % 5 != 1)) treat(d, k);
      std::string text = o3::text(d.s);
      const TopoDS_Shape s = fromText(text);
      if (!BRepCheck_Analyzer(s).IsValid()) return std::string("\"unsound\"");
      std::string cs;
      auto calls = callsFor(d, s, number);
      for (int i = 0; i < int(calls.size()); ++i) {
        const Call &c = calls[i];
        if (!some.empty() && std::find(some.begin(), some.end(), i) == some.end()) continue;
        if (!cs.empty()) cs += ",\n";
        cs += c.str();
        if (std::getenv("NOFORK")) cs += "[" + answer(text, c) + "]]";
        else cs += limited([&] { return answer(text, c); }, 20) + "]";
      }
      return "{\"n\":" + std::to_string(number) + ",\"name\":\"" + d.name + "\",\"volume\":" + oracle::num(d.volume) + ",\"brep\":" + jstr(text) + ",\"calls\":[" + cs + "]}";
    }, 900);
    // The answer comes in a list.
    if (told.size() < 20 || told[1] != '{') {
      std::fprintf(stderr, "%d: %s\n", number, told.c_str());
      continue;
    }
    out.case_(told.substr(1, told.size() - 2));
    std::fflush(stdout);
  }
  out.end();
}
