// Oracle for the parallels of planar wires, on inputs like those of real designs: housings with rounded corners, combs,
// gears, plates with many bores, letters, faces out of booleans and out of sections of solids, moved, mirrored and scaled
// faces, distances at which something just touches, and open wires. The results are texts of BRepTools::Write.
//   offset2d_check <family> <count> <seed>      families: see main
// goldens/offset2d_check_<family>.json, each with the count and the seed that the test names.
#include "offset2d_common.hxx"
#include "offset2d_letters.hxx"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopoDS_Compound.hxx>
#include <algorithm>
#include <array>
using namespace oracle;
using namespace o2d;

typedef std::vector<std::pair<double, double>> Pts;
struct Job { std::string name; TopoDS_Shape shape; bool open; std::vector<double> d; };

/// Bit 1: the wires are given instead of the face. Bit 2: SetApprox. Bit 4: the parallel of the first wire of the
/// parallel, back again. Bit 8: at the height 2.5.
static std::string offset(const TopoDS_Shape &in, int kind, GeomAbs_JoinType join, bool open, double d) {
  try {
    BRepOffsetAPI_MakeOffset m;
    if (kind & 1) {
      m.Init(join, open);
      for (TopoDS_Iterator it(in); it.More(); it.Next()) m.AddWire(TopoDS::Wire(it.Value()));
    } else m.Init(TopoDS::Face(in), join, open);
    if (kind & 2) m.SetApprox(true);
    m.Perform(d, kind & 8 ? 2.5 : 0.);
    if (!m.IsDone()) return "\"not done\"";
    if (m.Shape().IsNull()) return "\"null\"";
    if (!(kind & 4)) return "\"" + escape(text(m.Shape())) + "\"";
    TopExp_Explorer e(m.Shape(), TopAbs_WIRE);
    if (!e.More()) return "\"nothing\"";
    BRepOffsetAPI_MakeOffset n(TopoDS::Wire(e.Current()), join, open);
    n.Perform(-d);
    if (!n.IsDone()) return "\"not done\"";
    return n.Shape().IsNull() ? "\"null\"" : "\"" + escape(text(n.Shape())) + "\"";
  } catch (Standard_Failure const &e) { return "\"throws\""; }
}

/// A closed polygon with its corners rounded by tangent arcs of the given radii.
static std::vector<Side> rounded(const Pts &p, const std::vector<double> &r) {
  std::vector<Side> s;
  size_t n = p.size();
  for (size_t i = 0; i < n; ++i) {
    auto a = p[(i + n - 1) % n], b = p[i], c = p[(i + 1) % n];
    double ux = b.first - a.first, uy = b.second - a.second, vx = c.first - b.first, vy = c.second - b.second;
    double lu = std::hypot(ux, uy), lv = std::hypot(vx, vy);
    ux /= lu; uy /= lu; vx /= lv; vy /= lv;
    double turn = std::atan2(ux * vy - uy * vx, ux * vx + uy * vy), t = r[i] * std::tan(std::abs(turn) / 2);
    if (r[i] <= 0 || t > 0.49 * std::min(lu, lv)) { s.push_back({b.first, b.second, 0}); continue; }
    s.push_back({b.first - t * ux, b.second - t * uy, std::tan(turn / 4)});
    s.push_back({b.first + t * vx, b.second + t * vy, 0});
  }
  return s;
}
static TopoDS_Wire back(const std::vector<Side> &h) {
  std::vector<Side> b(h.rbegin(), h.rend());
  for (size_t k = 0; k < b.size(); ++k) b[k].bulge = -h[(2 * h.size() - 2 - k) % h.size()].bulge;
  return chain(b, true);
}
static double pick(Rng &g, std::initializer_list<double> l) { return *(l.begin() + (size_t)(g.uniform(0, 1) * l.size())); }

/// Outlines of extrusions: L, U, T, plus, Z, comb, H, with rounded corners.
static Pts profile(Rng &g, int kind) {
  double w = std::round(g.uniform(20, 60)), h = std::round(g.uniform(15, 50)), t = std::round(g.uniform(2, 6));
  switch (kind % 7) {
    case 0: return {{0, 0}, {w, 0}, {w, t}, {t, t}, {t, h}, {0, h}};
    case 1: return {{0, 0}, {w, 0}, {w, h}, {w - t, h}, {w - t, t}, {t, t}, {t, h}, {0, h}};
    case 2: return {{-t / 2, 0}, {t / 2, 0}, {t / 2, h - t}, {w / 2, h - t}, {w / 2, h}, {-w / 2, h}, {-w / 2, h - t}, {-t / 2, h - t}};
    case 3: return {{-t, -h}, {t, -h}, {t, -t}, {w, -t}, {w, t}, {t, t}, {t, h}, {-t, h}, {-t, t}, {-w, t}, {-w, -t}, {-t, -t}};
    case 4: return {{0, 0}, {w, 0}, {w, h}, {2 * w - t, h}, {2 * w - t, h + t}, {w - t, h + t}, {w - t, t}, {0, t}};
    case 5: {
      Pts p = {{0, 0}, {8 * t, 0}};
      for (int i = 3; i >= 0; --i) { p.push_back({2 * i * t + t, h}); p.push_back({2 * i * t, h}); if (i) { p.push_back({2 * i * t, t}); p.push_back({2 * i * t - t, t}); } }
      p[1].first = 7 * t;
      return p;
    }
    default: return {{0, 0}, {t, 0}, {t, h / 2 - t / 2}, {w - t, h / 2 - t / 2}, {w - t, 0}, {w, 0}, {w, h}, {w - t, h}, {w - t, h / 2 + t / 2}, {t, h / 2 + t / 2}, {t, h}, {0, h}};
  }
}

static void housings(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    Pts p = profile(g, i);
    double q = pick(g, {0.5, 1, 1, 1.5, 2});
    std::vector<double> rad(p.size(), q);
    if (i % 3 == 1) for (auto &x : rad) x = pick(g, {0, 0.5, 1, 2, 3});
    if (i % 3 == 2) for (auto &x : rad) x = std::round(g.uniform(0, 2) * 100) / 100;
    // The radius itself, half the narrowest passage, and both of them just missed.
    double t = 1e9;
    for (size_t k = 0; k < p.size(); ++k) t = std::min(t, std::hypot(p[k].first - p[(k + 1) % p.size()].first, p[k].second - p[(k + 1) % p.size()].second));
    double e = pick(g, {1e-9, 1e-7, 1e-6, 1e-4});
    r.push_back({"housing" + std::to_string(i), face(chain(rounded(p, rad), true)), false, {q, -q, t / 2, -t / 2, -t / 2 + e, -q - e, std::round(g.uniform(0.1, 1.5) * 100) / 100, -std::round(g.uniform(0.1, 1.5) * 100) / 100, g.uniform(3, 20)}});
  }
}

static void gears(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    int n = 6 + (int)g.uniform(0, 22);
    double ro = g.uniform(8, 30), m = 2 * ro / n, ri = ro - 1.1 * m, w = 2 * M_PI / n;
    std::vector<Side> s;
    for (int k = 0; k < n; ++k) {
      double a = w * k;
      bool arcs = i % 2;
      s.push_back({ri * cos(a), ri * sin(a), arcs ? std::tan(w * 0.3 / 4) : 0});
      s.push_back({ri * cos(a + 0.3 * w), ri * sin(a + 0.3 * w), i % 4 == 3 ? 0.12 : 0});
      s.push_back({ro * cos(a + 0.45 * w), ro * sin(a + 0.45 * w), arcs ? std::tan(w * 0.4 / 4) : 0});
      s.push_back({ro * cos(a + 0.85 * w), ro * sin(a + 0.85 * w), i % 4 == 3 ? 0.12 : 0});
    }
    std::vector<TopoDS_Wire> holes;
    if (i % 3) holes.push_back(circle(ri * 0.4, 0, 0, true));
    r.push_back({"gear" + std::to_string(i), face(chain(s, true), holes), false, {0.1, -0.1, 0.3 * m, -0.3 * m, 0.6 * m, -0.6 * m, 2 * m}});
  }
}

static void plates(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    int nx = 1 + (int)g.uniform(0, 4), ny = 1 + (int)g.uniform(0, 4);
    double p = std::round(g.uniform(8, 14)), rad = std::round(g.uniform(1, 3) * 10) / 10, m = rad + std::round(g.uniform(1, 5) * 10) / 10;
    double w = (nx - 1) * p + 2 * m, h = (ny - 1) * p + 2 * m;
    double c = i % 2 ? std::min(2., m / 2) : 0;
    std::vector<TopoDS_Wire> holes;
    for (int x = 0; x < nx; ++x) for (int y = 0; y < ny; ++y) {
      double cx = m + x * p, cy = m + y * p;
      switch (i % 4 == 3 ? (x + y) % 3 : 0) {
        case 1: holes.push_back(back(rounded({{cx - rad, cy - rad / 2}, {cx + rad, cy - rad / 2}, {cx + rad, cy + rad / 2}, {cx - rad, cy + rad / 2}}, {rad / 4, rad / 4, rad / 4, rad / 4}))); break;
        case 2: holes.push_back(ngon(6, rad, cx, cy, 0, true)); break;
        // A circle that runs clockwise, or one the other way that is turned round.
        default: holes.push_back(g.uniform(0, 1) < 0.5 ? circle(rad, cx, cy, true) : TopoDS::Wire(circle(rad, cx, cy).Reversed()));
      }
    }
    // Holes that touch each other or the border at the distance.
    r.push_back({"plate" + std::to_string(i), face(chain(rounded({{0, 0}, {w, 0}, {w, h}, {0, h}}, {c, c, c, c}), true), holes), false,
                 {0.2, -0.2, rad, rad / 2, -(m - rad) / 2, -(p - 2 * rad) / 2, -(m - rad) * 0.8, -std::round(g.uniform(0.5, 3) * 10) / 10}});
  }
}

/// Flanges and covers: a border with round corners or a disc, bolt holes about the centres of the corners, and openings
/// of several kinds between them, turned by any angle.
static void covers(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    double w = std::round(g.uniform(30, 60)), h = std::round(g.uniform(24, 40)), c = std::round(g.uniform(3, 7) * 2) / 2, turn = pick(g, {0, 0, M_PI / 4, 0.3, 1.1});
    double ct = cos(turn), st = sin(turn);
    auto at = [&](double x, double y) { return std::make_pair(ct * x - st * y, st * x + ct * y); };
    std::vector<TopoDS_Wire> holes;
    std::vector<std::array<double, 3>> taken;
    TopoDS_Wire outer;
    double q = std::round(c * g.uniform(0.3, 0.6) * 10) / 10;
    if (i % 3 == 0) {
      double ro = h / 2;
      outer = circle(ro);
      int n = 3 + (int)g.uniform(0, 4);
      for (int k = 0; k < n; ++k) { double a = turn + 2 * M_PI * k / n, rb = ro - c; holes.push_back(circle(q, rb * cos(a), rb * sin(a), k % 2)); if (k % 2 == 0) holes.back().Reverse(); taken.push_back({rb * cos(a), rb * sin(a), q}); }
      w = h;
    } else {
      Pts p = {at(-w / 2, -h / 2), at(w / 2, -h / 2), at(w / 2, h / 2), at(-w / 2, h / 2)};
      outer = chain(rounded(p, {c, c, c, c}), true);
      for (int k = 0; k < 4; ++k) { auto m = at((k % 2 ? 1 : -1) * (w / 2 - c), (k / 2 ? 1 : -1) * (h / 2 - c)); holes.push_back(circle(q, m.first, m.second, true)); taken.push_back({m.first, m.second, q}); }
    }
    double gap = 1e9;
    int wanted = 1 + (int)g.uniform(0, 4);
    for (int k = 0; k < 30 && wanted; ++k) {
      double s = std::round(g.uniform(1.5, 6) * 4) / 4, lim = i % 3 ? 0 : h / 2 - s - 1;
      double x = k == 0 ? 0 : g.uniform(-w / 2 + s + 1, w / 2 - s - 1), y = k == 0 ? 0 : g.uniform(-h / 2 + s + 1, h / 2 - s - 1);
      if (!(i % 3) && std::hypot(x, y) > lim) continue;
      auto m = at(x, y);
      double near = 1e9;
      for (auto &t : taken) near = std::min(near, std::hypot(t[0] - m.first, t[1] - m.second) - t[2] - s);
      if (near < 0.8) continue;
      gap = std::min(gap, near);
      taken.push_back({m.first, m.second, s});
      double a = turn + pick(g, {0, 0, M_PI / 2, 0.4});
      Pts box;
      for (auto e : Pts{{-0.8, -0.6}, {0.8, -0.6}, {0.8, 0.6}, {-0.8, 0.6}}) box.push_back({m.first + s * (e.first * cos(a) - e.second * sin(a)), m.second + s * (e.first * sin(a) + e.second * cos(a))});
      switch ((int)g.uniform(0, 5)) {
        case 0: holes.push_back(circle(s, m.first, m.second, true)); break;
        case 1: holes.push_back(ngon(6, s, m.first, m.second, a, true)); break;
        case 2: holes.push_back(back(rounded(box, {0, 0, 0, 0}))); break;
        case 3: holes.push_back(back(rounded(box, {s / 5, s / 5, s / 5, s / 5}))); break;
        default: {
          // A slot.
          double u = 0.6 * s, v = 0.4 * s, cx = cos(a), sx = sin(a);
          auto z = [&](double e, double f) { return std::make_pair(m.first + e * cx - f * sx, m.second + e * sx + f * cx); };
          auto p0 = z(-u, -v), p1 = z(u, -v), p2 = z(u, v), p3 = z(-u, v);
          holes.push_back(back({{p0.first, p0.second, 0}, {p1.first, p1.second, 1}, {p2.first, p2.second, 0}, {p3.first, p3.second, 1}}));
        }
      }
      --wanted;
    }
    double a = std::round(g.uniform(0.1, 1) * 100) / 100, b = std::round(g.uniform(1, 4) * 100) / 100;
    r.push_back({"cover" + std::to_string(i), face(outer, holes), false, {a, -a, b, -b, -(c - q) * 0.7, -g.uniform(2, 6)}});
  }
}

static void texts(Rng &g, int count, std::vector<Job> &r) {
  auto all = letters();
  for (int i = 0; i < count; ++i) {
    auto &l = all[i % all.size()];
    double k = i < (int)all.size() ? 1 : pick(g, {0.2, 0.5, 5});
    std::vector<std::pair<double, TopoDS_Wire>> w;
    for (auto &loop : l.loops) {
      std::vector<TopoDS_Vertex> v;
      double area = 0;
      for (size_t j = 0; j < loop.size(); ++j) { v.push_back(BRepBuilderAPI_MakeVertex(gp_Pnt(k * loop[j].x, k * loop[j].y, 0)).Vertex()); auto &n = loop[(j + 1) % loop.size()]; area += loop[j].x * n.y - loop[j].y * n.x; }
      BRepBuilderAPI_MakeWire m;
      for (size_t j = 0; j < loop.size(); ++j) {
        size_t n = (j + 1) % loop.size();
        if (!loop[j].curve) { m.Add(BRepBuilderAPI_MakeEdge(v[j], v[n]).Edge()); continue; }
        NCollection_Array1<gp_Pnt> q(1, 3);
        q(1) = gp_Pnt(k * loop[j].x, k * loop[j].y, 0); q(2) = gp_Pnt(k * loop[j].cx, k * loop[j].cy, 0); q(3) = gp_Pnt(k * loop[n].x, k * loop[n].y, 0);
        m.Add(BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(q), v[j], v[n]).Edge());
      }
      w.push_back({area, m.Wire()});
    }
    std::sort(w.begin(), w.end(), [](auto &a, auto &b) { return std::abs(a.first) > std::abs(b.first); });
    // The face lies on the left of its wires.
    for (size_t j = 0; j < w.size(); ++j) if ((w[j].first > 0) != (j == 0)) w[j].second.Reverse();
    // Letters of several pieces: the largest loop is the face, those inside it are holes.
    TopoDS_Wire outer = w[0].second;
    std::vector<TopoDS_Wire> holes;
    for (size_t j = 1; j < w.size() && l.c != 'i'; ++j) holes.push_back(w[j].second);
    BRepBuilderAPI_MakeFace f(gp_Pln(gp::XOY()), outer, true);
    for (auto &h : holes) f.Add(h);
    r.push_back({std::string("letter-") + l.c + std::to_string(i), f.Face(), false, {0.1 * k, -0.1 * k, 0.3 * k, -0.3 * k, 0.6 * k, -0.6 * k, k, 3 * k}});
  }
}

static TopoDS_Face disc(double r, double x, double y) { return face(circle(r, x, y)); }
static TopoDS_Face box(double w, double h, double x, double y, double turn) {
  double c = cos(turn), s = sin(turn);
  std::vector<Side> p;
  for (auto q : Pts{{-w / 2, -h / 2}, {w / 2, -h / 2}, {w / 2, h / 2}, {-w / 2, h / 2}}) p.push_back({x + c * q.first - s * q.second, y + s * q.first + c * q.second, 0});
  return face(chain(p, true));
}

static void booleans(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    TopoDS_Shape s = i % 3 == 0 ? disc(20, 0, 0) : i % 3 == 1 ? box(40, 30, 0, 0, 0) : face(ellipse(24, 14));
    int n = 1 + (int)g.uniform(0, 4);
    for (int k = 0; k < n; ++k) {
      double x = std::round(g.uniform(-22, 22)), y = std::round(g.uniform(-16, 16));
      TopoDS_Shape t = g.uniform(0, 1) < 0.5 ? disc(std::round(g.uniform(2, 9)), x, y) : box(g.uniform(4, 16), g.uniform(4, 16), x, y, pick(g, {0, 0, M_PI / 6, 0.3}));
      double u = g.uniform(0, 1);
      if (u < 0.7) s = BRepAlgoAPI_Cut(s, t).Shape();
      else s = BRepAlgoAPI_Fuse(s, t).Shape();
      if (s.IsNull()) break;
    }
    if (i % 2 && !s.IsNull()) { ShapeUpgrade_UnifySameDomain u(s); u.Build(); s = u.Shape(); }
    int k = 0;
    for (TopExp_Explorer e(s, TopAbs_FACE); e.More() && k < 3; e.Next(), ++k) {
      double a = std::round(g.uniform(0.2, 3) * 100) / 100;
      r.push_back({"boolean" + std::to_string(i) + "-" + std::to_string(k), e.Current(), false, {a, -a, 5 * a, -2 * a, -0.3}});
    }
  }
}

static void sections(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    TopoDS_Shape s;
    switch (i % 6) {
      case 0: s = BRepPrimAPI_MakeCylinder(g.uniform(4, 9), 40).Shape(); break;
      case 1: s = BRepPrimAPI_MakeCone(g.uniform(8, 12), g.uniform(2, 5), 40).Shape(); break;
      case 2: s = BRepPrimAPI_MakeTorus(12, g.uniform(2, 5)).Shape(); break;
      case 3: s = BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(gp_Pnt(-10, -8, 0), 20, 16, 40).Shape(), BRepPrimAPI_MakeCylinder(g.uniform(2, 6), 40).Shape()).Shape(); break;
      case 4: s = BRepPrimAPI_MakeSphere(10).Shape(); break;
      default: s = BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(10, 40).Shape(), BRepPrimAPI_MakeCylinder(g.uniform(2, 6), 40).Shape()).Shape();
    }
    double t = g.uniform(0, 1.2), f = g.uniform(0, 6);
    if (i % 6 == 4) t = pick(g, {0, M_PI / 2, 0.7});
    gp_Pln p(gp_Pnt(g.uniform(-2, 2), 0, i % 6 == 2 || i % 6 == 4 ? g.uniform(-1, 1) : 20), gp_Dir(sin(t) * cos(f), sin(t) * sin(f), cos(t)));
    TopoDS_Face plane = BRepBuilderAPI_MakeFace(p, -80, 80, -80, 80).Face();
    TopoDS_Shape c = BRepAlgoAPI_Common(plane, s).Shape();
    int k = 0;
    if (c.IsNull()) continue;
    for (TopExp_Explorer e(c, TopAbs_FACE); e.More() && k < 2; e.Next(), ++k) {
      double a = std::round(g.uniform(0.1, 1.5) * 100) / 100;
      r.push_back({"section" + std::to_string(i) + "-" + std::to_string(k), e.Current(), false, {a, -a, 4 * a, -3 * a}});
    }
  }
}

/// Faces of the other families, turned, mirrored, scaled, reversed, by a location or by new geometry.
static void moved(Rng &g, int count, std::vector<Job> &r) {
  std::vector<Job> a;
  housings(g, count / 4, a); plates(g, count / 4, a); texts(g, count / 4, a); booleans(g, count / 4, a);
  int i = 0;
  for (auto &j : a) {
    gp_Trsf m, t;
    double scale = 1;
    gp_Ax1 axis(gp_Pnt(g.uniform(-9, 9), g.uniform(-9, 9), g.uniform(-9, 9)), gp_Dir(g.uniform(-1, 1), g.uniform(-1, 1), g.uniform(0.1, 1)));
    int kind = i % 6;
    if (kind == 0) m.SetRotation(axis, g.uniform(0, 6));
    if (kind == 1) m.SetMirror(gp_Ax2(axis.Location(), axis.Direction()));
    if (kind == 2) m.SetMirror(gp_Ax1(gp::Origin(), gp::DX()));
    if (kind == 3) { scale = pick(g, {1e-3, 1e-2, 0.1}); m.SetScale(gp::Origin(), scale); }
    if (kind == 4) { scale = pick(g, {10, 100, 1000}); m.SetScale(gp::Origin(), scale); }
    if (kind == 5) m.SetTranslation(gp_Vec(g.uniform(-1e4, 1e4), g.uniform(-1e4, 1e4), g.uniform(-9, 9)));
    TopoDS_Shape s;
    if (kind == 0 && i % 4 == 0) s = j.shape.Moved(TopLoc_Location(m));
    else s = BRepBuilderAPI_Transform(j.shape, m, true).Shape();
    if (i % 5 == 0) s.Reverse();
    Job q{j.name + "-moved" + std::to_string(kind) + "-" + std::to_string(i), s, false, {}};
    for (size_t k = 0; k < j.d.size() && k < 5; ++k) q.d.push_back(j.d[k] * scale);
    r.push_back(q);
    ++i;
  }
}

static void curves(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    double a = std::round(g.uniform(0.2, 2) * 100) / 100, b = std::round(g.uniform(2, 9) * 100) / 100;
    switch (i % 5) {
      case 0: {
        // The outline of datum's spline_profile: one closed edge through points.
        Pts q;
        int n = 3 + (int)g.uniform(0, 9);
        double ph = g.uniform(0, 6);
        for (int k = 0; k < n; ++k) { double w = ph + 2 * M_PI * k / n, rad = g.uniform(8, 20); q.push_back({rad * cos(w), rad * sin(w)}); }
        r.push_back({"loop" + std::to_string(i), face(spline(q, false)), false, {a, -a, b, -b}});
        break;
      }
      case 1: {
        // datum's ellipse_profile, taller than wide too.
        double rx = std::round(g.uniform(3, 20)), ry = std::round(g.uniform(3, 20));
        gp_Ax2 axes(gp::Origin(), gp::DZ(), rx >= ry ? gp::DX() : gp::DY());
        occ::handle<Geom_Ellipse> e = new Geom_Ellipse(axes, std::max(rx, ry), std::min(rx, ry));
        double first = rx >= ry ? 0.0 : -M_PI / 2, lim = std::min(rx, ry) * std::min(rx, ry) / std::max(rx, ry);
        r.push_back({"ellipse" + std::to_string(i), face(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(e, first, first + 2 * M_PI).Edge()).Wire()), false, {a, -a, b, -lim, -lim * 1.2, -std::min(rx, ry) * 0.9}});
        break;
      }
      case 2: {
        // A tongue: a cubic curve and three lines.
        double w = g.uniform(8, 20), h = g.uniform(4, 15);
        TopoDS_Vertex v0 = BRepBuilderAPI_MakeVertex(gp_Pnt(0, 0, 0)), v1 = BRepBuilderAPI_MakeVertex(gp_Pnt(w, 0, 0)), v2 = BRepBuilderAPI_MakeVertex(gp_Pnt(w, h, 0)), v3 = BRepBuilderAPI_MakeVertex(gp_Pnt(0, h, 0));
        NCollection_Array1<gp_Pnt> q(1, 4);
        q(1) = gp_Pnt(w, h, 0); q(2) = gp_Pnt(w * g.uniform(0.5, 1), h + g.uniform(-6, 12), 0); q(3) = gp_Pnt(w * g.uniform(0, 0.5), h + g.uniform(-3, 12), 0); q(4) = gp_Pnt(0, h, 0);
        BRepBuilderAPI_MakeWire m;
        m.Add(BRepBuilderAPI_MakeEdge(v0, v1).Edge()); m.Add(BRepBuilderAPI_MakeEdge(v1, v2).Edge()); m.Add(BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(q), v2, v3).Edge()); m.Add(BRepBuilderAPI_MakeEdge(v3, v0).Edge());
        r.push_back({"tongue" + std::to_string(i), face(m.Wire()), false, {a, -a, b, -b / 2}});
        break;
      }
      case 3: {
        // An ellipse with a bore, or a spline with one.
        double rad = g.uniform(1, 3);
        r.push_back({"ellipse-bore" + std::to_string(i), face(ellipse(g.uniform(14, 20), g.uniform(8, 13), 1, 0, 0, g.uniform(0, 3)), {circle(rad, g.uniform(-4, 4), g.uniform(-3, 3), true)}), false, {a / 2, -a / 2, -a, b}});
        break;
      }
      default: {
        // A wavy line on a base.
        Pts q;
        int n = 4 + (int)g.uniform(0, 5);
        for (int k = 0; k <= n; ++k) q.push_back({24. - 24. * k / n, 10 + g.uniform(-3, 3)});
        TopoDS_Wire top = spline(q, false, false);
        TopoDS_Vertex a0, a1;
        TopExp::Vertices(top, a0, a1);
        TopoDS_Vertex c0 = BRepBuilderAPI_MakeVertex(gp_Pnt(0, 0, 0)), c1 = BRepBuilderAPI_MakeVertex(gp_Pnt(24, 0, 0));
        BRepBuilderAPI_MakeWire m(BRepBuilderAPI_MakeEdge(c0, c1).Edge());
        m.Add(BRepBuilderAPI_MakeEdge(c1, a0).Edge()); m.Add(top); m.Add(BRepBuilderAPI_MakeEdge(a1, c0).Edge());
        r.push_back({"wavy" + std::to_string(i), face(m.Wire()), false, {a, -a, b, -b / 2}});
      }
    }
  }
}

/// Polygons with special corners: split sides, sides that almost go on straight, very short sides, many corners, regular
/// ones offset to their centre, and wires whose edges come in any order and sense.
static void polygons(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    std::string n = std::to_string(i);
    double a = std::round(g.uniform(0.2, 2) * 100) / 100, b = std::round(g.uniform(2, 9) * 100) / 100;
    switch (i % 7) {
      case 0: {
        // Sides cut in two, exactly straight or nearly.
        double e = pick(g, {0, 0, 1e-9, 1e-7, 1e-5, 1e-3, -1e-7, -1e-5, -1e-3});
        r.push_back({"split" + n, face(chain({{0, 0, 0}, {10, -e, 0}, {20, 0, 0}, {20 + e, 6, 0}, {20, 15, 0}, {7, 15 + e, 0}, {0, 15, 0}}, true)), false, {a, -a, b, -b, -7.5}});
        break;
      }
      case 1: {
        // A very short side.
        double e = pick(g, {1e-6, 1e-5, 1e-4, 1e-2});
        r.push_back({"short" + n, face(chain({{0, 0, 0}, {20, 0, 0}, {20, 15, 0}, {8, 15, 0}, {8, 15 + e, 0}, {0, 15 + e, 0}}, true)), false, {a, -a, b, -b}});
        break;
      }
      case 2: {
        int k = 3 + (int)g.uniform(0, 14);
        double in = 10 * cos(M_PI / k);
        r.push_back({"regular" + n, face(ngon(k, 10, g.uniform(-5, 5), 0, g.uniform(0, 1))), false, {a, -a, -in * 0.999, -in + 1e-6, -in, -in - 1e-6, -in * 1.01}});
        break;
      }
      case 3: {
        // A circle of many segments.
        int k = 40 + (int)g.uniform(0, 100);
        r.push_back({"segments" + n, face(ngon(k, 10, 0, 0, g.uniform(0, 1))), false, {a, -a, b, -b}});
        break;
      }
      case 4: {
        // The edges in any order, some of them turned.
        auto s = star(g, 5 + i % 5, 6, 20, 0, 0, i % 2);
        TopoDS_Wire w = chain(s, true), v;
        std::vector<TopoDS_Shape> e;
        for (TopoDS_Iterator it(w); it.More(); it.Next()) e.push_back(it.Value());
        for (size_t k = e.size(); k > 1; --k) std::swap(e[k - 1], e[(size_t)(g.uniform(0, 1) * k)]);
        BRep_Builder bb;
        bb.MakeWire(v);
        for (auto &x : e) bb.Add(v, x);
        v.Closed(true);
        r.push_back({"any-order" + n, face(v), false, {a, -a, b, -b}});
        break;
      }
      case 5: {
        // A long corridor there and back.
        std::vector<Side> s;
        double t = g.uniform(1, 3), l = g.uniform(10, 25);
        int k = 3 + (int)g.uniform(0, 4);
        for (int q = 0; q < k; ++q) { s.push_back({q % 2 ? l : 0, q * 2 * t, 0}); s.push_back({q % 2 ? 0 : l, q * 2 * t, 0}); }
        for (int q = k - 1; q >= 0; --q) { s.push_back({(q % 2 ? 0 : l) + (q % 2 ? -t : t) * (q < k - 1 ? 1 : 0), q * 2 * t + t, 0}); s.push_back({(q % 2 ? l : 0) + (q % 2 ? -t : t) * (q > 0 ? 1 : 0), q * 2 * t + t, 0}); }
        for (size_t q = 1; q + 1 < s.size();) { if (std::abs((s[q].x - s[q - 1].x) * (s[q + 1].y - s[q].y) - (s[q].y - s[q - 1].y) * (s[q + 1].x - s[q].x)) < 1e-9) s.erase(s.begin() + q); else ++q; }
        r.push_back({"corridor" + n, face(chain(s, true)), false, {t / 4, -t / 4, t / 2, -t / 2, -0.49 * t, t, 3 * t}});
        break;
      }
      default: r.push_back({"star" + n, face(chain(star(g, 5 + i % 9, 4, 20, 0, 0, i % 2), true)), false, {a, -a, b, -b, 4 * b}});
    }
  }
}

static void opens(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    std::string n = std::to_string(i);
    double a = std::round(g.uniform(0.2, 2) * 100) / 100, b = std::round(g.uniform(2, 9) * 100) / 100;
    std::vector<Side> s;
    switch (i % 6) {
      case 0: { double x = 0, y = 0, f = 0; for (int k = 0; k < 3 + i % 5; ++k) { s.push_back({x, y, 0}); f += g.uniform(-1.4, 1.4); double l = g.uniform(3, 12); x += l * cos(f); y += l * sin(f); } break; }
      case 1: { s = rounded({{0, 0}, {20, 0}, {20, 12}, {34, 12}, {34, 0}}, {0, 3, 2, pick(g, {0, 1, 3}), 0}); s[0].bulge = 0; break; }
      case 2: s = {{0, 0, 0}, {8, 0, 0}, {16, 0, 0}, {16, 9, 0}, {16, 14, 0}}; break;
      case 3: s = {{0, 0, g.uniform(0.2, 0.9)}, {9, 2, -g.uniform(0.2, 0.9)}, {18, 0, 0}, {25, 3, 0}}; break;
      case 4: s = {{0, 0, 0}, {15, 0, 1}, {15, 6, 0}, {0, 6, 0}}; break;
      default: {
        Pts q;
        for (int k = 0; k < 4 + i % 4; ++k) q.push_back({6. * k, g.uniform(-4, 4)});
        r.push_back({"open-spline" + n, bare({spline(q, i % 2, false)}), true, {a, -a, b}});
        continue;
      }
    }
    r.push_back({"open" + n, bare({chain(s, false)}), true, {a, -a, b, -b}});
  }
}

/// Asks OCCT for the parallels of the jobs, and prints inputs and answers. `more`: other kinds of calls too.
static void answer(std::vector<Job> &jobs, bool more = false) {
  Out out;
  out.begin("offset2d_check");
  for (auto &j : jobs) {
    BRep_Builder b;
    TopoDS_Compound c;
    b.MakeCompound(c);
    for (TopExp_Explorer e(j.shape, TopAbs_WIRE); e.More(); e.Next()) b.Add(c, e.Current());
    std::string tf = text(j.shape), tw = text(c), s = "{\"name\":\"" + j.name + "\",\"open\":" + (j.open ? "true" : "false") + ",\"face\":\"" + escape(tf) + "\",\"wires\":\"" + escape(tw) + "\",\"r\":[";
    TopoDS_Shape f = parse(tf), w = parse(tw);
    bool first = true;
    auto put = [&](int kind, GeomAbs_JoinType join, bool open, double d) {
      std::string r = isolated([&] { return offset(kind & 1 ? w : f, kind, join, open, d); }, 20);
      s += (first ? "" : ",") + std::string("{\"kind\":") + std::to_string(kind) + ",\"join\":" + std::to_string((int)join) + ",\"open\":" + (open ? "true" : "false") + ",\"d\":" + num(d) + ",\"r\":" + (r.empty() ? "\"crash\"" : r) + "}";
      first = false;
    };
    for (size_t k = 0; k < j.d.size(); ++k) {
      put(j.open ? 1 : 0, GeomAbs_Arc, false, j.d[k]);
      if (j.open) { put(1, GeomAbs_Arc, true, j.d[k]); put(1, GeomAbs_Intersection, true, j.d[k]); }
      else if (k < 2) { put(1, GeomAbs_Arc, false, j.d[k]); put(0, GeomAbs_Intersection, false, j.d[k]); put(4, GeomAbs_Arc, false, j.d[k]); }
      if (more && k < 3) { put(8, GeomAbs_Arc, false, j.d[k]); put(9, GeomAbs_Arc, false, j.d[k]); put(2, GeomAbs_Arc, false, j.d[k]); put(0, GeomAbs_Tangent, false, j.d[k]); }
    }
    out.case_(s + "]}");
  }
  out.end();
}

int main(int argc, char **argv) {
  std::string family = argc > 1 ? argv[1] : "housings";
  int count = argc > 2 ? atoi(argv[2]) : 20;
  Rng g(argc > 3 ? atoi(argv[3]) : 1);
  std::vector<Job> jobs;
  if (family == "housings") housings(g, count, jobs);
  if (family == "gears") gears(g, count, jobs);
  if (family == "plates") plates(g, count, jobs);
  if (family == "covers") covers(g, count, jobs);
  if (family == "texts") texts(g, count, jobs);
  if (family == "booleans") booleans(g, count, jobs);
  if (family == "sections") sections(g, count, jobs);
  if (family == "moved") moved(g, count, jobs);
  if (family == "curves") curves(g, count, jobs);
  if (family == "polygons") polygons(g, count, jobs);
  if (family == "opens") opens(g, count, jobs);
  answer(jobs);
}
