// Oracle for the parallels of planar wires, second set of designs: pockets between ribs, housings with bosses, extrusion
// profiles, kidney slots and snap rings, threads, spirals, plates with letters, planar faces of solids with fillets and
// slanted bores, curves with corners inside one edge, very small and very large parts, and parallels of parallels.
// The answers have the form of offset2d_check.cpp, and offset2d_check.rs reads both.
//   offset2d_designs <family> <count> <seed> [more]      more: other kinds of calls too
#define main offset2d_check_main
#include "offset2d_check.cpp"
#undef main

#include <BRepAdaptor_Surface.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <GCE2d_MakeSegment.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_Parabola.hxx>

static double cents(double x) { return std::round(x * 100) / 100; }

/// A hole from its contour given against the clock.
static TopoDS_Wire hole(const std::vector<Side> &s) { return back(s); }

/// The faces of a shape after coplanar and collinear parts are joined.
static std::vector<TopoDS_Shape> unified(const TopoDS_Shape &s) {
  ShapeUpgrade_UnifySameDomain u(s);
  u.Build();
  std::vector<TopoDS_Shape> r;
  for (TopExp_Explorer e(u.Shape(), TopAbs_FACE); e.More(); e.Next()) r.push_back(e.Current());
  return r;
}

/// Pockets with ribs of one thickness between them: squares, triangles, hexagons.
static void ribs(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    int nx = 1 + (int)g.uniform(0, 4), ny = 1 + (int)g.uniform(0, 3);
    double t = pick(g, {1, 1.2, 1.5, 2, 3}), w = std::round(g.uniform(6, 14)), h = std::round(g.uniform(6, 14)), q = pick(g, {0, 0, 0.5, 1, 2});
    double b = pick(g, {1, 1, 1.5, 2}) * t;
    std::vector<TopoDS_Wire> holes;
    TopoDS_Wire outer;
    if (i % 3 == 0) {
      double W = 2 * b + nx * w + (nx - 1) * t, H = 2 * b + ny * h + (ny - 1) * t, c = pick(g, {0, q + b, 2});
      outer = chain(rounded({{0, 0}, {W, 0}, {W, H}, {0, H}}, {c, c, c, c}), true);
      for (int x = 0; x < nx; ++x) for (int y = 0; y < ny; ++y) {
        double X = b + x * (w + t), Y = b + y * (h + t);
        holes.push_back(hole(rounded({{X, Y}, {X + w, Y}, {X + w, Y + h}, {X, Y + h}}, {q, q, q, q})));
      }
    } else if (i % 3 == 1) {
      // Honeycomb: the walls between the cells have the thickness t.
      double s = w / 2, p = s + t / 2;
      double lo = 1e9, hi = -1e9, bo = 1e9, up = -1e9;
      for (int x = 0; x < nx; ++x) for (int y = 0; y < ny; ++y) {
        double X = 2 * p * x + (y % 2 ? p : 0), Y = std::sqrt(3.) * p * y, R = s / cos(M_PI / 6);
        Pts c;
        for (int k = 0; k < 6; ++k) c.push_back({X + R * cos(M_PI / 6 + k * M_PI / 3), Y + R * sin(M_PI / 6 + k * M_PI / 3)});
        holes.push_back(hole(rounded(c, std::vector<double>(6, q / 2))));
        lo = std::min(lo, X - s); hi = std::max(hi, X + s); bo = std::min(bo, Y - R); up = std::max(up, Y + R);
      }
      outer = chain({{lo - b, bo - b, 0}, {hi + b, bo - b, 0}, {hi + b, up + b, 0}, {lo - b, up + b, 0}}, true);
    } else {
      // A box with diagonal ribs: four triangles.
      double W = 2 * w, H = 2 * h, l = std::hypot(W, H), dx = t / 2 * l / H, dy = t / 2 * l / W;
      outer = chain({{-b, -b, 0}, {W + b, -b, 0}, {W + b, H + b, 0}, {-b, H + b, 0}}, true);
      std::vector<Pts> tri = {{{dx, 0}, {W - dx, 0}, {W / 2, H / 2 - dy}}, {{W, dy}, {W, H - dy}, {W / 2 + dx, H / 2}}, {{W - dx, H}, {dx, H}, {W / 2, H / 2 + dy}}, {{0, H - dy}, {0, dy}, {W / 2 - dx, H / 2}}};
      for (auto &x : tri) holes.push_back(hole(rounded(x, {q / 2, q / 2, q / 2})));
    }
    double e = pick(g, {1e-9, 1e-6, 1e-4, 1e-2});
    r.push_back({"ribs" + std::to_string(i), face(outer, holes), false, {-0.3 * t, 0.3 * t, -t / 2, -t / 2 + e, -t / 2 - e, q > 0 ? q : 1, -b * 0.75, w / 2 - 0.2, w}});
  }
}

/// Housings put together from rectangles and discs on a grid, so that much is tangent or falls together.
static void bosses(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    double w = 2 * std::round(g.uniform(12, 25)), h = 2 * std::round(g.uniform(8, 18)), t = pick(g, {1.5, 2, 3}), b = pick(g, {2.5, 3, 4}), d = pick(g, {1, 1.25, 1.6});
    TopoDS_Shape s = box(w, h, 0, 0, 0);
    double x = w / 2 - pick(g, {0, t, b}), y = h / 2 - pick(g, {0, t, b});
    if (i % 4 != 3) s = BRepAlgoAPI_Cut(s, box(w - 2 * t, h - 2 * t, 0, 0, 0)).Shape();
    for (int k = 0; k < 4; ++k) {
      if (i % 3 == 2 && k > 1) break;
      double X = (k % 2 ? 1 : -1) * x, Y = (k / 2 ? 1 : -1) * y;
      s = BRepAlgoAPI_Fuse(s, disc(b, X, Y)).Shape();
      s = BRepAlgoAPI_Cut(s, disc(d, X, Y)).Shape();
    }
    if (i % 2) s = BRepAlgoAPI_Fuse(s, box(t, h - t, std::round(g.uniform(-w / 4, w / 4)), 0, 0)).Shape();
    if (i % 5 == 1) s = BRepAlgoAPI_Cut(s, box(6, 3 * t, 0, h / 2, 0)).Shape();
    int k = 0;
    for (auto &f : unified(s)) {
      if (k == 2) break;
      r.push_back({"bosses" + std::to_string(i) + "-" + std::to_string(k++), f, false, {0.2, -0.2, -t / 2, -t / 2 + 1e-5, -(b - d) / 2, b, t, -cents(g.uniform(0.1, 1)), cents(g.uniform(1, 9))}});
    }
  }
}

/// A band along an arc with round or straight ends.
static std::vector<Side> kidney(double cx, double cy, double rm, double t, double a, double b, bool round) {
  auto at = [&](double r, double w) { return std::make_pair(cx + r * cos(w), cy + r * sin(w)); };
  auto p = at(rm + t / 2, a), q = at(rm + t / 2, b), u = at(rm - t / 2, b), v = at(rm - t / 2, a);
  double k = std::tan((b - a) / 4), e = round ? 1 : 0;
  return {{p.first, p.second, k}, {q.first, q.second, e}, {u.first, u.second, -k}, {v.first, v.second, e}};
}

static void slots(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    std::string n = std::to_string(i);
    double a = cents(g.uniform(0.1, 1)), b = cents(g.uniform(1, 8));
    switch (i % 5) {
      case 0: {
        // A disc with kidney slots on one circle, and a bore.
        double R = std::round(g.uniform(14, 25)), t = pick(g, {2, 3, 4}), rm = R - t / 2 - pick(g, {2, 3, 4});
        int k = 2 + (int)g.uniform(0, 4);
        double gap = g.uniform(0.25, 0.6) + t / rm, step = 2 * M_PI / k, bore = std::round(g.uniform(2, 5));
        std::vector<TopoDS_Wire> holes = {circle(bore, 0, 0, true)};
        for (int j = 0; j < k; ++j) holes.push_back(hole(kidney(0, 0, rm, t, j * step + gap / 2, (j + 1) * step - gap / 2, i % 2)));
        r.push_back({"kidneys" + n, face(circle(R), holes), false, {a, -a, t / 2, t / 2 - 1e-6, -(R - rm - t / 2) / 2, -(rm - t / 2 - bore) / 2, -b, b}});
        break;
      }
      case 1: {
        // A snap ring: a ring that is open, with eyes at its ends or not.
        double R = std::round(g.uniform(8, 20)), t = pick(g, {1.5, 2, 3}), w = g.uniform(0.1, 1.2);
        r.push_back({"snap" + n, face(chain(kidney(0, 0, R, t, w, 2 * M_PI - w, i % 2), true)), false, {a, -a, t / 2, -t / 2, -t / 2 + 1e-6, b, R * sin(w) - (i % 2 ? t / 2 : 0), R}});
        break;
      }
      case 2: {
        // A quarter of an extrusion profile, mirrored: T-slots on four sides.
        double s = pick(g, {10, 15, 20}), o = 0.3 * s, k = 0.55 * s, l = 0.09 * s, q = 0.18 * s, x = 0.25 * s, y = pick(g, {0, 0.3, 1});
        Pts p;
        for (int j = 0; j < 4; ++j) {
          double c = std::round(cos(j * M_PI / 2)), z = std::round(sin(j * M_PI / 2));
          for (auto e : Pts{{s, s}, {o, s}, {o, s - l}, {k, s - l}, {k, s - l - q}, {x + 0.1 * s, 0.45 * s}, {-x - 0.1 * s, 0.45 * s}, {-k, s - l - q}, {-k, s - l}, {-o, s - l}, {-o, s}}) p.push_back({c * e.first - z * e.second, z * e.first + c * e.second});
        }
        r.push_back({"extrusion" + n, face(chain(rounded(p, std::vector<double>(p.size(), y * 0.05 * s)), true), {circle(0.21 * s, 0, 0, true)}), false, {a * 0.3, -a * 0.3, -l / 2, -l / 2 + 1e-5, o, o - 1e-5, b, -0.12 * s}});
        break;
      }
      case 3: {
        // A keyhole and a dovetail on a plate, tangent circles in a row.
        double q = std::round(g.uniform(2, 5)), w = 20 + 4 * q;
        std::vector<TopoDS_Wire> holes;
        for (int j = 0; j < 3; ++j) holes.push_back(circle(q, w / 2 + (j - 1) * 2.0 * q * pick(g, {1.1, 1.25, 1.5}), 15, true));
        r.push_back({"row" + n, face(chain({{0, 0, 0}, {w / 2 - 4, 0, 0}, {w / 2 - 7, 5, 0}, {w / 2 + 7, 5, 0}, {w / 2 + 4, 0, 0}, {w, 0, 0}, {w, 15 + 2 * q, 0}, {0, 15 + 2 * q, 0}}, true), holes), false, {a, -a, -q * 0.1, -q * 0.25, -q * 0.5, -q / 2, 4, b}});
        break;
      }
      default: {
        // A cam: two circles with their common tangents, and a slot concentric with one of them.
        double R = std::round(g.uniform(6, 12)), q = std::round(g.uniform(2, 5)), l = std::round(g.uniform(R + 4, 30)), z = std::asin((R - q) / l);
        double x = sin(z), y = cos(z), k = std::tan((M_PI / 2 + z) / 2), m = std::tan((M_PI / 2 - z) / 2);
        std::vector<Side> s = {{R * x, -R * y, 0}, {l + q * x, -q * y, m}, {l + q * x, q * y, 0}, {R * x, R * y, k}};
        r.push_back({"cam" + n, face(chain(s, true), {circle(q / 2, l, 0, true), circle(R / 2, 0, 0, true)}), false, {a, -a, -q / 4, -q / 4 + 1e-6, -R / 4, -b / 2, b, -q}});
      }
    }
  }
}

static void threads(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    std::string n = std::to_string(i);
    double P = pick(g, {0.5, 1, 1.5, 2, 3}), D = P * g.uniform(5, 10), H = P * std::sqrt(3.) / 2;
    int k = 3 + (int)g.uniform(0, 9);
    std::vector<Side> s;
    double ro = D / 2, ri = ro - 5 * H / 8;
    if (i % 2 == 0) {
      // Half a section along the axis: crests of P/8, flanks of 60 degrees, roots flat or round.
      bool round = i % 4 == 0;
      s.push_back({0, 0, 0});
      s.push_back({ri, 0, 0});
      for (int j = 0; j < k; ++j) {
        double y = j * P + P / 8;
        s.push_back({ri, y, 0});
        s.push_back({ro, y + 5 * P / 16, 0});
        s.push_back({ro, y + 7 * P / 16, 0});
        s.push_back({ri, y + 3 * P / 4, round ? -std::tan(M_PI / 6) : 0});
      }
      s.back().bulge = 0;
      s.push_back({ri, k * P + P / 4, 0});
      s.push_back({0, k * P + P / 4, 0});
      r.push_back({"thread" + n, face(chain(s, true)), false, {0.05, -0.05, 0.1 * P, -0.1 * P, P / 8, 0.25 * P, 0.5 * P, -0.5 * P, P}});
    } else {
      // A cut across it: the flanks are spirals, given by points.
      Pts q;
      int m = 12;
      auto rad = [&](double a) { double x = a / (2 * M_PI); return x < 0.4 ? ri + (ro - ri) * x / 0.4 : x < 0.5 ? ro : x < 0.9 ? ro - (ro - ri) * (x - 0.5) / 0.4 : ri; };
      if (i % 4 == 1) {
        for (int j = 0; j < 2 * m; ++j) { double a = 2 * M_PI * j / (2 * m); q.push_back({rad(a) * cos(a), rad(a) * sin(a)}); }
        r.push_back({"thread-across" + n, face(spline(q, i % 8 == 1), {circle(ri / 2, 0, 0, true)}), false, {0.05, -0.05, 0.1 * P, -0.1 * P, 0.5 * P, -0.3 * P, P}});
      } else {
        for (int j = 0; j < 6 * m; ++j) { double a = 2 * M_PI * j / (6 * m); s.push_back({rad(a) * cos(a), rad(a) * sin(a), 0}); }
        r.push_back({"thread-polygon" + n, face(chain(s, true)), false, {0.05, -0.05, 0.1 * P, -0.1 * P, 0.5 * P, -0.3 * P, P}});
      }
    }
  }
}

static void spirals(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    std::string n = std::to_string(i);
    double t = pick(g, {1, 2, 3}), p = t + pick(g, {1, 1.5, 2, 4});
    int k = 2 + (int)g.uniform(0, 5);
    std::vector<Side> s;
    if (i % 3 == 0) {
      // Half circles about two centres in turn: each side of the band is smooth.
      std::vector<Side> in, out;
      double x0 = 3 * t, sign = 1, c = 0, R = x0;
      in.push_back({c - R, 0, 0}); out.push_back({c - R - t, 0, 0});
      for (int j = 0; j < k; ++j) {
        in.back().bulge = -1; out.back().bulge = -1;
        in.push_back({c + sign * R, 0, 0}); out.push_back({c + sign * (R + t), 0, 0});
        c -= sign * p / 4 * 2 * 0.5; R += p / 2 * 0.5 * 2 * 0.5; sign = -sign;
        // The next centre keeps the end point on the circle.
        R = std::abs(in.back().x - c);
      }
      s = out;
      for (size_t j = in.size(); j-- > 0;) s.push_back({in[j].x, in[j].y, j ? -in[j - 1].bulge : 0});
      s[out.size() - 1].bulge = 0;
    } else {
      // An Archimedean band through points, by segments or by two splines.
      int m = i % 3 == 1 ? 16 : 10;
      Pts in, out;
      for (int j = 0; j <= k * m / 2; ++j) { double a = 2 * M_PI * j / m, R = 3 + p * a / (2 * M_PI); in.push_back({R * cos(a), R * sin(a)}); out.push_back({(R + t) * cos(a), (R + t) * sin(a)}); }
      if (i % 3 == 1) {
        for (auto &q : out) s.push_back({q.first, q.second, 0});
        for (size_t j = in.size(); j-- > 0;) s.push_back({in[j].first, in[j].second, 0});
      } else {
        std::reverse(in.begin(), in.end());
        TopoDS_Wire a = spline(out, false, false), b = spline(in, false, false);
        TopoDS_Vertex a0, a1, b0, b1;
        TopExp::Vertices(a, a0, a1);
        TopExp::Vertices(b, b0, b1);
        BRepBuilderAPI_MakeWire m(a);
        m.Add(BRepBuilderAPI_MakeEdge(a1, b0).Edge()); m.Add(b); m.Add(BRepBuilderAPI_MakeEdge(b1, a0).Edge());
        if (m.IsDone()) r.push_back({"spiral" + n, face(m.Wire()), false, {0.2, -0.2, (p - t) / 2 - 0.01, (p - t) / 2 + 0.1, -t / 2 + 0.05, p}});
        continue;
      }
    }
    TopoDS_Face f = face(chain(s, true));
    if (BRepCheck_Analyzer(f).IsValid()) r.push_back({"spiral" + n, f, false, {0.2, -0.2, (p - t) / 2, (p - t) / 2 - 1e-5, (p - t) / 2 + 0.1, -t / 2, -t / 2 + 1e-5, p}});
  }
}

/// A plate with words cut out: the outer loops of the letters are holes.
static void nameplates(Rng &g, int count, std::vector<Job> &r) {
  auto all = letters();
  for (int i = 0; i < count; ++i) {
    std::vector<TopoDS_Wire> holes;
    double k = pick(g, {0.5, 1, 1}), x = 2, top = 0, low = 0;
    int n = 1 + (int)g.uniform(0, 3);
    for (int j = 0; j < n; ++j) {
      auto &l = all[(size_t)(g.uniform(0, 1) * all.size())];
      if (l.c == 'i') continue;
      double lo = 1e9, hi = -1e9, best = 0;
      const std::vector<std::decay_t<decltype(l.loops[0][0])>> *big = nullptr;
      for (auto &loop : l.loops) {
        double area = 0;
        for (size_t q = 0; q < loop.size(); ++q) { auto &m = loop[(q + 1) % loop.size()]; area += loop[q].x * m.y - loop[q].y * m.x; lo = std::min(lo, k * loop[q].x); hi = std::max(hi, k * loop[q].x); top = std::max(top, k * loop[q].y); low = std::min(low, k * loop[q].y); }
        if (std::abs(area) > std::abs(best)) { best = area; big = &loop; }
      }
      std::vector<TopoDS_Vertex> v;
      for (auto &q : *big) v.push_back(BRepBuilderAPI_MakeVertex(gp_Pnt(x - lo + k * q.x, k * q.y, 0)).Vertex());
      BRepBuilderAPI_MakeWire m;
      for (size_t q = 0; q < big->size(); ++q) {
        size_t z = (q + 1) % big->size();
        auto &c = (*big)[q];
        if (!c.curve) { m.Add(BRepBuilderAPI_MakeEdge(v[q], v[z]).Edge()); continue; }
        NCollection_Array1<gp_Pnt> p(1, 3);
        p(1) = gp_Pnt(x - lo + k * c.x, k * c.y, 0); p(2) = gp_Pnt(x - lo + k * c.cx, k * c.cy, 0); p(3) = gp_Pnt(x - lo + k * (*big)[z].x, k * (*big)[z].y, 0);
        m.Add(BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(p), v[q], v[z]).Edge());
      }
      TopoDS_Wire w = m.Wire();
      if (best > 0) w.Reverse();
      holes.push_back(w);
      x += hi - lo + pick(g, {0.6, 1, 2});
    }
    if (holes.empty()) continue;
    double c = pick(g, {0, 1, 1.9});
    r.push_back({"nameplate" + std::to_string(i), face(chain(rounded({{0, low - 2}, {x + 1, low - 2}, {x + 1, top + 2}, {0, top + 2}}, {c, c, c, c}), true), holes), false, {0.1, -0.1, 0.25, -0.3, -0.5, -0.9, 1}});
  }
}

/// The planar faces of solids: fillets, bores at an angle, cuts by other solids.
static void solids(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    TopoDS_Shape s = BRepPrimAPI_MakeBox(gp_Pnt(-20, -15, 0), 40, 30, 12).Shape();
    int n = 1 + (int)g.uniform(0, 3);
    for (int k = 0; k < n; ++k) {
      double t = pick(g, {0, 0, 0.3, 0.6}), f = g.uniform(0, 6), x = std::round(g.uniform(-14, 14)), y = std::round(g.uniform(-9, 9)), q = std::round(g.uniform(2, 5));
      gp_Ax2 a(gp_Pnt(x - 10 * tan(t) * cos(f), y - 10 * tan(t) * sin(f), -10), gp_Dir(sin(t) * cos(f), sin(t) * sin(f), cos(t)));
      TopoDS_Shape c;
      switch ((int)g.uniform(0, 4)) {
        case 0: c = BRepPrimAPI_MakeCone(a, q, q / 2, 60).Shape(); break;
        case 1: c = BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(x, y, 12), gp_Dir(sin(t), 0, cos(t))), q + 3, 2).Shape(); break;
        default: c = BRepPrimAPI_MakeCylinder(a, q, 60).Shape();
      }
      s = g.uniform(0, 1) < 0.8 ? BRepAlgoAPI_Cut(s, c).Shape() : BRepAlgoAPI_Fuse(s, c).Shape();
    }
    if (i % 2) {
      try {
        BRepFilletAPI_MakeFillet m(s);
        int k = 0;
        for (TopExp_Explorer e(s, TopAbs_EDGE); e.More() && k < 3; e.Next(), ++k) m.Add(1 + k % 2, TopoDS::Edge(e.Current()));
        m.Build();
        if (m.IsDone()) s = m.Shape();
      } catch (Standard_Failure const &) {}
    }
    int k = 0;
    for (TopExp_Explorer e(s, TopAbs_FACE); e.More() && k < 4; e.Next()) {
      if (BRepAdaptor_Surface(TopoDS::Face(e.Current())).GetType() != GeomAbs_Plane) continue;
      int edges = 0;
      for (TopExp_Explorer x(e.Current(), TopAbs_EDGE); x.More(); x.Next()) ++edges;
      if (edges == 4) continue;
      double a = cents(g.uniform(0.1, 2));
      r.push_back({"solid" + std::to_string(i) + "-" + std::to_string(k++), e.Current(), false, {a, -a, 4 * a, -2 * a}});
    }
  }
}

/// Curves that designs seldom have: corners inside one edge, conics, a cusp, edges on offset curves.
static void odd(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    std::string n = std::to_string(i);
    double a = cents(g.uniform(0.2, 1.5)), b = cents(g.uniform(1.5, 6));
    auto closed_by = [&](const occ::handle<Geom_Curve> &c, double f, double l, double depth) {
      TopoDS_Vertex v = BRepBuilderAPI_MakeVertex(c->Value(f)), w = BRepBuilderAPI_MakeVertex(c->Value(l));
      TopoDS_Vertex p = BRepBuilderAPI_MakeVertex(gp_Pnt(c->Value(l).X(), depth, 0)), q = BRepBuilderAPI_MakeVertex(gp_Pnt(c->Value(f).X(), depth, 0));
      BRepBuilderAPI_MakeWire m(BRepBuilderAPI_MakeEdge(c, v, w, f, l).Edge(), BRepBuilderAPI_MakeEdge(w, p).Edge(), BRepBuilderAPI_MakeEdge(p, q).Edge(), BRepBuilderAPI_MakeEdge(q, v).Edge());
      return BRepBuilderAPI_MakeFace(gp_Pln(gp::XOY()), m.Wire(), true).Face();
    };
    switch (i % 7) {
      case 0: {
        // A closed polygon as one B-spline of degree 1.
        auto s = star(g, 4 + i % 5, 8, 20, 0, 0, false);
        int k = (int)s.size() + 1;
        NCollection_Array1<gp_Pnt> p(1, k);
        NCollection_Array1<double> u(1, k);
        NCollection_Array1<int> m(1, k);
        for (int j = 1; j <= k; ++j) { auto &q = s[(j - 1) % s.size()]; p(j) = gp_Pnt(q.x, q.y, 0); u(j) = j; m(j) = j == 1 || j == k ? 2 : 1; }
        r.push_back({"degree1-" + n, face(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(occ::handle<Geom_Curve>(new Geom_BSplineCurve(p, u, m, 1)))).Wire()), false, {a, -a, b}});
        break;
      }
      case 1: {
        // A quadratic B-spline with a corner at a double knot.
        double h = g.uniform(3, 9);
        NCollection_Array1<gp_Pnt> p(1, 5);
        p(1) = gp_Pnt(20, 5, 0); p(2) = gp_Pnt(16, 5 + h, 0); p(3) = gp_Pnt(10, 8, 0); p(4) = gp_Pnt(5, 5 + h, 0); p(5) = gp_Pnt(0, 5, 0);
        NCollection_Array1<double> u(1, 3);
        NCollection_Array1<int> m(1, 3);
        u(1) = 0; u(2) = 1; u(3) = 2; m(1) = 3; m(2) = 2; m(3) = 3;
        r.push_back({"corner-inside-" + n, closed_by(new Geom_BSplineCurve(p, u, m, 2), 0, 2, 0), false, {a, -a, b, -b / 2}});
        break;
      }
      case 2: {
        occ::handle<Geom_Curve> c = new Geom_Parabola(gp_Ax2(gp_Pnt(0, 10, 0), gp::DZ(), gp_Dir(0, -1, 0)), g.uniform(0.5, 5));
        double l = g.uniform(5, 12);
        r.push_back({"parabola" + n, closed_by(c, c->Value(1).X() > 0 ? l : -l, c->Value(1).X() > 0 ? -l : l, -20), false, {a, -a, b, -b}});
        if (c->Value(1).X() <= 0) break;
        r.back().shape = closed_by(c->Reversed(), c->ReversedParameter(l), c->ReversedParameter(-l), c->Value(l).Y() - 5);
        break;
      }
      case 3: {
        occ::handle<Geom_Curve> c = new Geom_Hyperbola(gp_Ax2(gp_Pnt(0, 0, 0), gp::DZ(), gp_Dir(0, -1, 0)), g.uniform(1, 5), g.uniform(1, 6));
        double l = g.uniform(1, 1.6);
        bool left = c->Value(1).X() < 0;
        if (!left) c = c->Reversed();
        double f = left ? -l : c->FirstParameter();
        (void)f;
        occ::handle<Geom_Curve> t = new Geom_TrimmedCurve(c, -l, l);
        if (t->Value(-l).X() < t->Value(l).X()) { t = t->Reversed(); }
        r.push_back({"hyperbola" + n, closed_by(t, t->FirstParameter(), t->LastParameter(), t->Value(t->FirstParameter()).Y() - 5), false, {a, -a, b, -b}});
        break;
      }
      case 4: {
        // Bezier curves with a loop left out, a near cusp in the middle.
        double x = g.uniform(8, 11.5);
        NCollection_Array1<gp_Pnt> p(1, 4);
        p(1) = gp_Pnt(20, 5, 0); p(2) = gp_Pnt(20 - x, 16, 0); p(3) = gp_Pnt(x, 16, 0); p(4) = gp_Pnt(0, 5, 0);
        r.push_back({"cusp" + n, closed_by(new Geom_BezierCurve(p), 0, 1, 0), false, {a, -a, b, -b / 2}});
        break;
      }
      case 5: {
        // An edge on an offset curve of a spline or of an ellipse.
        auto h = new NCollection_HArray1<gp_Pnt>(1, 5);
        for (int j = 1; j <= 5; ++j) h->SetValue(j, gp_Pnt(30 - 6 * j, 10 + g.uniform(-2, 2), 0));
        GeomAPI_Interpolate in(h, false, 1e-7);
        in.Perform();
        occ::handle<Geom_Curve> c = new Geom_OffsetCurve(in.Curve(), pick(g, {-1.5, -0.7, 0.7, 1.5}), gp::DZ());
        r.push_back({"on-offset" + n, closed_by(c, c->FirstParameter(), c->LastParameter(), 0), false, {a, -a, b, -b / 2}});
        break;
      }
      default: {
        // Half an ellipse and an arc of another one, cut anywhere.
        double x = g.uniform(8, 14), y = g.uniform(3, 7), f = g.uniform(0, 3), l = f + g.uniform(1.5, 5);
        occ::handle<Geom_Ellipse> e = new Geom_Ellipse(gp_Ax2(gp::Origin(), gp::DZ(), gp::DX()), x, y);
        TopoDS_Vertex v = BRepBuilderAPI_MakeVertex(e->Value(f)), w = BRepBuilderAPI_MakeVertex(e->Value(l));
        BRepBuilderAPI_MakeWire m(BRepBuilderAPI_MakeEdge(e, v, w, f, l).Edge(), BRepBuilderAPI_MakeEdge(w, v).Edge());
        r.push_back({"segment-of-ellipse" + n, face(m.Wire()), false, {a, -a, b, -b / 2}});
      }
    }
  }
}

/// Designs of the other families: tiny, huge, far away, mirrored, turned round.
static void sizes(Rng &g, int count, std::vector<Job> &r) {
  std::vector<Job> a;
  ribs(g, count / 4, a); slots(g, count / 4, a); bosses(g, count / 8, a); threads(g, count / 8, a); odd(g, count / 4, a);
  int i = 0;
  for (auto &j : a) {
    gp_Trsf m, q;
    double scale = 1;
    gp_Ax1 axis(gp_Pnt(g.uniform(-9, 9), g.uniform(-9, 9), g.uniform(-9, 9)), gp_Dir(g.uniform(-1, 1), g.uniform(-1, 1), g.uniform(-1, 1)));
    int kind = i % 6;
    if (kind == 0) { scale = pick(g, {1e-3, 1e-2, 0.05}); m.SetScale(gp::Origin(), scale); }
    if (kind == 1) { scale = pick(g, {20, 100}); m.SetScale(gp::Origin(), scale); }
    if (kind == 2) { m.SetTranslation(gp_Vec(g.uniform(-1e5, 1e5), g.uniform(-1e5, 1e5), 0)); }
    if (kind == 3) { m.SetMirror(gp_Ax2(axis.Location(), axis.Direction())); q.SetRotation(axis, 1.1); m = m * q; }
    if (kind == 4) { m.SetRotation(axis, g.uniform(0, 6)); q.SetTranslation(gp_Vec(g.uniform(-300, 300), g.uniform(-300, 300), g.uniform(-300, 300))); m = q * m; }
    if (kind == 5) m.SetMirror(gp_Ax1(gp::Origin(), gp::DY()));
    // By a location of the face, of its wires, or by new geometry.
    TopoDS_Shape s = scale == 1 && kind != 3 && i % 4 < 2 ? j.shape.Moved(TopLoc_Location(m)) : BRepBuilderAPI_Transform(j.shape, m, true).Shape();
    if (i % 7 == 3) s.Reverse();
    Job x{j.name + "-size" + std::to_string(kind) + "-" + std::to_string(i), s, false, {}};
    for (size_t k = 0; k < j.d.size() && k < 5; ++k) x.d.push_back(j.d[k] * scale);
    r.push_back(x);
    ++i;
  }
}

/// Faces that a first parallel bounds: all wires of it that lie in one another.
static void again(Rng &g, int count, std::vector<Job> &r) {
  std::vector<Job> a;
  housings(g, count / 4, a); slots(g, count / 4, a); ribs(g, count / 6, a); covers(g, count / 6, a); curves(g, count / 6, a);
  int i = 0;
  for (auto &j : a) {
    ++i;
    double d = j.d[(size_t)(g.uniform(0, 1) * std::min<size_t>(4, j.d.size()))];
    std::string t = isolated([&]() -> std::string {
      try {
        BRepOffsetAPI_MakeOffset m(TopoDS::Face(j.shape), i % 5 == 0 ? GeomAbs_Intersection : GeomAbs_Arc);
        m.Perform(d);
        if (!m.IsDone() || m.Shape().IsNull()) return "";
        TopoDS_Face f;
        BRep_Builder b;
        b.MakeFace(f, new Geom_Plane(gp_Pln(gp::XOY())), Precision::Confusion());
        for (TopExp_Explorer e(m.Shape(), TopAbs_WIRE); e.More(); e.Next()) b.Add(f, e.Current());
        if (!BRepCheck_Analyzer(f).IsValid()) return "";
        return text(f);
      } catch (Standard_Failure const &) { return ""; }
    }, 20);
    if (t.size() < 100) continue;
    double x = cents(g.uniform(0.1, 2)), y = cents(g.uniform(0.5, 6));
    r.push_back({j.name + "-again" + std::to_string(i), parse(t), false, {-d, d, x, -x, y, -y}});
  }
}

/// What datum does with a curved outline: its parallel becomes a face of its own (BRepBuilderAPI_MakeFace with OnlyPlane),
/// gets a bore, and is offset again.
static void profiles(Rng &g, int count, std::vector<Job> &r) {
  std::vector<Job> a;
  curves(g, count, a);
  int i = 0;
  for (auto &j : a) {
    ++i;
    double d = pick(g, {j.d[0], j.d[0], -j.d[0] / 2, j.d[2]});
    double rad = g.uniform(1, 3), x = g.uniform(-3, 3), y = g.uniform(-3, 3);
    std::string t = isolated([&]() -> std::string {
      try {
        BRepOffsetAPI_MakeOffset m(TopoDS::Face(j.shape), GeomAbs_Arc);
        m.Perform(d);
        if (!m.IsDone() || m.Shape().IsNull()) return "";
        TopExp_Explorer e(m.Shape(), TopAbs_WIRE);
        BRepBuilderAPI_MakeFace f(TopoDS::Wire(e.Current()), true);
        if (!f.IsDone()) return "";
        TopoDS_Shape s = f.Face();
        if (i % 2) {
          s = BRepAlgoAPI_Cut(s, disc(rad, x, y)).Shape();
          TopExp_Explorer q(s, TopAbs_FACE);
          if (!q.More()) return "";
          s = q.Current();
        }
        return BRepCheck_Analyzer(s).IsValid() ? text(s) : "";
      } catch (Standard_Failure const &) { return ""; }
    }, 20);
    if (t.size() < 100) continue;
    double p = cents(g.uniform(0.1, 1.5)), q = cents(g.uniform(1.5, 6));
    r.push_back({j.name + "-profile" + std::to_string(i), parse(t), false, {p, -p, -d, q, -q, -q / 2}});
  }
}

/// Rectangles and discs on whole numbers joined and cut: tangent, concentric, coincident.
static void grid(Rng &g, int count, std::vector<Job> &r) {
  for (int i = 0; i < count; ++i) {
    auto part = [&]() -> TopoDS_Shape {
      double x = std::round(g.uniform(-8, 8)), y = std::round(g.uniform(-6, 6));
      if (g.uniform(0, 1) < 0.5) return disc(1 + (int)g.uniform(0, 5), x, y);
      return box(2 * (1 + (int)g.uniform(0, 5)), 2 * (1 + (int)g.uniform(0, 5)), x, y, g.uniform(0, 1) < 0.8 ? 0 : M_PI / 4);
    };
    TopoDS_Shape s = box(20, 14, 0, 0, 0);
    int n = 2 + (int)g.uniform(0, 5);
    for (int k = 0; k < n && !s.IsNull(); ++k) s = g.uniform(0, 1) < 0.6 ? BRepAlgoAPI_Cut(s, part()).Shape() : BRepAlgoAPI_Fuse(s, part()).Shape();
    if (s.IsNull()) continue;
    int k = 0;
    for (auto &f : unified(s)) {
      if (k == 2) break;
      r.push_back({"grid" + std::to_string(i) + "-" + std::to_string(k++), f, false, {0.3, -0.3, 0.5, -0.5, 1, -1, 2, -1.5, 5}});
    }
  }
}

#ifndef DESIGNS_ONLY
int main(int argc, char **argv) {
  std::string family = argc > 1 ? argv[1] : "ribs";
  int count = argc > 2 ? atoi(argv[2]) : 20;
  Rng g(argc > 3 ? atoi(argv[3]) : 1);
  std::vector<Job> jobs;
  if (family == "ribs") ribs(g, count, jobs);
  if (family == "bosses") bosses(g, count, jobs);
  if (family == "slots") slots(g, count, jobs);
  if (family == "threads") threads(g, count, jobs);
  if (family == "spirals") spirals(g, count, jobs);
  if (family == "nameplates") nameplates(g, count, jobs);
  if (family == "solids") solids(g, count, jobs);
  if (family == "odd") odd(g, count, jobs);
  if (family == "sizes") sizes(g, count, jobs);
  if (family == "again") again(g, count, jobs);
  if (family == "profiles") profiles(g, count, jobs);
  if (family == "grid") grid(g, count, jobs);
  // Some random designs cross themselves.
  jobs.erase(std::remove_if(jobs.begin(), jobs.end(), [](const Job &j) { return !BRepCheck_Analyzer(j.shape).IsValid(); }), jobs.end());
  answer(jobs, argc > 4);
}
#endif
