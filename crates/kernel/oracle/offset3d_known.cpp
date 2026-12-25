// BRepOffset_MakeOffset on random bodies whose offset is known without a kernel. Written like offset3d_make; each run has
// "p": points as [x, y, z, 1 when the point is inside of the right result] and "v": the right volume, or -1.
// Plates and turned bodies (outlines in a plane with their exact distances) inwards, outwards and open at the top; unions
// of them outwards; bodies without other bodies inwards; bodies between planes, with an exact volume.
// Arguments: the first and the last number of the bodies.
#include "offset3d_planar.hxx"

#include <BRepBndLib.hxx>
#include <array>

struct P2 {
  double x, y;
};
static double toSegment(P2 p, P2 a, P2 b) {
  double dx = b.x - a.x, dy = b.y - a.y, t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / (dx * dx + dy * dy);
  t = std::max(0.0, std::min(1.0, t));
  return std::hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}
/// A polygon with corners at right places, all rounded by `r` from inside, less discs.
struct Outline {
  std::vector<P2> p;
  double r = 0;
  std::vector<std::array<double, 3>> holes;
  bool turned = false;  // Sides on the axis x = 0 are no border.
  static bool in(const std::vector<P2> &p, P2 q) {
    bool c = false;
    for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++)
      if ((p[i].y > q.y) != (p[j].y > q.y) && q.x < (p[j].x - p[i].x) * (q.y - p[i].y) / (p[j].y - p[i].y) + p[i].x) c = !c;
    return c;
  }
  /// The distance to the border, less than 0 inside. For r > 0 the polygon has to be a rectangle round the origin.
  double distance(P2 q) const {
    double d;
    if (r > 0) {
      double a = p[2].x - r, b = p[2].y - r, x = std::abs(q.x) - a, y = std::abs(q.y) - b;
      d = std::hypot(std::max(x, 0.0), std::max(y, 0.0)) + std::min(std::max(x, y), 0.0) - r;
    } else {
      d = 1e100;
      for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++)
        if (!(turned && p[i].x == 0 && p[j].x == 0)) d = std::min(d, toSegment(q, p[j], p[i]));
      if (in(p, q)) d = -d;
    }
    for (auto &h : holes) d = std::max(d, h[2] - std::hypot(q.x - h[0], q.y - h[1]));
    return d;
  }
};
/// An outline drawn from z = 0 to `h`, or turned round z (then x is the radius, y the height), and moved.
struct Solid {
  Outline o;
  double h = 0;
  bool turned = false;
  double ball = 0;  // A ball of this radius instead.
  gp_Trsf t;
  /// The distance from the solid outside, less than 0 inside; the exact depth there. `top`: without the plane at the top.
  double distance(gp_Pnt q, bool top = false) const {
    q.Transform(t.Inverted());
    if (ball > 0) return q.Distance(gp_Pnt(0, 0, 0)) - ball;
    if (turned) return o.distance({std::hypot(q.X(), q.Y()), q.Z()});
    double d = o.distance({q.X(), q.Y()}), z = top ? -q.Z() : std::max(-q.Z(), q.Z() - h);
    if (d <= 0 && z <= 0) return std::max(d, z);
    return std::hypot(std::max(d, 0.0), std::max(z, 0.0));
  }
  TopoDS_Shape shape() const {
    if (ball > 0) return BRepBuilderAPI_Transform(BRepPrimAPI_MakeSphere(ball).Shape(), t, true).Shape();
    std::vector<gp_Pnt> q;
    for (auto &x : o.p) q.push_back(turned ? gp_Pnt(x.x, 0, x.y) : gp_Pnt(x.x, x.y, 0));
    TopoDS_Shape s;
    if (turned) s = BRepPrimAPI_MakeRevol(polygon(q), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))).Shape();
    else s = prism(q, gp_Vec(0, 0, h));
    if (o.r > 0) {
      std::vector<int> es;
      IMap m;
      TopExp::MapShapes(s, TopAbs_EDGE, m);
      for (int i = 1; i <= m.Extent(); ++i) {
        TopoDS_Vertex a, b;
        TopExp::Vertices(TopoDS::Edge(m(i)), a, b);
        if (std::abs(BRep_Tool::Pnt(a).Z() - BRep_Tool::Pnt(b).Z()) > h / 2) es.push_back(i);
      }
      s = fillet(s, o.r, es);
    }
    for (auto &x : o.holes) s = cut(s, cyl(x[0], x[1], -1, x[2], h + 2));
    return BRepBuilderAPI_Transform(s, t, true).Shape();
  }
};
static double half(Rng &r, double lo, double hi) { return std::round(2 * r.uniform(lo, hi)) / 2; }
static double pick(Rng &r, std::vector<double> v) { return v[r.next() % v.size()]; }

static Outline rectangle(Rng &r, bool holes) {
  Outline o;
  double a = half(r, 4, 15), b = half(r, 4, 12);
  o.p = {{-a, -b}, {a, -b}, {a, b}, {-a, b}};
  if (r.next() % 2) o.r = std::min(a, b) * r.uniform(0.1, 0.9);
  for (int i = 0, n = holes ? int(r.next() % 4) : 0; i < n; ++i) {
    double q = r.uniform(0.4, 2.5), x = r.uniform(-a + q + 0.5, a - q - 0.5), y = r.uniform(-b + q + 0.5, b - q - 0.5);
    bool free = o.distance({x, y}) < -q - 0.3;
    if (free) o.holes.push_back({x, y, q});
  }
  return o;
}
static Outline starOutline(Rng &r, bool holes) {
  Outline o;
  for (auto &q : star(r, 3 + int(r.next() % 6), 5, 12)) o.p.push_back({q.X(), q.Y()});
  if (holes && r.next() % 2) o.holes.push_back({0, 0, r.uniform(0.5, 1.5)});
  return o;
}
/// Half of a section through a turned body: it may lie on the axis.
static Outline section(Rng &r) {
  Outline o;
  o.turned = true;
  double x = r.next() % 2 ? 0 : r.uniform(2, 6), a = r.uniform(3, 8), b = r.uniform(3, 8), h = r.uniform(4, 12);
  switch (r.next() % 4) {
  case 0: o.p = {{x, 0}, {x + a, 0}, {x + a, h}, {x, h}}; break;
  case 1: o.p = {{x, 0}, {x + a, 0}, {x + b, h}, {x, h}}; break;
  case 2: o.p = {{x, 0}, {x + a, 0}, {x + a, h}, {x + a / 2, h}, {x + a / 2, h + b}, {x, h + b}}; break;
  default: o.p = {{x, -b}, {x + a, 0}, {x + a, h}, {x, h + b}}; break;
  }
  return o;
}
static gp_Trsf place(Rng &r, bool always = false) {
  gp_Trsf t, u;
  if (!always && r.next() % 2) return t;
  t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), r.next() % 3 ? gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(0.1, 1)) : gp_Dir(1, 0, 0)), r.next() % 3 ? r.uniform(-3, 3) : M_PI / 2);
  u.SetTranslation(gp_Vec(half(r, -5, 5), half(r, -5, 5), half(r, -5, 5)));
  t = u * t;
  if (r.next() % 3 == 0) {
    gp_Trsf m;
    m.SetMirror(gp_Ax2(gp_Pnt(1, 0, 0), gp_Dir(1, 0, 0)));
    t = m * t;
  }
  return t;
}
static Solid anySolid(Rng &r, bool holes) {
  Solid s;
  switch (r.next() % 5) {
  case 0: case 1: s.o = rectangle(r, holes); s.h = half(r, 3, 15); break;
  case 2: s.o = starOutline(r, holes); s.h = half(r, 3, 15); break;
  case 3: s.o = section(r); s.turned = true; break;
  default: if (holes) { s.o = rectangle(r, holes); s.h = half(r, 3, 15); } else s.ball = r.uniform(3, 8);
  }
  return s;
}

using Known = std::function<bool(const gp_Pnt &, double &)>;  // Inside? And the distance to where that changes.
struct KnownRun {
  Run r;
  Known in;
  double volume = -1;
};
struct KnownBody {
  TopoDS_Shape s;
  std::vector<KnownRun> runs;
  int one_in = 1;
};

static Known within(std::vector<Solid> l, double d) {
  return [l, d](const gp_Pnt &p, double &away) {
    double m = 1e100;
    for (auto &s : l) m = std::min(m, s.distance(p));
    away = std::abs(m - d);
    return m <= d;
  };
}
/// The place of the face that lies in the plane through the point `p` with the normal `n`.
static int faceAt(const TopoDS_Shape &s, const gp_Pnt &p, const gp_Dir &n) {
  IMap m;
  TopExp::MapShapes(s, TopAbs_FACE, m);
  for (int i = 1; i <= m.Extent(); ++i) {
    BRepAdaptor_Surface a(TopoDS::Face(m(i)));
    if (a.GetType() == GeomAbs_Plane && a.Plane().Distance(p) < 1e-6 && a.Plane().Axis().Direction().IsParallel(n, 1e-6)) return i;
  }
  return 0;
}

/// Half spaces {x: n x <= d}, and the volume between them: the sum over the faces, each cut out of a large square.
struct Planes {
  std::vector<gp_Dir> n;
  std::vector<double> d;
  double volume() const {
    double v = 0;
    for (size_t i = 0; i < n.size(); ++i) {
      gp_Ax2 a(gp_Pnt(0, 0, 0), n[i]);
      gp_XYZ o = n[i].XYZ() * d[i], x = a.XDirection().XYZ(), y = a.YDirection().XYZ();
      std::vector<P2> p = {{-1e3, -1e3}, {1e3, -1e3}, {1e3, 1e3}, {-1e3, 1e3}};
      for (size_t j = 0; j < n.size() && !p.empty(); ++j) {
        if (j == i) continue;
        double nx = n[j].XYZ().Dot(x), ny = n[j].XYZ().Dot(y), c = d[j] - n[j].XYZ().Dot(o);
        std::vector<P2> q;
        for (size_t k = 0; k < p.size(); ++k) {
          P2 s = p[k], e = p[(k + 1) % p.size()];
          double u = nx * s.x + ny * s.y - c, w = nx * e.x + ny * e.y - c;
          if (u <= 0) q.push_back(s);
          if ((u < 0 && w > 0) || (u > 0 && w < 0)) q.push_back({s.x + (e.x - s.x) * u / (u - w), s.y + (e.y - s.y) * u / (u - w)});
        }
        p = q;
      }
      double area = 0;
      for (size_t k = 0; k < p.size(); ++k) area += p[k].x * p[(k + 1) % p.size()].y - p[(k + 1) % p.size()].x * p[k].y;
      v += area / 2 * d[i] / 3;
    }
    return v;
  }
  bool in(const gp_Pnt &p, double &away) const {
    double m = -1e100;
    for (size_t i = 0; i < n.size(); ++i) m = std::max(m, n[i].XYZ().Dot(p.XYZ()) - d[i]);
    away = std::abs(m);
    return m <= 0;
  }
};

static KnownBody known(Rng &r, int kind) {
  KnownBody b;
  auto size = [&](double lo, double hi) { return std::round(20 * r.uniform(lo, hi)) / 20; };
  auto run = [&](double o, int j, int i, std::vector<int> c, Known k, double v = -1) { b.runs.push_back({{o, j, i, 0, 0, c, {}}, k, v}); };
  if (kind == 0 || kind == 1) {
    // One plate or turned body, closed and open.
    Solid s = anySolid(r, true);
    s.t = place(r);
    b.s = s.shape();
    for (double d : {size(0.1, 0.6), size(0.3, 2), size(1, 3)}) run(d, 0, int(r.next() % 4 == 0), {}, within({s}, d));
    for (double d : {size(0.1, 0.6), size(0.3, 2), size(1, 3)}) run(-d, int(r.next() % 2) * 2, int(r.next() % 4 == 0), {}, within({s}, -d));
    if (s.h > 0) {
      int top = faceAt(b.s, gp_Pnt(0, 0, s.h).Transformed(s.t), gp_Dir(0, 0, 1).Transformed(s.t));
      gp_Pln up(gp_Pnt(0, 0, s.h).Transformed(s.t), gp_Dir(0, 0, 1).Transformed(s.t));
      gp_Trsf back = s.t.Inverted();
      for (double d : {size(0.1, 0.6), size(0.3, 2), size(1, 3)}) {
        run(-d, 0, int(r.next() % 4 == 0), {top}, [=](const gp_Pnt &p, double &away) {
          double a = s.distance(p), c = s.distance(p, true) + d;
          away = std::min(std::abs(a), std::abs(c));
          return a <= 0 && c > 0;
        });
        run(d, 0, int(r.next() % 4 == 0), {top}, [=](const gp_Pnt &p, double &away) {
          double z = p.Transformed(back).Z() - s.h, a = s.distance(p), c = s.distance(p, true) - d;
          away = std::min({std::abs(a), std::abs(c), std::abs(z)});
          return z <= 0 && a > 0 && c <= 0;
        });
      }
    }
  } else if (kind == 2 || kind == 3) {
    // Bodies fused, larger.
    std::vector<Solid> l;
    for (int i = 0, n = 2 + int(r.next() % 2); i < n; ++i) {
      Solid s = anySolid(r, false);
      s.t = place(r, i > 0);
      TopoDS_Shape q = s.shape();
      b.s = i ? fuse(b.s, q) : q;
      l.push_back(s);
    }
    for (double d : {size(0.1, 0.5), size(0.2, 1), size(0.5, 2), size(1, 4)}) run(d, 0, int(r.next() % 4 == 0), {}, within(l, d));
  } else if (kind == 4 || kind == 5) {
    // A body less others, smaller.
    Solid s = anySolid(r, true);
    b.s = s.shape();
    std::vector<Solid> l;
    for (int i = 0, n = 1 + int(r.next() % 2); i < n; ++i) {
      Solid q = anySolid(r, false);
      q.t = place(r, true);
      b.s = cut(b.s, q.shape());
      l.push_back(q);
    }
    for (double d : {size(0.1, 0.4), size(0.2, 0.7), size(0.4, 1.2)})
      run(-d, 0, int(r.next() % 4 == 0), {}, [=](const gp_Pnt &p, double &away) {
        double m = 1e100;
        for (auto &q : l) m = std::min(m, q.distance(p));
        double a = -s.distance(p) - d, c = m - d;
        away = a > 0 && c > 0 ? std::min(a, c) : std::max(a > 0 ? 0 : -a, c > 0 ? 0 : -c);
        return a > 0 && c > 0;
      });
  } else {
    // Planes in all directions, or those of a box or a prism with some more.
    Planes q;
    auto add = [&](gp_Dir n, double d) { q.n.push_back(n); q.d.push_back(d); };
    if (r.next() % 3) {
      double a = half(r, 5, 12), c = half(r, 5, 12), h = half(r, 5, 12);
      for (int s : {-1, 1}) add(gp_Dir(s, 0, 0), a), add(gp_Dir(0, s, 0), c), add(gp_Dir(0, 0, s), h);
    } else {
      for (int i = 0, n = 5 + int(r.next() % 4); i < n; ++i) {
        double a = 2 * M_PI * (i + r.uniform(-0.2, 0.2)) / n;
        add(gp_Dir(std::cos(a), std::sin(a), r.uniform(-0.3, 0.3)), r.uniform(6, 9));
      }
      add(gp_Dir(0, 0, 1), 7), add(gp_Dir(0, 0, -1), 6);
    }
    for (int i = 0, n = int(r.next() % 7); i < n; ++i) add(gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(-1, 1)), r.uniform(5.5, 9));
    TopoDS_Shape s = BRepPrimAPI_MakeBox(gp_Pnt(-60, -60, -60), 120, 120, 120).Shape();
    for (size_t i = 0; i < q.n.size(); ++i) {
      gp_Pnt o(q.n[i].XYZ() * q.d[i]);
      TopoDS_Face f = BRepBuilderAPI_MakeFace(gp_Pln(o, q.n[i]), -200, 200, -200, 200).Face();
      s = cut(s, BRepPrimAPI_MakePrism(f, gp_Vec(q.n[i]) * 200).Shape());
    }
    b.s = s;
    double whole = q.volume();
    std::vector<int> all;
    for (size_t i = 0; i < q.n.size(); ++i) all.push_back(faceAt(b.s, gp_Pnt(q.n[i].XYZ() * q.d[i]), q.n[i]));
    for (int k = 0; k < 8; ++k) {
      double d = (k % 2 ? 1 : -1) * size(0.1, k < 4 ? 0.8 : 2.5);
      std::set<int> open;
      Planes in = q;
      for (int i = 0, n = k < 2 ? 0 : 1 + int(r.next() % 2); i < n; ++i) open.insert(int(r.next() % all.size()));
      std::vector<int> c;
      for (size_t i = 0; i < q.n.size(); ++i)
        if (open.count(int(i)) && all[i]) c.push_back(all[i]); else in.d[i] += d;
      double v = in.volume();
      Known w = c.empty() ? Known([=](const gp_Pnt &p, double &away) { return in.in(p, away); }) : Known([=](const gp_Pnt &p, double &away) {
        double e = 0;
        bool x = in.in(p, away), y = q.in(p, e);
        away = std::min(away, e);
        return x != y;
      });
      run(d, 2, int(r.next() % 2), c, w, c.empty() ? v : std::abs(whole - v));
      // Round joins inwards at convex edges are none.
      if (d < 0) run(d, 0, 0, c, w, c.empty() ? v : std::abs(whole - v));
    }
  }
  return b;
}

int main(int argc, char **argv) {
  oracle::Out out;
  out.begin("offset3d_known");
  for (int i = std::atoi(argv[1]), last = std::atoi(argv[2]); i <= last && argc > 2; ++i) {
    if (oracle::tooSlow([&] { Rng r(51000 + i); known(r, i % 8); }, 10)) continue;
    KnownBody b;
    Rng r(51000 + i);
    try {
      b = known(r, i % 8);
    } catch (const Standard_Failure &) {
      continue;
    }
    if (b.s.IsNull() || count(b.s, TopAbs_SOLID) != 1 || !BRepCheck_Analyzer(b.s).IsValid()) continue;
    std::string in, runs;
    TopoDS_Shape s = roundTrip(b.s, in);
    Bnd_Box box;
    BRepBndLib::Add(s, box);
    double x[6];
    box.Get(x[0], x[1], x[2], x[3], x[4], x[5]);
    for (auto &k : b.runs) {
      std::string one = run(in, k.r), p;
      double e = std::max(k.r.o, 0.0) + 0.3;
      for (int n = 0, tried = 0; n < 150 && tried < 3000; ++tried) {
        gp_Pnt q(r.uniform(x[0] - e, x[3] + e), r.uniform(x[1] - e, x[4] + e), r.uniform(x[2] - e, x[5] + e));
        double away = 0;
        bool inside = k.in(q, away);
        // Points near the border say more, those too near nothing.
        if (away < 5e-3 || (away > 0.3 && n % 2)) continue;
        p += (n++ ? "," : "") + oracle::arr({q.X(), q.Y(), q.Z(), double(inside)});
      }
      runs += (runs.empty() ? "" : ",\n") + one.substr(0, one.size() - 1) + ",\"v\":" + num(k.volume) + ",\"p\":[" + p + "]}";
    }
    out.case_("{\"name\":\"w" + std::to_string(i % 8) + "_" + std::to_string(i) + "\",\"in\":" + jstr(in) + ",\"runs\":[" + runs + "]}");
    std::fflush(stdout);
  }
  out.end();
}
