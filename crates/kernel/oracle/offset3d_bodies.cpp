// BRepOffset_MakeOffset on random bodies of the kinds that a design has: outlines with arcs, splines and holes drawn out
// or turned, bodies that are fused and cut, rounded and chamfered edges, lofts, pipes, and the same ones moved. Written
// like offset3d_make. Arguments: the first and the last number of the bodies; or a folder with .brep files, of which
// each is a body. BRepOffset is compiled again with maps in the order of the port (ordered_offset.py), so that each
// result has one text. The runs are those of datum (hollow with some faces open, larger by a distance, join by arcs), and one
// of the others; with a third argument those of offset3d_make, with all joins and options.
#include "offset3d_planar.hxx"

#include <BRepOffsetAPI_MakePipe.hxx>
#include <GC_MakeSegment.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <algorithm>
#include <dirent.h>
#include <fstream>

static TopoDS_Edge arc(const gp_Pnt &a, const gp_Pnt &m, const gp_Pnt &b) { return BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(a, m, b).Value()).Edge(); }
static TopoDS_Edge line(const gp_Pnt &a, const gp_Pnt &b) { return BRepBuilderAPI_MakeEdge(a, b).Edge(); }

/// A polygon with rounded corners, `k`: the radii as a part of what fits; corners without a radius stay sharp.
static TopoDS_Wire rounded(const std::vector<gp_Pnt> &p, Rng &r, double k) {
  int n = int(p.size());
  std::vector<gp_Pnt> in(n), mid(n), out(n);
  std::vector<bool> has(n);
  for (int i = 0; i < n; ++i) {
    gp_Vec a(p[i], p[(i + n - 1) % n]), b(p[i], p[(i + 1) % n]);
    double most = 0.45 * std::min(a.Magnitude(), b.Magnitude()), half = a.Angle(b) / 2, t = most * k * r.uniform(0.3, 1);
    has[i] = r.next() % 4 != 0 && half < 1.5;
    gp_Dir da(a), db(b), dm(gp_Vec(da) + gp_Vec(db));
    double rad = t * std::tan(half);
    in[i] = p[i].Translated(gp_Vec(da) * t);
    out[i] = p[i].Translated(gp_Vec(db) * t);
    mid[i] = p[i].Translated(gp_Vec(dm) * (rad / std::sin(half) - rad));
    if (!has[i]) in[i] = out[i] = p[i];
  }
  BRepBuilderAPI_MakeWire w;
  for (int i = 0; i < n; ++i) {
    if (has[i]) w.Add(arc(in[i], mid[i], out[i]));
    w.Add(line(out[i], in[(i + 1) % n]));
  }
  return w.Wire();
}
static TopoDS_Wire spline(const std::vector<gp_Pnt> &p) {
  occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, int(p.size()));
  for (size_t i = 0; i < p.size(); ++i) a->SetValue(int(i) + 1, p[i]);
  GeomAPI_Interpolate g(a, true, 1e-6);
  g.Perform();
  return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(g.Curve()).Edge()).Wire();
}
static TopoDS_Wire ellipse(double a, double b) { return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Elips(gp_Ax2(), a, b)).Edge()).Wire(); }
static TopoDS_Shape up(const TopoDS_Wire &w, double h) { return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w, true).Face(), gp_Vec(0, 0, h)).Shape(); }

static TopoDS_Shape outline(Rng &r, double lo, double hi, double h) {
  switch (r.next() % 5) {
  case 0: return up(rounded(star(r, 3 + int(r.next() % 5), lo, hi), r, 0.9), h);
  case 1: return up(rounded(star(r, 4, hi * 0.9, hi), r, 0.5), h);
  case 2: return up(spline(star(r, 5 + int(r.next() % 4), lo, hi)), h);
  case 3: return up(ellipse(hi, r.uniform(lo, hi * 0.95)), h);
  default: return up(BRepBuilderAPI_MakePolygon(gp_Pnt(-hi, -lo, 0), gp_Pnt(hi, -lo, 0), gp_Pnt(hi, lo, 0), gp_Pnt(-hi, lo, 0), true).Wire(), h);
  }
}
static TopoDS_Shape turnedOutline(Rng &r) {
  double x = r.uniform(0, 8), a = r.next() % 2 ? 2 * M_PI : r.uniform(1, 5.5);
  if (r.next() % 3 == 0) x = 0;
  std::vector<gp_Pnt> p = {{x, 0, 0}, {x + r.uniform(3, 8), 0, 0}, {x + r.uniform(3, 8), r.uniform(3, 8), 0}, {x, r.uniform(9, 12), 0}};
  TopoDS_Wire w = x == 0 ? BRepBuilderAPI_MakePolygon(p[0], p[1], p[2], p[3], true).Wire() : rounded(p, r, 0.8);
  return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w, true).Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)), a).Shape();
}
static gp_Dir anyDirection(Rng &r) {
  switch (r.next() % 5) {
  case 0: return gp_Dir(1, 0, 0);
  case 1: return gp_Dir(0, 1, 0);
  case 2: return gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(0.2, 1));
  default: return gp_Dir(0, 0, 1);
  }
}
/// A tool that cuts or is fused: a cylinder, a ball, a cone, a ring or an outline.
static TopoDS_Shape tool(Rng &r) {
  gp_Pnt at(std::round(r.uniform(-7, 7)), std::round(r.uniform(-7, 7)), std::round(r.uniform(-4, 8)));
  gp_Ax2 ax(at, anyDirection(r));
  switch (r.next() % 7) {
  case 0: return BRepPrimAPI_MakeSphere(at, r.uniform(2, 5)).Shape();
  case 1: return BRepPrimAPI_MakeCone(ax, r.uniform(1.5, 5), r.uniform(0.5, 1.4), r.uniform(4, 12)).Shape();
  case 2: return BRepPrimAPI_MakeTorus(ax, r.uniform(4, 7), r.uniform(1, 2.5)).Shape();
  case 3: return moved(outline(r, 2, 5, r.uniform(4, 14)), at.X(), at.Y(), at.Z());
  case 4: return box(at.X() - 2, at.Y() - 3, at.Z(), std::ceil(r.uniform(2, 6)), std::ceil(r.uniform(2, 7)), std::ceil(r.uniform(3, 12)));
  default: return BRepPrimAPI_MakeCylinder(ax, r.uniform(1, 4), r.uniform(5, 25)).Shape();
  }
}
static std::vector<TopoDS_Edge> someEdges(const TopoDS_Shape &s, Rng &r, int one_in) {
  IMap m;
  TopExp::MapShapes(s, TopAbs_EDGE, m);
  std::vector<TopoDS_Edge> v;
  for (int i = 1; i <= m.Extent(); ++i)
    if (!BRep_Tool::Degenerated(TopoDS::Edge(m(i))) && r.next() % one_in == 0) v.push_back(TopoDS::Edge(m(i)));
  return v;
}
static TopoDS_Shape softened(const TopoDS_Shape &s, Rng &r, double most) {
  double size = r.uniform(0.2, most);
  if (r.next() % 4 == 0) {
    BRepFilletAPI_MakeChamfer f(s);
    for (auto &e : someEdges(s, r, 3)) f.Add(size, e);
    return f.Shape();
  }
  BRepFilletAPI_MakeFillet f(s);
  for (auto &e : someEdges(s, r, 1 + int(r.next() % 4))) f.Add(size, e);
  return f.Shape();
}
static TopoDS_Shape unified(const TopoDS_Shape &s) {
  ShapeUpgrade_UnifySameDomain u(s);
  u.Build();
  return u.Shape();
}
static TopoDS_Wire lifted(const TopoDS_Wire &w, double z) { return TopoDS::Wire(moved(w, 0, 0, z)); }

static TopoDS_Shape body(Rng &r, int kind) {
  switch (kind) {
  case 0: return outline(r, 5, 12, r.uniform(3, 15));
  case 1: {
    TopoDS_Shape s = outline(r, 7, 13, r.uniform(4, 12));
    for (int i = 0, n = 1 + int(r.next() % 3); i < n; ++i) {
      TopoDS_Shape hole = r.next() % 3 ? cyl(r.uniform(-5, 5), r.uniform(-5, 5), r.next() % 2 ? -1 : 2, r.uniform(0.8, 3), 30) : moved(outline(r, 1, 3, 30), r.uniform(-4, 4), r.uniform(-4, 4), -1);
      s = cut(s, hole);
    }
    return s;
  }
  case 2: return turnedOutline(r);
  case 3: case 4: {
    TopoDS_Shape s = kind == 3 ? box(-10, -10, 0, 20, 20, 8) : cyl(0, 0, 0, 9, 10);
    for (int i = 0, n = 1 + int(r.next() % 3); i < n; ++i) {
      TopoDS_Shape t = tool(r);
      s = r.next() % 2 ? BRepAlgoAPI_Fuse(s, t).Shape() : cut(s, t);
    }
    return r.next() % 2 ? unified(s) : s;
  }
  case 5: return softened(r.next() % 2 ? box(0, 0, 0, 12, 10, 8) : cyl(0, 0, 0, 6, 9), r, 2.5);
  case 6: {
    TopoDS_Shape s = r.next() % 2 ? outline(r, 8, 12, r.uniform(4, 10)) : box(-10, -10, 0, 20, 20, 8);
    if (r.next() % 2) s = cut(s, cyl(1, 2, 3, r.uniform(2, 4), 20));
    if (r.next() % 2) s = unified(BRepAlgoAPI_Fuse(s, cyl(-2, 1, 2, r.uniform(1, 3), 14)).Shape());
    return softened(s, r, 1.2);
  }
  case 7: {
    bool ruled = r.next() % 2;
    int n = 2 + int(r.next() % 3);
    std::vector<TopoDS_Wire> w;
    int what = int(r.next() % 3), corners = 3 + int(r.next() % 4);
    for (int i = 0; i < n; ++i) {
      double z = i * r.uniform(3, 6), k = r.uniform(0.6, 1.3);
      if (what == 0) w.push_back(circle(z, 6 * k, r.uniform(-1, 1)));
      if (what == 1) w.push_back(lifted(BRepBuilderAPI_MakeWire(TopoDS::Wire(TopExp_Explorer(polygon(star(r, corners, 6 * k, 8 * k)), TopAbs_WIRE).Current())).Wire(), z));
      if (what == 2) w.push_back(i % 2 ? circle(z, 6 * k) : square(z, 6 * k, r.uniform(0, 0.4)));
    }
    return loft(w, true, ruled);
  }
  case 8: {
    // A pipe along a line, an arc and a line.
    double R = r.uniform(6, 12), t = r.uniform(1, 3);
    BRepBuilderAPI_MakeWire w(line({0, 0, 0}, {0, 0, 8}), arc({0, 0, 8}, {R - R * std::sqrt(0.5), 0, 8 + R * std::sqrt(0.5)}, {R, 0, 8 + R}));
    if (r.next() % 2) w.Add(line({R, 0, 8 + R}, {R + 6, 0, 8 + R}));
    TopoDS_Wire profile = r.next() % 2 ? circle(0, t) : square(0, t);
    return BRepOffsetAPI_MakePipe(w.Wire(), BRepBuilderAPI_MakeFace(profile, true).Face()).Shape();
  }
  default: {
    // One part of another: pieces of balls, cones and rings.
    TopoDS_Shape a = r.next() % 2 ? BRepPrimAPI_MakeSphere(8).Shape() : r.next() % 2 ? BRepPrimAPI_MakeTorus(8, 3).Shape() : BRepPrimAPI_MakeCone(9, 3, 11).Shape();
    TopoDS_Shape b = r.next() % 3 ? box(r.uniform(-8, 0), r.uniform(-8, 0), r.uniform(-6, 0), 14, 14, 14) : tool(r);
    return r.next() % 2 ? BRepAlgoAPI_Common(a, b).Shape() : cut(a, b);
  }
  }
}

static std::vector<Run> datumRuns(const TopoDS_Shape &s, Rng &r) {
  int nf = count(s, TopAbs_FACE);
  auto faces = [&](int n) {
    std::set<int> c;
    for (int i = 0; i < n; ++i) c.insert(1 + int(r.next() % nf));
    return std::vector<int>(c.begin(), c.end());
  };
  auto size = [&](double lo, double hi) { return std::round(20 * r.uniform(lo, hi)) / 20; };
  std::vector<Run> rs;
  for (int i = 0; i < 3; ++i) rs.push_back({-size(0.1, i == 2 ? 3 : 1), 0, 0, 0, 0, faces(1 + i % 2), {}});
  for (int i = 0; i < 2; ++i) rs.push_back({size(0.1, i ? 4 : 1), 0, 0, 0, 0, {}, {}});
  rs.push_back({size(0.1, 1), 0, 0, 0, 0, faces(1), {}});
  rs.push_back({-size(0.1, 1), 0, 0, 0, 0, {}, {}});
  rs.push_back({(r.next() % 2 ? 1 : -1) * size(0.1, 1.5), 2, int(r.next() % 2), 0, int(r.next() % 2), faces(int(r.next() % 2)), {}});
  return rs;
}

int main(int argc, char **argv) {
  variants = 1;
  oracle::Out out;
  std::vector<std::pair<std::string, TopoDS_Shape>> l;
  if (argc == 2) {
    out.begin("offset3d_files");
    std::vector<std::string> names;
    DIR *d = opendir(argv[1]);
    for (dirent *e; d && (e = readdir(d));) names.push_back(e->d_name);
    std::sort(names.begin(), names.end());
    for (auto &n : names) {
      if (n.size() < 6 || n.substr(n.size() - 5) != ".brep") continue;
      std::ifstream f(std::string(argv[1]) + "/" + n);
      std::stringstream t;
      t << f.rdbuf();
      l.push_back({n.substr(0, n.size() - 5), fromText(t.str())});
    }
  } else {
    out.begin("offset3d_bodies");
    for (int i = argc > 2 ? std::atoi(argv[1]) : 0, last = argc > 2 ? std::atoi(argv[2]) : 99; i <= last; ++i) {
      TopoDS_Shape s;
      if (oracle::tooSlow([&] { Rng r(7000 + i); body(r, i % 10); }, 10)) continue;
      try {
        Rng r(7000 + i);
        s = body(r, i % 10);
        if (!s.IsNull() && r.next() % 4 == 0) s = r.next() % 2 ? rotated(moved(s, 3, -4, 5), gp_Dir(1, 2, 3), 0.7) : s.Moved(moved(s, 3, -4, 5, 0.7).Location());
      } catch (const Standard_Failure &) {
        continue;
      }
      l.push_back({"b" + std::to_string(i), s});
    }
  }
  for (auto &b : l) {
    if (b.second.IsNull() || count(b.second, TopAbs_FACE) == 0 || !BRepCheck_Analyzer(b.second).IsValid()) continue;
    std::string in;
    TopoDS_Shape s = roundTrip(b.second, in);
    int seed = 1;
    for (char c : b.first) seed = seed * 31 % 1000003 + c;
    Rng r(seed);
    out.case_(caseOf(b.first, in, argc > 3 ? runsOf({b.first, in, s}) : datumRuns(s, r)));
    std::fflush(stdout);
  }
  out.end();
}
