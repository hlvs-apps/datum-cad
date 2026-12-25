// heal_corpus <folder>: writes sound bodies and copies of them broken on purpose, one B-rep file each.
#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepLib.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepPrimAPI_MakeWedge.hxx>
#include <BRepTools_ReShape.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <GeomConvert.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_Line.hxx>
#include <Geom_Plane.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <NCollection_HArray1.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <algorithm>
#include <functional>
#include <map>

#include "heal_common.hxx"

static BRep_Builder B;
static gp_Ax2 ax(double x, double y, double z, double dx, double dy, double dz) { return gp_Ax2(gp_Pnt(x, y, z), gp_Dir(dx, dy, dz)); }

static TopoDS_Edge spline_edge(bool periodic, int n, double r) {
  occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, n);
  for (int i = 1; i <= n; ++i) {
    double a = 2 * M_PI * (i - 1) / (periodic ? n : n + 2), q = r * (1 + 0.15 * std::cos(3 * a));
    p->SetValue(i, gp_Pnt(q * std::cos(a), q * std::sin(a), 0));
  }
  GeomAPI_Interpolate g(p, periodic, 1e-7);
  g.Perform();
  return BRepBuilderAPI_MakeEdge(g.Curve());
}

static std::vector<std::pair<std::string, TopoDS_Shape>> bases() {
  std::vector<std::pair<std::string, TopoDS_Shape>> v;
  auto add = [&](const char *n, const std::function<TopoDS_Shape()> &f) {
    try { v.push_back({n, f()}); } catch (const Standard_Failure &) { std::fprintf(stderr, "no %s\n", n); }
  };
  add("box", [] { return BRepPrimAPI_MakeBox(10, 20, 30).Shape(); });
  add("cyl", [] { return BRepPrimAPI_MakeCylinder(5, 12).Shape(); });
  add("cone", [] { return BRepPrimAPI_MakeCone(6, 3, 10).Shape(); });
  add("apex", [] { return BRepPrimAPI_MakeCone(6, 0, 10).Shape(); });
  add("sphere", [] { return BRepPrimAPI_MakeSphere(7).Shape(); });
  add("torus", [] { return BRepPrimAPI_MakeTorus(9, 3).Shape(); });
  add("cylpart", [] { return BRepPrimAPI_MakeCylinder(5, 12, 2.1).Shape(); });
  add("spherepart", [] { return BRepPrimAPI_MakeSphere(7, -0.6, 1.1, 4.0).Shape(); });
  add("toruspart", [] { return BRepPrimAPI_MakeTorus(9, 3, 0.4, 2.5, 3.5).Shape(); });
  add("wedge", [] { return BRepPrimAPI_MakeWedge(10, 8, 6, 2, 1, 7, 5).Shape(); });
  add("boxhole", [] { return BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(20, 20, 8).Shape(), BRepPrimAPI_MakeCylinder(ax(10, 10, -1, 0, 0, 1), 4, 10).Shape()).Shape(); });
  add("crosscyl", [] { return BRepAlgoAPI_Fuse(BRepPrimAPI_MakeCylinder(ax(0, 0, -10, 0, 0, 1), 5, 20).Shape(), BRepPrimAPI_MakeCylinder(ax(-10, 0, 0, 1, 0, 0), 4, 20).Shape()).Shape(); });
  add("boxes", [] { return BRepAlgoAPI_Fuse(BRepPrimAPI_MakeBox(10, 10, 10).Shape(), BRepPrimAPI_MakeBox(gp_Pnt(10, 0, 0), 10, 10, 10).Shape()).Shape(); });
  add("steps", [] { return BRepAlgoAPI_Fuse(BRepAlgoAPI_Fuse(BRepPrimAPI_MakeBox(10, 10, 10).Shape(), BRepPrimAPI_MakeBox(gp_Pnt(10, 0, 0), 10, 10, 10).Shape()).Shape(), BRepPrimAPI_MakeBox(gp_Pnt(5, 0, 10), 10, 10, 5).Shape()).Shape(); });
  auto halves = [](const TopoDS_Shape &s, const TopoDS_Shape &tool) { return BRepAlgoAPI_Fuse(BRepAlgoAPI_Common(s, tool).Shape(), BRepAlgoAPI_Cut(s, tool).Shape()).Shape(); };
  TopoDS_Shape right = BRepPrimAPI_MakeBox(gp_Pnt(0, -50, -50), 100, 100, 100).Shape();
  TopoDS_Shape upper = BRepPrimAPI_MakeBox(gp_Pnt(-50, -50, 2), 100, 100, 100).Shape();
  TopoDS_Shape corner = BRepPrimAPI_MakeBox(gp_Pnt(1, 1, 1), 100, 100, 100).Shape();
  add("cylhalves", [&] { return halves(BRepPrimAPI_MakeCylinder(5, 12).Shape(), right); });
  add("conehalves", [&] { return halves(BRepPrimAPI_MakeCone(6, 3, 10).Shape(), right); });
  add("apexhalves", [&] { return halves(BRepPrimAPI_MakeCone(6, 0, 10).Shape(), right); });
  add("spherehalves", [&] { return halves(BRepPrimAPI_MakeSphere(7).Shape(), right); });
  add("sphereupper", [&] { return halves(BRepPrimAPI_MakeSphere(7).Shape(), upper); });
  add("spherecorner", [&] { return halves(BRepPrimAPI_MakeSphere(7).Shape(), corner); });
  add("torushalves", [&] { return halves(BRepPrimAPI_MakeTorus(9, 3).Shape(), right); });
  add("torusupper", [&] { return halves(BRepPrimAPI_MakeTorus(9, 3).Shape(), upper); });
  add("toruscorner", [&] { return halves(BRepPrimAPI_MakeTorus(9, 3).Shape(), corner); });
  add("cylupper", [&] { return halves(BRepPrimAPI_MakeCylinder(5, 12).Shape(), upper); });
  add("cylcorner", [&] { return halves(BRepPrimAPI_MakeCylinder(5, 12).Shape(), corner); });
  add("coneupper", [&] { return halves(BRepPrimAPI_MakeCone(6, 3, 10).Shape(), upper); });
  add("fillet", [] {
    TopoDS_Shape b = BRepPrimAPI_MakeBox(10, 20, 30).Shape();
    BRepFilletAPI_MakeFillet f(b);
    int k = 0;
    for (TopExp_Explorer e(b, TopAbs_EDGE); e.More() && k < 9; e.Next(), ++k)
      if (k % 2 == 0) f.Add(2.0, TopoDS::Edge(e.Current()));
    return f.Shape();
  });
  add("spline", [] { return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(spline_edge(true, 9, 8)).Wire(), true).Shape(), gp_Vec(0, 0, 10)).Shape(); });
  add("splinehalves", [&] { return halves(BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(spline_edge(true, 9, 8)).Wire(), true).Shape(), gp_Vec(0, 0, 10)).Shape(), right); });
  add("splineopen", [] {
    TopoDS_Edge e = spline_edge(false, 9, 8);
    TopoDS_Edge l = BRepBuilderAPI_MakeEdge(TopExp::LastVertex(e, true), TopExp::FirstVertex(e, true));
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(e, l).Wire(), true).Shape(), gp_Vec(1, 2, 10)).Shape();
  });
  add("lathe", [] {
    NCollection_Array1<gp_Pnt> p(1, 6);
    double r[] = {4, 6, 5, 7, 3, 4};
    for (int i = 1; i <= 6; ++i) p(i) = gp_Pnt(r[i - 1], 0, 2.0 * i);
    TopoDS_Edge e = BRepBuilderAPI_MakeEdge(GeomAPI_PointsToBSpline(p).Curve());
    gp_Pnt a(0, 0, 2), b(0, 0, 12);
    BRepBuilderAPI_MakeWire w(e);
    w.Add(BRepBuilderAPI_MakeEdge(p(6), b));
    w.Add(BRepBuilderAPI_MakeEdge(b, a));
    w.Add(BRepBuilderAPI_MakeEdge(a, p(1)));
    return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w.Wire(), true).Shape(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))).Shape();
  });
  add("plate", [] {
    TopoDS_Shape s = BRepPrimAPI_MakeBox(40, 30, 4).Shape();
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 2; ++j) s = BRepAlgoAPI_Cut(s, BRepPrimAPI_MakeCylinder(ax(8 + 12 * i, 8 + 14 * j, -1, 0, 0, 1), 2 + 0.5 * i, 6).Shape()).Shape();
    return s;
  });
  add("two", [] {
    TopoDS_Compound c;
    B.MakeCompound(c);
    TopoDS_Shape s = BRepPrimAPI_MakeCylinder(3, 4).Shape();
    gp_Trsf t;
    t.SetRotation(gp_Ax1(gp_Pnt(1, 2, 3), gp_Dir(1, 1, 0)), 0.7);
    B.Add(c, s);
    B.Add(c, s.Moved(TopLoc_Location(t)));
    t.SetTranslation(gp_Vec(20, 0, 0));
    B.Add(c, BRepPrimAPI_MakeBox(3, 4, 5).Shape().Moved(TopLoc_Location(t)));
    return TopoDS_Shape(c);
  });
  add("boxincyl", [] { return BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(10, 20).Shape(), BRepPrimAPI_MakeBox(gp_Pnt(-3, -3, 5), 6, 6, 6).Shape()).Shape(); });
  add("slottube", [] { return BRepAlgoAPI_Cut(BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(10, 20).Shape(), BRepPrimAPI_MakeCylinder(8, 20).Shape()).Shape(), BRepPrimAPI_MakeBox(gp_Pnt(-20, -2, 6), 40, 4, 6).Shape()).Shape(); });
  return v;
}

// ---- breaking ----
static TopoDS_Shape copy(const TopoDS_Shape &s) { return BRepBuilderAPI_Copy(s, true).Shape(); }
static std::vector<TopoDS_Shape> all(const TopoDS_Shape &s, TopAbs_ShapeEnum t) {
  TopTools_IndexedMapOfShape m;
  TopExp::MapShapes(s, t, m);
  std::vector<TopoDS_Shape> v;
  for (int i = 1; i <= m.Extent(); ++i) v.push_back(m(i));
  return v;
}
using Rng = oracle::Rng;
static bool chance(Rng &r, double p) { return r.uniform(0, 1) < p; }

/// Every face built again from the edge lists that `f` gives back.
static TopoDS_Shape rewire(const TopoDS_Shape &s, const std::function<std::vector<std::vector<TopoDS_Shape>>(const TopoDS_Face &, std::vector<std::vector<TopoDS_Shape>>)> &f) {
  BRepTools_ReShape rs;
  for (const auto &x : all(s, TopAbs_FACE)) {
    TopoDS_Face face = TopoDS::Face(x.Oriented(TopAbs_FORWARD));
    std::vector<std::vector<TopoDS_Shape>> ws;
    for (TopoDS_Iterator w(face, false); w.More(); w.Next()) {
      ws.push_back({});
      for (TopoDS_Iterator e(w.Value()); e.More(); e.Next()) ws.back().push_back(e.Value());
    }
    TopoDS_Face n = TopoDS::Face(face.EmptyCopied());
    for (const auto &l : f(face, ws)) {
      TopoDS_Wire w;
      B.MakeWire(w);
      for (const auto &e : l) B.Add(w, e);
      w.Closed(BRep_Tool::IsClosed(w));
      B.Add(n, w);
    }
    rs.Replace(face, n);
  }
  return rs.Apply(s);
}

static occ::handle<Geom2d_Curve> moved(const occ::handle<Geom2d_Curve> &c, double du, double dv) { return occ::down_cast<Geom2d_Curve>(c->Translated(gp_Vec2d(du, dv))); }

using Break = std::function<TopoDS_Shape(const TopoDS_Shape &, Rng &)>;
static std::vector<std::pair<std::string, Break>> breaks() {
  std::vector<std::pair<std::string, Break>> v;
  auto pcurves = [](TopoDS_Shape &s, Rng &r, double p, const std::function<void(TopoDS_Edge &, const TopoDS_Face &, occ::handle<Geom2d_Curve>, bool, Rng &)> &f) {
    for (const auto &x : all(s, TopAbs_FACE)) {
      TopoDS_Face face = TopoDS::Face(x.Oriented(TopAbs_FORWARD));
      if (!occ::down_cast<Geom_Plane>(BRep_Tool::Surface(face)).IsNull()) continue;
      for (const auto &y : all(face, TopAbs_EDGE)) {
        TopoDS_Edge e = TopoDS::Edge(y);
        double a, b;
        occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(e, face, a, b);
        if (c.IsNull() || !chance(r, p)) continue;
        f(e, face, c, BRep_Tool::IsClosed(e, face), r);
      }
    }
  };
  v.push_back({"sound", [](const TopoDS_Shape &s, Rng &) { return s; }});
  v.push_back({"nopc", [=](const TopoDS_Shape &s0, Rng &r) {
    TopoDS_Shape s = copy(s0);
    pcurves(s, r, 0.6, [](TopoDS_Edge &e, const TopoDS_Face &f, occ::handle<Geom2d_Curve>, bool closed, Rng &) {
      if (BRep_Tool::Degenerated(e)) return;
      occ::handle<Geom2d_Curve> n;
      if (closed) B.UpdateEdge(e, n, n, f, 0); else B.UpdateEdge(e, n, f, 0);
    });
    return s;
  }});
  v.push_back({"noc3d", [](const TopoDS_Shape &s0, Rng &r) {
    TopoDS_Shape s = copy(s0);
    for (const auto &y : all(s, TopAbs_EDGE)) {
      TopoDS_Edge e = TopoDS::Edge(y);
      double a, b;
      occ::handle<Geom2d_Curve> c;
      occ::handle<Geom_Surface> q;
      TopLoc_Location l;
      BRep_Tool::CurveOnSurface(e, c, q, l, a, b);
      if (!c.IsNull() && chance(r, 0.5)) B.UpdateEdge(e, occ::handle<Geom_Curve>(), 0);
    }
    return s;
  }});
  v.push_back({"shift", [=](const TopoDS_Shape &s0, Rng &r) {
    TopoDS_Shape s = copy(s0);
    pcurves(s, r, 0.4, [](TopoDS_Edge &e, const TopoDS_Face &f, occ::handle<Geom2d_Curve> c, bool closed, Rng &q) {
      occ::handle<Geom_Surface> g = BRep_Tool::Surface(f);
      if (closed) return;
      double du = g->IsUPeriodic() ? g->UPeriod() * (chance(q, 0.5) ? 1 : -1) : 0, dv = g->IsVPeriodic() && chance(q, 0.5) ? g->VPeriod() : 0;
      double a, b;
      BRep_Tool::Range(e, a, b);
      B.UpdateEdge(e, moved(c, du, dv), f, 0);
      B.Range(e, f, a, b);
    });
    return s;
  }});
  v.push_back({"jitter", [=](const TopoDS_Shape &s0, Rng &r) {
    TopoDS_Shape s = copy(s0);
    pcurves(s, r, 0.5, [](TopoDS_Edge &e, const TopoDS_Face &f, occ::handle<Geom2d_Curve> c, bool closed, Rng &q) {
      if (closed) return;
      double h = std::pow(10., q.uniform(-6, -3)), a, b;
      BRep_Tool::Range(e, a, b);
      B.UpdateEdge(e, moved(c, q.uniform(-h, h), q.uniform(-h, h)), f, 0);
      B.Range(e, f, a, b);
    });
    return s;
  }});
  v.push_back({"shuffle", [](const TopoDS_Shape &s, Rng &r) {
    return rewire(copy(s), [&](const TopoDS_Face &, std::vector<std::vector<TopoDS_Shape>> w) {
      for (auto &l : w) for (size_t i = l.size(); i > 1; --i) std::swap(l[i - 1], l[r.next() % i]);
      return w;
    });
  }});
  v.push_back({"revwire", [](const TopoDS_Shape &s, Rng &r) {
    return rewire(copy(s), [&](const TopoDS_Face &, std::vector<std::vector<TopoDS_Shape>> w) {
      for (auto &l : w) if (chance(r, 0.4)) { std::reverse(l.begin(), l.end()); for (auto &e : l) e.Reverse(); }
      return w;
    });
  }});
  v.push_back({"revedge", [](const TopoDS_Shape &s, Rng &r) {
    return rewire(copy(s), [&](const TopoDS_Face &, std::vector<std::vector<TopoDS_Shape>> w) {
      for (auto &l : w) for (auto &e : l) if (chance(r, 0.15)) e.Reverse();
      return w;
    });
  }});
  v.push_back({"lostedge", [](const TopoDS_Shape &s, Rng &r) {
    return rewire(copy(s), [&](const TopoDS_Face &, std::vector<std::vector<TopoDS_Shape>> w) {
      for (auto &l : w) if (l.size() > 2 && chance(r, 0.3)) l.erase(l.begin() + r.next() % l.size());
      return w;
    });
  }});
  v.push_back({"noseam", [](const TopoDS_Shape &s, Rng &) {
    return rewire(copy(s), [&](const TopoDS_Face &f, std::vector<std::vector<TopoDS_Shape>> w) {
      std::vector<std::vector<TopoDS_Shape>> o;
      for (auto &l : w) {
        std::vector<TopoDS_Shape> k;
        bool cut = false;
        for (auto &e : l) {
          if (BRep_Tool::IsClosed(TopoDS::Edge(e), f)) { cut = true; if (!k.empty()) o.push_back(k); k.clear(); }
          else k.push_back(e);
        }
        if (cut || !k.empty()) { if (!k.empty()) o.push_back(k); }
      }
      return o;
    });
  }});
  v.push_back({"nodegen", [](const TopoDS_Shape &s, Rng &) {
    return rewire(copy(s), [&](const TopoDS_Face &, std::vector<std::vector<TopoDS_Shape>> w) {
      for (auto &l : w) l.erase(std::remove_if(l.begin(), l.end(), [](const TopoDS_Shape &e) { return BRep_Tool::Degenerated(TopoDS::Edge(e)); }), l.end());
      return w;
    });
  }});
  v.push_back({"nowire", [](const TopoDS_Shape &s, Rng &) {
    return rewire(copy(s), [&](const TopoDS_Face &f, std::vector<std::vector<TopoDS_Shape>> w) {
      occ::handle<Geom_Surface> g = BRep_Tool::Surface(f);
      if (g->IsUPeriodic() && (g->IsVPeriodic() || !occ::down_cast<Geom_SphericalSurface>(g).IsNull())) w.clear();
      return w;
    });
  }});
  v.push_back({"revface", [](const TopoDS_Shape &s0, Rng &r) {
    TopoDS_Shape s = copy(s0);
    BRepTools_ReShape rs;
    for (const auto &sh : all(s, TopAbs_SHELL)) {
      TopoDS_Shell n;
      B.MakeShell(n);
      for (TopoDS_Iterator f(sh.Oriented(TopAbs_FORWARD)); f.More(); f.Next()) B.Add(n, chance(r, 0.4) ? f.Value().Reversed() : f.Value());
      n.Closed(sh.Closed());
      rs.Replace(sh.Oriented(TopAbs_FORWARD), n);
    }
    return rs.Apply(s);
  }});
  v.push_back({"apart", [](const TopoDS_Shape &s, Rng &) {
    TopoDS_Shell n;
    B.MakeShell(n);
    for (const auto &f : all(s, TopAbs_FACE)) B.Add(n, copy(f));
    return TopoDS_Shape(n);
  }});
  v.push_back({"copyedges", [](const TopoDS_Shape &s, Rng &r) {
    return rewire(copy(s), [&](const TopoDS_Face &, std::vector<std::vector<TopoDS_Shape>> w) {
      for (auto &l : w) for (auto &e : l) if (chance(r, 0.4) && l.size() > 2) e = copy(e);
      return w;
    });
  }});
  v.push_back({"tiny", [](const TopoDS_Shape &s0, Rng &r) {
    // A piece of 1e-6 .. 1e-3 cut off from some edges, everywhere the edge is used.
    TopoDS_Shape s = copy(s0);
    BRepTools_ReShape rs;
    for (const auto &y : all(s, TopAbs_EDGE)) {
      TopoDS_Edge e = TopoDS::Edge(y.Oriented(TopAbs_FORWARD));
      if (BRep_Tool::Degenerated(e) || !chance(r, 0.4)) continue;
      double a, b;
      occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, b);
      if (c.IsNull()) continue;
      TopoDS_Vertex v1, v2, m;
      TopExp::Vertices(e, v1, v2);
      double t = a + std::pow(10., r.uniform(-6, -3));
      if (t >= b) continue;
      B.MakeVertex(m, c->Value(t), 1e-7);
      TopoDS_Edge e1 = TopoDS::Edge(e.EmptyCopied()), e2 = TopoDS::Edge(e.EmptyCopied());
      B.Add(e1, v1); B.Add(e1, m.Oriented(TopAbs_REVERSED)); B.Range(e1, a, t);
      B.Add(e2, m); B.Add(e2, v2.Oriented(TopAbs_REVERSED)); B.Range(e2, t, b);
      TopoDS_Wire w;
      B.MakeWire(w);
      B.Add(w, e1); B.Add(w, e2);
      rs.Replace(e, w);
    }
    return rs.Apply(s);
  }});
  v.push_back({"offvertex", [](const TopoDS_Shape &s0, Rng &r) {
    TopoDS_Shape s = copy(s0);
    for (const auto &y : all(s, TopAbs_VERTEX)) {
      if (!chance(r, 0.5)) continue;
      TopoDS_Vertex x = TopoDS::Vertex(y);
      double h = std::pow(10., r.uniform(-6, -2.5));
      gp_Pnt p = BRep_Tool::Pnt(x);
      B.UpdateVertex(x, gp_Pnt(p.X() + r.uniform(-h, h), p.Y() + r.uniform(-h, h), p.Z() + r.uniform(-h, h)), 0);
    }
    return s;
  }});
  v.push_back({"twovertices", [](const TopoDS_Shape &s, Rng &r) {
    // Neighbouring edges get vertices of their own, a small distance apart.
    return rewire(copy(s), [&](const TopoDS_Face &, std::vector<std::vector<TopoDS_Shape>> w) {
      for (auto &l : w) for (auto &e : l) {
        if (!chance(r, 0.3) || BRep_Tool::Degenerated(TopoDS::Edge(e))) continue;
        TopoDS_Edge f = TopoDS::Edge(e.Oriented(TopAbs_FORWARD)), n = TopoDS::Edge(f.EmptyCopied());
        for (TopoDS_Iterator it(f); it.More(); it.Next()) B.Add(n, copy(it.Value()));
        double a, b;
        BRep_Tool::Range(f, a, b);
        B.Range(n, a, b);
        e = n.Oriented(e.Orientation());
      }
      return w;
    });
  }});
  v.push_back({"oneshell", [](const TopoDS_Shape &s, Rng &) {
    // All faces, and a far copy of them, in a single shell.
    TopoDS_Shell n;
    B.MakeShell(n);
    gp_Trsf t;
    t.SetTranslation(gp_Vec(100, 0, 0));
    TopoDS_Shape c = copy(s), d = copy(s).Moved(TopLoc_Location(t));
    for (TopExp_Explorer f(c, TopAbs_FACE); f.More(); f.Next()) B.Add(n, f.Current());
    for (TopExp_Explorer f(d, TopAbs_FACE); f.More(); f.Next()) B.Add(n, f.Current());
    TopoDS_Solid o;
    B.MakeSolid(o);
    B.Add(o, n);
    return TopoDS_Shape(o);
  }});
  v.push_back({"splines", [](const TopoDS_Shape &s0, Rng &) {
    TopoDS_Shape s = copy(s0);
    for (const auto &y : all(s, TopAbs_EDGE)) {
      TopoDS_Edge e = TopoDS::Edge(y);
      double a, b;
      occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, b);
      if (c.IsNull()) continue;
      B.UpdateEdge(e, GeomConvert::CurveToBSplineCurve(new Geom_TrimmedCurve(c, a, b), Convert_QuasiAngular), 0);
      BRepLib::SameParameter(e, 1e-5, true);
    }
    return s;
  }});
  v.push_back({"novertex", [](const TopoDS_Shape &s, Rng &r) {
    // Edges lose one of their vertices, or both.
    return rewire(copy(s), [&](const TopoDS_Face &, std::vector<std::vector<TopoDS_Shape>> w) {
      for (auto &l : w) for (auto &e : l) {
        if (!chance(r, 0.3)) continue;
        TopoDS_Edge f = TopoDS::Edge(e.Oriented(TopAbs_FORWARD)), n = TopoDS::Edge(f.EmptyCopied());
        for (TopoDS_Iterator it(f); it.More(); it.Next()) if (chance(r, 0.3)) B.Add(n, it.Value());
        double a, b;
        BRep_Tool::Range(f, a, b);
        B.Range(n, a, b);
        e = n.Oriented(e.Orientation());
      }
      return w;
    });
  }});
  return v;
}

int main(int argc, char **argv) {
  if (argc < 2) return 2;
  std::string dir = argv[1];
  uint64_t seed = 1;
  for (const auto &b : bases())
    for (const auto &k : breaks()) {
      // This kind came later; the other bodies keep their seeds.
      Rng r(k.first == "novertex" ? 5000 + seed : seed++);
      std::string name = b.first + "_" + k.first;
      try {
        std::string t = heal::text(heal::read(heal::text(b.second)));
        t = heal::text(k.second(heal::read(t), r));
        heal::save(dir + "/" + name + ".brep", t);
      } catch (const Standard_Failure &e) { std::fprintf(stderr, "%s: %s\n", name.c_str(), e.what()); }
    }
}
