// The corners of fillets: what ChFi3d_Builder::PerformFilletOnVertex makes of the stripes that end at a vertex
// (ChFi3d_Builder_C1.cxx, _C2.cxx, ChFi3d_FilBuilder_C2.cxx, _C3.cxx). On every body the fillets of single edges, of two
// and of three edges at a vertex, and of all edges at a vertex with more. After all vertices everything that the stripes
// and the data structure hold is printed. `chfi3d_corner small` writes the golden of the repository, `chfi3d_corner more`
// takes bodies that are made for corners, and a name after that takes one body.
#include "chfi3d_common.hxx"

#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <ChFi3d_FilBuilder.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <TopOpeBRepDS_CurvePointInterference.hxx>
#include <TopOpeBRepDS_HDataStructure.hxx>
#include <TopOpeBRepDS_SurfaceCurveInterference.hxx>
#include <set>

using namespace cf;

/// A curve: its range, its type, three points, and the size of a spline.
static void shortCurve(L &l, const Curve3 &c) {
  if (c.IsNull()) { l.raw("null"); return; }
  L o;
  double a = c->FirstParameter(), b = c->LastParameter();
  o.n(a).n(b);
  a = std::max(a, -20.), b = std::min(b, 20.);
  GeomAdaptor_Curve g(c);
  o.i(g.GetType());
  for (double t : {0., 0.4, 1.}) o.p(c->Value(a + (b - a) * t));
  if (g.GetType() == GeomAbs_BSplineCurve) o.i(g.Degree()).i(g.NbPoles()).i(g.NbKnots());
  l.raw(o.str());
}
static void shortCurve(L &l, const Curve2 &c) {
  if (c.IsNull()) { l.raw("null"); return; }
  L o;
  double a = c->FirstParameter(), b = c->LastParameter();
  o.n(a).n(b);
  a = std::max(a, -20.), b = std::min(b, 20.);
  Geom2dAdaptor_Curve g(c);
  o.i(g.GetType());
  for (double t : {0., 0.4, 1.}) o.q(c->Value(a + (b - a) * t));
  if (g.GetType() == GeomAbs_BSplineCurve) o.i(g.Degree()).i(g.NbPoles()).i(g.NbKnots());
  l.raw(o.str());
}
static void surface(L &l, const Surf &s) {
  if (s.IsNull()) { l.raw("null"); return; }
  L o;
  double a, b, c, d;
  s->Bounds(a, b, c, d);
  o.n(a).n(b).n(c).n(d);
  a = std::max(a, -20.), b = std::min(b, 20.), c = std::max(c, -20.), d = std::min(d, 20.);
  GeomAdaptor_Surface g(s);
  o.i(g.GetType());
  for (double t : {0., 0.4, 1.}) o.p(s->Value(a + (b - a) * t, c + (d - c) * (t < 1 ? 0.3 : 1)));
  if (g.GetType() == GeomAbs_BSplineSurface) o.i(g.UDegree()).i(g.VDegree()).i(g.NbUPoles()).i(g.NbVPoles()).i(g.NbUKnots()).i(g.NbVKnots());
  l.raw(o.str());
}

static void point(L &l, const Index &ix, const ChFiDS_CommonPoint &p) {
  L o;
  o.n(p.Tolerance()).p(p.Point()).i(p.IsOnArc()).i(p.IsVertex());
  if (p.IsOnArc()) o.i(ix.of(p.Arc())).n(p.ParameterOnArc()).i(p.TransitionOnArc());
  if (p.IsVertex()) o.i(ix.of(p.Vertex()));
  l.raw(o.str());
}
static void interferences(L &o, const NCollection_List<occ::handle<TopOpeBRepDS_Interference>> &li) {
  L l;
  for (NCollection_List<occ::handle<TopOpeBRepDS_Interference>>::Iterator it(li); it.More(); it.Next()) {
    const occ::handle<TopOpeBRepDS_Interference> &i = it.Value();
    L x;
    if (i.IsNull()) { l.raw("null"); continue; }
    x.i(i->GeometryType()).i(i->Geometry()).i(i->SupportType()).i(i->Support()).i(i->Transition().Orientation(TopAbs_IN));
    if (auto c = occ::down_cast<TopOpeBRepDS_CurvePointInterference>(i)) x.n(c->Parameter());
    if (auto c = occ::down_cast<TopOpeBRepDS_SurfaceCurveInterference>(i)) shortCurve(x, c->PCurve());
    l.raw(x.str());
  }
  o.raw(l.str());
}

/// A stripe: both ends, and its surfaces.
static std::string stripe(const Index &ix, const ChFiDS_Stripe &st) {
  L r;
  r.i(st.SolidIndex());
  for (bool f : {true, false}) {
    double a, b;
    st.Parameters(f, a, b);
    // The C++ does not set them when it makes no curve.
    if (st.Curve(f) == 0) a = b = 0;
    r.i(st.Curve(f)).n(a).n(b).i(st.IndexPoint(f, 1)).i(st.IndexPoint(f, 2)).i(st.IsInDS(f)).i(st.Orientation(f));
    shortCurve(r, st.Curve(f) ? st.PCurve(f) : Curve2());
  }
  for (auto &d : st.SetOfSurfData()->Sequence()) {
    L o;
    o.i(d->IndexOfS1()).i(d->IndexOfS2()).i(d->Surf()).i(d->Orientation());
    for (int s : {1, 2}) {
      const ChFiDS_FaceInterference &f = d->Interference(s);
      o.n(f.FirstParameter()).n(f.LastParameter()).i(f.LineIndex()).i(f.Transition());
      shortCurve(o, f.PCurveOnFace());
      shortCurve(o, f.PCurveOnSurf());
    }
    for (bool f : {true, false})
      for (int s : {1, 2}) point(o, ix, d->Vertex(f, s));
    r.raw(o.str());
  }
  return r.str();
}

static void state(L &r, const Index &ix, ChFi3d_FilBuilder &B) {
  L sts;
  for (auto &st : B.myListStripe) sts.raw(stripe(ix, *st));
  r.raw(sts.str());
  const TopOpeBRepDS_DataStructure &d = B.myDS->DS();
  L sh, cu, su, pt, rg, ev;
  for (int i = 1; i <= d.NbShapes(); ++i) {
    L x;
    x.i(ix.of(d.Shape(i, false)));
    interferences(x, d.ShapeInterferences(i, false));
    if (d.HasNewSurface(d.Shape(i, false))) surface(x, d.NewSurface(d.Shape(i, false)));
    sh.raw(x.str());
  }
  for (int i = 1; i <= d.NbSurfaces(); ++i) {
    L x;
    x.n(d.Surface(i).Tolerance());
    surface(x, d.Surface(i).Surface());
    interferences(x, d.SurfaceInterferences(i));
    su.raw(x.str());
  }
  for (int i = 1; i <= d.NbCurves(); ++i) {
    L x;
    x.n(d.Curve(i).Tolerance());
    shortCurve(x, d.Curve(i).Curve());
    interferences(x, d.CurveInterferences(i));
    cu.raw(x.str());
  }
  for (int i = 1; i <= d.NbPoints(); ++i) { L x; x.n(d.Point(i).Tolerance()).p(d.Point(i).Point()); pt.raw(x.str()); }
  for (auto &g : B.myRegul) rg.i(g.Curve()).i(g.IsSurface1()).i(g.S1()).i(g.IsSurface2()).i(g.S2());
  for (int i = 1; i <= ix.m.Extent(); ++i)
    if (B.myEVIMap.IsBound(ix.m(i))) {
      L x;
      x.i(i);
      for (int k : B.myEVIMap.Find(ix.m(i))) x.i(k);
      ev.raw(x.str());
    }
  r.raw(sh.str()).raw(su.str()).raw(cu.str()).raw(pt.str()).raw(rg.str()).raw(ev.str());
}

/// Fillets along some edges, up to their corners.
static void corners(L &o, const Body &b, const Index &ix, const std::vector<int> &edges, const std::vector<double> &radii) {
  IMap es;
  TopExp::MapShapes(b.s, TopAbs_EDGE, es);
  ChFi3d_FilBuilder B(b.s, ChFi3d_Rational, 1.e-2);
  for (size_t i = 0; i < edges.size(); ++i) B.Add(radii[i], TopoDS::Edge(es(edges[i])));
  o.i(B.NbElements());
  if (B.NbElements() == 0) return;
  // What Compute does before the corners.
  B.UpdateTolesp();
  B.Reset();
  B.myDS = new TopOpeBRepDS_HDataStructure();
  B.done = true;
  B.hasresult = false;
  for (auto &st : B.myListStripe) {
    occ::handle<ChFiDS_Spine> sp = st->Spine();
    if (sp->FirstStatus() <= ChFiDS_BreakPoint) B.myVDataMap.Add(sp->FirstVertex(), st);
    else if (sp->FirstStatus() == ChFiDS_FreeBoundary) B.ExtentOneCorner(sp->FirstVertex(), st);
    if (sp->LastStatus() <= ChFiDS_BreakPoint) B.myVDataMap.Add(sp->LastVertex(), st);
    else if (sp->LastStatus() == ChFiDS_FreeBoundary) B.ExtentOneCorner(sp->LastVertex(), st);
  }
  B.ExtentAnalyse();
  bool bad = false;
  for (auto it = NCollection_List<occ::handle<ChFiDS_Stripe>>::Iterator(B.myListStripe); it.More(); it.Next()) {
    it.Value()->Spine()->SetErrorStatus(ChFiDS_Ok);
    try {
      B.PerformSetOfSurf(it.ChangeValue());
    } catch (const Standard_Failure &) {
      bad = true;
    }
    if (!B.done) bad = true;
    B.done = true;
  }
  o.i(bad);
  if (bad) return;
  L before;
  for (auto &st : B.myListStripe) before.raw(stripe(ix, *st));
  o.raw(before.str());
  for (int j = 1; j <= B.myVDataMap.Extent(); ++j) {
    o.i(ix.of(B.myVDataMap.FindKey(j)));
    try {
      B.PerformFilletOnVertex(j);
      o.i(B.done);
    } catch (const Standard_Failure &e) {
      if (getenv("SHOW_ERRORS")) std::fprintf(stderr, "vertex %d: %s\n", j, e.what());
      o.i(2);
      return;
    }
    B.done = true;
  }
  state(o, ix, B);
}

// --------------------------------------------------------------------------------------------------------- the bodies

static TopoDS_Shape pyramid(double w, double h, int n, double x = 0, double y = 0) {
  BRepBuilderAPI_MakePolygon p;
  for (int i = 0; i < n; ++i) p.Add(gp_Pnt(w * std::cos(2 * M_PI * i / n), w * std::sin(2 * M_PI * i / n), 0));
  p.Close();
  BRepOffsetAPI_ThruSections t(true, true);
  t.AddWire(p.Wire());
  t.AddVertex(BRepBuilderAPI_MakeVertex(gp_Pnt(x, y, h)));
  t.Build();
  return t.Shape();
}
static TopoDS_Shape fused(const TopoDS_Shape &a, const TopoDS_Shape &b) { return BRepAlgoAPI_Fuse(a, b).Shape(); }

static std::vector<Body> cornerBodies() {
  std::vector<std::pair<std::string, std::function<TopoDS_Shape()>>> ms;
  auto add = [&](const std::string &n, std::function<TopoDS_Shape()> f) { ms.push_back({n, f}); };
  gp_Dir X(1, 0, 0), Y(0, 1, 0);
  add("step", [] { return fused(box(0, 0, 0, 20, 20, 10), box(0, 0, 10, 10, 20, 8)); });
  add("boss", [] { return fused(box(0, 0, 0, 20, 20, 10), box(5, 6, 10, 8, 9, 7)); });
  add("boss_edge", [] { return fused(box(0, 0, 0, 20, 20, 10), box(0, 6, 10, 8, 9, 7)); });
  add("boss_corner", [] { return fused(box(0, 0, 0, 20, 20, 10), box(0, 0, 10, 8, 9, 7)); });
  add("pocket", [] { return cut(box(0, 0, 0, 20, 20, 14), box(5, 6, 5, 8, 9, 20)); });
  add("pocket_edge", [] { return cut(box(0, 0, 0, 20, 20, 14), box(-5, 6, 5, 13, 9, 20)); });
  add("corner_out", [] { return cut(box(0, 0, 0, 20, 20, 20), box(10, 11, 12, 20, 20, 20)); });
  add("pyramid3", [] { return pyramid(12, 14, 3); });
  add("pyramid4", [] { return pyramid(12, 14, 4); });
  add("pyramid5", [] { return pyramid(12, 14, 5, 1, 2); });
  add("slant", [] { return cut(box(0, 0, 0, 20, 20, 20), moved(box(-20, -20, 0, 60, 60, 30), 0, 0, 14, 0.3)); });
  add("skew_prism", [] { return prism({{0, 0, 0}, {18, 2, 0}, {22, 14, 0}, {9, 19, 0}, {-3, 12, 0}}, gp_Vec(3, -2, 13)); });
  for (double off : {0., 0.3, 0.9, -0.4})
    add("seam_" + std::to_string(off), [off] { return cut(cyl(0, 0, 0, 10, 20), box(-20, -20, 12, 40, 20 + off, 20)); });
  add("seam_boss", [] { return fused(cyl(0, 0, 0, 10, 20), box(6, -0.3, 5, 12, 5, 6)); });
  add("seam_wall", [] { return cut(cyl(0, 0, 0, 10, 20), box(4, -20, 6, 20, 19.6, 5)); });
  add("small_chamfer", [] { return chamfer(box(0, 0, 0, 20, 16, 12), 0.6, {1, 3}); });
  add("small_chamfers", [] { return chamfer(box(0, 0, 0, 20, 16, 12), 0.5, {1, 3, 5, 7}); });
  add("small_fillet", [] { return fillet(box(0, 0, 0, 20, 16, 12), 0.6, {1, 3}); });
  add("small_fillets", [] { return fillet(box(0, 0, 0, 20, 16, 12), 1.2, {1, 3, 5, 7}); });
  add("rounded_step", [] { return fillet(fused(box(0, 0, 0, 20, 20, 10), box(0, 0, 10, 10, 20, 8)), 0.8, {4}); });
  add("cone_foot", [] { return fused(box(-14, -14, -6, 28, 28, 6), pyramid(9, 11, 4)); });
  add("cylinder_foot", [] { return fused(box(-12, -12, -6, 24, 24, 6), cut(cyl(0, 0, 0, 7, 12), box(-20, -20, -1, 40, 17, 30))); });
  add("half_cylinder", [] { return cut(cyl(0, 0, 0, 9, 14), box(-20, -20, -1, 40, 20, 30)); });
  add("quarter", [] { return cut(cut(cyl(0, 0, 0, 9, 14), box(-20, -20, -1, 40, 20, 30)), box(-20, -20, -1, 20, 40, 30)); });
  add("ball_cut", [] { return cut(BRepPrimAPI_MakeSphere(10).Shape(), box(1, 2, 3, 20, 20, 20)); });
  add("cylinder_side", [=] { return cut(box(0, 0, 0, 20, 20, 20), cyl(-1, 20, 20, 9, 30, X)); });
  add("cylinder_both", [=] { return cut(cut(box(0, 0, 0, 20, 20, 20), cyl(-1, 20, 20, 9, 30, X)), cyl(20, -1, 20, 7, 30, Y)); });
  add("groove", [=] { return cut(box(0, 0, 0, 20, 20, 12), cyl(-1, 10, 12, 4, 30, X)); });
  add("nurbs_step", [] { return nurbs(fused(box(0, 0, 0, 20, 20, 10), box(0, 0, 10, 10, 20, 8))); });
  add("nurbs_wedge", [] { return nurbs(prism({{0, 0, 0}, {20, 0, 0}, {3, 12, 0}}, gp_Vec(1, 2, 15))); });
  add("curved_loft", [] { return loft({square(0, 8), square(7, 10, 0.2), square(14, 7)}, true, false); });
  for (int k = 0; k < 24; ++k)
    add("grid_" + std::to_string(k), [k] {
      // Boxes on a grid, put together and cut out of each other: corners of all kinds.
      oracle::Rng g(900 + k);
      auto u = [&](int n) { return double(g.next() % n); };
      TopoDS_Shape s = box(0, 0, 0, 18, 18, 18);
      for (int i = 0; i < 2 + k % 3; ++i) {
        double x = 3 * u(6) - 3, y = 3 * u(6) - 3, z = 3 * u(6), dx = 6 + 3 * u(4), dy = 6 + 3 * u(4), dz = 6 + 3 * u(4);
        TopoDS_Shape t = box(x, y, z, dx, dy, dz);
        if (k % 4 == 3) t = moved(t, 0, 0, 0, 0.1 * (1 + u(3)));
        s = u(2) == 0 && i ? fused(s, t) : cut(s, t);
      }
      return s;
    });
  std::vector<Body> r;
  for (auto &m : ms) {
    Body b;
    b.name = m.first;
    b.s = roundTrip(m.second(), b.text);
    r.push_back(b);
  }
  return r;
}

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small", more = argc > 1 && std::string(argv[1]) == "more";
  std::string only = argc > 2 ? argv[2] : "";
  int single = argc > 3 ? atoi(argv[3]) : -1;
  oracle::Out out;
  out.begin("chfi3d_corner");
  std::fflush(stdout);
  static const std::set<std::string> FEW = {"box", "slot", "boss", "pyramid4"};
  std::vector<Body> bs;
  if (!more) bs = allBodies(false);
  if (more || small)
    for (auto &b : cornerBodies()) bs.push_back(b);
  int nb[4] = {0, 0, 0, 0};
  for (auto &b : bs) {
    if (small && !FEW.count(b.name)) continue;
    if (!only.empty() && b.name != only) continue;
    Index ix(b.s);
    IMap es, vs;
    TopExp::MapShapes(b.s, TopAbs_EDGE, es);
    TopExp::MapShapes(b.s, TopAbs_VERTEX, vs);
    ChFiDS_Map VE;
    VE.Fill(b.s, TopAbs_VERTEX, TopAbs_EDGE);
    struct Run { std::vector<int> e; std::vector<double> r; };
    std::vector<Run> runs;
    for (int i = 1; i <= es.Extent(); ++i)
      if (!BRep_Tool::Degenerated(TopoDS::Edge(es(i))))
        for (double r : {0.7, 2.2}) runs.push_back({{i}, {r}});
    for (int v = 1; v <= vs.Extent(); ++v) {
      std::vector<int> at;
      for (List::Iterator it(VE(vs(v))); it.More(); it.Next()) {
        int i = es.FindIndex(it.Value());
        if (!BRep_Tool::Degenerated(TopoDS::Edge(es(i))) && std::find(at.begin(), at.end(), i) == at.end()) at.push_back(i);
      }
      int n = (int)at.size();
      for (int i = 0; i < n; ++i)
        for (int j = i + 1; j < n && j < i + 3; ++j) {
          runs.push_back({{at[i], at[j]}, {0.8, 0.8}});
          if ((v + i) % 2) runs.push_back({{at[i], at[j]}, {1.4, 0.6}});
          else runs.push_back({{at[i], at[j]}, {0.7, 1.9}});
        }
      if (n >= 3) {
        runs.push_back({{at[0], at[1], at[2]}, {0.9, 0.9, 0.9}});
        runs.push_back({{at[0], at[1], at[2]}, {0.6, 1.3, 0.9}});
        runs.push_back({{at[2], at[0], at[1]}, {1.8, 0.7, 0.7}});
      }
      if (n > 3) runs.push_back({at, std::vector<double>(n, 0.6)});
    }
    L all;
    for (size_t k = 0; k < runs.size(); ++k) {
      if (small && k % 9 != 1) continue;
      if (single >= 0 && (int)k != single) continue;
      ++nb[std::min<size_t>(runs[k].e.size(), 4) - 1];
      auto f = [&] {
        alarm(30);
        L o;
        o.t([&](L &q) { corners(q, b, ix, runs[k].e, runs[k].r); });
        return o.s;
      };
      L x, e, r;
      for (int i : runs[k].e) e.i(i);
      for (double d : runs[k].r) r.n(d);
      x.i((int)k).raw(e.str()).raw(r.str()).raw(getenv("NOFORK") ? f() : o3::apart(f));
      all.raw(x.str());
    }
    out.case_("{\"name\":\"" + b.name + "\",\"brep\":" + jstr(b.text) + ",\"runs\":" + all.str() + "}");
    std::fflush(stdout);
  }
  out.end();
  std::fprintf(stderr, "one %d, two %d, three %d, more %d\n", nb[0], nb[1], nb[2], nb[3]);
}
