// The corners of fillets: what ChFi3d_Builder::PerformFilletOnVertex makes of the stripes that end at a vertex
// (ChFi3d_Builder_C1.cxx, _C2.cxx, ChFi3d_FilBuilder_C2.cxx, _C3.cxx). On every body the fillets of single edges, of two
// and of three edges at a vertex, and of all edges at a vertex with more. After all vertices everything that the stripes
// and the data structure hold is printed. `chfi3d_corner small` writes the golden of the repository, `more` takes
// bodies that are made for corners, `random` and `round` bodies of random steps, and `prepare` calls PerformOneCorner as
// PerformMoreThreeCorner does it, to extend a face for a fillet. A name after that takes one body.
#include "chfi3d_corner_bodies.hxx"

#include <ChFi3d_FilBuilder.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <TopOpeBRepDS_CurvePointInterference.hxx>
#include <TopOpeBRepDS_HDataStructure.hxx>
#include <TopOpeBRepDS_SurfaceCurveInterference.hxx>
#include <map>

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
static void corners(L &o, const Body &b, const Index &ix, const std::vector<int> &edges, const std::vector<double> &radii,
                    bool prepare) {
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
  // STOP=<n>: only the first corners, to find the one that differs.
  int stop = getenv("STOP") ? atoi(getenv("STOP")) : B.myVDataMap.Extent();
  for (int j = 1; j <= stop; ++j) {
    o.i(ix.of(B.myVDataMap.FindKey(j)));
    try {
      if (prepare) B.PerformOneCorner(j, true);
      else B.PerformFilletOnVertex(j);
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

/// The degrees of the spline surfaces of a body. ChFi3d_ExtendSurface raises them in place.
static int degrees(const TopoDS_Shape &s) {
  IMap fs;
  TopExp::MapShapes(s, TopAbs_FACE, fs);
  int n = 0;
  TopLoc_Location l;
  for (int i = 1; i <= fs.Extent(); ++i)
    if (auto b = occ::down_cast<Geom_BSplineSurface>(BRep_Tool::Surface(TopoDS::Face(fs(i)), l))) n += b->UDegree() + b->VDegree();
  return n;
}

int main(int argc, char **argv) {
  std::string mode = argc > 1 ? argv[1] : "";
  bool small = mode == "small", prepare = mode == "prepare";
  std::string only = argc > 2 ? argv[2] : "";
  int single = argc > 3 ? atoi(argv[3]) : -1;
  // Every SHARDS-th body from the one numbered SHARD, to share the work between processes.
  int shard = getenv("SHARD") ? atoi(getenv("SHARD")) : 0, shards = getenv("SHARDS") ? atoi(getenv("SHARDS")) : 1, nth = 0;
  oracle::Out out;
  out.begin("chfi3d_corner");
  std::fflush(stdout);
  // The small golden: one run, or every 20th for -1. `curved_loft` 23 has a line of an intersection that ends beside a
  // restriction, `random_106` 13 a face that is raised in degree, `random_211` 103 a fillet that ends with two surfaces.
  static const std::map<std::string, int> FEW = {{"box", -1}, {"slot", -1}, {"boss", -1}, {"pyramid4", -1}, {"curved_loft", 23}, {"random_106", 13}, {"random_211", 103}};
  std::vector<Body> bs;
  auto more = [&](std::vector<Body> x) { bs.insert(bs.end(), x.begin(), x.end()); };
  if (mode.empty() || mode == "all" || small) more(allBodies(false));
  if (mode == "more" || small || prepare) more(cornerBodies());
  if (mode == "random" || prepare) more(randomBodies(prepare ? 60 : 240));
  if (mode == "round") more(roundBodies(240));
  if (small) more(made({{"random_106", [] { return randomBody(106); }}, {"random_211", [] { return randomBody(211); }}}));
  int nb[4] = {0, 0, 0, 0};
  for (auto &b : bs) {
    if (small && !FEW.count(b.name)) continue;
    if ((!only.empty() && b.name != only) || nth++ % shards != shard) continue;
    bool random = !prepare && (b.name.rfind("random_", 0) == 0 || b.name.rfind("round_", 0) == 0);
    Index ix(b.s);
    IMap es, vs;
    TopExp::MapShapes(b.s, TopAbs_EDGE, es);
    TopExp::MapShapes(b.s, TopAbs_VERTEX, vs);
    ChFiDS_Map VE;
    VE.Fill(b.s, TopAbs_VERTEX, TopAbs_EDGE);
    struct Run { std::vector<int> e; std::vector<double> r; };
    std::vector<Run> runs;
    static const double R[7] = {0.5, 1, 2, 3, 0.8, 1.6, 4.5};
    for (int i = 1; i <= es.Extent(); ++i)
      if (!BRep_Tool::Degenerated(TopoDS::Edge(es(i)))) {
        if (random) for (int k = 0; k < 3; ++k) runs.push_back({{i}, {R[(i + 3 * k) % 7]}});
        else for (double r : {0.7, 2.2}) runs.push_back({{i}, {r}});
      }
    for (int v = 1; v <= vs.Extent() && !prepare; ++v) {
      std::vector<int> at;
      for (List::Iterator it(VE(vs(v))); it.More(); it.Next()) {
        int i = es.FindIndex(it.Value());
        if (!BRep_Tool::Degenerated(TopoDS::Edge(es(i))) && std::find(at.begin(), at.end(), i) == at.end()) at.push_back(i);
      }
      int n = (int)at.size();
      for (int i = 0; i < n; ++i)
        for (int j = i + 1; j < n && j < i + 3; ++j) {
          if (random) {
            runs.push_back({{at[i], at[j]}, {R[(v + i) % 7], R[(v + i) % 7]}});
            continue;
          }
          runs.push_back({{at[i], at[j]}, {0.8, 0.8}});
          if ((v + i) % 2) runs.push_back({{at[i], at[j]}, {1.4, 0.6}});
          else runs.push_back({{at[i], at[j]}, {0.7, 1.9}});
        }
      if (n >= 3) {
        if (random) {
          runs.push_back({{at[0], at[1], at[2]}, {R[v % 7], R[v % 7], R[v % 2 ? v % 7 : 4]}});
          continue;
        }
        runs.push_back({{at[0], at[1], at[2]}, {0.9, 0.9, 0.9}});
        runs.push_back({{at[0], at[1], at[2]}, {0.6, 1.3, 0.9}});
        runs.push_back({{at[2], at[0], at[1]}, {1.8, 0.7, 0.7}});
      }
      if (n > 3) runs.push_back({at, std::vector<double>(n, 0.6)});
    }
    L all;
    for (size_t k = 0; k < runs.size(); ++k) {
      if (small && (FEW.at(b.name) < 0 ? k % 20 != 1 : (int)k != FEW.at(b.name))) continue;
      if (single >= 0 && (int)k != single) continue;
      ++nb[std::min<size_t>(runs[k].e.size(), 4) - 1];
      auto f = [&] {
        limitTime();
        L o;
        int given = degrees(b.s);
        o.t([&](L &q) { corners(q, b, ix, runs[k].e, runs[k].r, prepare); });
        if (degrees(b.s) != given) o.i(1);
        return o.s;
      };
      L x, e, r;
      for (int i : runs[k].e) e.i(i);
      for (double d : runs[k].r) r.n(d);
      x.i((int)k).raw(e.str()).raw(r.str()).raw(getenv("NOFORK") ? f() : o3::apart(f));
      all.raw(x.str());
    }
    out.case_("{\"name\":\"" + b.name + "\"" + (prepare ? ",\"prepare\":true" : "") + ",\"brep\":" + jstr(b.text) + ",\"runs\":" + all.str() + "}");
    std::fflush(stdout);
  }
  out.end();
  std::fprintf(stderr, "one %d, two %d, three %d, more %d\n", nb[0], nb[1], nb[2], nb[3]);
}
