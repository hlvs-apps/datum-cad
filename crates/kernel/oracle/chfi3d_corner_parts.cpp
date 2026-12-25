// The static functions of ChFi3d_Builder_C1.cxx and ChFi3d_Builder_C2.cxx one by one. The sources are included, so it
// needs OCCT_SOURCE. The lines at the ends of fillets are moved to every edge and face at the vertex, whether a corner
// would do that or not. `chfi3d_corner_parts small` writes the golden of the repository.
#include "chfi3d_corner_bodies.hxx"

#include <BRepAdaptor_Curve2d.hxx>
#include <ChFi3d_FilBuilder.hxx>
#include <TopOpeBRepDS_HDataStructure.hxx>
#include <set>

#include <ChFi3d_Builder_C1.cxx>
#include <ChFi3d_Builder_C2.cxx>

using namespace cf;

/// What an `Update` leaves: its answer, the end of the line and the common point.
static void after(L &o, bool ok, const ChFiDS_FaceInterference &fi, const ChFiDS_CommonPoint &cp, bool first) {
  o.i(ok).n(fi.Parameter(first)).i(cp.IsOnArc()).p(cp.Point());
  if (cp.IsOnArc()) o.n(cp.ParameterOnArc());
}

static void ends(L &o, const Body &b, ChFi3d_FilBuilder &B, int &turn) {
  ChFiDS_Map VE, EF;
  VE.Fill(b.s, TopAbs_VERTEX, TopAbs_EDGE);
  EF.Fill(b.s, TopAbs_EDGE, TopAbs_FACE);
  TopOpeBRepDS_DataStructure &ds = B.myDS->ChangeDS();
  for (auto &st : B.myListStripe) {
    auto &seq = st->ChangeSetOfSurfData()->ChangeSequence();
    if (seq.IsEmpty()) continue;
    for (bool first : {true, false}) {
      TopoDS_Vertex V = first ? st->Spine()->FirstVertex() : st->Spine()->LastVertex();
      if (V.IsNull()) continue;
      const occ::handle<ChFiDS_SurfData> &sd = first ? seq.First() : seq.Last();
      occ::handle<GeomAdaptor_Surface> gs = new GeomAdaptor_Surface(ds.Surface(sd->Surf()).Surface());
      std::vector<TopoDS_Edge> es;
      for (List::Iterator it(VE(V)); it.More(); it.Next()) {
        TopoDS_Edge E = TopoDS::Edge(it.Value());
        if (!BRep_Tool::Degenerated(E) && std::none_of(es.begin(), es.end(), [&](const TopoDS_Edge &x) { return x.IsSame(E); })) es.push_back(E);
      }
      for (int s : {1, 2}) {
        const ChFiDS_FaceInterference &fi0 = sd->Interference(s);
        const ChFiDS_CommonPoint &cp0 = sd->Vertex(first, s);
        if (fi0.PCurveOnSurf().IsNull()) continue;
        TopoDS_Shape Fop = B.myDS->Shape(sd->Index(s));
        for (auto &E : es)
          for (List::Iterator jt(EF(E)); jt.More(); jt.Next(), ++turn) {
            TopoDS_Face F = TopoDS::Face(jt.Value());
            o.t([&](L &q) {
              occ::handle<BRepAdaptor_Surface> fb = new BRepAdaptor_Surface(F);
              occ::handle<BRepAdaptor_Curve2d> pc = new BRepAdaptor_Curve2d(E, F);
              ChFiDS_FaceInterference fi = fi0;
              ChFiDS_CommonPoint cp = cp0;
              gp_Pnt2d uv(0, 0);
              double w = fi.Parameter(first), par = BRep_Tool::Parameter(V, E);
              occ::handle<Geom_Curve> line = ds.Curve(fi.LineIndex()).Curve();
              q.i(turn % 5);
              switch (turn % 5) {
                case 0: {
                  double tol = turn % 2 ? 10. : 1.e-3;
                  bool ok = Update(fb, pc, gs, fi, cp, uv, first, par, w, tol);
                  after(q, ok, fi, cp, first);
                  q.q(uv).n(par).n(w);
                  break;
                }
                case 1: {
                  occ::handle<GeomAdaptor_Curve> ct = new GeomAdaptor_Curve(line);
                  bool ok = Update(fb, ct, fi, cp, uv, first, w);
                  after(q, ok, fi, cp, first);
                  q.q(uv).n(w);
                  break;
                }
                case 2: {
                  bool ok = Update(fb, pc, gs, fi, cp, first);
                  after(q, ok, fi, cp, first);
                  break;
                }
                case 3: {
                  if (Fop.IsNull() || Fop.ShapeType() != TopAbs_FACE) break;
                  bool ok = IntersUpdateOnSame(gs, fb, line, TopoDS::Face(Fop), F, E, V, first, 0.5, fi, cp, uv, w);
                  after(q, ok, fi, cp, first);
                  q.q(uv).n(w);
                  break;
                }
                default: {
                  Curve2 c;
                  ComputeCurve2d(line, F, c);
                  curve(q, c);
                }
              }
            });
          }
        // Does the line stay at one parameter of the fillet?
        Geom2dAdaptor_Curve on(fi0.PCurveOnSurf());
        double f = fi0.FirstParameter(), l = fi0.LastParameter();
        gp_Pnt2d at = on.Value(f);
        for (double tol : {1.e-9, 1.e-4, 0.5})
          o.i(IsShrink(on, f, l, at.X(), true, tol)).i(IsShrink(on, f, l, at.Y(), false, tol)).i(IsShrink(on, f, l, at.Y() + 0.01, false, tol));
      }
    }
  }
}

static void faces(L &o, const Body &b, oracle::Rng &g) {
  IMap fs;
  TopExp::MapShapes(b.s, TopAbs_FACE, fs);
  for (int i = 1; i <= fs.Extent(); ++i) {
    TopoDS_Face F = TopoDS::Face(fs(i));
    o.t([&](L &q) {
      BRepAdaptor_Surface bs(F);
      for (int k = 0; k < 4; ++k) {
        double x[4];
        for (double &y : x) y = g.uniform(-7, 7);
        gp_Pnt2d a(x[0], x[1]), c(x[2], x[3]);
        ChFi3d_Recale(bs, a, c, k % 2);
        q.q(a).q(c);
      }
      Surf s = occ::down_cast<Geom_Surface>(BRep_Tool::Surface(F)->Copy());
      occ::handle<GeomAdaptor_Surface> h1 = new GeomAdaptor_Surface(s), h2 = new GeomAdaptor_Surface(s);
      Reduce((i % 2 ? 0. : 1.), 0.5, h1, h2);
      for (auto &h : {h1, h2}) q.n(h->FirstUParameter()).n(h->LastUParameter()).n(h->FirstVParameter()).n(h->LastVParameter());
      int prol = 0;
      ChFi3d_ExtendSurface(s, prol);
      q.i(prol != 0);
      if (prol) {
        double u0, u1, v0, v1;
        s->Bounds(u0, u1, v0, v1);
        q.n(u0).n(u1).n(v0).n(v1);
        for (double t : {0., 0.31, 0.5, 0.87, 1.}) q.p(s->Value(u0 + (u1 - u0) * t, v0 + (v1 - v0) * (1 - t)));
      }
    });
  }
  IMap es;
  TopExp::MapShapes(b.s, TopAbs_EDGE, es);
  for (int i = 1; i <= es.Extent(); ++i) {
    double u0, u1;
    Curve3 c = BRep_Tool::Curve(TopoDS::Edge(es(i)), u0, u1);
    if (c.IsNull()) continue;
    occ::handle<GeomAdaptor_Curve> h = new GeomAdaptor_Curve(c, u0, u1);
    Reduce((i % 2 ? 0. : 1.), 0.5, h);
    o.n(h->FirstParameter()).n(h->LastParameter());
  }
}

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  oracle::Out out;
  out.begin("chfi3d_corner_parts");
  std::fflush(stdout);
  oracle::Rng g(33);
  // recadre: a parameter, a wish, and a period.
  L rec;
  for (int k = 0; k < 40; ++k) {
    double p = g.uniform(-9, 9), ref = g.uniform(-9, 9), a = g.uniform(-3, 3), b = a + g.uniform(0, 7);
    rec.n(p).n(ref).n(a).n(b).n(recadre(p, ref, true, a, b)).n(recadre(p, ref, false, a, b));
  }
  out.case_("{\"recadre\":" + rec.str() + "}");
  std::vector<Body> bs = allBodies(false);
  auto more = [&](std::vector<Body> x) { bs.insert(bs.end(), x.begin(), x.end()); };
  more(cornerBodies());
  more(randomBodies(60));
  static const std::set<std::string> FEW = {"box", "seam_0.300000", "nurbs_wedge"};
  int turn = 0;
  for (auto &b : bs) {
    if (small && !FEW.count(b.name)) continue;
    IMap es;
    TopExp::MapShapes(b.s, TopAbs_EDGE, es);
    L runs, fs;
    for (int i = 1; i <= es.Extent(); ++i) {
      if (BRep_Tool::Degenerated(TopoDS::Edge(es(i))) || (small && i % 3 != 1)) continue;
      double r = i % 3 == 1 ? 0.7 : i % 3 == 2 ? 1.3 : 2.4;
      int t0 = turn;
      std::string s = o3::apart([&] {
        alarm(30);
        L o;
        o.t([&](L &q) {
          ChFi3d_FilBuilder B(b.s, ChFi3d_Rational, 1.e-2);
          B.Add(r, TopoDS::Edge(es(i)));
          if (B.NbElements() == 0) return;
          B.UpdateTolesp();
          B.Reset();
          B.myDS = new TopOpeBRepDS_HDataStructure();
          B.done = true;
          for (auto it = NCollection_List<occ::handle<ChFiDS_Stripe>>::Iterator(B.myListStripe); it.More(); it.Next()) {
            it.Value()->Spine()->SetErrorStatus(ChFiDS_Ok);
            B.PerformSetOfSurf(it.ChangeValue());
          }
          if (B.done) ends(q, b, B, turn);
        });
        return o.s;
      });
      L x;
      x.i(i).n(r).i(t0).raw(s);
      runs.raw(x.str());
      turn += 7;
    }
    uint64_t seed = g.next();
    fs.raw(o3::apart([&] {
      alarm(30);
      L o;
      oracle::Rng h(seed);
      faces(o, b, h);
      return o.str();
    }));
    out.case_("{\"name\":\"" + b.name + "\",\"brep\":" + jstr(b.text) + ",\"seed\":\"" + std::to_string(seed) + "\",\"ends\":" + runs.str() + ",\"faces\":" + fs.str() + "}");
    std::fflush(stdout);
  }
  out.end();
}
