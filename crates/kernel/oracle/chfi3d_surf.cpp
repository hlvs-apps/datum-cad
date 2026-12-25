// ChFi3d_Builder_6.cxx, ChFi3d_Builder_SpKP.cxx and ChFi3d_FilBuilder.cxx: fillets along the edges of every body, as
// surfaces and as a simulation, and the functions below them. The three files are compiled into this program, which so
// reaches their static functions: it needs OCCT_SOURCE. `chfi3d_surf small` writes the golden of the repository.
#include "chfi3d_common.hxx"

#include <ChFi3d_FilBuilder.hxx>
#include <Geom2dConvert.hxx>
#include <Geom2dAPI_PointsToBSpline.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <GeomFill.hxx>
#include <Law_Interpol.hxx>

#include <ChFi3d_Builder_6.cxx>
#include <ChFi3d_Builder_SpKP.cxx>
#include <ChFi3d_FilBuilder.cxx>

using namespace cf;
using HSD = occ::handle<ChFiDS_SurfData>;
using HStripe = occ::handle<ChFiDS_Stripe>;
using HAS = occ::handle<BRepAdaptor_Surface>;
using HAC = occ::handle<BRepAdaptor_Curve2d>;
using HTT = occ::handle<Adaptor3d_TopolTool>;
using HE = occ::handle<ChFiDS_ElSpine>;
using HSp = occ::handle<ChFiDS_Spine>;

/// How often each function was reached, for a look at what the cases cover.
static int reached[10];

struct Fil : ChFi3d_FilBuilder {
  using ChFi3d_FilBuilder::ChFi3d_FilBuilder;
  void SimulKPart(const HSD &a) const override { ++reached[0]; ChFi3d_FilBuilder::SimulKPart(a); }
  bool SimulSurf(HSD &a, const HE &b, const HSp &c, const int d, const HAS &e, const HTT &f, const HAS &g, const HTT &h, const double i, double &j, double &k, const bool l, const bool m, const bool n, const bool o, const bool p, const math_Vector &q, int &r, int &s) override {
    ++reached[1];
    return ChFi3d_FilBuilder::SimulSurf(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, p, q, r, s);
  }
  void SimulSurf(HSD &a, const HE &b, const HSp &c, const int d, const HAS &e, const HTT &f, const HAC &g, const HAS &h, const HAC &i, bool &j, const HAS &k, const HTT &l, const TopAbs_Orientation m, const double n, const double o, double &p, double &q, const bool r, const bool s, const bool t, const bool u, const bool v, const bool w, const math_Vector &x) override {
    ++reached[2];
    ChFi3d_FilBuilder::SimulSurf(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, p, q, r, s, t, u, v, w, x);
  }
  void SimulSurf(HSD &a, const HE &b, const HSp &c, const int d, const HAS &e, const HTT &f, const TopAbs_Orientation g, const HAS &h, const HTT &i, const HAC &j, const HAS &k, const HAC &l, bool &m, const double n, const double o, double &p, double &q, const bool r, const bool s, const bool t, const bool u, const bool v, const bool w, const math_Vector &x) override {
    ++reached[3];
    ChFi3d_FilBuilder::SimulSurf(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, p, q, r, s, t, u, v, w, x);
  }
  void SimulSurf(HSD &a, const HE &b, const HSp &c, const int d, const HAS &e, const HTT &f, const HAC &g, const HAS &h, const HAC &i, bool &j, const TopAbs_Orientation k, const HAS &l, const HTT &m, const HAC &n, const HAS &o, const HAC &p, bool &q, const TopAbs_Orientation r, const double s, const double t, double &u, double &v, const bool w, const bool x, const bool y, const bool z, const bool aa, const bool bb, const bool cc, const math_Vector &dd) override {
    ++reached[4];
    ChFi3d_FilBuilder::SimulSurf(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, p, q, r, s, t, u, v, w, x, y, z, aa, bb, cc, dd);
  }
  using Seq = NCollection_Sequence<HSD>;
  bool PerformSurf(Seq &a, const HE &b, const HSp &c, const int d, const HAS &e, const HTT &f, const HAS &g, const HTT &h, const double i, const double j, const double k, double &l, double &m, const bool n, const bool o, const bool p, const bool q, const bool r, const math_Vector &s, int &t, int &u) override {
    ++reached[5];
    return ChFi3d_FilBuilder::PerformSurf(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, p, q, r, s, t, u);
  }
  void PerformSurf(Seq &a, const HE &b, const HSp &c, const int d, const HAS &e, const HTT &f, const HAC &g, const HAS &h, const HAC &i, bool &j, const HAS &k, const HTT &l, const TopAbs_Orientation m, const double n, const double o, const double p, double &q, double &r, const bool s, const bool t, const bool u, const bool v, const bool w, const bool x, const math_Vector &y) override {
    ++reached[6];
    ChFi3d_FilBuilder::PerformSurf(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, p, q, r, s, t, u, v, w, x, y);
  }
  void PerformSurf(Seq &a, const HE &b, const HSp &c, const int d, const HAS &e, const HTT &f, const TopAbs_Orientation g, const HAS &h, const HTT &i, const HAC &j, const HAS &k, const HAC &l, bool &m, const double n, const double o, const double p, double &q, double &r, const bool s, const bool t, const bool u, const bool v, const bool w, const bool x, const math_Vector &y) override {
    ++reached[7];
    ChFi3d_FilBuilder::PerformSurf(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, p, q, r, s, t, u, v, w, x, y);
  }
  void PerformSurf(Seq &a, const HE &b, const HSp &c, const int d, const HAS &e, const HTT &f, const HAC &g, const HAS &h, const HAC &i, bool &j, const TopAbs_Orientation k, const HAS &l, const HTT &m, const HAC &n, const HAS &o, const HAC &p, bool &q, const TopAbs_Orientation r, const double s, const double t, const double u, double &v, double &w, const bool x, const bool y, const bool z, const bool aa, const bool bb, const bool cc, const bool dd, const math_Vector &ee) override {
    ++reached[8];
    ChFi3d_FilBuilder::PerformSurf(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, p, q, r, s, t, u, v, w, x, y, z, aa, bb, cc, dd, ee);
  }
};

static void surface(L &l, const Surf &s) {
  if (s.IsNull()) { l.raw("null"); return; }
  L o;
  double a, b, c, d;
  s->Bounds(a, b, c, d);
  o.n(a).n(b).n(c).n(d);
  a = std::max(a, -9.); b = std::min(b, 9.); c = std::max(c, -9.); d = std::min(d, 9.);
  for (double t : {0.2, 0.7}) {
    gp_Pnt p;
    gp_Vec du, dv;
    s->D1(a + (b - a) * t, c + (d - c) * t * t, p, du, dv);
    o.p(p).v(du).v(dv);
  }
  if (auto g = occ::down_cast<Geom_BSplineSurface>(s)) {
    o.i(g->UDegree()).i(g->VDegree()).i(g->NbUPoles()).i(g->NbVPoles()).i(g->IsURational()).i(g->IsVRational());
    for (int k = 1; k <= g->NbUKnots(); ++k) o.n(g->UKnot(k)).i(g->UMultiplicity(k));
    for (int k = 1; k <= g->NbVKnots(); ++k) o.n(g->VKnot(k)).i(g->VMultiplicity(k));
    for (int i = 1; i <= g->NbUPoles(); ++i)
      for (int j = 1; j <= g->NbVPoles(); ++j) o.p(g->Pole(i, j)).n(g->Weight(i, j));
  }
  l.raw(o.str());
}
static void point(L &l, const Index &ix, const ChFiDS_CommonPoint &p) {
  L o;
  o.n(p.Tolerance()).p(p.Point()).n(p.Parameter()).i(p.IsOnArc()).i(p.IsVertex()).i(p.HasVector());
  if (p.IsOnArc()) o.i(ix.of(p.Arc())).n(p.ParameterOnArc()).i(p.TransitionOnArc());
  if (p.IsVertex()) o.i(ix.of(p.Vertex()));
  if (p.HasVector()) o.v(p.Vector());
  l.raw(o.str());
}
static void interference(L &l, TopOpeBRepDS_DataStructure &ds, const ChFiDS_FaceInterference &f) {
  L o;
  o.i(f.LineIndex()).i(f.Transition()).n(f.FirstParameter()).n(f.LastParameter());
  if (f.LineIndex()) {
    const TopOpeBRepDS_Curve &c = ds.Curve(f.LineIndex());
    o.n(c.Tolerance());
    curve(o, c.Curve());
  }
  curve(o, f.PCurveOnFace());
  curve(o, f.PCurveOnSurf());
  l.raw(o.str());
}
static void sections(L &l, const HSD &d) {
  auto sec = occ::down_cast<NCollection_HArray1<ChFiDS_CircSection>>(d->Simul());
  if (sec.IsNull()) { l.raw("null"); return; }
  L o;
  o.i(sec->Length());
  for (int i = 1; i <= sec->Length(); ++i) {
    gp_Circ c;
    double f, la;
    sec->Value(i).Get(c, f, la);
    o.n(f).n(la).p(c.Location()).v(gp_Vec(c.Axis().Direction())).v(gp_Vec(c.XAxis().Direction())).n(c.Radius());
  }
  l.raw(o.str());
}
static void data(L &l, const Index &ix, TopOpeBRepDS_DataStructure &ds, const HSD &d) {
  L o;
  auto shape = [&](int i) { return i == 0 ? -7 : ix.of(ds.Shape(i)); };
  o.i(shape(d->IndexOfS1())).i(shape(d->IndexOfS2())).i(d->Orientation()).i(d->TwistOnS1()).i(d->TwistOnS2());
  o.n(d->FirstSpineParam()).n(d->LastSpineParam()).n(d->FirstExtensionValue()).n(d->LastExtensionValue());
  gp_Pnt2d a, b, c, e;
  d->Get2dPoints(a, b, c, e);
  o.q(a).q(b).q(c).q(e);
  for (bool first : {true, false})
    for (int s : {1, 2}) point(o, ix, d->Vertex(first, s));
  o.i(d->Surf());
  if (d->Surf()) {
    o.n(ds.Surface(d->Surf()).Tolerance());
    surface(o, ds.Surface(d->Surf()).Surface());
    interference(o, ds, d->InterferenceOnS1());
    interference(o, ds, d->InterferenceOnS2());
  }
  sections(o, d);
  l.raw(o.str());
}
static void spine(L &l, const HSp &sp) {
  L o;
  o.n(sp->FirstParameter()).n(sp->LastParameter()).i(sp->ErrorStatus()).i(sp->HasFirstTgt()).i(sp->HasLastTgt());
  l.raw(o.str());
}

/// The radii of a fillet along the contour of an edge.
static void radii(ChFi3d_FilBuilder &b, const TopoDS_Edge &E, int kind, double r) {
  if (kind == 0) { b.Add(r, E); return; }
  b.Add(E);
  int ic = b.Contains(E);
  if (ic == 0) return;
  b.SetRadius(r, ic, b.FirstVertex(ic));
  b.SetRadius(1.7 * r, ic, b.LastVertex(ic));
  if (kind == 2) b.SetRadius(gp_XY(0.4, 0.6 * r), ic, 1);
}

static const ChFi3d_FilletShape SHAPES[3] = {ChFi3d_Rational, ChFi3d_QuasiAngular, ChFi3d_Polynomial};

/// One fillet: its surfaces or its sections. `longer` moves the ends of the spine first, as Compute does.
static std::string one(const Body &b, const Index &ix, int e, int kind, double r, int shape, bool simul, bool longer) {
  L o;
  try {
    Fil f(b.s, SHAPES[shape], 1.e-2);
    IMap es;
    TopExp::MapShapes(b.s, TopAbs_EDGE, es);
    TopoDS_Edge E = TopoDS::Edge(es(e));
    radii(f, E, kind, r);
    if (f.myListStripe.IsEmpty()) return "[]";
    HStripe st = f.myListStripe.First();
    if (longer) {
      f.ExtentOneCorner(st->Spine()->FirstVertex(), st);
      if (!st->Spine()->IsClosed()) f.ExtentOneCorner(st->Spine()->LastVertex(), st);
    }
    o.t([&](L &q) {
      if (simul) f.Simulate(1);
      else f.PerformSetOfSurf(st, false);
      q.i(f.done).i(f.NbSurf(1));
    });
    spine(o, st->Spine());
    if (!st->SetOfSurfData().IsNull())
      for (int k = 1; k <= st->SetOfSurfData()->Length(); ++k) data(o, ix, f.myDS->ChangeDS(), st->SetOfSurfData()->Value(k));
  } catch (const Standard_Failure &) {
    return "[\"throw\"]";
  }
  return o.str();
}

#include "chfi3d_surf_parts.hxx"

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  std::string only = argc > 1 && !small ? argv[1] : "";
  oracle::Out out;
  out.begin("chfi3d_surf");
  int n = 0;
  for (auto &b : allBodies(small)) {
    if (!only.empty() && b.name != only) continue;
    Index ix(b.s);
    IMap es;
    TopExp::MapShapes(b.s, TopAbs_EDGE, es);
    L cases;
    int nb = 0;
    for (int e = 1; e <= es.Extent(); ++e) {
      if (BRep_Tool::Degenerated(TopoDS::Edge(es(e)))) continue;
      if (small && ++nb > 2) break;
      for (int k = 0; k < (small ? 2 : 7); ++k, ++n) {
        static const double R[7] = {1.5, 0.8, 0.4, 4, 9, 2.2, 0.9};
        static const int KIND[7] = {0, 2, 0, 0, 0, 1, 1};
        double r = R[k];
        int shape = (n / 2) % 3;
        for (int simul = 0; simul < 2; ++simul) {
          bool longer = (n + simul) % 2;
          std::string s;
          if (getenv("NOFORK")) s = one(b, ix, e, KIND[k], r, shape, simul, longer);
          else s = o3::apart([&] { return one(b, ix, e, KIND[k], r, shape, simul, longer); });
          L c;
          c.i(e).i(KIND[k]).n(r).i(shape).i(simul).i(longer).raw(s);
          cases.raw(c.str());
        }
      }
    }
    L ps;
    parts(ps, b, ix, small);
    out.case_("{\"name\":\"" + b.name + "\",\"brep\":" + jstr(b.text) + ",\"fillets\":" + cases.str() + ",\"parts\":" + ps.str() + "}");
  }
  out.end();
  std::fprintf(stderr, "reached: SimulKPart %d, SimulSurf %d %d %d %d, PerformSurf %d %d %d %d\n", reached[0], reached[1], reached[2], reached[3], reached[4], reached[5], reached[6], reached[7], reached[8]);
}
