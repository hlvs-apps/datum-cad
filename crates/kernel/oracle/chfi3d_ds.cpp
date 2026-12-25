// The functions of ChFi3d_Builder_0.cxx that work on stripes and on the data structure: ChFi3d_FilDS, ChFi3d_IsInFront,
// ChFi3d_SearchFD, ChFi3d_StripeEdgeInter, ChFi3d_ExtrSpineCarac, ChFi3d_BoundSurf, ChFi3d_EnlargeBox. The stripes are
// made up: along the contours of all bodies, with surfaces, lines, arcs and vertices from random numbers, so that every
// branch is met. `chfi3d_ds small` writes the golden of the repository.
#include "chfi3d_common.hxx"

#include <csetjmp>
#include <csignal>

#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <TopOpeBRepDS_CurvePointInterference.hxx>
#include <TopOpeBRepDS_SurfaceCurveInterference.hxx>

using namespace cf;
using oracle::Rng;
using DS = TopOpeBRepDS_DataStructure;
using Stripe = occ::handle<ChFiDS_Stripe>;
using Data = occ::handle<ChFiDS_SurfData>;

/// Where a function reads through a null handle or shape, OCCT ends in a signal. The run is left out then.
static sigjmp_buf BACK;
static void onSignal(int) { siglongjmp(BACK, 1); }

static int pick(Rng &r, int n) { return int(r.next() % n); }
static TopAbs_Orientation side(Rng &r) { return pick(r, 2) ? TopAbs_FORWARD : TopAbs_REVERSED; }
static gp_XYZ rnd3(Rng &r, double a) { double x = r.uniform(-a, a), y = r.uniform(-a, a), z = r.uniform(-a, a); return gp_XYZ(x, y, z); }
static gp_XY rnd2(Rng &r, double a) { double x = r.uniform(-a, a), y = r.uniform(-a, a); return gp_XY(x, y); }

static Curve3 seg(const gp_Pnt &a, const gp_Pnt &b) {
  NCollection_Array1<gp_Pnt> p(1, 2);
  p(1) = a; p(2) = b;
  NCollection_Array1<double> k(1, 2);
  k(1) = 0; k(2) = 1;
  NCollection_Array1<int> m(1, 2);
  m.Init(2);
  return new Geom_BSplineCurve(p, k, m, 1);
}
static Curve2 seg(const gp_Pnt2d &a, const gp_Pnt2d &b) {
  NCollection_Array1<gp_Pnt2d> p(1, 2);
  p(1) = a; p(2) = b;
  NCollection_Array1<double> k(1, 2);
  k(1) = 0; k(2) = 1;
  NCollection_Array1<int> m(1, 2);
  m.Init(2);
  return new Geom2d_BSplineCurve(p, k, m, 1);
}

/// A point of a line: on an arc of the face, in a vertex, or free.
static void commonPoint(ChFiDS_CommonPoint &cp, Rng &r, const gp_Pnt &p, const TopoDS_Face &F) {
  cp.SetPoint(p);
  cp.SetTolerance(r.uniform(1e-7, 1e-3));
  std::vector<TopoDS_Edge> es;
  for (TopExp_Explorer x(F, TopAbs_EDGE); x.More(); x.Next())
    if (!BRep_Tool::Degenerated(TopoDS::Edge(x.Current()))) es.push_back(TopoDS::Edge(x.Current()));
  TopoDS_Edge e = es[pick(r, int(es.size()))];
  double f, l;
  BRep_Tool::Range(e, f, l);
  double w = f + (l - f) * r.uniform(0.1, 0.9);
  TopAbs_Orientation o = side(r);
  if (pick(r, 3)) cp.SetArc(1e-4, e, w, o);
  if (pick(r, 5) == 0) {
    TopoDS_Vertex v = TopExp::FirstVertex(e);
    if (!v.IsNull()) { cp.SetVertex(v); cp.SetPoint(BRep_Tool::Pnt(v)); }
  }
}

static Stripe make(DS &d, Rng &r, const Contour &c, const ChFiDS_Map &EF, const TopoDS_Shape &body) {
  occ::handle<ChFiDS_FilSpine> sp = new ChFiDS_FilSpine(1.e-4);
  for (auto &e : c.es) sp->SetEdges(e);
  if (c.closed) { sp->SetFirstStatus(ChFiDS_Closed); sp->SetLastStatus(ChFiDS_Closed); }
  sp->Load();
  sp->SetRadius(1.5);
  if (pick(r, 3) == 0) sp->SetRadius(gp_XY(sp->LastParameter() * 0.5, 2.0), 1);
  occ::handle<ChFiDS_ElSpine> es = new ChFiDS_ElSpine();
  es->FirstParameter(sp->FirstParameter());
  es->LastParameter(sp->LastParameter());
  es->SetPeriodic(c.closed);
  gp_Pnt p;
  gp_Vec v;
  sp->D1(sp->FirstParameter(), p, v);
  es->SetFirstPointAndTgt(p, v);
  sp->D1(sp->LastParameter(), p, v);
  es->SetLastPointAndTgt(p, v);
  occ::handle<ChFiDS_Spine> bsp = sp;
  ChFi3d_PerformElSpine(es, bsp, GeomAbs_C1, 1.e-4);
  sp->AppendElSpine(es);

  Stripe st = new ChFiDS_Stripe();
  st->ChangeSpine() = sp;
  st->SetSolidIndex(d.AddShape(body));
  st->OrientationOnFace1(side(r));
  st->OrientationOnFace2(side(r));
  st->ChangeSetOfSurfData() = new NCollection_HSequence<occ::handle<ChFiDS_SurfData>>();
  Data before;
  int n = 0;
  for (auto &E : c.es) {
    TopoDS_Face F[2];
    ChFi3d_conexfaces(E, F[0], F[1], EF);
    if (F[1].IsNull()) F[1] = F[0];
    Data sd = new ChFiDS_SurfData();
    sd->ChangeOrientation() = side(r);
    int kind = pick(r, 4);
    // One after the other: the order of the arguments of a call is open in C++.
    gp_Pnt loc(rnd3(r, 5));
    gp_Dir dir(rnd3(r, 1));
    gp_Ax3 ax(loc, dir);
    // The ends of the two lines on the faces, a little beside the edge.
    gp_Pnt2d uv[2][2], us[2][2];
    gp_Pnt P[2][2];
    bool rev = E.Orientation() == TopAbs_REVERSED;
    for (int s = 0; s < 2; ++s) {
      double f, l;
      Curve2 pc = BRep_Tool::CurveOnSurface(E, F[s], f, l);
      gp_XY off = rnd2(r, 0.3);
      for (int k = 0; k < 2; ++k) {
        uv[s][k] = gp_Pnt2d(pc->Value((k == 1) != rev ? l : f).XY() + off);
        P[s][k] = BRep_Tool::Surface(F[s])->Value(uv[s][k].X(), uv[s][k].Y());
      }
    }
    Surf S;
    if (kind == 0) {
      NCollection_Array2<gp_Pnt> q(1, 2, 1, 2);
      for (int s = 0; s < 2; ++s) for (int k = 0; k < 2; ++k) { q(k + 1, s + 1) = P[s][k]; us[s][k] = gp_Pnt2d(k, s); }
      NCollection_Array1<double> kn(1, 2);
      kn(1) = 0; kn(2) = 1;
      NCollection_Array1<int> m(1, 2);
      m.Init(2);
      S = new Geom_BSplineSurface(q, kn, kn, m, m, 1, 1);
    } else {
      double a = r.uniform(0, 1), b = r.uniform(1.5, 3);
      for (int s = 0; s < 2; ++s) for (int k = 0; k < 2; ++k)
        us[s][k] = kind != 2 ? gp_Pnt2d(s ? b : a, 4. * k + (pick(r, 3) ? 0 : 0.5)) : gp_Pnt2d(k ? b : a, 1. + s + (pick(r, 3) ? 0 : 0.5));
      if (kind == 1) S = new Geom_CylindricalSurface(ax, 2.0);
      else if (kind == 3) S = new Geom_Plane(ax);
      else S = new Geom_ToroidalSurface(ax, 6.0, 1.5);
      for (int s = 0; s < 2; ++s) for (int k = 0; k < 2; ++k) P[s][k] = S->Value(us[s][k].X(), us[s][k].Y());
    }
    sd->ChangeSurf(d.AddSurface(TopOpeBRepDS_Surface(S, 1e-4)));
    for (int s = 0; s < 2; ++s) {
      ChFiDS_FaceInterference &fi = sd->ChangeInterference(s + 1);
      int line = pick(r, 12) ? d.AddCurve(TopOpeBRepDS_Curve(seg(P[s][0], P[s][1]), 1e-4)) : 0;
      fi.SetInterference(line, side(r), seg(uv[s][0], uv[s][1]), seg(us[s][0], us[s][1]));
      double from = pick(r, 4) ? 0. : 0.05;
      fi.SetFirstParameter(from);
      fi.SetLastParameter(pick(r, 9) ? 1. : from);
      int is;
      switch (pick(r, 8)) {
        case 0: is = 0; break;
        case 1: is = -d.AddSurface(TopOpeBRepDS_Surface(new Geom_Plane(ax), 1e-4)); break;
        default: is = d.AddShape(F[s]);
      }
      if (s == 0) sd->ChangeIndexOfS1(is); else sd->ChangeIndexOfS2(is);
      int ic = pick(r, 6) ? 0 : d.AddShape(E);
      if (s == 0) sd->SetIndexOfC1(ic); else sd->SetIndexOfC2(ic);
      for (int k = 0; k < 2; ++k) commonPoint(sd->ChangeVertex(k == 0, s + 1), r, P[s][k], F[s]);
      if (!before.IsNull() && pick(r, 2)) sd->ChangeVertex(true, s + 1) = before->Vertex(false, s + 1);
    }
    for (int k = 0; k < 2; ++k)
      if (pick(r, 6) == 0) sd->ChangeVertex(k == 0, 2) = sd->Vertex(k == 0, 1);
    sd->FirstSpineParam(sp->FirstParameter(++n));
    sd->LastSpineParam(sp->LastParameter(n));
    st->ChangeSetOfSurfData()->Append(sd);
    before = sd;
  }
  for (int k = 0; k < 2; ++k) {
    bool first = k == 0;
    const Data &sd = first ? st->SetOfSurfData()->Value(1) : before;
    if (!first && c.closed && pick(r, 2)) {
      st->SetCurve(st->Curve(true), false);
      for (int s = 1; s <= 2; ++s) st->SetIndexPoint(st->IndexPoint(true, s), false, s);
    } else {
      st->SetCurve(d.AddCurve(TopOpeBRepDS_Curve(seg(sd->Vertex(first, 1).Point(), sd->Vertex(first, 2).Point()), 1e-4)), first);
      for (int s = 1; s <= 2; ++s) st->SetIndexPoint(ChFi3d_IndexPointInDS(sd->Vertex(first, s), d), first, s);
    }
    gp_Pnt2d pa(rnd2(r, 1)), pb(rnd2(r, 1));
    st->ChangePCurve(first) = seg(pa, pb);
    st->SetParameters(first, 0.1, 0.9);
    st->SetOrientation(side(r), first);
    if (pick(r, 4) == 0) st->InDS(first, 1 + pick(r, 2));
  }
  return st;
}

// ---------------------------------------------------------------------------------------------- the data structure

static void list(L &o, const NCollection_List<occ::handle<TopOpeBRepDS_Interference>> &li) {
  L l;
  for (NCollection_List<occ::handle<TopOpeBRepDS_Interference>>::Iterator it(li); it.More(); it.Next()) {
    const occ::handle<TopOpeBRepDS_Interference> &i = it.Value();
    TopOpeBRepDS_Kind GK, SK;
    int G, S;
    i->GKGSKS(GK, G, SK, S);
    L x;
    x.i(GK).i(G).i(SK).i(S).i(i->Transition().Orientation(TopAbs_IN));
    if (auto c = occ::down_cast<TopOpeBRepDS_CurvePointInterference>(i)) x.n(c->Parameter());
    if (auto c = occ::down_cast<TopOpeBRepDS_SurfaceCurveInterference>(i)) curve(x, c->PCurve());
    l.raw(x.str());
  }
  o.raw(l.str());
}
static void dump(L &out, DS &d, const Index &ix) {
  L sh, cu, su, pt;
  for (int i = 1; i <= d.NbShapes(); ++i) { L x; x.i(ix.of(d.Shape(i, false))); list(x, d.ShapeInterferences(i, false)); sh.raw(x.str()); }
  for (int i = 1; i <= d.NbCurves(); ++i) {
    L x;
    const TopOpeBRepDS_Curve &c = d.Curve(i);
    x.n(c.Tolerance()).i(c.GetSCI1().IsNull() ? -1 : c.GetSCI1()->Geometry()).i(c.GetSCI2().IsNull());
    curve(x, c.Curve());
    list(x, d.CurveInterferences(i));
    cu.raw(x.str());
  }
  for (int i = 1; i <= d.NbSurfaces(); ++i) { L x; list(x, d.SurfaceInterferences(i)); su.raw(x.str()); }
  for (int i = 1; i <= d.NbPoints(); ++i) { L x; x.p(d.Point(i).Point()).n(d.Point(i).Tolerance()); pt.raw(x.str()); }
  out.raw(sh.str()).raw(cu.str()).raw(su.str()).raw(pt.str());
}

static void box(L &o, const Bnd_Box &b) {
  if (b.IsVoid()) { o.i(-1); return; }
  double x[6];
  b.Get(x[0], x[1], x[2], x[3], x[4], x[5]);
  for (double y : x) o.n(y);
}

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  std::signal(SIGSEGV, onSignal);
  oracle::Out out;
  out.begin("chfi3d_ds");
  for (auto &b : allBodies(small)) {
    if (b.name == "single_face" || b.name == "many_at_edge") continue;
    if (small && b.name != "cylinder" && b.name != "box_round" && b.name != "box_open") continue;
    Index ix(b.s);
    ChFiDS_Map VE, EF;
    VE.Fill(b.s, TopAbs_VERTEX, TopAbs_EDGE);
    EF.Fill(b.s, TopAbs_EDGE, TopAbs_FACE);
    IMap es;
    TopExp::MapShapes(b.s, TopAbs_EDGE, es);
    std::vector<Contour> cs;
    for (int i = 1; i <= es.Extent(); ++i) {
      TopoDS_Edge E = TopoDS::Edge(es(i));
      if (BRep_Tool::Degenerated(E)) continue;
      if (small && i > 2) break;
      cs.push_back(chain(E, VE));
    }
    L runs, lost;
    Rng r(3);
    for (size_t i = 0; i < cs.size(); ++i)
      for (int turn = 0; turn < (small ? 1 : 3); ++turn) {
        L l;
        const Contour *c[2] = {&cs[i], &cs[(i + 1) % cs.size()]};
        L ids;
        for (auto k : c) { L x; x.i(k->closed); for (auto &e : k->es) x.i(ix.of(e)); ids.raw(x.str()); }
        l.raw(ids.str());
        DS d;
        Stripe st[2];
        for (int k = 0; k < 2; ++k) st[k] = make(d, r, *c[k], EF, b.s);
        for (int k = 0; k < 2; ++k) {
          int n = st[k]->SetOfSurfData()->Length();
          for (int j = 1; j <= n; ++j) {
            const Data &sd = st[k]->SetOfSurfData()->Value(j);
            for (int m = 0; m < 4; ++m)
              l.t([&](L &o) {
                Bnd_Box x, y;
                ChFi3d_EnlargeBox(d, m & 1 ? st[k] : Stripe(), sd, x, y, m & 2);
                box(o, x);
                box(o, y);
                if (d.NbPoints() > 0) ChFi3d_SetPointTolerance(d, x, 1 + (j + m) % d.NbPoints());
              });
            for (int jf = 1; jf <= 2; ++jf)
              l.t([&](L &o) { gp_Pnt p; gp_Vec v; double R; ChFi3d_ExtrSpineCarac(d, st[k], j, 0.3 * jf, jf, jf == 1 ? 1 : -1, p, v, R); o.p(p).v(v).n(R); });
            l.t([&](L &o) {
              for (int m = 0; m < 3; ++m) {
                occ::handle<GeomAdaptor_Surface> s = ChFi3d_BoundSurf(d, sd, m == 0 ? 0 : m, m == 2 ? 1 : 2);
                o.n(s->FirstUParameter()).n(s->LastUParameter()).n(s->FirstVParameter()).n(s->LastVParameter());
              }
            });
          }
        }
        TopoDS_Vertex vtx = TopExp::FirstVertex(c[0]->es[0]);
        int n1 = st[0]->SetOfSurfData()->Length(), n2 = st[1]->SetOfSurfData()->Length();
        for (int m = 0; m < 8; ++m) {
          int s1 = m & 1 ? 1 : -1, s2 = m & 2 ? 1 : -1;
          int i1 = s1 == 1 ? 1 : n1, i2 = s2 == 1 ? 1 : n2;
          l.t([&](L &o) {
            double p1 = -7, p2 = -8;
            TopoDS_Face f;
            bool same = false, vis;
            int j1 = -1, j2 = -1;
            bool ok = ChFi3d_IsInFront(d, st[0], st[1], i1, i2, s1, s2, p1, p2, f, same, j1, j2, vis, vtx, m & 4, m & 4);
            o.i(ok).n(p1).n(p2).i(ix.of(f)).i(same).i(j1).i(j2).i(vis);
          });
          if (m < 4)
            l.t([&](L &o) {
              double p1 = -7, p2 = -8;
              TopoDS_Face f;
              bool same = false;
              int j1 = -1, j2 = -1, k1 = -1, k2 = -1;
              bool ok = ChFi3d_SearchFD(d, st[0], st[1], s1, s2, k1, k2, p1, p2, i1, i2, f, same, j1, j2);
              o.i(ok).n(p1).n(p2).i(ix.of(f)).i(same).i(j1).i(j2).i(k1).i(k2);
            });
        }
        l.t([&](L &o) { ChFi3d_StripeEdgeInter(st[0], st[1], d, 1e-5); o.i(1); });
        NCollection_List<ChFiDS_Regul> reg;
        if (sigsetjmp(BACK, 1)) {
          runs.raw("null");
          lost.raw(l.s.substr(0, l.s.find("]]") + 2));
          continue;
        }
        for (int k = 0; k < 2; ++k) l.t([&](L &o) { ChFi3d_FilDS(st[k]->SolidIndex(), st[k], d, reg, 1e-4, 1e-5); o.i(1); });
        L rg;
        for (NCollection_List<ChFiDS_Regul>::Iterator it(reg); it.More(); it.Next()) {
          const ChFiDS_Regul &g = it.Value();
          rg.i(g.Curve()).i(g.IsSurface1()).i(g.S1()).i(g.IsSurface2()).i(g.S2());
        }
        l.raw(rg.str());
        dump(l, d, ix);
        runs.raw(l.str());
        lost.raw("null");
      }
    out.case_("{\"name\":\"" + b.name + "\",\"brep\":" + jstr(b.text) + ",\"runs\":" + runs.str() + ",\"lost\":" + lost.str() + "}");
  }
  out.end();
}
