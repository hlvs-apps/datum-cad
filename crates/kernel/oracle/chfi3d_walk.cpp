// ChFi3d_Builder_1.cxx and ChFi3d_Builder_2.cxx: the contour of an edge, and what the walk along it asks at the border of
// the faces, on every edge and vertex of every body. The two files are compiled into this program, which so reaches their
// static functions: it needs OCCT_SOURCE. `chfi3d_walk small` writes the golden of the repository.
#include "chfi3d_common.hxx"

#include <ChFi3d_FilBuilder.hxx>
#include <GC_MakeSegment.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Line.hxx>

#include <ChFi3d_Builder_1.cxx>
#include <ChFi3d_Builder_2.cxx>

using namespace cf;
using HSD = occ::handle<ChFiDS_SurfData>;
using HS = occ::handle<BRepAdaptor_Surface>;
using HC2 = occ::handle<BRepAdaptor_Curve2d>;

static const gp_Vec VECS[6] = {{1, 0, 0}, {0, -1, 0}, {0, 0, 1}, {1, 2, 3}, {-1, 0.5, -0.2}, {0.3, -0.4, 0}};

static IMap sub(const TopoDS_Shape &s, TopAbs_ShapeEnum t) {
  IMap m;
  TopExp::MapShapes(s, t, m);
  return m;
}
static TopoDS_Edge forward(const TopoDS_Edge &e) {
  TopoDS_Edge r = e;
  r.Orientation(TopAbs_FORWARD);
  return r;
}

/// The surface of a face: its bounds, a point, the orientation of the face. -1 for a null handle.
static void surf(L &o, const Index &ix, const HS &s) {
  if (s.IsNull()) { o.i(-9); return; }
  int i = ix.of(s->Face());
  o.i(i);
  if (i == -2) {
    gp_Pnt p;
    gp_Vec du, dv;
    s->D1(0.5, 0.25, p, du, dv);
    o.i(s->Face().Orientation()).p(p).v(du).v(dv);
  }
}
static void arc(L &o, const Index &ix, const HC2 &c) {
  if (c.IsNull() || c->Edge().IsNull()) { o.i(-9); return; }
  o.i(ix.of(c->Edge())).i(ix.of(c->Face())).q(c->Value(c->FirstParameter())).q(c->Value(c->LastParameter()));
}

struct Ctx {
  const Body &b;
  Index ix;
  ChFi3d_FilBuilder B;
  Ctx(const Body &body) : b(body), ix(body.s), B(body.s, ChFi3d_Rational, 1.e-2) {}
};

static void contour(L &l, Ctx &c, const TopoDS_Edge &E, const TopoDS_Face &F2) {
  for (double off : {-1., 0.4})
    for (int k = 0; k < 2; ++k) {
      occ::handle<ChFiDS_Spine> sp = new ChFiDS_FilSpine(1.e-4);
      sp->SetEdges(k ? TopoDS::Edge(forward(E).Reversed()) : forward(E));
      c.B.myEdgeFirstFace.Clear();
      l.t([&](L &o) {
        bool r = c.B.PerformElement(sp, off, k ? F2 : TopoDS_Face());
        o.i(r);
        if (!r) return;
        o.i(sp->NbEdges()).i(sp->FirstStatus()).i(sp->LastStatus()).i(sp->GetTypeOfConcavity());
        for (int j = 1; j <= sp->NbEdges(); ++j) o.i(c.ix.of(sp->Edges(j))).i(c.ix.of(c.B.myEdgeFirstFace(sp->Edges(j))));
        if (off > 0) {
          for (int j = 1; j <= sp->NbEdges(); ++j) {
            TopoDS_Edge oe = sp->OffsetEdges(j);
            double f, la;
            if (oe.IsNull()) { o.i(-1); continue; }
            Curve3 cu = BRep_Tool::Curve(oe, f, la);
            o.i(oe.Orientation()).n(f).n(la);
            curve(o, cu);
          }
          return;
        }
        o.t([&](L &q) {
          c.B.PerformExtremity(sp);
          q.i(sp->FirstStatus()).i(sp->LastStatus()).i(sp->IsTangencyExtremity(true)).i(sp->IsTangencyExtremity(false));
        });
        o.t([&](L &q) {
          TopAbs_Orientation o1, o2;
          int ch;
          bool r = c.B.StripeOrientations(sp, o1, o2, ch);
          q.i(r).i(o1).i(o2).i(ch);
          for (int j = 1; j <= sp->NbEdges(); ++j) {
            HS a, d;
            c.B.ConexFaces(sp, j, a, d);
            surf(q, c.ix, a);
            surf(q, c.ix, d);
          }
        });
      });
    }
}

/// A common point on an edge at a fraction of its range; at the ends the vertex is set too.
static ChFiDS_CommonPoint onArc(const TopoDS_Edge &E, double t, const gp_Vec *v) {
  BRepAdaptor_Curve bc(E);
  double w = bc.FirstParameter() * (1 - t) + bc.LastParameter() * t;
  ChFiDS_CommonPoint cp;
  cp.SetArc(1.e-5, E, w, TopAbs_FORWARD);
  cp.SetPoint(bc.Value(w));
  if (v) cp.SetVector(*v);
  if (t == 0) cp.SetVertex(TopExp::FirstVertex(E));
  if (t == 1) cp.SetVertex(TopExp::LastVertex(E));
  return cp;
}
static void point(L &o, const Index &ix, const ChFiDS_CommonPoint &p) {
  o.n(p.Tolerance()).p(p.Point()).i(p.IsOnArc()).i(p.IsVertex()).i(p.HasVector());
  if (p.IsOnArc()) o.i(ix.of(p.Arc())).n(p.ParameterOnArc()).i(p.TransitionOnArc());
  if (p.IsVertex()) o.i(ix.of(p.Vertex()));
}

struct Side {
  HS s = new BRepAdaptor_Surface(), ref = new BRepAdaptor_Surface(), bis;
  HC2 hc, hcref = new BRepAdaptor_Curve2d();
  gp_Pnt2d pp, ppbis;
  double w = 0;
  bool recp = false, recs = false, recrst = false, obst = false;
};
static void startSol(L &o, Ctx &c, const occ::handle<ChFiDS_Spine> &sp, Side &s, const HSD &sd, bool first, bool decroch, const TopoDS_Vertex &vref) {
  bool r = c.B.StartSol(sp, s.s, s.pp, s.hc, s.w, sd, first, 1, s.ref, s.hcref, s.recp, s.recs, s.recrst, s.obst, s.bis, s.ppbis, decroch, vref);
  o.i(r);
  surf(o, c.ix, s.s);
  o.q(s.pp).n(s.w).i(s.recp).i(s.recs).i(s.recrst).i(s.obst);
  arc(o, c.ix, s.hc);
  surf(o, c.ix, s.ref);
  arc(o, c.ix, s.hcref);
  surf(o, c.ix, s.bis);
  if (!s.bis.IsNull()) o.q(s.ppbis);
}

/// What happens beside a point `E` of the border of the face `F`.
static void beside(L &l, Ctx &c, const TopoDS_Edge &E, const TopoDS_Face &F) {
  occ::handle<ChFiDS_Spine> sp = new ChFiDS_FilSpine(1.e-4);
  sp->SetEdges(forward(E));
  sp->Load();
  TopOpeBRepDS_DataStructure &ds = c.B.myDS->ChangeDS();
  double mid = 0.5 * (BRepAdaptor_Curve(E).FirstParameter() + BRepAdaptor_Curve(E).LastParameter());
  gp_Pnt pe;
  gp_Vec te;
  BRepAdaptor_Curve(E).D1(mid, pe, te);
  l.t([&](L &o) { TopoDS_Face v; o.i(IsG1(c.B.myEFMap, E, F, v)); o.i(c.ix.of(v)); });

  // The neighbor that a plane across the edge finds.
  l.t([&](L &o) {
    HS s = new BRepAdaptor_Surface(F);
    TopoDS_Face f = F, ff = F;
    ff.Orientation(TopAbs_FORWARD);
    double x, y;
    getCurveOnSurface(forward(E), ff)->Value(mid).Coord(x, y);
    occ::handle<GeomAdaptor_Surface> pl = new GeomAdaptor_Surface(new Geom_Plane(pe, te));
    o.i(BonVoisin(pe, s, f, pl, E, x, y, c.B.myEFMap, 1.e-4));
    surf(o, c.ix, s);
    o.n(x).n(y);
  });

  for (double t : {0.3, 0., 1.}) {
    for (int k = -1; k < 8; ++k) {
      gp_Vec v = k == 6 ? te : k == 7 ? te.Reversed() : k >= 0 ? VECS[k] : gp_Vec();
      ChFiDS_CommonPoint cp = onArc(E, t, k >= 0 ? &v : nullptr);
      l.t([&](L &o) { TopoDS_Face f; o.i(c.B.SearchFace(sp, cp, F, f)); o.i(c.ix.of(f)); });
      if (k == 1 || k == 2 || k == 4) continue;
      l.t([&](L &o) { o.i(isTangentToArc(cp, 0.1)); });
      l.t([&](L &o) {
        ChFiDS_CommonPoint q;
        q.SetPoint(gp_Pnt(1, 2, 3));
        ChangeTransition(cp, q, ds.AddShape(F), c.B.myDS);
        point(o, c.ix, q);
      });
      HSD sd = new ChFiDS_SurfData();
      sd->ChangeIndexOfS1(ds.AddShape(F));
      sd->ChangeVertexFirstOnS1() = cp;
      for (int j = 0; j < 4; ++j) {
        TopoDS_Vertex vref;
        if (j == 1) vref = TopExp::FirstVertex(E);
        l.t([&](L &o) {
          Side s;
          if (j == 2) s.ref->Initialize(F);
          startSol(o, c, sp, s, sd, true, j >= 2, vref);
          if (j > 1 || !s.obst) return;
          // Along the obstacle to its end, and over the vertex there. (A path cannot leave with a new edge at both.)
          for (double e : {0.6, 1.}) {
            HSD next = new ChFiDS_SurfData();
            next->ChangeIndexOfS1(ds.AddShape(s.s->Face()));
            next->ChangeVertexLastOnS1() = onArc(s.hc->Edge(), e, &v);
            o.t([&](L &q) { startSol(q, c, sp, s, next, false, false, vref); });
          }
        });
      }
    }
  }
  // A point inside the face, and the zone of an extension.
  l.t([&](L &o) {
    HSD sd = new ChFiDS_SurfData();
    sd->ChangeIndexOfS1(ds.AddShape(F));
    sd->Set2dPoints(gp_Pnt2d(1, 2), gp_Pnt2d(3, 4), gp_Pnt2d(5, 6), gp_Pnt2d(7, 8));
    Side s;
    startSol(o, c, sp, s, sd, false, false, TopoDS_Vertex());
    sd->ChangeInterferenceOnS1().ChangePCurveOnFace() = new Geom2d_Line(gp_Pnt2d(1, 1), gp_Dir2d(3, 4));
    sd->ChangeInterferenceOnS1().SetFirstParameter(2);
    sd->ChangeInterferenceOnS1().SetLastParameter(5);
    startSol(o, c, sp, s, sd, false, false, TopoDS_Vertex());
    sd->ChangeVertexFirstOnS1() = onArc(E, 0.3, &te);
    sd->ChangeVertexFirstOnS2() = onArc(E, 0.7, &te);
    startSol(o, c, sp, s, sd, true, false, TopoDS_Vertex());
  });
  l.t([&](L &o) {
    HSD sd = new ChFiDS_SurfData();
    sd->ChangeIndexOfS1(ds.AddShape(F));
    sd->ChangeVertexLastOnS1() = onArc(E, 0.3, nullptr);
    HS s = new BRepAdaptor_Surface(F);
    gp_Pnt2d p(9, 9);
    ChFi3d_BuildPlane(ds, s, p, sd, false, 1);
    surf(o, c.ix, s);
    o.q(p);
  });
}

static void numbers(oracle::Out &out, int nbLists);

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  oracle::Out out;
  out.begin("chfi3d_walk");
  for (auto &b : allBodies(false)) {
    if (small && b.name != "box" && b.name != "cylinder" && b.name != "half_sphere") continue;
    Ctx c(b);
    const ChFiDS_Map &EF = c.B.myEFMap, &VE = c.B.myVEMap;
    IMap es = sub(b.s, TopAbs_EDGE), fs = sub(b.s, TopAbs_FACE), vs = sub(b.s, TopAbs_VERTEX);
    L contours, borders, verts;
    for (int i = 1; i <= es.Extent(); ++i) {
      TopoDS_Edge E = TopoDS::Edge(es(i));
      if (BRep_Tool::Degenerated(E)) continue;
      TopoDS_Face F1, F2;
      ChFi3d_conexfaces(E, F1, F2, EF);
      L l, m;
      TopoDS_Vertex V[2];
      TopExp::Vertices(E, V[0], V[1]);
      for (auto &v : V) {
        if (v.IsNull()) continue;
        l.t([&](L &o) { o.i(TangentOnVertex(v, E, EF, 1.e-2)).i(TangentOnVertex(v, E, EF, 1.0)).i(TangentOnVertex(v, E, EF, 1.7)); });
        for (List::Iterator it(VE(v)); it.More(); it.Next())
          l.t([&](L &o) { o.i(c.B.FaceTangency(E, TopoDS::Edge(it.Value()), v)); });
      }
      l.t([&](L &o) { o.i(IsFree(E, EF)); });
      l.t([&](L &o) {
        occ::handle<ChFiDS_Spine> sp = new ChFiDS_FilSpine(1.e-4);
        sp->SetEdges(E);
        sp->Load();
        HSD sd = new ChFiDS_SurfData();
        sd->ChangeInterferenceOnS1().SetFirstParameter(0.25);
        sd->ChangeInterferenceOnS1().SetLastParameter(0.75);
        for (bool f : {true, false}) {
          gp_Pnt p;
          gp_Vec d;
          TgtKP(sd, sp, 1, f, p, d);
          o.p(p).v(d);
        }
      });
      l.t([&](L &o) {
        double f, la;
        Curve3 cu = BRep_Tool::Curve(E, f, la);
        ChFiDS_ElSpine els;
        els.SetCurve(cu);
        els.FirstParameter(f);
        els.LastParameter(la);
        Extrema_ExtPC ext;
        ext.Initialize(els, f, la, 1.e-7);
        for (double t : {0.1, 0.55, 0.9})
          for (double d : {0., 1.e-3, 0.5}) {
            gp_Pnt p = cu->Value(f * (1 - t) + la * t);
            p.Translate(gp_Vec(d, d, -d));
            double w = 0.5 * (f + la);
            o.i(Projection(ext, p, els, w, 1.e-4)).n(w);
          }
      });
      contour(l, c, E, F2);
      if (!F1.IsNull()) beside(m, c, E, F1);
      if (!F2.IsNull()) beside(m, c, E, F2);
      contours.raw(l.str());
      borders.raw(m.str());
    }
    for (int i = 1; i <= vs.Extent(); ++i) {
      TopoDS_Vertex v = TopoDS::Vertex(vs(i));
      L l;
      for (int j = 1; j <= fs.Extent(); ++j) {
        TopoDS_Face F = TopoDS::Face(fs(j));
        if (!sub(F, TopAbs_VERTEX).Contains(v)) continue;
        for (auto &d : VECS) {
          l.t([&](L &o) { o.i(IsInput(d, v, F)).i(IsInput(d.Reversed(), v, F)); });
          l.t([&](L &o) {
            ChFiDS_CommonPoint cp;
            cp.SetVertex(v);
            cp.SetVector(d);
            TopoDS_Face a, e;
            o.i(SearchFaceOnV(cp, F, VE, EF, a, e)).i(c.ix.of(a)).i(c.ix.of(e));
          });
        }
      }
      verts.raw(l.str());
    }
    out.case_("{\"name\":\"" + b.name + "\",\"brep\":" + jstr(b.text) + ",\"contours\":" + contours.str() + ",\"borders\":" + borders.str() + ",\"verts\":" + verts.str() + "}");
  }
  numbers(out, small ? 15 : 60);
  out.end();
}

/// ConcatCurves, and the functions that put surfaces into a stripe and take them out.
static void numbers(oracle::Out &out, int nbLists) {
  L cs;
  gp_Pnt P[5] = {{0, 0, 0}, {3, 0, 0}, {3, 4, 1}, {7, 4, 1}, {20, 0, 0}};
  Curve3 circ = new Geom_TrimmedCurve(new Geom_Circle(gp_Ax2(gp_Pnt(3, 2, 0), gp_Dir(1, 0, 0), gp_Dir(0, -1, 0)), 2), 0, 1.5);
  std::vector<Curve3> all = {GC_MakeSegment(P[0], P[1]).Value(), GC_MakeSegment(P[2], P[1]).Value(), GC_MakeSegment(P[2], P[3]).Value(),
                             GC_MakeSegment(P[4], gp_Pnt(20, 5, 5)).Value(), circ};
  for (int turn = 0; turn < 5; ++turn)
    for (int n = 1; n <= 5; ++n)
      cs.t([&](L &o) {
        NCollection_Sequence<Curve3> in, res;
        for (int i = 0; i < n; ++i) in.Append(all[(turn + 2 * i) % 5]);
        ConcatCurves(in, res);
        o.i(res.Length());
        for (int i = 1; i <= res.Length(); ++i) curve(o, res(i));
      });

  L lists;
  oracle::Rng rng(20261225);
  for (int k = 0; k < nbLists; ++k) {
    occ::handle<ChFiDS_Stripe> st = new ChFiDS_Stripe();
    st->ChangeSetOfSurfData() = new NCollection_HSequence<HSD>();
    std::vector<HSD> sds = {HSD()};
    L ops, res;
    auto dump = [&] {
      L o;
      for (auto &x : st->SetOfSurfData()->Sequence())
        for (size_t i = 1; i < sds.size(); ++i)
          if (sds[i] == x) {
            const ChFiDS_FaceInterference &f1 = x->InterferenceOnS1(), &f2 = x->InterferenceOnS2();
            o.i((int)i).i(x->IndexOfS1()).i(x->IndexOfS2()).n(f1.FirstParameter()).n(f1.LastParameter()).n(f2.FirstParameter()).n(f2.LastParameter());
            o.i(f1.LineIndex()).i(f2.LineIndex()).p(x->VertexFirstOnS1().Point()).p(x->VertexLastOnS2().Point());
          }
      res.raw(o.str());
    };
    for (int j = 0; j < 12; ++j) {
      int op = (int)rng.uniform(0, 5), n = st->SetOfSurfData()->Length();
      auto pick = [&] { // 0 is the null handle
        int i = (int)rng.uniform(0, n + 1);
        if (i == 0) return 0;
        for (size_t q = 1; q < sds.size(); ++q)
          if (sds[q] == st->SetOfSurfData()->Value(i)) return (int)q;
        return 0;
      };
      if (op < 3) {
        HSD sd = new ChFiDS_SurfData();
        int q = (int)sds.size();
        sd->ChangeIndexOfS1(q);
        sd->ChangeIndexOfS2(100 + q);
        for (int s = 1; s <= 2; ++s) {
          sd->ChangeInterference(s).SetFirstParameter(q + 0.25 * s);
          sd->ChangeInterference(s).SetLastParameter(q + 0.25 * s + 0.1);
          sd->ChangeInterference(s).SetLineIndex(q * 10 + s);
        }
        if (q % 2) {
          sd->ChangeVertexFirstOnS1().SetArc(0.1, TopoDS_Edge(), 1, TopAbs_FORWARD);
          sd->ChangeVertexLastOnS2().SetArc(0.1, TopoDS_Edge(), 1, TopAbs_FORWARD);
        }
        sds.push_back(sd);
        int r = pick();
        ops.i(op % 2).i(r).i(q);
        if (op % 2) InsertAfter(st, sds[r], sd);
        else InsertBefore(st, sds[r], sd);
      } else if (op == 3 && n > 0) {
        // Two surfaces in the order of the sequence.
        int a = (int)rng.uniform(0, n + 1), z = a + 1 + (int)rng.uniform(0, n + 1 - a);
        auto id = [&](int i) {
          if (i < 1 || i > n) return 0;
          for (size_t q = 1; q < sds.size(); ++q)
            if (sds[q] == st->SetOfSurfData()->Value(i)) return (int)q;
          return 0;
        };
        ops.i(2).i(id(a)).i(id(z));
        RemoveSD(st, sds[id(a)], sds[id(z)]);
      } else if (op == 4 && n > 0) {
        bool first = rng.uniform(0, 1) < 0.5;
        int ons = rng.uniform(0, 1) < 0.5 ? 1 : 2, intf = 7, intl = 8;
        HSD sd = first ? st->SetOfSurfData()->First() : st->SetOfSurfData()->Last();
        ChFiDS_CommonPoint ref;
        ref.SetPoint(gp_Pnt(j, k, 5));
        ops.i(3).i(first).i(ons).i(j);
        ChFi3d_Purge(st, sd, ref, first, ons, intf, intl);
        ops.i(intf).i(intl);
      } else {
        continue;
      }
      dump();
    }
    lists.raw("[" + ops.str() + "," + res.str() + "]");
  }
  Bnd_Box bx;
  bx.Add(gp_Pnt(1, 2, 3));
  bx.Add(gp_Pnt(4, 6, 3.5));
  L d;
  d.n(ChFi3d_BoxDiag(bx));
  bx.Enlarge(0.25);
  d.n(ChFi3d_BoxDiag(bx));
  d.t([&](L &o) { o.n(ChFi3d_BoxDiag(Bnd_Box())); });
  out.case_("{\"name\":\"numbers\",\"concat\":" + cs.str() + ",\"lists\":" + lists.str() + ",\"diag\":" + d.str() + "}");
}
