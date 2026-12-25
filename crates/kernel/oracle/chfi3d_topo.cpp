// ChFi3d.cxx and the functions of ChFi3d_Builder_0.cxx that look at edges, faces and vertices, on every edge, face and
// vertex of every body. `chfi3d_topo small` writes the golden of the repository.
#include "chfi3d_common.hxx"

#include <BRepAdaptor_Curve2d.hxx>
#include <BRepBlend_Extremity.hxx>
#include <BRepTopAdaptor_HVertex.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <IntSurf_Transition.hxx>

using namespace cf;

static ChFiDS_Map mapOf(const TopoDS_Shape &s, TopAbs_ShapeEnum a, TopAbs_ShapeEnum b) {
  ChFiDS_Map m;
  m.Fill(s, a, b);
  return m;
}
static IMap sub(const TopoDS_Shape &s, TopAbs_ShapeEnum t) {
  IMap m;
  TopExp::MapShapes(s, t, m);
  return m;
}
static occ::handle<ChFiDS_Stripe> stripeOf(const TopoDS_Edge &e, int nbSurf) {
  occ::handle<ChFiDS_FilSpine> sp = new ChFiDS_FilSpine(1.e-4);
  sp->SetEdges(e);
  sp->Load();
  occ::handle<ChFiDS_Stripe> st = new ChFiDS_Stripe();
  st->ChangeSpine() = sp;
  if (nbSurf >= 0) {
    st->ChangeSetOfSurfData() = new NCollection_HSequence<occ::handle<ChFiDS_SurfData>>();
    for (int i = 0; i < nbSurf; ++i) st->ChangeSetOfSurfData()->Append(new ChFiDS_SurfData());
  }
  return st;
}

/// The ends of a walk on a face: beside an edge, in a vertex, free.
static void ends(L &l, const TopoDS_Face &F, const Index &ix) {
  Surf S = BRep_Tool::Surface(F);
  int n = 0;
  for (TopExp_Explorer x(F, TopAbs_EDGE); x.More() && n < 3; x.Next()) {
    TopoDS_Edge E = TopoDS::Edge(x.Current());
    if (BRep_Tool::Degenerated(E)) continue;
    ++n;
    double f, t;
    Curve2 pc = BRep_Tool::CurveOnSurface(E, F, f, t);
    for (int k = 0; k < 6; ++k) {
      double w = k == 0 ? f + (t - f) * .4 : k == 1 ? f + (t - f) * 1e-6 : k == 2 ? t - (t - f) * 1e-6 : f;
      gp_Pnt2d q = pc->Value(w);
      gp_Pnt p = S->Value(q.X(), q.Y());
      occ::handle<Adaptor2d_Curve2d> arc = new BRepAdaptor_Curve2d(E, F);
      if (k == 5) arc = new Geom2dAdaptor_Curve(pc, f, t);
      BRepBlend_Extremity e(p, q.X(), q.Y(), 0.37, 2e-5);
      if (k == 3) e.SetVertex(new BRepTopAdaptor_HVertex(TopExp::FirstVertex(E), occ::handle<BRepAdaptor_Curve2d>(new BRepAdaptor_Curve2d(E, F))));
      if (k != 4) {
        IntSurf_Transition tl(false, IntSurf_In), ta(false, IntSurf_Out);
        e.AddArc(arc, w, tl, ta);
      }
      if (k != 2) e.SetTangent(gp_Vec(1, -2, 3));
      for (int m = 0; m < 4; ++m)
        l.t([&](L &o) {
          ChFiDS_CommonPoint c;
          c.SetTolerance(1e-6);
          ChFi3d_FilCommonPoint(e, IntSurf_TypeTrans(m), m % 2 != k % 2, c, m == 3 ? 1e-2 : 1e-4);
          o.p(c.Point()).n(c.Tolerance()).n(c.Parameter()).i(c.IsVertex()).i(c.IsOnArc()).i(c.HasVector());
          if (c.IsVertex()) o.i(ix.of(c.Vertex()));
          if (c.IsOnArc()) o.i(ix.of(c.Arc())).n(c.ParameterOnArc()).i(c.TransitionOnArc());
          if (c.HasVector()) o.v(c.Vector());
        });
    }
  }
}

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  oracle::Out out;
  out.begin("chfi3d_topo");
  for (auto &b : allBodies(small)) {
    Index ix(b.s);
    ChFiDS_Map EF = mapOf(b.s, TopAbs_EDGE, TopAbs_FACE), VE = mapOf(b.s, TopAbs_VERTEX, TopAbs_EDGE);
    ChFiDS_Map VF = mapOf(b.s, TopAbs_VERTEX, TopAbs_FACE);
    ChFiDS_Map ESo = mapOf(b.s, TopAbs_EDGE, TopAbs_SOLID), ESh = mapOf(b.s, TopAbs_EDGE, TopAbs_SHELL);
    IMap es = sub(b.s, TopAbs_EDGE), fs = sub(b.s, TopAbs_FACE), vs = sub(b.s, TopAbs_VERTEX);

    L edges;
    for (int i = 1; i <= es.Extent(); ++i) {
      TopoDS_Edge E = TopoDS::Edge(es(i));
      L l;
      TopoDS_Face F1, F2;
      l.t([&](L &o) { ChFi3d_conexfaces(E, F1, F2, EF); o.i(ix.of(F1)).i(ix.of(F2)); });
      l.t([&](L &o) { TopoDS_Face a, c; ChFi3d_edge_common_faces(EF(E), a, c); o.i(ix.of(a)).i(ix.of(c)); });
      l.t([&](L &o) {
        TopoDS_Face a, c;
        ChFi3d_edge_common_faces(EF(E), a, c);
        if (BRep_Tool::Degenerated(E) || a.IsSame(c)) return;
        TopAbs_Orientation o1, o2;
        int k = ChFi3d::ConcaveSide(BRepAdaptor_Surface(a), BRepAdaptor_Surface(c), E, o1, o2);
        o.i(k).i(o1).i(o2).i(ChFi3d::DefineConnectType(E, a, c, 1.e-3, true));
        o.i(ChFi3d::IsTangentFaces(E, a, c, GeomAbs_G1)).i(ChFi3d::IsTangentFaces(E, a, c, GeomAbs_G2));
      });
      l.t([&](L &o) { TopoDS_Face f; ChFi3d_cherche_face1(EF(E), F1, f); o.i(ix.of(f)); });
      if (!F1.IsNull()) l.t([&](L &o) { o.i(ChFi3d_IsPseudoSeam(E, F1)); });
      if (BRep_Tool::Degenerated(E)) { edges.raw(l.str()); continue; }
      if (!F2.IsNull()) {
        for (int k = 0; k < 4; ++k) {
          TopoDS_Edge e = E;
          TopoDS_Face f1 = F1, f2 = F2;
          if (k == 1) e.Reverse();
          if (k == 2) f1.Reverse();
          if (k == 3) std::swap(f1, f2);
          l.t([&](L &o) {
            BRepAdaptor_Surface s1(f1), s2(f2);
            TopAbs_Orientation o1, o2;
            int c = ChFi3d::ConcaveSide(s1, s2, e, o1, o2);
            o.i(c).i(o1).i(o2);
          });
          l.t([&](L &o) { o.i(ChFi3d::DefineConnectType(e, f1, f2, 1.e-3, true)).i(ChFi3d::DefineConnectType(e, f1, f2, 0.6, false)); });
        }
        l.t([&](L &o) { o.i(ChFi3d::IsTangentFaces(E, F1, F2, GeomAbs_G1)); });
        l.t([&](L &o) { o.i(ChFi3d::IsTangentFaces(E, F1, F2, GeomAbs_G2)); });
        l.t([&](L &o) { o.i(ChFi3d::IsTangentFaces(E, F1, F2, GeomAbs_C2)); });
        l.t([&](L &o) { o.i(ChFi3d_evalconti(E, F1, F2)); });
        l.t([&](L &o) {
          occ::handle<ChFiDS_FilSpine> sp = new ChFiDS_FilSpine(1.e-4);
          sp->SetEdges(E);
          sp->Load();
          sp->SetRadius(1.0);
          BRepAdaptor_Surface s1(F1), s2(F2);
          o.i(ChFi3d_KParticular(sp, 1, s1, s2)).i(ChFi3d_KParticular(sp, 1, s2, s1));
          sp->SetRadius(gp_XY(sp->LastParameter() * 0.5, 2.0), 1);
          o.i(ChFi3d_KParticular(sp, 1, s1, s2));
        });
      }
      // Without a shell OCCT reads the first shape of an empty list.
      if (ESh.Contains(E) && !ESh(E).IsEmpty()) l.t([&](L &o) {
        TopOpeBRepDS_DataStructure d;
        d.AddShape(b.s);
        o.i(ChFi3d_SolidIndex(stripeOf(E, 0)->Spine(), d, ESo, ESh));
        o.i(d.NbShapes()).i(ix.of(d.Shape(d.NbShapes())));
      });
      // The vertices of the edge, and another one.
      TopoDS_Vertex V[3];
      TopExp::Vertices(E, V[0], V[1]);
      for (int k = 1; k <= vs.Extent(); ++k)
        if (!vs(k).IsSame(V[0]) && !vs(k).IsSame(V[1])) { V[2] = TopoDS::Vertex(vs(k)); break; }
      for (int k = 0; k < 3; ++k) {
        if (V[k].IsNull()) continue;
        for (int nb : {-1, 3})
          l.t([&](L &o) { int sens = 7; int r = ChFi3d_IndexOfSurfData(V[k], stripeOf(E, nb), sens); o.i(r).i(sens); });
        l.t([&](L &o) { int sens = 7; TopoDS_Edge r = ChFi3d_EdgeFromV1(V[k], stripeOf(E, 0), sens); o.i(ix.of(r)).i(sens); });
      }
      edges.raw(l.str());
    }

    L faces;
    for (int i = 1; i <= fs.Extent(); ++i) {
      TopoDS_Face F = TopoDS::Face(fs(i));
      L l;
      l.t([&](L &o) { bool c; TopoDS_Edge e; ChFi3d_Couture(F, c, e); o.i(c).i(ix.of(e)); });
      ends(l, F, ix);
      IMap fv = sub(F, TopAbs_VERTEX), fe = sub(F, TopAbs_EDGE);
      for (int k = 1; k <= fv.Extent(); ++k) {
        TopoDS_Vertex v = TopoDS::Vertex(fv(k));
        l.t([&](L &o) { bool c; TopoDS_Edge e; ChFi3d_CoutureOnVertex(F, v, c, e); o.i(c).i(ix.of(e)); });
        for (int j = 1; j <= fe.Extent(); ++j) {
          TopoDS_Edge E1 = TopoDS::Edge(fe(j));
          l.t([&](L &o) { TopoDS_Edge e; TopoDS_Vertex w; ChFi3d_cherche_element(v, E1, F, e, w); o.i(ix.of(e)).i(ix.of(w)); });
          l.t([&](L &o) {
            NCollection_Array1<TopoDS_Shape> a(0, 1);
            a(0) = E1;
            a(1) = fe(j % fe.Extent() + 1);
            TopoDS_Edge e;
            TopoDS_Vertex w;
            ChFi3d_cherche_edge(v, a, F, e, w);
            o.i(ix.of(e)).i(ix.of(w));
          });
        }
      }
      faces.raw(l.str());
    }

    L verts;
    for (int i = 1; i <= vs.Extent(); ++i) {
      TopoDS_Vertex v = TopoDS::Vertex(vs(i));
      L l;
      l.t([&](L &o) { o.i(ChFi3d_nbface(VF(v))); });
      l.t([&](L &o) { o.i(ChFi3d_NbNotDegeneratedEdges(v, VE)).i(ChFi3d_NumberOfEdges(v, VE)); });
      l.t([&](L &o) { o.i(ChFi3d_NbSharpEdges(v, VE, EF)).i(ChFi3d_NumberOfSharpEdges(v, VE, EF)); });
      l.t([&](L &o) {
        bool f;
        TopoDS_Edge a, c;
        ChFi3d_ChercheBordsLibres(VE, v, f, a, c);
        o.i(f).i(ix.of(a)).i(ix.of(c));
      });
      std::vector<TopoDS_Edge> at;
      for (List::Iterator it(VE(v)); it.More(); it.Next()) {
        TopoDS_Edge e = TopoDS::Edge(it.Value());
        bool there = BRep_Tool::Degenerated(e);
        for (auto &x : at) there = there || x.IsSame(e);
        if (!there) at.push_back(e);
      }
      for (auto &x : at)
        for (auto &y : at) {
          l.t([&](L &o) { o.n(ChFi3d_AngleEdge(v, x, y)); });
          l.t([&](L &o) { TopoDS_Vertex w; bool f; ChFi3d_cherche_vertex(x, y, w, f); o.i(f).i(ix.of(w)); });
        }
      if (at.size() >= 3) l.t([&](L &o) { o.i(ChFi3d_EdgeState(at.data(), EF)); });
      verts.raw(l.str());
    }
    out.case_("{\"name\":\"" + b.name + "\",\"brep\":" + jstr(b.text) + ",\"edges\":" + edges.str() + ",\"faces\":" + faces.str() + ",\"verts\":" + verts.str() + "}");
  }

  // The functions of numbers alone.
  L nx;
  TopAbs_Orientation os[2] = {TopAbs_FORWARD, TopAbs_REVERSED};
  for (auto a : os) for (auto c : os) for (auto d : os) for (auto e : os) {
    for (int ch : {-8, -7, -4, -1, 1, 2, 3, 4, 5, 6, 7, 8}) {
      TopAbs_Orientation o1 = a, o2 = c;
      int r = ChFi3d::NextSide(o1, o2, d, e, ch);
      nx.i(r).i(o1).i(o2);
    }
    TopAbs_Orientation o = a;
    ChFi3d::NextSide(o, c, d);
    nx.i(o);
    for (auto g : os) nx.i(ChFi3d::SameSide(a, c, d, e, g));
  }
  out.case_("{\"name\":\"sides\",\"r\":" + nx.str() + "}");
  out.end();
}
