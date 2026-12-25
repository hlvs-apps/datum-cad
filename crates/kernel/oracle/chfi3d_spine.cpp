// ChFi3d_PerformElSpine, ChFi3d_IsSmooth and ChFi3d_ApproxByC2 on the smooth contours of all bodies.
// `chfi3d_spine small` writes the golden of the repository.
#include "chfi3d_common.hxx"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Elips.hxx>

using namespace cf;

static TopoDS_Edge oriented(const TopoDS_Edge &e, bool from, const TopoDS_Vertex &v) {
  // The edge so that it starts (or ends) in the vertex.
  TopoDS_Vertex a, b;
  TopExp::Vertices(e, a, b);
  bool fwd = from ? a.IsSame(v) : b.IsSame(v);
  return TopoDS::Edge(e.Oriented(fwd ? TopAbs_FORWARD : TopAbs_REVERSED));
}
static gp_Vec tangent(const TopoDS_Edge &e, bool atEnd) {
  BRepAdaptor_Curve c(e);
  bool rev = e.Orientation() == TopAbs_REVERSED;
  gp_Pnt p;
  gp_Vec d;
  c.D1(atEnd != rev ? c.LastParameter() : c.FirstParameter(), p, d);
  if (d.Magnitude() > 1e-12) d.Normalize();
  return rev ? d.Reversed() : d;
}

struct Contour {
  std::vector<TopoDS_Edge> es;
  bool closed = false;
};

/// The edges that go on smoothly from the end of an edge.
static Contour chain(const TopoDS_Edge &start, const ChFiDS_Map &VE) {
  Contour c;
  c.es.push_back(start);
  TopoDS_Vertex first = TopExp::FirstVertex(start, true);
  for (int guard = 0; guard < 50; ++guard) {
    TopoDS_Vertex v = TopExp::LastVertex(c.es.back(), true);
    gp_Vec t = tangent(c.es.back(), true);
    if (v.IsSame(first)) {
      c.closed = t.Dot(tangent(c.es.front(), false)) > 1 - 1e-6;
      return c;
    }
    bool found = false;
    for (List::Iterator it(VE(v)); it.More() && !found; it.Next()) {
      TopoDS_Edge e = TopoDS::Edge(it.Value());
      if (BRep_Tool::Degenerated(e)) continue;
      bool used = false;
      for (auto &x : c.es) used = used || x.IsSame(e);
      if (used) continue;
      e = oriented(e, true, v);
      if (t.Dot(tangent(e, false)) > 1 - 1e-6) { c.es.push_back(e); found = true; }
    }
    if (!found) return c;
  }
  return c;
}

static occ::handle<ChFiDS_Spine> spineOf(const Contour &c) {
  occ::handle<ChFiDS_Spine> sp = new ChFiDS_Spine(1.e-4);
  for (auto &e : c.es) { sp->SetEdges(e); sp->SetOffsetEdges(e); }
  if (c.closed) { sp->SetFirstStatus(ChFiDS_Closed); sp->SetLastStatus(ChFiDS_Closed); }
  sp->Load();
  return sp;
}

static void one(L &r, const Contour &c, const Index &ix, bool small) {
  std::vector<int> ids;
  for (auto &e : c.es) ids.push_back(ix.of(e));
  L l;
  l.raw(iarr(ids)).i(c.closed);
  L runs;
  double f = 0, len = 0;
  try {
    occ::handle<ChFiDS_Spine> sp = spineOf(c);
    f = sp->FirstParameter();
    len = sp->LastParameter() - f;
  } catch (const Standard_Failure &) {
    return;
  }
  struct Range { double a, b; bool per; GeomAbs_Shape cont; bool off; };
  std::vector<Range> rs = {{0, 1, c.closed, GeomAbs_C1, false}, {0, 1, c.closed, GeomAbs_C3, true}, {.3, .7, false, GeomAbs_C1, false}};
  if (c.closed) {
    rs.push_back({.4, 1.2, false, GeomAbs_C1, false});
  } else {
    rs.push_back({-.2, 1.3, false, GeomAbs_C1, false});
    rs.push_back({-.05, .8, false, GeomAbs_C3, false});
    rs.push_back({-.4, -.1, false, GeomAbs_C1, false});
    rs.push_back({1.05, 1.5, false, GeomAbs_C1, false});
  }
  if (small) rs.erase(rs.begin() + 1);
  for (auto &g : rs) {
    runs.t([&](L &o) {
      occ::handle<ChFiDS_Spine> sp = spineOf(c);
      double wf = f + g.a * len, wl = f + g.b * len;
      if (!c.closed) {
        if (g.a < 0) { sp->SetFirstParameter(wf); sp->SetFirstTgt(f); }
        if (g.b > 1) { sp->SetLastParameter(wl); sp->SetLastTgt(f + len); }
      }
      occ::handle<ChFiDS_ElSpine> es = new ChFiDS_ElSpine();
      es->FirstParameter(wf);
      es->LastParameter(wl);
      es->SetPeriodic(g.per);
      gp_Pnt p;
      gp_Vec v;
      sp->D1(wf, p, v);
      es->SetFirstPointAndTgt(p, v);
      sp->D1(wl, p, v);
      es->SetLastPointAndTgt(p, v);
      ChFi3d_PerformElSpine(es, sp, g.cont, 1.e-4, g.off);
      o.n(es->FirstParameter()).n(es->LastParameter()).i(es->NbVertices());
      for (int k = 1; k <= es->NbVertices(); ++k) o.p(es->VertexWithTangent(k).Location()).v(gp_Vec(es->VertexWithTangent(k).Direction()));
      GeomAdaptor_Curve gc;
      if (es->GetType() == GeomAbs_Line) curve(o, new Geom_Line(es->Line()));
      else if (es->GetType() == GeomAbs_BSplineCurve) curve(o, es->BSpline());
      else o.i(es->GetType());
    });
  }
  l.raw(runs.str());
  r.raw(l.str());
}

/// Contours that are no edges of a body: the stadium, the circle and the ellipse of OCCT's own test, a wave with a jump
/// in the curvature, a corner that is not quite smooth.
static TopoDS_Shape wires() {
  BRep_Builder B;
  TopoDS_Compound c;
  B.MakeCompound(c);
  auto add = [&](const std::vector<TopoDS_Edge> &es) {
    BRepBuilderAPI_MakeWire w;
    for (auto &e : es) w.Add(e);
    B.Add(c, w.Wire());
  };
  for (double s : {1.0, 1.0e4}) {
    double r = 10 * s, l = 50 * s;
    gp_Pnt p1(0, r, 0), p2(l, r, 0), p3(l, -r, 0), p4(0, -r, 0);
    add({BRepBuilderAPI_MakeEdge(p1, p2), BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(p2, gp_Pnt(l + r, 0, 0), p3).Value()),
         BRepBuilderAPI_MakeEdge(p3, p4), BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(p4, gp_Pnt(-r, 0, 0), p1).Value())});
    gp_Elips e(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 30 * s, 20 * s);
    add({BRepBuilderAPI_MakeEdge(e, 0, M_PI), BRepBuilderAPI_MakeEdge(e, M_PI, 2 * M_PI)});
  }
  gp_Circ k(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 20.0);
  add({BRepBuilderAPI_MakeEdge(k, 0, .5 * M_PI), BRepBuilderAPI_MakeEdge(k, .5 * M_PI, M_PI), BRepBuilderAPI_MakeEdge(k, M_PI, 1.5 * M_PI), BRepBuilderAPI_MakeEdge(k, 1.5 * M_PI, 2 * M_PI)});
  oracle::Rng rng(7);
  for (int n = 0; n < 6; ++n) {
    int np = 5 + n;
    NCollection_Array1<gp_Pnt> p(1, np);
    NCollection_Array1<double> w(1, np);
    for (int i = 1; i <= np; ++i) {
      p(i) = gp_Pnt(i * 3 + rng.uniform(-1, 1), rng.uniform(-3, 3), rng.uniform(-3, 3));
      w(i) = rng.uniform(.5, 2);
    }
    int deg = 2 + n % 3, in = np - deg - 1;
    NCollection_Array1<double> kn(1, 2 + in);
    NCollection_Array1<int> mu(1, 2 + in);
    for (int i = 1; i <= 2 + in; ++i) { kn(i) = i * 1.5; mu(i) = 1; }
    mu(1) = mu(2 + in) = deg + 1;
    Curve3 b;
    if (n % 2) b = new Geom_BSplineCurve(p, w, kn, mu, deg);
    else b = new Geom_BSplineCurve(p, kn, mu, deg);
    TopoDS_Edge e1 = BRepBuilderAPI_MakeEdge(b);
    gp_Pnt q;
    gp_Vec d;
    b->D1(b->LastParameter(), q, d);
    d.Normalize();
    TopoDS_Edge e2 = BRepBuilderAPI_MakeEdge(TopExp::LastVertex(e1), BRepBuilderAPI_MakeVertex(q.Translated(d * 8.)).Vertex());
    add({e1, e2});
  }
  return c;
}

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  std::vector<Body> bs = allBodies(small);
  Body w;
  w.name = "wires";
  w.s = roundTrip(wires(), w.text);
  bs.push_back(w);
  oracle::Out out;
  out.begin("chfi3d_spine");
  for (auto &b : bs) {
    Index ix(b.s);
    ChFiDS_Map VE;
    VE.Fill(b.s, TopAbs_VERTEX, TopAbs_EDGE);
    IMap es;
    TopExp::MapShapes(b.s, TopAbs_EDGE, es);
    L r, sm;
    int nb = 0;
    for (int i = 1; i <= es.Extent(); ++i) {
      TopoDS_Edge E = TopoDS::Edge(es(i));
      if (BRep_Tool::Degenerated(E)) continue;
      if (small && ++nb > (b.name == "wires" ? 11 : 1)) break;
      for (auto o : {TopAbs_FORWARD, TopAbs_REVERSED}) {
        TopoDS_Edge e = TopoDS::Edge(E.Oriented(o));
        Contour alone;
        alone.es.push_back(e);
        Contour ch = chain(e, VE);
        if (ch.es.size() > 1 || ch.closed) one(r, ch, ix, small);
        if (ch.es.size() == 1 ? !ch.closed : !small) one(r, alone, ix, small);
        if (small) break;
      }
      double f, l;
      Curve3 c = BRep_Tool::Curve(E, f, l);
      Curve3 t = new Geom_TrimmedCurve(c, f, l);
      sm.t([&](L &o) { o.i(ChFi3d_IsSmooth(t)); curve(o, ChFi3d_ApproxByC2(t)); });
    }
    out.case_("{\"name\":\"" + b.name + "\",\"brep\":" + jstr(b.text) + ",\"contours\":" + r.str() + ",\"smooth\":" + sm.str() + "}");
  }
  out.end();
}
