// ChFiDS_FilSpine and ChFiDS_ChamfSpine on chains of edges: lengths, points and derivatives with and without tangent
// ends, the search for edges and parameters, and the laws of radii set on edges, vertices and at parameters.
#include "blend_common.hxx"
#include <ChFiDS_FilSpine.hxx>
#include <Law_Composite.hxx>
#include <Standard_Failure.hxx>
#include <gp_XY.hxx>

using namespace blend;

/// The upper loop of a plate with round corners, one spline side and a taper: lines, arcs and a B-spline that join smoothly.
static TopoDS_Shape track() {
  BRepBuilderAPI_MakeWire w;
  auto line = [&](double a, double b, double c, double d) { w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(a, b, 0), gp_Pnt(c, d, 0)).Edge()); };
  auto arc = [&](double x, double y, double r, double a, double b) {
    w.Add(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(x, y, 0), gp_Dir(0, 0, 1)), r), a, b).Edge());
  };
  line(3, 0, 17, 0);
  arc(17, 3, 3, -M_PI / 2, 0);
  line(20, 3, 20, 8);
  arc(18, 8, 2, 0, M_PI / 2);
  occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, 4);
  p->SetValue(1, gp_Pnt(18, 10, 0)); p->SetValue(2, gp_Pnt(13, 11, 0)); p->SetValue(3, gp_Pnt(8, 9.5, 0)); p->SetValue(4, gp_Pnt(3, 10, 0));
  GeomAPI_Interpolate it(p, false, 1e-7);
  it.Load(gp_Vec(-1, 0, 0), gp_Vec(-1, 0, 0));
  it.Perform();
  w.Add(BRepBuilderAPI_MakeEdge(it.Curve()).Edge());
  arc(3, 7, 3, M_PI / 2, M_PI);
  line(0, 7, 0, 3);
  arc(3, 3, 3, M_PI, 1.5 * M_PI);
  return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w.Wire()).Face(), gp_Vec(0, 0, 4)).Shape();
}

struct Num {
  std::vector<double> v;
  void operator()(double x) { v.push_back(x); }
  void operator()(const gp_Pnt& p) { add(v, p); }
  void operator()(const gp_Vec& p) { add(v, p); }
};

int main(int argc, char** argv) {
  int nb = argc > 1 ? std::atoi(argv[1]) : 400;
  oracle::Out out;
  out.begin("blend_spine");
  Written w = asWritten(track());
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(w.shape, TopAbs_EDGE, edges);
  // The loop on the top: edges with both ends at z = 4, in the order of the chain.
  std::vector<int> loop;
  for (int i = 1; i <= edges.Extent(); i++) {
    TopoDS_Vertex a, b;
    TopExp::Vertices(TopoDS::Edge(edges(i)), a, b);
    if (BRep_Tool::Pnt(a).Z() > 3.9 && BRep_Tool::Pnt(b).Z() > 3.9) loop.push_back(i);
  }
  std::vector<int> chain{loop[0]};
  std::vector<bool> reversed{false};
  TopoDS_Vertex end = TopExp::LastVertex(TopoDS::Edge(edges(loop[0]).Oriented(TopAbs_FORWARD)));
  while (chain.size() < loop.size()) {
    bool found = false;
    for (int i : loop) {
      if (std::find(chain.begin(), chain.end(), i) != chain.end()) continue;
      TopoDS_Edge e = TopoDS::Edge(edges(i).Oriented(TopAbs_FORWARD));
      if (TopExp::FirstVertex(e).IsSame(end)) { chain.push_back(i); reversed.push_back(false); end = TopExp::LastVertex(e); found = true; break; }
      if (TopExp::LastVertex(e).IsSame(end)) { chain.push_back(i); reversed.push_back(true); end = TopExp::FirstVertex(e); found = true; break; }
    }
    if (!found) break;
  }
  std::string cs = "[", rs = "[";
  for (size_t i = 0; i < chain.size(); i++) {
    cs += (i ? "," : "") + std::to_string(chain[i]);
    rs += (i ? "," : "") + std::string(reversed[i] ? "true" : "false");
  }
  out.case_("{\"kind\":\"solid\",\"brep\":" + brep(w) + ",\"chain\":" + cs + "],\"reversed\":" + rs + "]}");
  int n = (int)chain.size();
  oracle::Rng rng(20261225);
  for (int c = 0; c < nb; c++) {
    bool closed = c % 4 == 0;
    int from = closed ? 0 : (int)(rng.next() % n), count = closed ? n : 1 + (int)(rng.next() % (n - 1));
    bool flip = rng.next() % 2;
    std::vector<double> script{(double)closed, (double)from, (double)count, (double)flip};
    std::vector<std::pair<int, bool>> used;
    for (int i = 0; i < count; i++) { int k = (from + i) % n; used.push_back({chain[k], reversed[k]}); }
    if (flip) {
      std::reverse(used.begin(), used.end());
      for (auto& u : used) u.second = !u.second;
    }
    occ::handle<ChFiDS_FilSpine> sp = new ChFiDS_FilSpine(1.e-4);
    for (auto& u : used) sp->SetEdges(TopoDS::Edge(edges(u.first).Oriented(u.second ? TopAbs_REVERSED : TopAbs_FORWARD)));
    if (closed) { sp->SetFirstStatus(ChFiDS_Closed); sp->SetLastStatus(ChFiDS_Closed); }
    sp->Load();
    Num z;
    double total = sp->LastParameter();
    z(sp->FirstParameter());
    z(total);
    for (int i = 1; i <= count; i++) { z(sp->FirstParameter(i)); z(sp->LastParameter(i)); z(sp->Length(i)); }
    std::string s = "{\"kind\":\"spine\"";
    // Ends that go on along the tangent, or a longer range.
    double ext = closed ? 0 : rng.uniform(0, 2);
    script.push_back(ext);
    if (!closed && ext > 0.5) {
      double a = rng.uniform(-0.1, 0.3) * sp->Length(1), b = total - rng.uniform(-0.1, 0.3) * sp->Length(count);
      script.push_back(a);
      script.push_back(b);
      sp->SetFirstTgt(a);
      sp->SetLastTgt(b);
      sp->SetFirstParameter(-ext);
      sp->SetLastParameter(total + ext);
    }
    double ref = rng.uniform(0, total);
    script.push_back(ref);
    if (c % 3 == 0) sp->SetReference(ref);
    if (c % 3 == 1) sp->SetReference(1 + (int)(ref) % count);
    for (int k = 0; k < 6; k++) {
      double u = rng.uniform(sp->FirstParameter() - 0.5, sp->LastParameter() + 0.5);
      if (k == 5) u = sp->LastParameter(1 + (int)(rng.next() % count));
      script.push_back(u);
      gp_Pnt p;
      gp_Vec v1, v2;
      z(sp->Index(u, true));
      z(sp->Index(u, false));
      z(sp->Value(u));
      sp->D1(u, p, v1);
      z(p); z(v1);
      sp->D2(u, p, v1, v2);
      z(p); z(v1); z(v2);
      if (u > 0 && u < total) {
        double q, q2;
        sp->Parameter(u, q, true);
        sp->Parameter(u, q2, false);
        z(q); z(q2);
        z(sp->Absc(q2));
      }
    }
    sp->UnsetReference();
    // The radii.
    int nset = 1 + (int)(rng.next() % 5);
    std::string radii = "[";
    for (int k = 0; k < nset; k++) {
      int what = (int)(rng.next() % 5);
      double r = rng.uniform(0.2, 0.9), where = rng.uniform(0, 1);
      int e = 1 + (int)(rng.next() % count);
      if (k == 0 && c % 2 == 0) what = 1;
      if (k) radii += ",";
      radii += arr({(double)what, r, where, (double)e});
      TopoDS_Edge ed = sp->Edges(e);
      if (what == 0) sp->SetRadius(r);
      else if (what == 1) sp->SetRadius(r, ed);
      else if (what == 2) sp->SetRadius(r, TopExp::FirstVertex(ed));
      else if (what == 3) sp->SetRadius(gp_XY(where, r), e);
      else sp->UnSetRadius(ed);
    }
    radii += "]";
    // One elementary spine over all, or one that covers a part.
    std::vector<double> cuts;
    double a = sp->FirstParameter(), b = sp->LastParameter();
    if (c % 5 == 1) {
      int i = 1 + (int)(rng.next() % count), j = i + (int)(rng.next() % (count - i + 1));
      a = sp->FirstParameter(i);
      b = sp->LastParameter(j);
    }
    occ::handle<ChFiDS_ElSpine> el = new ChFiDS_ElSpine();
    el->FirstParameter(a);
    el->LastParameter(b);
    bool per = closed && c % 5 != 1;
    if (per) el->SetPeriodic(true);
    s += ",\"script\":" + arr(script) + ",\"radii\":" + radii + ",\"el\":" + arr({a, b, (double)per});
    for (int i = 1; i <= count; i++) z(sp->IsConstant(i));
    z(sp->IsConstant());
    bool raised = false;
    try {
      sp->AppendElSpine(el);
      sp->SplitDone(true);
      occ::handle<Law_Composite> l = sp->Law(el);
      z(l->ChangeLaws().Extent());
      for (occ::handle<Law_Function>& f : l->ChangeLaws()) { double x, y; f->Bounds(x, y); z(x); z(y); }
      for (int k = 0; k <= 12; k++) { double f, d, d2; l->D2(a + (b - a) * k / 12., f, d, d2); z(f); z(d); z(d2); }
      z(sp->MaxRadFromSeqAndLaws());
      sp->SetRadius(gp_XY(0.37, 0.77), 1);
      l = sp->Law(el);
      for (int k = 0; k <= 5; k++) z(l->Value(a + (b - a) * k / 5.));
    } catch (Standard_Failure const&) { raised = true; }
    out.case_(s + ",\"raised\":" + (raised ? "true" : "false") + ",\"out\":" + arr(z.v) + "}");
  }
  out.end();
}
