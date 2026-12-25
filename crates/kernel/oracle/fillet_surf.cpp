// FilletSurf_Builder: the surfaces of a fillet of constant radius along chains of edges of every body, with their curves on
// the faces, the places where they start and end, and the sections of a simulation; and the errors of lists of edges that
// give none. `small` writes the golden of the repository.
// Case: a body with its "runs": "e" the indices of the edges, "a" the radius, "r" the answer, "s" the simulation.
#include "chfi3d_bodies.hxx"

#include <FilletSurf_Builder.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Geom_Circle.hxx>

using namespace cf;

static void surface(L &l, const Surf &s) {
  if (s.IsNull()) { l.raw("null"); return; }
  L o;
  double a, b, c, d;
  s->Bounds(a, b, c, d);
  o.n(a).n(b).n(c).n(d);
  for (int i = 0; i <= 3; ++i)
    for (int j = 0; j <= 3; ++j) {
      gp_Pnt p;
      gp_Vec u, v;
      s->D1(a + (b - a) * i / 3, c + (d - c) * j / 3, p, u, v);
      o.p(p).v(u).v(v);
    }
  if (auto t = occ::down_cast<Geom_BSplineSurface>(s)) o.i(t->UDegree()).i(t->VDegree()).i(t->NbUPoles()).i(t->NbVPoles());
  l.raw(o.str());
}

static void run(L &o, const Body &b, const Index &ix, const IMap &m, const std::vector<int> &es, double r, bool simul) {
  List l;
  for (int i : es) l.Append(i == 0 ? TopoDS_Shape(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(1, 0, 0)).Edge()) : m(i));
  FilletSurf_Builder B(b.s, l, r);
  o.i(B.IsDone()).i(B.StatusError());
  if (simul) {
    B.Simulate();
    o.i(B.IsDone()).i(B.StatusError());
    o.t([&](L &o) {
      o.i(B.NbSurface());
      for (int i = 1; i <= B.NbSurface(); ++i) {
        int n = B.NbSection(i);
        o.i(n);
        for (int j = 1; j <= n; ++j) {
          auto t = B.Section(i, j);
          gp_Circ c = occ::down_cast<Geom_Circle>(t->BasisCurve())->Circ();
          o.p(c.Location()).v(gp_Vec(c.Axis().Direction())).n(c.Radius()).n(t->FirstParameter()).n(t->LastParameter());
        }
      }
    });
    return;
  }
  B.Perform();
  o.i(B.IsDone()).i(B.StatusError());
  o.t([&](L &o) {
    o.i(B.NbSurface());
    for (int i = 1; i <= B.NbSurface(); ++i) {
      surface(o, B.SurfaceFillet(i));
      o.n(B.TolApp3d(i)).i(ix.of(B.SupportFace1(i))).i(ix.of(B.SupportFace2(i)));
      curve(o, B.CurveOnFace1(i));
      curve(o, B.CurveOnFace2(i));
      curve(o, B.PCurveOnFace1(i));
      curve(o, B.PCurve1OnFillet(i));
      curve(o, B.PCurveOnFace2(i));
      curve(o, B.PCurve2OnFillet(i));
    }
  });
  o.t([&](L &o) { o.n(B.FirstParameter()); });
  o.t([&](L &o) { o.n(B.LastParameter()); });
  o.t([&](L &o) { o.i(B.StartSectionStatus()); });
  o.t([&](L &o) { o.i(B.EndSectionStatus()); });
}

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  std::string only = argc > 1 && !small ? argv[1] : "";
  oracle::Out out;
  out.begin("fillet_surf");
  std::fflush(stdout);
  std::vector<Body> bodies = allBodies(false);
  for (auto &b : walkBodies()) bodies.push_back(b);
  for (auto &b : bodies) {
    if (small && b.name != "box_round") continue;
    if (!only.empty() && b.name != only) continue;
    Index ix(b.s);
    IMap m, vs;
    TopExp::MapShapes(b.s, TopAbs_EDGE, m);
    ChFiDS_Map VE;
    VE.Fill(b.s, TopAbs_VERTEX, TopAbs_EDGE);
    struct Run { std::vector<int> e; double r; };
    std::vector<Run> runs = {{{}, 1}, {{0}, 1}};
    for (int i = 1; i <= m.Extent(); ++i) {
      if (BRep_Tool::Degenerated(TopoDS::Edge(m(i))) || (small && i % 9 != 4)) continue;
      // The edge alone, the contour of tangent edges, one with a hole, and with an edge that does not go on.
      std::vector<int> c;
      for (auto &e : chain(TopoDS::Edge(m(i)), VE).es) c.push_back(m.FindIndex(e));
      runs.push_back({{i}, 0.6});
      if (!small) runs.push_back({{i}, 2.1});
      if (c.size() > 1) runs.push_back({c, 0.8});
      if (c.size() > 2) {
        std::vector<int> d = c;
        d.erase(d.begin() + 1);
        runs.push_back({d, 0.8});
        d = {c[0], c[1]};
        runs.push_back({d, 1.3});
      }
      runs.push_back({{i, i % m.Extent() + 1}, 0.7});
    }
    std::string rs;
    for (auto &r : runs) {
      if (!rs.empty()) rs += ",\n";
      std::vector<double> e(r.e.begin(), r.e.end());
      rs += "{\"e\":" + oracle::arr(e) + ",\"a\":" + oracle::num(r.r);
      rs += ",\"r\":" + cf::apart([&](L &o) { run(o, b, ix, m, r.e, r.r, false); });
      rs += ",\"s\":" + cf::apart([&](L &o) { run(o, b, ix, m, r.e, r.r, true); }) + "}";
    }
    out.case_("{\"name\":\"" + b.name + "\",\"brep\":" + jstr(b.text) + ",\"runs\":[" + rs + "]}");
    std::fflush(stdout);
  }
  out.end();
}
