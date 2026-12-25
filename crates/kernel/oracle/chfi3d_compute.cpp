// ChFi3d_Builder::Compute (ChFi3d_Builder.cxx): whole fillets on every body, their history and their errors, and the shape
// that comes out. `chfi3d_compute small` writes the golden of the repository, a name takes one body.
#include "chfi3d_compute.hxx"

#include <ChFi3d_FilBuilder.hxx>

using namespace cf;

/// The fillet of some edges.
static void fillet(L &o, const Body &b, const Index &ix, const std::vector<TopoDS_Edge> &es, double r) {
  ChFi3d_FilBuilder B(b.s, ChFi3d_Rational, 1.e-2);
  for (auto &e : es) B.Add(r, e);
  o.i(B.NbElements());
  if (B.NbElements() == 0) return;
  B.Compute();
  made(o, B, b, ix, es);
}

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  std::string only = argc > 1 && !small ? argv[1] : "";
  oracle::Out out;
  out.begin("chfi3d_compute");
  std::fflush(stdout);
  std::vector<Body> bodies = allBodies(false);
  for (auto &b : walkBodies()) bodies.push_back(b);
  for (auto &b : bodies) {
    if (small && b.name != "box" && b.name != "cylinder" && b.name != "l_prism") continue;
    if (!only.empty() && b.name != only) continue;
    Index ix(b.s);
    IMap m;
    TopExp::MapShapes(b.s, TopAbs_EDGE, m);
    std::vector<TopoDS_Edge> es;
    for (int i = 1; i <= m.Extent(); ++i)
      if (!BRep_Tool::Degenerated(TopoDS::Edge(m(i)))) es.push_back(TopoDS::Edge(m(i)));
    // Each edge alone with a small and with a larger radius, two neighbors in the list, and all edges.
    L all;
    auto add = [&](const std::vector<TopoDS_Edge> &e, double r) { all.raw(apart([&](L &o) { fillet(o, b, ix, e, r); })); };
    for (size_t i = 0; i < es.size(); i += small ? 7 : es.size() > 100 ? 29 : 1) {
      add({es[i]}, 0.5);
      add({es[i]}, 2);
      if (i > 0) add({es[i - 1], es[i]}, 0.7);
    }
    add(es, 0.4);
    out.case_("{\"name\":\"" + b.name + "\",\"brep\":" + jstr(b.text) + ",\"fillets\":" + all.str() + "}");
    std::fflush(stdout);
  }
  out.end();
}
