// ChFi3d_Builder::Compute (ChFi3d_Builder.cxx): whole fillets on every body, their history and their errors, and the shape
// that comes out. `chfi3d_compute small` writes the golden of the repository, a name takes one body.
#include "chfi3d_bodies.hxx"

#include <ChFi3d_FilBuilder.hxx>
#include <TopOpeBRepBuild_HBuilder.hxx>
#include <TopOpeBRepDS_HDataStructure.hxx>

using namespace cf;

static std::string brep(const TopoDS_Shape &s) {
  std::ostringstream os;
  BRepTools::Write(s, os, false, false, TopTools_FormatVersion_CURRENT);
  return jstr(os.str());
}

/// The fillet of some edges.
static void fillet(L &o, const Body &b, const Index &ix, const std::vector<TopoDS_Edge> &es, double r) {
  ChFi3d_FilBuilder B(b.s, ChFi3d_Rational, 1.e-2);
  for (auto &e : es) B.Add(r, e);
  o.i(B.NbElements());
  if (B.NbElements() == 0) return;
  B.Compute();
  o.i(B.IsDone()).i(B.HasResult()).i(B.NbFaultyContours());
  for (int i = 1; i <= B.NbFaultyContours(); ++i) o.i(B.FaultyContour(i));
  o.i(B.NbFaultyVertices());
  for (int i = 1; i <= B.NbFaultyVertices(); ++i) o.i(ix.of(B.FaultyVertex(i)));
  L c;
  for (int i = 1; i <= B.NbElements(); ++i) {
    c.i(B.StripeStatus(i)).i(B.NbComputedSurfaces(i)).n(B.Length(i)).i(ix.of(B.FirstVertex(i))).i(ix.of(B.LastVertex(i)));
    c.n(B.Abscissa(i, B.LastVertex(i))).n(B.RelativeAbscissa(i, B.FirstVertex(i))).i(B.Closed(i)).i(B.ClosedAndTangent(i));
  }
  for (auto &e : es) {
    int k = 0;
    c.i(B.Contains(e)).i(B.Contains(e, k)).i(k);
  }
  o.raw(c.str());
  // The data structure that the builder works on: what Compute does to the tolerances and the ranges of the curves.
  L d;
  const TopOpeBRepDS_DataStructure &ds = B.myDS->DS();
  d.i(ds.NbSurfaces()).i(ds.NbCurves()).i(ds.NbPoints()).i(ds.NbShapes());
  for (int i = 1; i <= ds.NbSurfaces(); ++i) d.n(ds.Surface(i).Tolerance());
  for (int i = 1; i <= ds.NbCurves(); ++i) {
    double f = 0, l = 0;
    bool r = ds.Curve(i).Range(f, l);
    d.n(ds.Curve(i).Tolerance()).i(r).n(r ? f : 0).n(r ? l : 0);
  }
  for (int i = 1; i <= ds.NbPoints(); ++i) d.n(ds.Point(i).Tolerance()).p(ds.Point(i).Point());
  for (int i = 1; i <= ds.NbShapes(); ++i) d.i(ix.of(ds.Shape(i)));
  o.raw(d.str());
  if (B.IsDone()) {
    L g;
    for (TopAbs_ShapeEnum t : {TopAbs_EDGE, TopAbs_VERTEX}) {
      IMap m;
      TopExp::MapShapes(b.s, t, m);
      for (int i = 1; i <= m.Extent(); ++i) g.i(B.Generated(m(i)).Extent());
    }
    o.raw(g.str());
    o.raw(brep(B.Shape()));
  } else if (B.HasResult())
    o.raw(brep(B.BadShape()));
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
