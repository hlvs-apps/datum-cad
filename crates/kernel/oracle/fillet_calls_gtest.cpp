// The bodies and the edges of OCCT's own tests of BRepFilletAPI (GTests/BRepFilletAPI_MakeFillet_Test.cxx and
// _MakeChamfer_Test.cxx) as calls for `fillet_calls`:
//   bin/fillet_calls_gtest > ../goldens/fillet_calls_gtest.txt
//   bin/fillet_calls ../goldens/fillet_calls_gtest.txt > ../goldens/fillet_calls_gtest.json
#include "chfi3d_common.hxx"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <GC_MakeSegment.hxx>
#include <GProp_GProps.hxx>
#include <ShapeFix_Shape.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>

using namespace cf;

struct Op {
  char kind;
  TopoDS_Shape edge;
  std::vector<double> a;
};

static IMap edgesOf(const TopoDS_Shape &s) {
  IMap m;
  TopExp::MapShapes(s, TopAbs_EDGE, m);
  return m;
}

static void put(const std::string &name, const TopoDS_Shape &s, const std::vector<Op> &ops) {
  const IMap es = edgesOf(s);
  std::ostringstream o;
  o.precision(17);
  o << ops.size() << "\n";
  for (const Op &x : ops) {
    o << x.kind << " " << es.FindIndex(x.edge) << " 0 " << x.a.size();
    for (double d : x.a) o << " " << d;
    o << "\n";
  }
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_CURRENT);
  std::printf("== %s %zu\n%s", name.c_str(), o.str().size(), o.str().c_str());
}

// Rounds the edges of a cut on each solid of it, as the test OCC1077 does.
static TopoDS_Shape cutBlend(const TopoDS_Shape &s, const TopoDS_Shape &tool, double r) {
  static int n = 0;
  BRepAlgoAPI_Cut cut(s, tool);
  TopoDS_Compound all;
  BRep_Builder bb;
  bb.MakeCompound(all);
  for (TopExp_Explorer x(cut.Shape(), TopAbs_SOLID); x.More(); x.Next()) {
    const TopoDS_Shape &solid = x.Current();
    BRepFilletAPI_MakeFillet f(solid);
    const IMap es = edgesOf(solid);
    std::vector<Op> ops;
    for (const TopoDS_Shape &e : cut.SectionEdges()) {
      f.Add(r, TopoDS::Edge(e));
      if (es.Contains(e)) ops.push_back({'r', e, {r}});
    }
    put("occ1077." + std::to_string(++n), solid, ops);
    f.Build();
    bb.Add(all, f.IsDone() ? f.Shape() : solid);
  }
  occ::handle<ShapeFix_Shape> fix = new ShapeFix_Shape(all);
  fix->Perform();
  return fix->Shape();
}

static TopoDS_Shape ring(gp_Pnt a, gp_Pnt b, double angle) {
  const gp_Vec up(0, 0, 10);
  BRepBuilderAPI_MakePolygon p;
  p.Add(a);
  p.Add(b);
  p.Add(b.Translated(up));
  p.Add(a.Translated(up));
  p.Add(a);
  return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(p.Wire(), false).Face(), gp::OZ(), angle).Shape();
}

int main() {
  {
    const TopoDS_Shape box = BRepPrimAPI_MakeBox(100., 100., 100.).Shape();
    TopExp_Explorer w(box, TopAbs_WIRE);
    std::vector<TopoDS_Shape> e;
    for (TopExp_Explorer x(w.Current(), TopAbs_EDGE); x.More(); x.Next()) e.push_back(x.Current());
    const std::vector<double> law{0, 5, 0.3, 15, 0.7, 15, 1, 5};
    put("occ570.1", box, {{'u', e[0], law}, {'r', e[1], {5}}, {'u', e[2], law}, {'r', e[3], {5}}});
  }
  {
    const gp_Pnt a1(-27.598139, -7.0408573, 0), a2(-28.483755, -17.487625, 0), a3(-19.555504, -22.983587, 0);
    const gp_Pnt b1(12.125083, -22.983587, 0), b2(21.1572, -17.27554, 0), b3(19.878168, -6.6677585, 0);
    const gp_Pnt c1(3.265825, 13.724955, 0), c2(-4.7233953, 17.406338, 0), c3(-12.529893, 13.351856, 0);
    BRepBuilderAPI_MakeWire w;
    w.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(a1, a2, a3).Value()));
    w.Add(BRepBuilderAPI_MakeEdge(GC_MakeSegment(a3, b1).Value()));
    w.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(b1, b2, b3).Value()));
    w.Add(BRepBuilderAPI_MakeEdge(GC_MakeSegment(b3, c1).Value()));
    w.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(c1, c2, c3).Value()));
    w.Add(BRepBuilderAPI_MakeEdge(GC_MakeSegment(c3, a1).Value()));
    const TopoDS_Shape s = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w.Wire()).Face(), gp_Vec(0, 0, 111), true).Shape();
    std::vector<TopoDS_Edge> es;
    for (TopExp_Explorer x(s, TopAbs_EDGE); x.More(); x.Next()) es.push_back(TopoDS::Edge(x.Current()));
    // The first two edges that give the area of the test.
    bool found = false;
    for (size_t i = 0; i < es.size() && !found; ++i)
      for (size_t j = i + 1; j < es.size() && !found; ++j) try {
          BRepFilletAPI_MakeFillet f(s);
          f.Add(10, es[i]);
          f.Add(10, es[j]);
          f.Build();
          if (!f.IsDone() || !BRepCheck_Analyzer(f.Shape()).IsValid()) continue;
          GProp_GProps a;
          BRepGProp::SurfaceProperties(f.Shape(), a);
          found = std::abs(a.Mass() - 17816.2) < 17816.2 * 0.002;
          if (found) put("occ828.1", s, {{'r', es[i], {10}}, {'r', es[j], {10}}});
        } catch (const Standard_Failure &) {
        }
  }
  {
    TopoDS_Shape s = BRepAlgoAPI_Common(BRepPrimAPI_MakeBox(gp_Pnt(-5, -5, -5), 10, 10, 10).Shape(), BRepPrimAPI_MakeSphere(7).Shape()).Shape();
    for (const gp_Ax2 &a : {gp_Ax2(gp_Pnt(0, 0, -10), gp::DZ()), gp_Ax2(gp_Pnt(-10, 0, 0), gp::DX()), gp_Ax2(gp_Pnt(0, -10, 0), gp::DY())})
      s = cutBlend(s, BRepPrimAPI_MakeCylinder(a, 3, 20).Shape(), 0.7);
  }
  {
    const double f1 = 7.0710678118654752440, f2 = 14.1421356237309504880;
    const TopoDS_Shape r1 = ring(gp_Pnt(10, 0, 0), gp_Pnt(20, 0, 0), 2 * M_PI);
    const TopoDS_Shape r2 = ring(gp_Pnt(f1, f1, 10), gp_Pnt(f2, f2, 10), 270 * M_PI / 180);
    const TopoDS_Shape r3 = ring(gp_Pnt(10, 0, 20), gp_Pnt(20, 0, 20), 2 * M_PI);
    ShapeUpgrade_UnifySameDomain u(BRepAlgoAPI_Fuse(BRepAlgoAPI_Fuse(r3, r2).Shape(), r1).Shape(), true, true, true);
    u.Build();
    const IMap es = edgesOf(u.Shape());
    std::vector<Op> ops;
    for (int i = 1; i <= es.Extent(); ++i) ops.push_back({'r', es(i), {1}});
    put("occ426.1", u.Shape(), ops);
  }
  {
    const TopoDS_Shape s =
        BRepAlgoAPI_Fuse(BRepPrimAPI_MakeBox(10., 10., 10.).Shape(), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(5, 0, 5), gp_Dir(0, 1, 0)), 3, 10).Shape()).Shape();
    std::vector<Op> ops;
    for (TopExp_Explorer x(s, TopAbs_EDGE); x.More() && ops.size() < 4; x.Next()) ops.push_back({'d', x.Current(), {0.5}});
    put("chamfer_after_fusion.1", s, ops);
  }
  TopoDS_Shape s = BRepPrimAPI_MakeBox(20., 20., 20.).Shape();
  for (int i = 0; i < 3; ++i) {
    const IMap es = edgesOf(s);
    const TopoDS_Edge e = TopoDS::Edge(es((i * 3 + 1) % es.Extent() + 1));
    put("sequential_chamfer." + std::to_string(i + 1), s, {{'d', e, {1}}});
    BRepFilletAPI_MakeChamfer c(s);
    c.Add(1, e);
    c.Build();
    if (c.IsDone()) s = c.Shape();
  }
}
