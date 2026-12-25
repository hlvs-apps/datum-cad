// Golden data for occt-check: BRepCheck_Analyzer on many small bodies broken at random (seeded). A mutant is a copy
// of a body with one or two faults: a vertex, a tolerance, a flag, a range, a curve or a pcurve changed, a sub-shape
// turned, left out or added twice. The bodies come from primitives, booleans, lofts, fillets, revolutions and faces
// with free-form outlines, some of which cross themselves.
//
// Usage: check_mutants <mutants per body> [exact]; with less than 10, of every other body. Each mutant runs in a process of its own, because OCCT reads
// null pointers on some of them.
// Case: {"base": .brep text} for a body, before its mutants; {"name", "from", "to", "text": the lines from..to of
//       the body's text are replaced by these, "exact": 1 with SetExactMethod, then the answers
//       (check_common.hxx)}, or "crash": the signal that ended OCCT, or "random": 1 where OCCT's answers depend on
//       the addresses of the shapes in memory (each case is asked with several layouts).
#include "check_common.hxx"
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_Line.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Line.hxx>
#include <Geom_Plane.hxx>
#include <Geom_SphericalSurface.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <functional>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

using oracle::Rng;
static oracle::Out out;
static BRep_Builder B;
using Map = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;

static double pick(Rng &r, std::initializer_list<double> v) { return *(v.begin() + r.next() % v.size()); }

// ------------------------------------------------------------------------------------------------- the bodies
static TopoDS_Shape moved(const TopoDS_Shape &s, double x, double y, double z) {
  gp_Trsf t; t.SetTranslation(gp_Vec(x, y, z));
  return BRepBuilderAPI_Transform(s, t, true).Shape();
}
static occ::handle<Geom_BSplineCurve> ring(const std::vector<gp_Pnt> &p) {
  occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, (int)p.size());
  for (size_t i = 0; i < p.size(); ++i) a->SetValue((int)i + 1, p[i]);
  GeomAPI_Interpolate I(a, true, 1e-7);
  I.Perform();
  return I.Curve();
}
// A flat outline of one closed spline through points around a circle; `wild` lets it cross itself.
static TopoDS_Wire outline(Rng &r, int n, double wild, double z) {
  std::vector<gp_Pnt> p;
  for (int i = 0; i < n; ++i) {
    double w = 2 * M_PI * i / n + wild * r.uniform(-1, 1), q = 5 + wild * r.uniform(-4, 4);
    p.push_back(gp_Pnt(q * std::cos(w), q * std::sin(w), z));
  }
  return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(ring(p)).Edge()).Wire();
}
static TopoDS_Face flat_face(const TopoDS_Wire &w) {
  return BRepBuilderAPI_MakeFace(new Geom_Plane(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), w, true).Face();
}
// A patch of a surface inside one closed free-form pcurve.
static TopoDS_Shape patch(Rng &r, const occ::handle<Geom_Surface> &s, double u0, double v0, double size, double wild) {
  int n = 5 + (int)(r.next() % 4);
  occ::handle<NCollection_HArray1<gp_Pnt2d>> a = new NCollection_HArray1<gp_Pnt2d>(1, n);
  for (int i = 0; i < n; ++i) {
    double w = 2 * M_PI * i / n, q = size * (1 + wild * r.uniform(-1.6, 1));
    a->SetValue(i + 1, gp_Pnt2d(u0 + q * std::cos(w), v0 + q * std::sin(w)));
  }
  Geom2dAPI_Interpolate I(a, true, 1e-9);
  I.Perform();
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(I.Curve(), s).Edge();
  BRepLib::BuildCurves3d(e);
  return BRepBuilderAPI_MakeFace(s, BRepBuilderAPI_MakeWire(e).Wire(), true).Shape();
}
static TopoDS_Shape loft(bool ruled, const std::vector<TopoDS_Wire> &w) {
  BRepOffsetAPI_ThruSections t(true, ruled, 1e-6);
  for (auto &x : w) t.AddWire(x);
  t.Build();
  return t.Shape();
}
static TopoDS_Wire square(double a, double z) {
  BRepBuilderAPI_MakePolygon p(gp_Pnt(-a, -a, z), gp_Pnt(a, -a, z), gp_Pnt(a, a, z), gp_Pnt(-a, a, z), true);
  return p.Wire();
}
static TopoDS_Wire circle(double a, double z) {
  return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1)), a)).Edge()).Wire();
}

static std::vector<std::pair<std::string, std::function<TopoDS_Shape(Rng &)>>> bodies() {
  using R = Rng &;
  std::vector<std::pair<std::string, std::function<TopoDS_Shape(R)>>> v;
  v.push_back({"box", [](R) { return BRepPrimAPI_MakeBox(10, 20, 30).Shape(); }});
  v.push_back({"cylinder", [](R) { return BRepPrimAPI_MakeCylinder(5, 10).Shape(); }});
  v.push_back({"cone with apex", [](R) { return BRepPrimAPI_MakeCone(5, 0, 10).Shape(); }});
  v.push_back({"sphere", [](R) { return BRepPrimAPI_MakeSphere(6).Shape(); }});
  v.push_back({"torus", [](R) { return BRepPrimAPI_MakeTorus(10, 3).Shape(); }});
  v.push_back({"moved ball in a compound with a box", [](R) {
    TopoDS_Compound c; B.MakeCompound(c);
    gp_Trsf t; t.SetRotation(gp_Ax1(gp_Pnt(1, 2, 3), gp_Dir(1, 1, 1)), 0.7);
    B.Add(c, BRepPrimAPI_MakeSphere(6).Shape().Moved(TopLoc_Location(t)));
    B.Add(c, BRepPrimAPI_MakeBox(3, 4, 5).Shape().Moved(TopLoc_Location(t)).Reversed());
    return TopoDS_Shape(c); }});
  v.push_back({"box less cylinder", [](R) { return BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(10, 10, 5).Shape(), moved(BRepPrimAPI_MakeCylinder(2, 20).Shape(), 5, 5, -5)).Shape(); }});
  v.push_back({"ball less cylinder", [](R) { return BRepAlgoAPI_Cut(BRepPrimAPI_MakeSphere(6).Shape(), moved(BRepPrimAPI_MakeCylinder(2, 20).Shape(), 2.5, 0.4, -10)).Shape(); }});
  v.push_back({"crossed cylinders", [](R) {
    gp_Trsf t; t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), M_PI / 2);
    return BRepAlgoAPI_Common(BRepPrimAPI_MakeCylinder(3, 20).Shape(), moved(BRepBuilderAPI_Transform(BRepPrimAPI_MakeCylinder(2, 20).Shape(), t, true).Shape(), 0.5, 10, 8)).Shape(); }});
  v.push_back({"smooth loft of circles and square", [](R) { return loft(false, {circle(5, 0), circle(3, 5), circle(4, 10)}); }});
  v.push_back({"smooth loft of squares", [](R) { return loft(false, {square(5, 0), square(3, 5), square(4, 10)}); }});
  v.push_back({"ruled loft square to circle", [](R) { return loft(true, {square(5, 0), circle(3, 8)}); }});
  v.push_back({"filleted box", [](R) {
    TopoDS_Shape b = BRepPrimAPI_MakeBox(10, 12, 8).Shape();
    BRepFilletAPI_MakeFillet f(b); Map m; TopExp::MapShapes(b, TopAbs_EDGE, m);
    f.Add(1.5, TopoDS::Edge(m(1))); f.Add(1.0, TopoDS::Edge(m(5))); f.Build();
    return f.Shape(); }});
  v.push_back({"extruded spline", [](R r) { return BRepPrimAPI_MakePrism(flat_face(outline(r, 7, 0.12, 0)), gp_Vec(0, 0, 4)).Shape(); }});
  v.push_back({"extruded ellipse", [](R) {
    occ::handle<Geom_Curve> c = new Geom_Ellipse(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 5, 3);
    return BRepPrimAPI_MakePrism(flat_face(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c).Edge()).Wire()), gp_Vec(0, 0, 4)).Shape(); }});
  v.push_back({"turned spline", [](R r) {
    std::vector<gp_Pnt> p;
    for (int i = 0; i < 6; ++i) { double w = M_PI * i / 3, q = 2 + r.uniform(-0.4, 0.4); p.push_back(gp_Pnt(8 + q * std::cos(w), 0, q * std::sin(w))); }
    TopoDS_Face f = BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(ring(p)).Edge()).Wire(), true).Face();
    return BRepPrimAPI_MakeRevol(f, gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 2.5).Shape(); }});
  v.push_back({"spline sheet", [](R r) {
    NCollection_Array2<gp_Pnt> p(1, 5, 1, 5);
    for (int i = 1; i <= 5; ++i) for (int j = 1; j <= 5; ++j) p(i, j) = gp_Pnt(i * 3, j * 2, r.uniform(-0.8, 0.8));
    return BRepBuilderAPI_MakeFace(GeomAPI_PointsToBSplineSurface(p).Surface(), 1e-7).Shape(); }});
  for (int k = 0; k < 10; ++k) {
    double wild = k * 0.07;
    v.push_back({"spline outline " + std::to_string(k), [wild](R r) { return TopoDS_Shape(flat_face(outline(r, 6 + (int)(r.next() % 6), wild, 0))); }});
    v.push_back({"patch of a cylinder " + std::to_string(k), [k](R r) { return patch(r, new Geom_CylindricalSurface(gp_Ax3(), 4), 2, 1, 0.8, k * 0.11); }});
    v.push_back({"patch of a ball " + std::to_string(k), [k](R r) { return patch(r, new Geom_SphericalSurface(gp_Ax3(), 4), 2, 0.2, 0.6, k * 0.11); }});
    v.push_back({"prism of a wild outline " + std::to_string(k), [wild](R r) { return BRepPrimAPI_MakePrism(flat_face(outline(r, 6 + (int)(r.next() % 4), wild, 0)), gp_Vec(0, 0, 4)).Shape(); }});
  }
  return v;
}

// ------------------------------------------------------------------------------------------------- the faults
static occ::handle<BRep_TEdge> te(const TopoDS_Shape &e) { return occ::down_cast<BRep_TEdge>(e.TShape()); }
static TopoDS_Shape any(Rng &r, const TopoDS_Shape &s, TopAbs_ShapeEnum t) {
  Map m; TopExp::MapShapes(s, t, m);
  return m.IsEmpty() ? TopoDS_Shape() : m(1 + (int)(r.next() % m.Extent()));
}
// Any curve representation of the edge for which `ok` holds.
static occ::handle<BRep_CurveRepresentation> rep(Rng &r, const TopoDS_Shape &e, const std::function<bool(const BRep_CurveRepresentation &)> &ok) {
  std::vector<occ::handle<BRep_CurveRepresentation>> v;
  for (NCollection_List<occ::handle<BRep_CurveRepresentation>>::Iterator it(te(e)->Curves()); it.More(); it.Next()) if (ok(*it.Value())) v.push_back(it.Value());
  if (v.empty()) return nullptr;
  return v[r.next() % v.size()];
}
// The children of `p` listed again: `f` says what stands for child i.
static void relist(const TopoDS_Shape &p, const std::function<std::vector<TopoDS_Shape>(int, const TopoDS_Shape &)> &f) {
  std::vector<TopoDS_Shape> kids;
  TopoDS_Shape q = p.Located(TopLoc_Location()).Oriented(TopAbs_FORWARD);
  for (TopoDS_Iterator it(q, false, false); it.More(); it.Next()) kids.push_back(it.Value());
  bool open = q.Closed();
  q.Free(true); q.TShape()->Locked(false);
  for (auto &k : kids) B.Remove(q, k);
  int i = 0;
  for (auto &k : kids) for (auto &n : f(i++, k)) B.Add(q, n);
  q.Closed(open);
}
static double small_or_big(Rng &r) { return pick(r, {1e-9, 1e-8, 1e-7, 3e-7, 1e-6, 1e-5, 1e-4, 1e-3, 0.02, 0.5, 5}); }

static std::string fault(Rng &r, TopoDS_Shape &s) {
  switch (r.next() % 26) {
    case 0: { TopoDS_Shape v = any(r, s, TopAbs_VERTEX); if (v.IsNull()) return ""; double d = small_or_big(r);
      B.UpdateVertex(TopoDS::Vertex(v), BRep_Tool::Pnt(TopoDS::Vertex(v)).Translated(gp_Vec(d, -d * 0.3, d * 0.7)), 0); return "vertex moved " + oracle::num(d); }
    case 1: { TopoDS_Shape v = any(r, s, TopAbs_VERTEX); if (v.IsNull()) return ""; double t = pick(r, {0, 1e-9, 1e-5, 1e-3, 0.1, 1, 10});
      occ::down_cast<BRep_TVertex>(v.TShape())->Tolerance(t); return "vertex tolerance " + oracle::num(t); }
    case 2: { TopoDS_Shape e = any(r, s, TopAbs_EDGE); if (e.IsNull()) return ""; double t = pick(r, {0, 1e-12, 1e-9, 1e-5, 1e-3, 0.1, 1});
      te(e)->Tolerance(t); return "edge tolerance " + oracle::num(t); }
    case 3: { TopoDS_Shape e = any(r, s, TopAbs_EDGE); if (e.IsNull()) return ""; te(e)->SameParameter(!te(e)->SameParameter()); return "SameParameter flag"; }
    case 4: { TopoDS_Shape e = any(r, s, TopAbs_EDGE); if (e.IsNull()) return ""; te(e)->SameRange(!te(e)->SameRange()); return "SameRange flag"; }
    case 5: { TopoDS_Shape e = any(r, s, TopAbs_EDGE); if (e.IsNull()) return ""; te(e)->Degenerated(!te(e)->Degenerated()); return "Degenerated flag"; }
    case 6: case 7: {  // the range of one representation, or of all
      TopoDS_Shape e = any(r, s, TopAbs_EDGE); if (e.IsNull()) return ""; double d = small_or_big(r); int how = (int)(r.next() % 5); bool all = r.next() % 2;
      auto one = rep(r, e, [](const BRep_CurveRepresentation &) { return true; });
      for (NCollection_List<occ::handle<BRep_CurveRepresentation>>::Iterator it(te(e)->ChangeCurves()); it.More(); it.Next()) {
        occ::handle<BRep_GCurve> g = occ::down_cast<BRep_GCurve>(it.Value());
        if (g.IsNull() || (!all && it.Value() != one)) continue;
        double a, b; g->Range(a, b);
        if (how == 0) g->SetRange(a + d, b); else if (how == 1) g->SetRange(a, b - d); else if (how == 2) g->SetRange(b, a); else if (how == 3) g->SetRange(a - d, b + d); else g->SetRange(a + d, b + d);
      }
      return "range " + std::to_string(how) + " by " + oracle::num(d) + (all ? " in all" : ""); }
    case 8: {  // the 3D curve moved, dropped or a second one
      TopoDS_Shape e = any(r, s, TopAbs_EDGE); if (e.IsNull()) return "";
      auto c = rep(r, e, [](const BRep_CurveRepresentation &x) { return x.IsCurve3D(); }); if (c.IsNull()) return "";
      int how = (int)(r.next() % 4); double d = small_or_big(r);
      if (how == 0) c->Curve3D(nullptr);
      else if (how == 1) te(e)->ChangeCurves().Remove(c);
      else if (how == 2) te(e)->ChangeCurves().Append(occ::down_cast<BRep_CurveRepresentation>(c->Copy()));
      else if (!c->Curve3D().IsNull()) c->Curve3D(occ::down_cast<Geom_Curve>(c->Curve3D()->Translated(gp_Vec(d, 0, -d))));
      return "3D curve " + std::to_string(how) + " by " + oracle::num(d); }
    case 9: case 10: case 11: case 12: {  // a pcurve moved, dropped, turned, exchanged, given a loop, a wrong speed
      TopoDS_Shape e = any(r, s, TopAbs_EDGE); if (e.IsNull()) return "";
      auto c = rep(r, e, [](const BRep_CurveRepresentation &x) { return x.IsCurveOnSurface(); }); if (c.IsNull()) return "";
      int how = (int)(r.next() % 6); double d = small_or_big(r);
      if (how == 0) te(e)->ChangeCurves().Remove(c);
      else if (how == 1) c->PCurve(occ::down_cast<Geom2d_Curve>(c->PCurve()->Translated(gp_Vec2d(d, d * 0.4))));
      else if (how == 2 && c->IsCurveOnClosedSurface()) { auto p = c->PCurve(); c->PCurve(c->PCurve2()); c->PCurve2(p); }
      else if (how == 3) { occ::handle<BRep_GCurve> g = occ::down_cast<BRep_GCurve>(c); double a, b; g->Range(a, b);
        if (std::abs(a) > 1e50 || std::abs(b) > 1e50 || b <= a) return "";
        gp_Pnt2d p = c->PCurve()->Value(a), q = c->PCurve()->Value(b); gp_Vec2d w(p, q), n(-w.Y(), w.X());
        NCollection_Array1<gp_Pnt2d> z(1, 4); double k = pick(r, {3, 1.2, 0.9});
        z(1) = p; z(2) = p.Translated(w * k + n); z(3) = p.Translated(w * (1 - k) + n); z(4) = q;
        NCollection_Array1<double> kn(1, 2); kn(1) = a; kn(2) = b; NCollection_Array1<int> mu(1, 2); mu(1) = mu(2) = 4;
        c->PCurve(new Geom2d_BSplineCurve(z, kn, mu, 3)); }
      else if (how == 4) { occ::handle<BRep_GCurve> g = occ::down_cast<BRep_GCurve>(c); double a, b; g->Range(a, b);
        if (std::abs(a) > 1e50 || std::abs(b) > 1e50 || b <= a) return "";
        NCollection_Array1<gp_Pnt2d> z(1, 3); z(1) = c->PCurve()->Value(a); z(3) = c->PCurve()->Value(b); z(2) = gp_Pnt2d(z(1).XY() * 0.7 + z(3).XY() * 0.3);
        NCollection_Array1<double> kn(1, 2); kn(1) = a; kn(2) = b; NCollection_Array1<int> mu(1, 2); mu(1) = mu(2) = 3;
        c->PCurve(new Geom2d_BSplineCurve(z, kn, mu, 2)); }
      else te(e)->ChangeCurves().Prepend(occ::down_cast<BRep_CurveRepresentation>(c->Copy()));
      return "pcurve " + std::to_string(how) + " by " + oracle::num(d); }
    case 13: { TopoDS_Shape f = any(r, s, TopAbs_FACE); if (f.IsNull()) return ""; occ::handle<BRep_TFace> t = occ::down_cast<BRep_TFace>(f.TShape());
      int how = (int)(r.next() % 3); double d = small_or_big(r);
      if (t->Surface().IsNull()) return "";
      if (how == 0) t->Surface(nullptr); else if (how == 1) t->Surface(occ::down_cast<Geom_Surface>(t->Surface()->Translated(gp_Vec(d, d, d)))); else t->Tolerance(d);
      return "surface " + std::to_string(how) + " by " + oracle::num(d); }
    case 14: { TopoDS_Shape x = any(r, s, TopAbs_SHELL); if (x.IsNull()) return ""; x.Closed(!x.Closed()); return "Closed flag of a shell"; }
    default: {  // a child of an edge, a wire, a face, a shell or a solid: turned, left out, doubled, in or out
      TopAbs_ShapeEnum t = (TopAbs_ShapeEnum)(TopAbs_SOLID + r.next() % 5);
      TopoDS_Shape p = any(r, s, t); if (p.IsNull()) return "";
      int n = p.NbChildren(); if (n == 0) return "";
      int k = (int)(r.next() % n), how = (int)(r.next() % 6); if (how == 5) how = 0;
      relist(p, [&](int i, const TopoDS_Shape &c) -> std::vector<TopoDS_Shape> {
        if (i != k) return {c};
        switch (how) {
          case 0: return {c.Reversed()};
          case 1: return {};
          case 2: return {c, c};
          case 3: return {c, c.Reversed()};
          default: return {c.Oriented(r.next() % 2 ? TopAbs_INTERNAL : TopAbs_EXTERNAL)};
        }
      });
      return std::string("child ") + std::to_string(how) + " of " + TopAbs::ShapeTypeToString(t); }
  }
}

// ------------------------------------------------------------------------------------------------- the run
static std::vector<std::string> lines(const std::string &t) {
  std::vector<std::string> v; size_t a = 0;
  while (a < t.size()) { size_t b = t.find('\n', a); if (b == std::string::npos) b = t.size(); v.push_back(t.substr(a, b - a)); a = b + 1; }
  return v;
}
static std::string difference(const std::vector<std::string> &a, const std::vector<std::string> &b) {
  size_t f = 0, e = 0;
  while (f < a.size() && f < b.size() && a[f] == b[f]) ++f;
  while (e < a.size() - f && e < b.size() - f && a[a.size() - 1 - e] == b[b.size() - 1 - e]) ++e;
  std::string t;
  for (size_t i = f; i < b.size() - e; ++i) t += b[i] + "\n";
  return "\"from\":" + std::to_string(f) + ",\"to\":" + std::to_string(a.size() - e) + ",\"text\":" + check::jstr(t);
}
// Leaves holes of random sizes in the heap, so that the shapes get other addresses.
static void shuffle_heap(uint64_t seed) {
  Rng r(seed); std::vector<void *> v;
  for (int i = 0; i < 4000; ++i) v.push_back(malloc(32 + 16 * (r.next() % 30)));
  for (void *p : v) if (r.next() % 2) free(p);
}
// What `f` returns, from a process of its own; "crash" and the signal when OCCT ends it.
static std::string apart(const std::function<std::string()> &f) {
  int p[2]; if (pipe(p)) return "";
  std::fflush(stdout);
  pid_t pid = fork();
  if (pid == 0) {
    close(p[0]); alarm(20); prctl(PR_SET_DUMPABLE, 0);
    std::string s = f(); size_t at = 0;
    while (at < s.size()) { ssize_t n = write(p[1], s.data() + at, s.size() - at); if (n <= 0) break; at += (size_t)n; }
    _exit(0);
  }
  close(p[1]);
  std::string s; char buf[65536]; ssize_t n;
  while ((n = read(p[0], buf, sizeof buf)) > 0) s.append(buf, (size_t)n);
  close(p[0]);
  int st = 0; waitpid(pid, &st, 0);
  if (WIFSIGNALED(st)) return ",\"crash\":" + std::to_string(WTERMSIG(st)) + "}";
  return s;
}

static std::string often(const std::function<std::string()> &f) {
  std::string first = apart(f);
  if (first.find("\"crash\"") != std::string::npos) return first;
  for (int i = 1; i < 6; ++i)
    if (apart([&] { shuffle_heap(i); return f(); }) != first) return ",\"random\":1}";
  return first;
}

int main(int argc, char **argv) {
  int count = argc > 1 ? std::atoi(argv[1]) : 40;
  bool exact = argc > 2;
  out.begin("check_mutants");
  int b = 0;
  for (auto &body : bodies()) {
    Rng r(9000 + 17 * (uint64_t)b++ + (exact ? 5 : 0));
    if (count < 10 && b % 2) continue;
    std::string text;
    try { text = check::brep_text(check::brep_read(check::brep_text(body.second(r)))); }
    catch (Standard_Failure &e) { std::fprintf(stderr, "no %s: %s\n", body.first.c_str(), e.ExceptionType()); continue; }
    auto base = lines(text);
    out.case_("{\"base\":" + check::jstr(text) + "}");
    int n = body.first.find("outline") != std::string::npos || body.first.find("patch") != std::string::npos ? count / 5 : count;
    for (int k = 0; k < n; ++k) {
      TopoDS_Shape s = check::brep_read(text);
      std::string name, t2;
      if (k > 0) {
        try {
          for (int i = 0; i < 1 + (r.next() % 3 == 0); ++i) { std::string f = fault(r, s); if (!f.empty()) name += (name.empty() ? "" : "; ") + f; }
          t2 = check::brep_text(s);
        } catch (Standard_Failure &) { continue; }
        if (name.empty()) continue;
      } else { name = "unchanged"; t2 = text; }
      out.case_("{\"name\":" + check::jstr(body.first + ": " + name) + "," + difference(base, lines(t2)) + (exact ? ",\"exact\":1" : "") +
                often([&] { return check::analyze_text(t2, exact); }));
    }
  }
  out.end();
}
