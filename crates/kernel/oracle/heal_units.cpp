// heal_units <group> <in.brep> ...: the small classes of TKShHealing asked one by one, at random points of each body.
// Prints, for each body, its name and what each question gave. Every body in a process of its own.
// heal_units --json <name> <group>:<in.brep> ...: the same as a golden, each body in it once.
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Curve2d.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepLib.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Bnd_Box2d.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Surface.hxx>
#include <NCollection_HArray2.hxx>
#include <NCollection_HSequence.hxx>
#include <ShapeAnalysis_Curve.hxx>
#include <ShapeAnalysis_Edge.hxx>
#include <ShapeAnalysis_FreeBoundData.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <ShapeAnalysis_FreeBoundsProperties.hxx>
#include <ShapeAnalysis_ShapeContents.hxx>
#include <ShapeAnalysis_ShapeTolerance.hxx>
#include <ShapeAnalysis_Shell.hxx>
#include <ShapeAnalysis_Surface.hxx>
#include <ShapeAnalysis_TransferParameters.hxx>
#include <ShapeAnalysis_TransferParametersProj.hxx>
#include <ShapeAnalysis_WireOrder.hxx>
#include <ShapeAnalysis_Geom.hxx>
#include <ShapeAnalysis_WireVertex.hxx>
#include <ShapeBuild_Edge.hxx>
#include <ShapeBuild_ReShape.hxx>
#include <ShapeConstruct.hxx>
#include <ShapeConstruct_Curve.hxx>
#include <ShapeFix.hxx>
#include <ShapeFix_Edge.hxx>
#include <ShapeFix_Face.hxx>
#include <ShapeFix_Shell.hxx>
#include <ShapeFix_Solid.hxx>
#include <ShapeFix_SplitTool.hxx>
#include <ShapeFix_Wire.hxx>
#include <ShapeFix_WireVertex.hxx>
#include <Standard_ErrorHandler.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <gp_Trsf2d.hxx>
#include <sys/wait.h>
#include <unistd.h>

#include <set>

#include "heal_common.hxx"

using oracle::arr;
using oracle::Rng;
using S = TopoDS_Shape;
static std::ostringstream said;
static std::vector<S> all(const S &s, TopAbs_ShapeEnum t) {
  TopTools_IndexedMapOfShape m;
  TopExp::MapShapes(s, t, m);
  std::vector<S> v;
  for (int i = 1; i <= m.Extent(); ++i) v.push_back(m(i));
  return v;
}
template <class T> static int flags(const T &f) {
  int v = 0;
  for (int i = 0; i < 18; ++i) if (f.Status(static_cast<ShapeExtend_Status>(i))) v |= 1 << i;
  return v;
}
template <class F> static void ask(const char *name, const F &f) {
  said << " " << name << ":";
  try { f(); } catch (const Standard_Failure &) { said << "threw"; }
}
static std::string p3(const gp_Pnt &p) { return arr({p.X(), p.Y(), p.Z()}); }
static std::string p2(const gp_Pnt2d &p) { return arr({p.X(), p.Y()}); }
static gp_Pnt near(const gp_Pnt &p, Rng &r, double h) { return gp_Pnt(p.X() + r.uniform(-h, h), p.Y() + r.uniform(-h, h), p.Z() + r.uniform(-h, h)); }
static bool wild(double x) { return !(std::abs(x) < 1e50); }

static void edges(const S &s, Rng &r) {
  int n = 0;
  for (const auto &x : all(s, TopAbs_FACE)) {
    TopoDS_Face f = TopoDS::Face(x);
    for (TopExp_Explorer i(f, TopAbs_EDGE); i.More() && n < 60; i.Next(), ++n) {
      TopoDS_Edge e = TopoDS::Edge(i.Current());
      said << "\ne" << n;
      ShapeAnalysis_Edge q;
      double a = 0, b = 0;
      ask("same", [&] { said << q.CheckSameParameter(e, a) << flags(q) << arr({a}); });
      ask("samef", [&] { said << q.CheckSameParameter(e, f, a, 7) << flags(q) << arr({a}); });
      ask("tol", [&] { said << q.CheckVertexTolerance(e, a, b) << flags(q) << arr({a, b}); });
      ask("tolf", [&] { said << q.CheckVertexTolerance(e, f, a, b) << flags(q) << arr({a, b}); });
      ask("c3p", [&] { said << q.CheckCurve3dWithPCurve(e, f) << flags(q); });
      ask("vc", [&] { said << q.CheckVerticesWithCurve3d(e, r.uniform(0, 1) < 0.5 ? -1 : 1e-9, int(r.next() % 3)) << flags(q); });
      ask("vp", [&] { said << q.CheckVerticesWithPCurve(e, f, r.uniform(0, 1) < 0.5 ? -1 : 1e-9, int(r.next() % 3)) << flags(q); });
      ask("cl", [&] { said << q.IsClosed3d(e) << q.HasPCurve(e, f) << q.HasCurve3d(e) << q.IsSeam(e, f); });
      ask("uv", [&] { gp_Pnt2d p, z; said << q.BoundUV(e, f, p, z); said << p2(p) << p2(z); });
      for (double d : {0., 0.1, 0.7}) for (bool at : {false, true})
        ask("tan", [&] { gp_Pnt2d p(0, 0); gp_Vec2d v(0, 0); bool k = q.GetEndTangent2d(e, f, at, p, v, d); said << k; if (k) said << arr({p.X(), p.Y(), v.X(), v.Y()}); });
    }
  }
}

static void overlap(const S &s, Rng &r) {
  auto es = all(s, TopAbs_EDGE);
  for (size_t i = 0; i < es.size() && i < 25; ++i) {
    TopoDS_Edge e = TopoDS::Edge(es[i]), g = TopoDS::Edge(es[(i + 1) % es.size()]);
    if (BRep_Tool::Degenerated(e) || BRep_Tool::Degenerated(g)) continue;
    said << "\no" << i;
    gp_Trsf t;
    t.SetTranslation(gp_Vec(r.uniform(-1e-3, 1e-3), 0, 0));
    S m = BRepBuilderAPI_Copy(e).Shape().Moved(TopLoc_Location(t));
    for (double d : {0., 0.7}) {
      ask("next", [&] { ShapeAnalysis_Edge q; double tol = 1e-3; said << q.CheckOverlapping(e, g, tol, d) << flags(q) << arr({tol}); });
      ask("self", [&] { ShapeAnalysis_Edge q; double tol = 2e-3; said << q.CheckOverlapping(e, TopoDS::Edge(m), tol, d) << flags(q) << arr({tol}); });
    }
  }
}

static void curves(const S &s, Rng &r) {
  ShapeAnalysis_Curve q;
  int n = 0;
  for (const auto &x : all(s, TopAbs_EDGE)) {
    if (n++ >= 30) break;
    double a, b;
    occ::handle<Geom_Curve> c = BRep_Tool::Curve(TopoDS::Edge(x), a, b);
    if (c.IsNull() || wild(a) || wild(b)) continue;
    said << "\nc" << n;
    gp_Pnt m = c->Value((a + b) / 2);
    double size = c->Value(a).Distance(m) + 1e-3, prev = a;
    for (int i = 0; i < 6; ++i) {
      gp_Pnt p = near(c->Value(r.uniform(a, b)), r, size * (i < 2 ? 1e-6 : i < 4 ? 0.1 : 2)), z;
      double t = 0, pre = i % 2 ? 1e-7 : 1e-2;
      if (i == 5) p = c->Value(b);
      ask("p", [&] { said << arr({q.Project(c, p, pre, z, t)}) << arr({t}) << p3(z); });
      ask("pn", [&] { said << arr({q.Project(c, p, pre, z, t, false)}) << arr({t}) << p3(z); });
      ask("pr", [&] { said << arr({q.Project(c, p, pre, z, t, a, b)}) << arr({t}) << p3(z); });
      ask("prn", [&] { said << arr({q.Project(c, p, pre, z, t, a + (b - a) * 0.3, b, false)}) << arr({t}) << p3(z); });
      ask("nx", [&] { said << arr({q.NextProject(prev, c, p, pre, z, t, a, b)}) << arr({t}) << p3(z); prev = t; });
      ask("nxn", [&] { said << arr({q.NextProject(prev, c, p, pre, z, t, a, b, false)}) << arr({t}) << p3(z); });
      GeomAdaptor_Curve g(c, a, b);
      ask("ad", [&] { said << arr({q.Project(g, p, pre, z, t)}) << arr({t}); });
      ask("act", [&] { said << arr({q.ProjectAct(g, p, pre, z, t)}) << arr({t}); });
      ask("nxa", [&] { said << arr({q.NextProject(prev, g, p, pre, z, t)}) << arr({t}); });
    }
    for (int i = 0; i < 6; ++i) {
      double f = r.uniform(a - (b - a), b + (b - a)), l = i % 3 == 2 ? f : r.uniform(a - (b - a), b + (b - a));
      if (i == 4) { f = a; l = b + 1e-9; }
      if (i == 5) { f = b; l = a; }
      ask("range", [&] { double u = f, v = l; said << q.ValidateRange(occ::down_cast<Geom_Curve>(c->Copy()), u, v, 1e-5); said << arr({u, v}); });
    }
    ask("closed", [&] { said << q.IsClosed(c) << q.IsClosed(c, size) << q.IsPeriodic(c); });
    ask("planar", [&] { gp_XYZ w(0, 0, 0); said << q.IsPlanar(c, w, 1e-5); said << arr({w.X(), w.Y(), w.Z()}); gp_XYZ v(0, 0, 1); said << q.IsPlanar(c, v, 1e-5); });
    ask("pts", [&] { NCollection_Sequence<gp_Pnt> l; said << q.GetSamplePoints(c, a, b, l) << l.Length(); if (l.Length()) said << p3(l.First()) << p3(l((l.Length() + 1) / 2)) << p3(l.Last()); });
  }
  n = 0;
  for (const auto &x : all(s, TopAbs_FACE)) for (const auto &y : all(x.Oriented(TopAbs_FORWARD), TopAbs_EDGE)) {
    if (n++ >= 40) break;
    double a, b;
    TopoDS_Face f = TopoDS::Face(x.Oriented(TopAbs_FORWARD));
    TopoDS_Edge e = TopoDS::Edge(y.Oriented(TopAbs_FORWARD));
    occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(e, f, a, b), d = BRep_Tool::CurveOnSurface(TopoDS::Edge(e.Reversed()), f, a, b);
    if (c.IsNull() || wild(a) || wild(b)) continue;
    said << "\nd" << n;
    ask("box", [&] { for (bool k : {false, true}) for (int m : {2, 7}) { Bnd_Box2d z; q.FillBndBox(c, a, b, m, k, z); double i, j, u, v; z.Get(i, j, u, v); said << arr({i, j, u, v}); } });
    ask("seam", [&] { said << q.SelectForwardSeam(c, d) << q.SelectForwardSeam(d, c); });
    ask("per", [&] { said << q.IsPeriodic(c); });
    ask("pts", [&] { NCollection_Sequence<gp_Pnt2d> l; said << q.GetSamplePoints(c, a, b, l) << l.Length(); if (l.Length()) said << p2(l.First()) << p2(l((l.Length() + 1) / 2)) << p2(l.Last()); });
    ask("rng", [&] { said << ShapeAnalysis_Edge().CheckPCurveRange(a, b, c) << ShapeAnalysis_Edge().CheckPCurveRange(a - 1, b + 1, c) << ShapeAnalysis_Edge().CheckPCurveRange(a - 4, b + 4, c); });
  }
}

static void surfaces(const S &s, Rng &r) {
  int n = 0;
  for (const auto &x : all(s, TopAbs_FACE)) {
    if (n++ >= 25) break;
    TopoDS_Face f = TopoDS::Face(x);
    occ::handle<Geom_Surface> g = BRep_Tool::Surface(f);
    if (g.IsNull()) continue;
    double a, b, c, d;
    BRepTools::UVBounds(f, a, b, c, d);
    if (wild(a) || wild(b) || wild(c) || wild(d) || !(b > a) || !(d > c)) continue;
    occ::handle<ShapeAnalysis_Surface> q = new ShapeAnalysis_Surface(g);
    said << "\nf" << n;
    double size = g->Value(a, c).Distance(g->Value((a + b) / 2, (c + d) / 2)) + 1e-3;
    gp_Pnt2d prev(a, c);
    for (int i = 0; i < 8; ++i) {
      double u = i == 6 ? a : r.uniform(a, b), v = i == 7 ? d : r.uniform(c, d);
      gp_Pnt p = near(g->Value(u, v), r, size * (i < 3 || i > 5 ? 1e-7 : i < 5 ? 0.05 : 1));
      double pre = i % 2 ? 1e-7 : 1e-3;
      ask("uv", [&] { said << p2(q->ValueOfUV(p, pre)) << arr({q->Gap()}); });
      ask("nx", [&] { prev = q->NextValueOfUV(prev, p, pre); said << p2(prev) << arr({q->Gap()}); });
      ask("nxm", [&] { said << p2(q->NextValueOfUV(prev, p, pre, 1e-2)) << arr({q->Gap()}); });
      ask("iso", [&] { double e = r.uniform(a, b), h = r.uniform(c, d); double z = q->UVFromIso(p, pre, e, h); said << arr({z, e, h}); });
      ask("deg", [&] { said << q->IsDegenerated(p, size * 0.3); gp_Pnt2d k(u, v); said << q->ProjectDegenerated(p, size * 0.3, gp_Pnt2d(r.uniform(a, b), r.uniform(c, d)), k); said << p2(k); });
      ask("dv", [&] { gp_Pnt2d k, l; double y = 0, z = 0; bool o = q->DegeneratedValues(p, size * 0.3, k, l, y, z, i % 2); said << o; if (o) said << p2(k) << p2(l) << arr({y, z}); });
      ask("seg", [&] { gp_Pnt2d k(u, v), l(r.uniform(a, b), v); said << q->IsDegenerated(k, l, 1e-3, 10.) << q->IsDegenerated(k, l, size, 0.1); });
    }
    ask("closed", [&] { for (double e : {-1., 1e-9, 1e-2, 1.}) said << q->IsUClosed(e) << q->IsVClosed(e); });
    ask("sing", [&] { for (double e : {1e-9, 1e-2, 5.}) said << q->HasSingularities(e) << q->NbSingularities(e); });
    ask("box", [&] {
      for (int k = 0; k < 4; ++k) {
        const Bnd_Box &z = k == 0 ? q->GetBoxUF() : k == 1 ? q->GetBoxUL() : k == 2 ? q->GetBoxVF() : q->GetBoxVL();
        said << z.IsVoid() << z.IsOpen();
      }
    });
    ask("points", [&] {
      NCollection_Sequence<gp_Pnt> ps;
      NCollection_Sequence<gp_Pnt2d> us;
      for (int i = 0; i < 9; ++i) { gp_Pnt2d w(a + (b - a) * i / 8, c + (d - c) * (i < 3 ? 0. : i < 6 ? 0.5 : 1.)); ps.Append(g->Value(w.X(), w.Y())); us.Append(w); }
      for (bool k : {true, false}) { said << q->ProjectDegenerated(9, ps, us, 1e-2, k); for (int i = 1; i <= 9; ++i) said << p2(us(i)); }
    });
  }
}

static void transfer(const S &s0, Rng &r, std::string &out) {
  S s = BRepBuilderAPI_Copy(s0).Shape();
  int n = 0;
  TopoDS_Compound made;
  BRep_Builder().MakeCompound(made);
  for (const auto &x : all(s, TopAbs_FACE)) for (const auto &y : all(x, TopAbs_EDGE)) {
    if (n++ >= 30) break;
    TopoDS_Face f = TopoDS::Face(x);
    TopoDS_Edge e = TopoDS::Edge(y);
    double a, b;
    BRep_Tool::Range(e, a, b);
    if (wild(a) || wild(b)) continue;
    said << "\nt" << n;
    for (int k = 0; k < 2; ++k)
      ask(k ? "proj" : "lin", [&] {
        occ::handle<ShapeAnalysis_TransferParameters> q = k ? new ShapeAnalysis_TransferParametersProj(e, f) : new ShapeAnalysis_TransferParameters(e, f);
        q->SetMaxTolerance(1e-3);
        said << q->IsSameRange();
        for (int i = 0; i < 5; ++i) {
          double t = i == 0 ? a : i == 1 ? b : r.uniform(a, b);
          said << arr({q->Perform(t, true), q->Perform(t, false)});
        }
        occ::handle<NCollection_HSequence<double>> l = new NCollection_HSequence<double>;
        for (int i = 0; i <= 4; ++i) l->Append(a + (b - a) * i / 4.);
        for (bool to : {true, false}) { occ::handle<NCollection_HSequence<double>> z = q->Perform(l, to); for (int i = 1; i <= z->Length(); ++i) said << oracle::num(z->Value(i)) << " "; }
        if (BRep_Tool::Degenerated(e)) return;
        TopoDS_Edge m = ShapeBuild_Edge().Copy(e, false);
        q->TransferRange(m, a + (b - a) * 0.25, a + (b - a) * 0.6, k == 1 && n % 2);
        BRep_Builder().Add(made, m);
      });
  }
  out = heal::text(made);
}

static void build(const S &s0, Rng &r, std::string &out) {
  S s = BRepBuilderAPI_Copy(s0).Shape();
  ShapeBuild_Edge q;
  ShapeFix_Edge fix;
  int n = 0;
  TopoDS_Compound made;
  BRep_Builder().MakeCompound(made);
  auto keep = [&](const S &x) { if (!x.IsNull()) BRep_Builder().Add(made, x); };
  auto fs = all(s, TopAbs_FACE);
  for (size_t j = 0; j < fs.size(); ++j) for (const auto &y : all(fs[j], TopAbs_EDGE)) {
    if (n++ >= 24) break;
    TopoDS_Face f = TopoDS::Face(fs[j]);
    TopoDS_Edge e = TopoDS::Edge(y);
    double a, b;
    BRep_Tool::Range(e, a, b);
    if (wild(a) || wild(b)) continue;
    said << "\nb" << n;
    ask("copy", [&] { keep(q.Copy(e, n % 2)); });
    ask("new", [&] {
      TopoDS_Vertex v, w;
      BRep_Builder().MakeVertex(v, gp_Pnt(1, 2, 3), 1e-3);
      keep(q.CopyReplaceVertices(e, v, w));
      keep(q.CopyReplaceVertices(TopoDS::Edge(e.Reversed()), w, v));
    });
    ask("ranges", [&] { TopoDS_Edge m = q.Copy(e, false); q.SetRange3d(m, a, a + (b - a) * 0.5); q.CopyRanges(m, e, 0.2, 0.7); keep(m); });
    ask("trsf", [&] {
      double u = a, v = b;
      occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(e, f, u, v);
      if (c.IsNull() || wild(u) || wild(v)) return;
      gp_Trsf2d t;
      t.SetRotation(gp_Pnt2d(0.3, 0.1), r.uniform(-1, 1));
      for (double k : {1., 2.5, -0.5}) {
        double g = u, h = v;
        occ::handle<Geom2d_Curve> d = q.TransformPCurve(c, t, k, g, h);
        said << arr({g, h}) << d->DynamicType()->Name();
        for (int i = 0; i < 3; ++i) said << p2(d->Value(g + (h - g) * i / 2.));
      }
    });
    ask("reassign", [&] { TopoDS_Edge m = q.Copy(e, false); said << q.ReassignPCurve(m, f, TopoDS::Face(fs[(j + 1) % fs.size()])); keep(m); });
    ask("nopc", [&] { TopoDS_Edge m = q.Copy(e, false); q.RemovePCurve(m, f); said << fix.FixAddPCurve(m, f, BRep_Tool::IsClosed(e, f), 0.) << flags(fix); keep(m); });
    ask("noc3", [&] { TopoDS_Edge m = q.Copy(e, false); if (!BRep_Tool::Degenerated(m)) { q.RemoveCurve3d(m); said << q.BuildCurve3d(m); keep(m); } });
    ask("c3", [&] { TopoDS_Edge m = q.Copy(e, false); if (!BRep_Tool::Degenerated(m)) { q.RemoveCurve3d(m); said << fix.FixAddCurve3d(m) << flags(fix); keep(m); } });
    ask("rm", [&] { TopoDS_Edge m = q.Copy(e, false); said << fix.FixRemovePCurve(m, f) << flags(fix) << fix.FixRemoveCurve3d(m) << flags(fix); keep(m); });
    ask("vtol", [&] { TopoDS_Edge m = TopoDS::Edge(BRepBuilderAPI_Copy(e).Shape()); said << fix.FixVertexTolerance(m) << flags(fix) << fix.FixVertexTolerance(m, f) << flags(fix); keep(m); });
    ask("rev", [&] { TopoDS_Edge m = q.Copy(e, false); said << fix.FixReversed2d(m, f) << flags(fix); keep(m); });
    ask("sp", [&] {
      TopoDS_Edge m = TopoDS::Edge(BRepBuilderAPI_Copy(e).Shape());
      BRep_Builder().SameParameter(m, false);
      said << fix.FixSameParameter(m, n % 3 ? 0. : 1e-3) << flags(fix);
      keep(m);
    });
  }
  out = heal::text(made);
}

static void counts(const S &s, Rng &r) {
  ask("tol", [&] {
    ShapeAnalysis_ShapeTolerance t;
    for (TopAbs_ShapeEnum k : {TopAbs_SHAPE, TopAbs_VERTEX, TopAbs_EDGE, TopAbs_FACE, TopAbs_SHELL}) for (int m : {-1, 0, 1}) said << arr({t.Tolerance(s, m, k)});
    for (TopAbs_ShapeEnum k : {TopAbs_SHAPE, TopAbs_VERTEX, TopAbs_EDGE, TopAbs_FACE, TopAbs_SHELL, TopAbs_WIRE, TopAbs_SOLID}) {
      auto o = t.OverTolerance(s, 1e-6, k), i = t.InTolerance(s, 1e-8, 1e-5, k);
      said << " " << (o.IsNull() ? -1 : o->Length()) << "/" << (i.IsNull() ? -1 : i->Length());
    }
  });
  ask("contents", [&] {
    ShapeAnalysis_ShapeContents c;
    c.ModifyBigSplineMode() = c.ModifyIndirectMode() = c.ModifyOffsetSurfaceMode() = c.ModifyTrimmed3dMode() = c.ModifyOffsetCurveMode() = c.ModifyTrimmed2dMode() = true;
    c.Perform(s);
    said << c.NbSolids() << " " << c.NbShells() << " " << c.NbFaces() << " " << c.NbWires() << " " << c.NbEdges() << " " << c.NbVertices() << " " << c.NbSolidsWithVoids() << " " << c.NbBigSplines() << " " << c.NbC0Surfaces() << " " << c.NbC0Curves() << " "
         << c.NbOffsetSurf() << " " << c.NbIndirectSurf() << " " << c.NbOffsetCurves() << " " << c.NbTrimmedCurve2d() << " " << c.NbTrimmedCurve3d() << " " << c.NbBSplibeSurf() << " " << c.NbBezierSurf() << " " << c.NbTrimSurf() << " " << c.NbWireWitnSeam() << " " << c.NbWireWithSevSeams() << " "
         << c.NbFaceWithSevWires() << " " << c.NbNoPCurve() << " " << c.NbFreeFaces() << " " << c.NbFreeWires() << " " << c.NbFreeEdges() << " " << c.NbSharedSolids() << " " << c.NbSharedShells() << " " << c.NbSharedFaces() << " " << c.NbSharedWires() << " " << c.NbSharedFreeWires() << " "
         << c.NbSharedFreeEdges() << " " << c.NbSharedEdges() << " " << c.NbSharedVertices();
  });
  ask("shell", [&] {
    ShapeAnalysis_Shell q;
    q.LoadShells(s);
    said << q.NbLoaded();
    for (bool a : {false, true}) for (bool b : {false, true}) said << " " << q.CheckOrientedShells(s, a, b) << q.HasBadEdges() << q.HasFreeEdges() << q.HasConnectedEdges() << " " << all(q.BadEdges(), TopAbs_EDGE).size() << "/" << all(q.FreeEdges(), TopAbs_EDGE).size();
  });
  ask("bounds", [&] {
    // some faces only, so that there are free bounds
    TopoDS_Compound c;
    BRep_Builder b;
    b.MakeCompound(c);
    for (const auto &f : all(s, TopAbs_FACE)) if (r.uniform(0, 1) < 0.6) b.Add(c, f);
    for (double tol : {0., 1e-4}) {
      std::unique_ptr<ShapeAnalysis_FreeBoundsProperties> q(tol > 0 ? new ShapeAnalysis_FreeBoundsProperties(c, tol, true, true) : new ShapeAnalysis_FreeBoundsProperties(c, false, false));
      said << q->Perform() << q->NbClosedFreeBounds() << "/" << q->NbOpenFreeBounds();
      auto tell = [&](const occ::handle<ShapeAnalysis_FreeBoundData> &d) { said << arr({d->Area(), d->Perimeter(), d->Ratio(), d->Width()}) << d->NbNotches(); };
      for (int i = 1; i <= q->NbClosedFreeBounds(); ++i) tell(q->ClosedFreeBound(i));
      for (int i = 1; i <= q->NbOpenFreeBounds(); ++i) tell(q->OpenFreeBound(i));
    }
  });
  ask("least", [&] { S k = s; said << arr({ShapeFix::LeastEdgeSize(k)}); });
}

static void order(const S &, Rng &r) {
  for (int k = 0; k < 40; ++k) {
    said << "\nw" << k;
    int n = 1 + r.next() % 9, loops = 1 + r.next() % 3;
    std::vector<std::array<double, 10>> es;
    double gap = std::pow(10., r.uniform(-9, -1));
    for (int l = 0; l < loops; ++l) {
      std::vector<gp_XYZ> p;
      std::vector<gp_XY> u;
      for (int i = 0; i <= n; ++i) { p.push_back(gp_XYZ(r.uniform(-9, 9), r.uniform(-9, 9), r.uniform(-1, 1) + 5 * l)); u.push_back(gp_XY(r.uniform(-3, 3), r.uniform(-3, 3))); }
      if (r.uniform(0, 1) < 0.7) { p[n] = p[0]; u[n] = u[0]; }
      for (int i = 0; i < n; ++i) {
        gp_XYZ a = p[i], b = p[i + 1];
        gp_XY c = u[i], d = u[i + 1];
        a.SetX(a.X() + r.uniform(-gap, gap)); d.SetX(d.X() + r.uniform(-gap, gap));
        if (r.uniform(0, 1) < 0.25) { std::swap(a, b); std::swap(c, d); }
        es.push_back({a.X(), a.Y(), a.Z(), b.X(), b.Y(), b.Z(), c.X(), c.Y(), d.X(), d.Y()});
      }
    }
    for (size_t i = es.size(); i > 1; --i) if (r.uniform(0, 1) < 0.6) std::swap(es[i - 1], es[r.next() % i]);
    for (int m = 0; m < 3; ++m)
      ask("order", [&] {
        ShapeAnalysis_WireOrder w(m != 0, std::pow(10., -1. - 3 * m), m == 2);
        w.KeepLoopsMode() = k % 2;
        for (const auto &e : es) {
          gp_XYZ a(e[0], e[1], e[2]), b(e[3], e[4], e[5]);
          gp_XY c(e[6], e[7]), d(e[8], e[9]);
          if (m == 0) w.Add(c, d);
          if (m == 1) w.Add(a, b);
          if (m == 2) w.Add(a, b, c, d);
        }
        w.Perform(true);
        said << w.IsDone() << w.Status() << "(";
        for (int i = 1; i <= w.NbEdges(); ++i) said << w.Ordered(i) << " ";
        said << ")" << arr({w.Gap(), w.Gap(1)});
        w.SetChains(1e-3);
        said << w.NbChains();
        for (int i = 1; i <= w.NbChains(); ++i) { int a, b; w.Chain(i, a, b); said << "," << a << "-" << b; }
      });
  }
}

static void wires(const S &s, Rng &r, std::string &out) {
  // the edges of the body, copied and mixed, joined to wires again
  TopoDS_Compound made;
  BRep_Builder b;
  b.MakeCompound(made);
  auto es = all(s, TopAbs_EDGE);
  for (int k = 0; k < 6; ++k) {
    occ::handle<NCollection_HSequence<S>> l = new NCollection_HSequence<S>;
    for (const auto &e : es) {
      if (r.uniform(0, 1) < 0.35 || l->Length() > 40) continue;
      S x = k % 2 ? e : BRepBuilderAPI_Copy(e).Shape();
      l->Append(r.uniform(0, 1) < 0.3 ? x.Reversed() : x);
    }
    if (l->IsEmpty()) continue;
    for (int i = l->Length(); i > 1; --i) l->Exchange(i, 1 + int(r.next() % i));
    ask("join", [&] {
      occ::handle<NCollection_HSequence<S>> w, c, o;
      ShapeAnalysis_FreeBounds::ConnectEdgesToWires(l, k < 4 ? 1e-6 : 1e-2, k % 2, w);
      said << w->Length();
      for (int i = 1; i <= w->Length(); ++i) b.Add(made, w->Value(i));
      ShapeAnalysis_FreeBounds::SplitWires(w, 1e-6, k % 2, c, o);
      said << "/" << c->Length() << "/" << o->Length();
      for (int i = 1; i <= c->Length(); ++i) b.Add(made, c->Value(i));
      TopoDS_Compound d, e;
      ShapeAnalysis_FreeBounds::DispatchWires(w, d, e);
      b.Add(made, d); b.Add(made, e);
    });
  }
  out = heal::text(made);
}

// ShapeFix_Face and ShapeFix_Wire with their switches set at random, on every face
static void switches(const S &s, Rng &r, std::string &out) {
  TopoDS_Compound made;
  BRep_Builder b;
  b.MakeCompound(made);
  int n = 0;
  for (const auto &x : all(s, TopAbs_FACE)) {
    if (n++ >= 14) break;
    for (int k = 0; k < 4; ++k) {
      TopoDS_Face f = TopoDS::Face(BRepBuilderAPI_Copy(x).Shape());
      double small = std::pow(10., r.uniform(-7, -2)), large = std::pow(10., r.uniform(-3, 0));
      auto w = [&] { double t = r.uniform(0, 1); return t < 0.4 ? -1 : t < 0.7 ? 1 : 0; };
      auto set = [&](ShapeFix_Wire &q) {
        q.ModifyTopologyMode() = r.uniform(0, 1) < 0.5; q.ModifyGeometryMode() = r.uniform(0, 1) < 0.7; q.ModifyRemoveLoopMode() = w(); q.ClosedWireMode() = r.uniform(0, 1) < 0.8;
        q.PreferencePCurveMode() = r.uniform(0, 1) < 0.5; q.FixGapsByRangesMode() = r.uniform(0, 1) < 0.5;
        q.FixReorderMode() = w(); q.FixSmallMode() = w(); q.FixConnectedMode() = w(); q.FixEdgeCurvesMode() = w(); q.FixDegeneratedMode() = w(); q.FixSelfIntersectionMode() = w();
        q.FixLackingMode() = w(); q.FixGaps3dMode() = w(); q.FixGaps2dMode() = w(); q.FixReversed2dMode() = w(); q.FixRemovePCurveMode() = w(); q.FixAddPCurveMode() = w();
        q.FixRemoveCurve3dMode() = 0; q.FixAddCurve3dMode() = w(); q.FixSeamMode() = w(); q.FixShiftedMode() = w(); q.FixSameParameterMode() = w(); q.FixVertexToleranceMode() = w();
        q.FixNotchedEdgesMode() = w(); q.FixSelfIntersectingEdgeMode() = w(); q.FixIntersectingEdgesMode() = w(); q.FixNonAdjacentIntersectingEdgesMode() = w(); q.FixTailMode() = w();
        q.SetMaxTailAngle(r.uniform(0, 1) < 0.5 ? 0.1 : 0.5); q.SetMaxTailWidth(r.uniform(0, 1) < 0.5 ? 1e-2 : 0.3);
      };
      auto tell = [&](ShapeFix_Wire &q) {
        auto g = [&](const char *a, auto m) { int v = 0; for (int i = 0; i < 18; ++i) if ((q.*m)(static_cast<ShapeExtend_Status>(i))) v |= 1 << i; said << a << v; };
        g(" r", &ShapeFix_Wire::StatusReorder); g("s", &ShapeFix_Wire::StatusSmall); g("c", &ShapeFix_Wire::StatusConnected); g("e", &ShapeFix_Wire::StatusEdgeCurves);
        g("d", &ShapeFix_Wire::StatusDegenerated); g("i", &ShapeFix_Wire::StatusSelfIntersection); g("l", &ShapeFix_Wire::StatusLacking); g("o", &ShapeFix_Wire::StatusClosed);
        g("G", &ShapeFix_Wire::StatusGaps3d); g("g", &ShapeFix_Wire::StatusGaps2d); g("n", &ShapeFix_Wire::StatusNotches); g("t", &ShapeFix_Wire::StatusFixTails);
      };
      said << "\nm" << n << "." << k;
      bool with = r.uniform(0, 1) < 0.6;
      if (k % 2) {
        ask("face", [&] {
          ShapeFix_Face q(f);
          if (with) q.SetContext(new ShapeBuild_ReShape);
          q.SetPrecision(small); q.SetMaxTolerance(large);
          set(*q.FixWireTool());
          q.FixOrientationMode() = w(); q.FixAddNaturalBoundMode() = w(); q.FixMissingSeamMode() = w(); q.FixSmallAreaWireMode() = w(); q.RemoveSmallAreaFaceMode() = w();
          q.FixIntersectingWiresMode() = w(); q.FixLoopWiresMode() = w(); q.FixSplitFaceMode() = w(); q.AutoCorrectPrecisionMode() = r.uniform(0, 1) < 0.5; q.FixPeriodicDegeneratedMode() = w();
          said << q.Perform() << flags(q);
          tell(*q.FixWireTool());
          if (!q.Result().IsNull()) b.Add(made, q.Result());
        });
      } else {
        for (const auto &y : all(f, TopAbs_WIRE)) ask("wire", [&] {
          ShapeFix_Wire q(TopoDS::Wire(y), f, small);
          if (with) q.SetContext(new ShapeBuild_ReShape);
          q.SetMaxTolerance(large);
          set(q);
          said << q.Perform();
          tell(q);
          TopoDS_Face h = TopoDS::Face(f.EmptyCopied());
          b.Add(h, q.Wire());
          b.Add(made, h);
        });
      }
    }
  }
  out = heal::text(made);
}

// ShapeFix_WireVertex, ShapeFix_SplitTool, ShapeAnalysis_Geom and the converters of ShapeConstruct
static void tools(const S &s, Rng &r, std::string &out) {
  TopoDS_Compound made;
  BRep_Builder b;
  b.MakeCompound(made);
  int n = 0;
  for (const auto &x : all(s, TopAbs_FACE)) {
    if (n++ >= 8) break;
    TopoDS_Face f = TopoDS::Face(BRepBuilderAPI_Copy(x).Shape());
    said << "\nt" << n;
    for (const auto &y : all(f, TopAbs_WIRE))
      for (int k = 0; k < 2; ++k) {
        double pre = std::pow(10., r.uniform(-7, -1));
        TopoDS_Wire w = TopoDS::Wire(BRepBuilderAPI_Copy(y).Shape());
        ask("ends", [&] {
          ShapeFix_WireVertex q;
          q.Init(w, pre);
          for (int i = 1; i <= q.Analyzer().NbEdges(); ++i) said << q.Analyzer().Status(i) << arr({q.Analyzer().UPrevious(i), q.Analyzer().UFollowing(i)});
          said << " " << (k ? q.Fix() : q.FixSame());
          b.Add(made, q.Wire());
        });
      }
    int m = 0;
    for (TopExp_Explorer i(f, TopAbs_EDGE); i.More() && m < 12; i.Next(), ++m) {
      TopoDS_Edge e = TopoDS::Edge(i.Current());
      double u, v;
      BRep_Tool::Range(e, u, v);
      if (wild(u) || wild(v)) continue;
      double t = r.uniform(u, v), h = r.uniform(u, v);
      ask("split", [&] {
        gp_Pnt2d p = BRep_Tool::CurveOnSurface(e, f, u, v)->Value(t);
        TopoDS_Vertex z;
        b.MakeVertex(z, BRep_Tool::Surface(f)->Value(p.X(), p.Y()), 1e-6);
        TopoDS_Edge c, d;
        bool k = ShapeFix_SplitTool().SplitEdge(e, t, z, f, c, d, 1e-4, 1e-6);
        said << k;
        if (k) { b.Add(made, c); b.Add(made, d); }
        TopoDS_Edge c2, d2;
        k = ShapeFix_SplitTool().SplitEdge(e, std::min(t, h), std::max(t, h), z, f, c2, d2, 1e-1, 1e-2);
        said << k;
        if (k) { b.Add(made, c2); b.Add(made, d2); }
      });
      ask("cut", [&] {
        TopoDS_Edge c = ShapeBuild_Edge().Copy(e, false);
        bool line = false, k = ShapeFix_SplitTool().CutEdge(c, m % 2 ? u : v, t, f, line);
        said << k << line;
        b.Add(made, c);
      });
      ask("spline", [&] {
        if (BRep_Tool::Degenerated(e)) return;
        occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, u, v);
        occ::handle<Geom_BSplineCurve> z = ShapeConstruct::ConvertCurveToBSpline(c, u, v, 1e-5, m % 2 ? GeomAbs_C1 : GeomAbs_C2, 50, 3 + m % 6);
        said << z->Degree() << " " << z->NbPoles() << arr({z->FirstParameter(), z->LastParameter()});
        for (int j = 0; j < 4; ++j) said << p3(z->Value(z->FirstParameter() + (z->LastParameter() - z->FirstParameter()) * j / 3.));
        occ::handle<Geom_BSplineCurve> y = ShapeConstruct_Curve().ConvertToBSpline(c, u, v, 1e-6);
        said << !y.IsNull();
        if (!y.IsNull()) said << y->Degree() << " " << y->NbPoles() << p3(y->Value(u)) << p3(y->Value(v));
      });
    }
    ask("spline2", [&] {
      double a, c, d, e;
      BRepTools::UVBounds(f, a, c, d, e);
      if (wild(a) || wild(c) || wild(d) || wild(e) || c - a < 1e-6 || e - d < 1e-6) return;
      occ::handle<Geom_BSplineSurface> z = ShapeConstruct::ConvertSurfaceToBSpline(BRep_Tool::Surface(f), a, c, d, e, 1e-3, GeomAbs_C1, 100, 8);
      if (z.IsNull()) return;
      said << z->UDegree() << " " << z->VDegree() << " " << z->NbUPoles() << " " << z->NbVPoles();
      double u0, u1, v0, v1;
      z->Bounds(u0, u1, v0, v1);
      said << arr({u0, u1, v0, v1});
      for (int j = 0; j < 4; ++j) said << p3(z->Value(u0 + (u1 - u0) * j / 3., v0 + (v1 - v0) * (3 - j) / 3.));
    });
  }
  for (int k = 0; k < 12; ++k) {
    said << "\np" << k;
    int nb = 3 + r.next() % 8;
    NCollection_Array1<gp_Pnt> p(1, nb);
    double flat = std::pow(10., r.uniform(-6, 0.5));
    gp_Trsf t;
    t.SetRotation(gp_Ax1(gp_Pnt(1, 2, 3), gp_Dir(1, 2, k)), k);
    for (int i = 1; i <= nb; ++i) { double c = r.uniform(-flat, flat), d = r.uniform(-5, 5), e = r.uniform(-5, 5); p(i) = gp_Pnt(d, e, c).Transformed(t); }
    ask("plane", [&] { gp_Pln q; double d = 0; bool o = ShapeAnalysis_Geom::NearestPlane(p, q, d); said << o; if (o) said << arr({d, q.Distance(gp_Pnt(0, 0, 0)), std::abs(q.Axis().Direction().Z())}); });
    ask("trsf", [&] {
      occ::handle<NCollection_HArray2<double>> c = new NCollection_HArray2<double>(1, 3, 1, 4);
      double scale = k % 3 ? 1 : r.uniform(0.5, 3), noise = k % 2 ? 0 : std::pow(10., r.uniform(-9, -2));
      for (int i = 1; i <= 3; ++i) for (int j = 1; j <= 4; ++j) { double w = r.uniform(-noise, noise); c->SetValue(i, j, t.Value(i, j) * (j < 4 ? scale : 1) + w); }
      gp_Trsf q;
      bool o = ShapeAnalysis_Geom::PositionTrsf(c, q, k % 4 ? 1. : 25.4, 1e-4);
      said << o;
      if (o) for (int i = 1; i <= 3; ++i) said << arr({q.Value(i, 1), q.Value(i, 2), q.Value(i, 3), q.Value(i, 4)});
    });
  }
  out = heal::text(made);
}

static void whole(const std::string &g, const S &s0, Rng &r, std::string &out) {
  S s = BRepBuilderAPI_Copy(s0).Shape();
  if (g == "smallremove") { occ::handle<ShapeBuild_ReShape> c = new ShapeBuild_ReShape; out = heal::text(ShapeFix::RemoveSmallEdges(s, 2e-2, c)); }
  if (g == "vertexposition") { occ::handle<ShapeBuild_ReShape> c = new ShapeBuild_ReShape; said << ShapeFix::FixVertexPosition(s, 1e-4, c); out = heal::text(s); }
  if (g == "regularity") { for (const auto &e : all(s, TopAbs_EDGE)) if (r.uniform(0, 1) < 0.2) for (const auto &f : all(s, TopAbs_FACE)) (void)f; ShapeFix::EncodeRegularity(s, 1e-3); out = heal::text(s); }
  if (g == "solids") {
    TopoDS_Compound made;
    BRep_Builder().MakeCompound(made);
    for (const auto &h : all(s, TopAbs_SHELL)) {
      ask("solid", [&] { ShapeFix_Solid f; f.CreateOpenSolidMode() = true; BRep_Builder().Add(made, f.SolidFromShell(TopoDS::Shell(h))); said << flags(f); });
      ask("shell", [&] {
        ShapeFix_Shell f(TopoDS::Shell(h));
        f.SetNonManifoldFlag(true);
        said << f.FixFaceOrientation(TopoDS::Shell(h), true, true) << f.NbShells() << flags(f);
        if (!f.Shape().IsNull()) BRep_Builder().Add(made, f.Shape());
        if (!f.ErrorFaces().IsNull()) BRep_Builder().Add(made, f.ErrorFaces());
      });
    }
    out = heal::text(made);
  }
}

static std::string run(const std::string &g, const S &s, uint64_t seed) {
  said.str("");
  std::string out;
  Rng r(seed);
  try {
    if (g == "edges") edges(s, r);
    else if (g == "overlap") overlap(s, r);
    else if (g == "curves") curves(s, r);
    else if (g == "surfaces") surfaces(s, r);
    else if (g == "transfer") transfer(s, r, out);
    else if (g == "build") build(s, r, out);
    else if (g == "counts") counts(s, r);
    else if (g == "order") order(s, r);
    else if (g == "wires") wires(s, r, out);
    else if (g == "switches") switches(s, r, out);
    else if (g == "tools") tools(s, r, out);
    else whole(g, s, r, out);
  } catch (const Standard_Failure &e) { said << "threw"; }
  return out;
}

static uint64_t seed_of(const std::string &name) {
  uint64_t h = 1469598103934665603ull;
  for (unsigned char c : name) h = (h ^ c) * 1099511628211ull;
  return h;
}
static std::string in_quotes(const std::string &s) {
  std::string o = "\"";
  for (char c : s) if (c == '\n') o += "\\n"; else o += c;
  return o + "\"";
}
static std::string base(const std::string &file) {
  std::string n = file.substr(file.rfind('/') + 1);
  return n.substr(0, n.rfind('.'));
}

int main(int argc, char **argv) {
  std::string first = argv[1];
  if (first == "--json") {
    oracle::Out out;
    out.begin(argv[2]);
    std::set<std::string> bodies;
    for (int i = 3; i < argc; ++i) {
      std::string a = argv[i], g = a.substr(0, a.find(':')), file = a.substr(a.find(':') + 1), in = heal::slurp(file), n = base(file);
      if (bodies.insert(n).second) out.case_("{\"body\":" + in_quotes(n) + ",\"text\":" + in_quotes(in) + "}");
      std::string t = run(g, heal::read(in), seed_of(n));
      out.case_("{\"op\":" + in_quotes(g) + ",\"on\":" + in_quotes(n) + ",\"out\":" + in_quotes(t) + ",\"says\":" + in_quotes(said.str()) + "}");
    }
    out.end();
    return 0;
  }
  std::string dir = argv[2];
  for (int i = 3; i < argc; ++i) {
    std::string n = base(argv[i]);
    pid_t p = fork();
    if (p == 0) {
      alarm(30);
      std::string t = run(first, heal::read(heal::slurp(argv[i])), seed_of(n));
      heal::save(dir + "/" + n + ".brep", t);
      heal::save(dir + "/" + n + ".txt", said.str() + "\n");
      _exit(0);
    }
    int st;
    waitpid(p, &st, 0);
    if (WIFSIGNALED(st)) { heal::save(dir + "/" + n + ".brep", ""); heal::save(dir + "/" + n + ".txt", "died of signal " + std::to_string(WTERMSIG(st)) + "\n"); }
  }
}
