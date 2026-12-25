// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Oracle for TopOpeBRepTool, as far as TopOpeBRepBuild_HBuilder reaches it, and for the classes of TopOpeBRepBuild
// that can be called alone. Each case is a shape (as the text of BRepTools::Write, read back first) with calls on its
// faces and edges. The argument is the number of calls per shape; with `rest` before it, the calls are those of the
// functions that no fillet needs.
#include "oracle.hxx"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Surface.hxx>
#include <Precision.hxx>
#include <ProjLib_ProjectedCurve.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopOpeBRepBuild_ShapeListOfShape.hxx>
// For IsUClosed, IsVClosed and LocalD1.
#define private public
#include <TopOpeBRepBuild_WireEdgeSet.hxx>
#undef private
#include <TopOpeBRepBuild_BlockBuilder.hxx>
#include <TopOpeBRepBuild_ShellFaceSet.hxx>
#include <TopOpeBRepBuild_SolidBuilder.hxx>
#include <TopOpeBRepBuild_FaceBuilder.hxx>
#include <TopOpeBRepBuild_Pave.hxx>
#include <TopOpeBRepBuild_PaveSet.hxx>
#include <TopOpeBRepBuild_PaveClassifier.hxx>
#include <TopOpeBRepBuild_EdgeBuilder.hxx>
#include <TopOpeBRepBuild_GTopo.hxx>
#include <TopOpeBRepBuild_ShellFaceClassifier.hxx>
#include <TopOpeBRepBuild_WireEdgeClassifier.hxx>
#include <TopOpeBRepBuild_WireToFace.hxx>
#include <TopOpeBRepBuild_Builder.hxx>
#include <TopOpeBRepDS_BuildTool.hxx>
#include <TopOpeBRepTool_GeomTool.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <TopOpeBRepTool_2d.hxx>
#include <TopOpeBRepTool_CORRISO.hxx>
#include <TopOpeBRepTool_CurveTool.hxx>
#include <TopOpeBRepTool_GEOMETRY.hxx>
#include <TopOpeBRepTool_HBoxTool.hxx>
#include <TopOpeBRepTool_PROJECT.hxx>
#include <TopOpeBRepTool_ShapeClassifier.hxx>
#include <TopOpeBRepTool_ShapeTool.hxx>
#include <TopOpeBRepTool_SC.hxx>
#include <TopOpeBRepTool_SolidClassifier.hxx>
#include <TopOpeBRepTool_TOOL.hxx>
#include <TopOpeBRepTool_TOPOLOGY.hxx>
#include <TopOpeBRepTool_tol.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir2d.hxx>
#include <gp_Pln.hxx>

#include <cstdlib>
#include <functional>
#include <sstream>
#include <sys/wait.h>
#include <unistd.h>

using oracle::num;

static std::string esc(const std::string& t) {
  std::string s = "\"";
  for (char c : t) {
    if (c == '\n') s += "\\n";
    else if (c == '"' || c == '\\') { s += '\\'; s += c; }
    else s += c;
  }
  return s + "\"";
}
static std::string text_of(const TopoDS_Shape& s) {
  std::ostringstream os;
  BRepTools::Write(s, os);
  return os.str();
}
static TopoDS_Shape read_back(const std::string& t) {
  std::istringstream is(t);
  TopoDS_Shape s;
  BRep_Builder b;
  BRepTools::Read(s, is, b);
  return s;
}

struct Calls {
  std::string json = "[";
  bool first = true;
  // A call: its name, the indices and numbers it was made with, and what it gave.
  void add(const char* name, const std::string& args, const std::function<std::string()>& f) {
    std::string r;
    if (std::getenv("WHAT")) std::fprintf(stderr, "%s %s\n", name, args.c_str());
    try { r = "[" + f() + "]"; } catch (const Standard_Failure& x) { r = "\"raises\""; if (std::getenv("WHY")) std::fprintf(stderr, "%s %s: %s\n", name, args.c_str(), x.what()); }
    json += std::string(first ? "" : ",\n") + "[\"" + name + "\",[" + args + "]," + r + "]";
    first = false;
  }
};
static std::string b(bool x) { return x ? "true" : "false"; }
template <class... T> static std::string nums(T... v) {
  std::string s;
  bool f = true;
  for (double x : {double(v)...}) { if (!f) s += ","; s += num(x); f = false; }
  return s;
}
static std::string pt(const gp_Pnt& p) { return nums(p.X(), p.Y(), p.Z()); }
static std::string vc(const gp_Vec& p) { return nums(p.X(), p.Y(), p.Z()); }
static std::string p2(const gp_Pnt2d& p) { return nums(p.X(), p.Y()); }
// A curve by points and by its ends.
static std::string curve(const occ::handle<Geom2d_Curve>& c, double f, double l) {
  if (c.IsNull()) return "null";
  std::string s = "[" + esc(c->DynamicType()->Name());
  for (double t : {0.0, 0.3, 0.7, 1.0}) {
    gp_Pnt2d p;
    gp_Vec2d v;
    c->D1((1 - t) * f + t * l, p, v);
    s += "," + nums(p.X(), p.Y(), v.X(), v.Y());
  }
  return s + "]";
}

struct Shape {
  TopoDS_Shape s;
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> faces, edges, vertices, wires;
  const TopoDS_Face& f(int i) const { return TopoDS::Face(faces(i)); }
  const TopoDS_Edge& e(int i) const { return TopoDS::Edge(edges(i)); }
};

static TopoDS_Face spline_wall() {
  NCollection_Array1<gp_Pnt> p(1, 6);
  double z[] = {0, 2, 1, 3, 2.5, 4};
  for (int i = 1; i <= 6; i++) p(i) = gp_Pnt(3.0 * i, z[i - 1], 0);
  occ::handle<Geom_BSplineCurve> c = GeomAPI_PointsToBSpline(p).Curve();
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(c);
  return TopoDS::Face(BRepPrimAPI_MakePrism(e, gp_Vec(1, 0.5, 7)).Shape());
}
static TopoDS_Shape turned() {
  NCollection_Array1<gp_Pnt> p(1, 4);
  p(1) = gp_Pnt(5, 0, 0);
  p(2) = gp_Pnt(7, 0, 2);
  p(3) = gp_Pnt(4, 0, 5);
  p(4) = gp_Pnt(6, 0, 8);
  occ::handle<Geom_BSplineCurve> c = GeomAPI_PointsToBSpline(p).Curve();
  BRepBuilderAPI_MakeWire w;
  w.Add(BRepBuilderAPI_MakeEdge(c));
  w.Add(BRepBuilderAPI_MakeEdge(p(4), gp_Pnt(0, 0, 8)));
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 8), gp_Pnt(0, 0, 0)));
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), p(1)));
  return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w.Wire()).Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))).Shape();
}

static std::vector<std::pair<std::string, TopoDS_Shape>> shapes() {
  std::vector<std::pair<std::string, TopoDS_Shape>> l;
  l.push_back({"box", BRepPrimAPI_MakeBox(gp_Pnt(-1, 2, 0), 10, 6, 4).Shape()});
  l.push_back({"cylinder", BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(1, 2, 3), gp_Dir(0.2, 0.3, 1)), 4, 9).Shape()});
  l.push_back({"cone", BRepPrimAPI_MakeCone(5, 0, 7).Shape()});
  l.push_back({"frustum", BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 1, 0), gp_Dir(1, 0, 1)), 5, 2, 6, 4.0).Shape()});
  l.push_back({"sphere", BRepPrimAPI_MakeSphere(gp_Pnt(3, 0, 0), 5).Shape()});
  l.push_back({"torus", BRepPrimAPI_MakeTorus(8, 2).Shape()});
  TopoDS_Shape box = BRepPrimAPI_MakeBox(gp_Pnt(-6, -6, 0), 12, 12, 5).Shape();
  TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1)), 3, 9).Shape();
  l.push_back({"boss", BRepAlgoAPI_Fuse(box, cyl).Shape()});
  l.push_back({"hole", BRepAlgoAPI_Cut(box, cyl).Shape()});
  l.push_back({"ball_corner", BRepAlgoAPI_Cut(box, BRepPrimAPI_MakeSphere(gp_Pnt(6, 6, 5), 4).Shape()).Shape()});
  gp_Trsf t;
  t.SetRotation(gp_Ax1(gp_Pnt(1, 1, 0), gp_Dir(0, 1, 1)), 0.7);
  l.push_back({"moved", l[6].second.Moved(TopLoc_Location(t))});
  l.push_back({"wall", spline_wall()});
  l.push_back({"turned", turned()});
  return l;
}

// Does the edge lie on the surface of the face? The projection of others is slow and no use.
static bool lies_on(const TopoDS_Edge& e, const TopoDS_Face& f) {
  double a, z;
  FUN_tool_bounds(e, a, z);
  BRepAdaptor_Curve bc(e);
  for (double t : {0.0, 0.21, 0.5, 0.83, 1.0}) {
    gp_Pnt2d q;
    double d;
    if (!FUN_tool_projPonF(bc.Value((1 - t) * a + t * z), f, q, d) || d > 1e-5) return false;
  }
  return true;
}
// The 3D curve of an edge as an edge of its own, without vertices and curves on faces.
static TopoDS_Edge bare(const TopoDS_Edge& e) {
  double a, z;
  occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, z);
  TopoDS_Edge x;
  BRep_Builder B;
  B.MakeEdge(x, c, 1e-7);
  B.Range(x, a, z);
  return x;
}

// OCCT ends the program where the projection gives a null curve: such an edge raises here.
static void check_projection(const TopoDS_Edge& e, const TopoDS_Face& f, bool trim) {
  double a, z;
  if (!BRep_Tool::CurveOnSurface(e, f, a, z).IsNull()) return;
  occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, z);
  occ::handle<GeomAdaptor_Curve> gac = trim ? new GeomAdaptor_Curve(c, a, z) : new GeomAdaptor_Curve(c);
  ProjLib_ProjectedCurve pc(new BRepAdaptor_Surface(f, false), gac);
  if (pc.GetType() == GeomAbs_BSplineCurve && pc.BSpline().IsNull()) throw Standard_Failure("null projection");
}

static void calls_on(Calls& c, const Shape& s, oracle::Rng& r, int n) {
  int nf = s.faces.Extent(), ne = s.edges.Extent(), nv = s.vertices.Extent();
  auto pick = [&](int k) { return 1 + int(r.next() % uint64_t(k)); };
  auto on_edge = [&](const TopoDS_Edge& e, double t) {
    double f, l;
    FUN_tool_bounds(e, f, l);
    return (1 - t) * f + t * l;
  };
  for (int i = 0; i < n; i++) {
    int ie = pick(ne), je = pick(ne), iff = pick(nf), jf = pick(nf), iv = pick(nv);
    TopoDS_Edge e = s.e(ie), e2 = s.e(je);
    if (r.next() % 2) e.Reverse();
    if (r.next() % 3 == 0) e2.Reverse();
    TopoDS_Face f = s.f(iff), f2 = s.f(jf);
    int oe = e.Orientation(), oe2 = e2.Orientation(), of = f.Orientation();
    double t = r.uniform(-0.1, 1.1), par = 0;
    bool degenerated = BRep_Tool::Degenerated(e);
    if (!degenerated) par = on_edge(e, t);
    BRepAdaptor_Surface bas(f);
    double u = r.uniform(bas.FirstUParameter(), bas.LastUParameter());
    double v = r.uniform(bas.FirstVParameter(), bas.LastVParameter());
    if (i % 5 == 0) v = r.next() % 2 ? bas.FirstVParameter() : bas.LastVParameter();
    gp_Pnt2d uv(u, v);
    gp_Pnt p = bas.Value(u, v).Translated(gp_Vec(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(-1, 1)));
    std::string E = std::to_string(ie) + "," + std::to_string(oe);
    std::string E2 = std::to_string(je) + "," + std::to_string(oe2);
    std::string F = std::to_string(iff), F2 = std::to_string(jf);

    c.add("ng_s", F + "," + p2(uv), [&] { return vc(gp_Vec(FUN_tool_ngS(uv, BRep_Tool::Surface(f)))); });
    c.add("nggeom_f", F + "," + p2(uv), [&] { return vc(FUN_tool_nggeomF(uv, f)); });
    c.add("nt", F + "," + p2(uv), [&] {
      gp_Dir d;
      return TopOpeBRepTool_TOOL::Nt(uv, f, d) ? vc(gp_Vec(d)) : std::string("false");
    });
    c.add("proj_f", F + "," + pt(p), [&] {
      gp_Pnt2d q;
      double d;
      return FUN_tool_projPonF(p, f, q, d) ? nums(q.X(), q.Y(), d) : std::string("false");
    });
    c.add("proj_bounded_f", F + "," + pt(p), [&] {
      gp_Pnt2d q;
      double d;
      return FUN_tool_projPonboundedF(p, f, q, d) ? nums(q.X(), q.Y(), d) : std::string("false");
    });
    c.add("adjust", F + "," + nums(u + 7 * t, v - 5 * t), [&] {
      double x = u + 7 * t, y = v - 5 * t;
      TopOpeBRepTool_ShapeTool::AdjustOnPeriodic(f, x, y);
      return nums(x, y);
    });
    c.add("faces_so", F + "," + F2, [&] { return b(TopOpeBRepTool_ShapeTool::ShapesSameOriented(f, f2)); });
    c.add("orient", E + "," + F, [&] {
      TopAbs_Orientation o1, o2;
      bool k1 = FUN_tool_orientEinF(e, f, o1), k2 = FUN_tool_orientEinFFORWARD(e, f, o2);
      return b(k1) + "," + std::to_string(int(o1)) + "," + b(k2) + "," + std::to_string(int(o2));
    });
    if (degenerated || lies_on(e, f)) c.add("has_curve", E + "," + F, [&] { return b(FC2D_HasC3D(e)) + "," + b(FC2D_HasCurveOnSurface(e, f)); });
    if (degenerated) continue;
    c.add("value_e", E + "," + num(par), [&] {
      gp_Pnt q;
      return FUN_tool_value(par, e, q) ? pt(q) : std::string("false");
    });
    c.add("tangent", E + "," + num(par), [&] {
      gp_Vec q;
      return TopOpeBRepTool_TOOL::TggeomE(par, e, q) ? vc(q) : std::string("false");
    });
    c.add("edge_data", E + "," + num(par), [&] {
      gp_Dir T, N;
      double C;
      double tol = TopOpeBRepTool_ShapeTool::EdgeData(e, par, T, N, C);
      return nums(tol, T.X(), T.Y(), T.Z(), C);
    });
    c.add("proj_e", E + "," + pt(p), [&] {
      double q, d;
      return FUN_tool_projPonE(p, e, q, d) ? nums(q, d) : std::string("false");
    });
    if (!BRep_Tool::Degenerated(e2)) {
      c.add("edges_so", E + "," + E2, [&] { return b(TopOpeBRepTool_ShapeTool::ShapesSameOriented(e, e2)); });
      c.add("curves_so", E + "," + E2, [&] {
        bool so = false;
        return FUN_tool_curvesSO(e, e2, so) ? b(so) : std::string("null");
      });
      c.add("par_e", E + "," + num(par) + "," + E2, [&] {
        double q;
        return FUN_tool_parE(e, par, e2, q, 1.5) ? num(q) : std::string("false");
      });
    }
    c.add("par_f", E + "," + num(par) + "," + F, [&] {
      gp_Pnt2d q;
      return FUN_tool_parF(e, par, f, q, 1.5) ? p2(q) : std::string("false");
    });
    if (lies_on(e, f)) {
    c.add("curve_on_f", E + "," + F + "," + b(i % 2), [&] {
      double a, z, tol;
      check_projection(e, f, i % 2);
      occ::handle<Geom2d_Curve> pc = FC2D_CurveOnSurface(e, f, a, z, tol, i % 2);
      bool iu, iv;
      gp_Dir2d d;
      gp_Pnt2d o;
      bool iso = TopOpeBRepTool_TOOL::UVISO(pc, iu, iv, d, o);
      return nums(a, z, tol) + "," + curve(pc, a, z) + "," + b(iso) + "," + b(iu) + "," + b(iv);
    });
    c.add("curve_beside", E + "," + F + "," + E2, [&] {
      double a, z, tol;
      check_projection(e, f, true);
      occ::handle<Geom2d_Curve> pc = FC2D_CurveOnSurface(e, f, e2, a, z, tol, true);
      return nums(a, z, tol) + "," + curve(pc, a, z);
    });
    c.add("paron_ef", E + "," + num(par) + "," + F, [&] {
      gp_Pnt2d q;
      check_projection(e, f, false);
      return FUN_tool_paronEF(e, par, f, q) ? p2(q) : std::string("false");
    });
    }
    if (s.s.ShapeType() < TopAbs_SHELL && lies_on(e, f) && lies_on(e2, f)) {
      c.add("classify_e", E + "," + F + "," + E2, [&] {
        check_projection(e, f, true);
        TopOpeBRepTool_ShapeClassifier k;
        int a = k.StateShapeShape(e, s.s), d = k.StateShapeShape(e, f, 1);
        NCollection_List<TopoDS_Shape> avoid;
        avoid.Append(e2);
        int g = k.StateShapeShape(f, avoid, s.s);
        return nums(a, d, g);
      });
      c.add("classify_p", pt(p), [&] {
        TopOpeBRepTool_SolidClassifier k;
        TopExp_Explorer x(s.s, TopAbs_SOLID), y(s.s, TopAbs_SHELL);
        int a = k.Classify(TopoDS::Solid(x.Current()), p, 1e-7);
        int d = k.Classify(TopoDS::Shell(y.Current()), p, 1e-7);
        return nums(a, d);
      });
    }
    c.add("split_e", E + "," + num(t), [&] {
      TopoDS_Shape x;
      FUN_ds_CopyEdge(e, x);
      BRep_Builder B;
      TopExp_Explorer ex(e, TopAbs_VERTEX);
      for (; ex.More(); ex.Next()) {
        B.Add(x, ex.Current());
        FUN_ds_Parameter(x, ex.Current(), BRep_Tool::Parameter(TopoDS::Vertex(ex.Current()), e));
      }
      double w = on_edge(e, 0.25 + 0.5 * std::abs(t));
      TopoDS_Vertex m;
      B.MakeVertex(m, BRepAdaptor_Curve(e).Value(w), 1e-7);
      m.Orientation(TopAbs_INTERNAL);
      B.Add(x, m);
      FUN_ds_Parameter(x, m, w);
      NCollection_List<TopoDS_Shape> l;
      bool ok = TopOpeBRepTool_TOOL::SplitE(TopoDS::Edge(x), l);
      TopoDS_Compound all;
      B.MakeCompound(all);
      B.Add(all, x);
      for (auto it = l.begin(); it != l.end(); ++it) B.Add(all, *it);
      return b(ok) + "," + esc(text_of(all));
    });
    (void)iv;
  }
  for (int i = 1; i <= nf; i++) {
    const TopoDS_Face& f = s.f(i);
    std::string F = std::to_string(i);
    c.add("face", F, [&] {
      bool uc = false, vc_ = false;
      double up = 0, vp = 0, tol;
      bool cl = FUN_tool_closedS(f, uc, up, vc_, vp);
      FTOL_FaceTolerances3d(f, s.f(1), tol);
      Bnd_Box B;
      TopOpeBRepTool_HBoxTool::ComputeBox(f, B);
      double x0, y0, z0, x1, y1, z1;
      B.Get(x0, y0, z0, x1, y1, z1);
      return b(cl) + "," + b(uc) + "," + num(up) + "," + b(vc_) + "," + num(vp) + "," + b(FUN_tool_plane(f)) + "," +
             nums(TopOpeBRepTool_TOOL::minDUV(f), TopOpeBRepTool_ShapeTool::Resolution3d(f, 1e-5), FUN_tool_maxtol(f), tol,
                  x0, y0, z0, x1, y1, z1);
    });
    for (int j = 1; j <= ne; j++) {
      if (BRep_Tool::Degenerated(s.e(j)) || !lies_on(s.e(j), f)) continue;
      c.add("bare_curve", F + "," + std::to_string(j), [&] {
        TopoDS_Edge x = bare(s.e(j));
        std::string r1;
        double a, z, tol;
        // A whole line on a surface that is no quadric: its approximation is noise.
        bool whole_line = BRepAdaptor_Curve(x).GetType() == GeomAbs_Line && BRepAdaptor_Surface(f).GetType() > GeomAbs_Torus;
        for (bool trim : {true, false}) {
          if (!trim && whole_line) continue;
          check_projection(x, f, trim);
          occ::handle<Geom2d_Curve> pc = FC2D_CurveOnSurface(x, f, a, z, tol, trim);
          r1 += nums(a, z, tol) + "," + curve(pc, a, z) + ",";
        }
        occ::handle<Geom2d_Curve> pc = FC2D_CurveOnSurface(x, f, s.e(j), a, z, tol, true);
        r1 += curve(pc, a, z);
        gp_Pnt2d q;
        if (!whole_line) r1 += FUN_tool_paronEF(x, 0.4 * a + 0.6 * z, f, q) ? "," + p2(q) : std::string(",false");
        bool ok = FUN_tool_pcurveonF(f, x);
        return r1 + "," + b(ok) + "," + esc(text_of(x));
      });
      c.add("recadre", F + "," + std::to_string(j), [&] {
        TopOpeBRepTool_CORRISO k(f);
        check_projection(s.e(j), f, false);
        TopoDS_Compound two;
        BRep_Builder B;
        B.MakeCompound(two);
        B.Add(two, s.e(j));
        bool ok = k.Init(two);
        double per, par;
        bool onU = k.Refclosed(1, per);
        int a = k.EdgeOUTofBoundsUV(s.e(j), onU, k.Tol(1, 1e-7), par);
        return b(ok) + "," + b(onU) + "," + std::to_string(a) + "," + num(par);
      });
    }
  }
}

// The blocks of a set: how many elements each has.
static std::string blocks(TopOpeBRepBuild_ShapeSet& ss) {
  TopOpeBRepBuild_BlockBuilder bb(ss);
  std::string s = "[";
  bool first = true;
  for (bb.InitBlock(); bb.MoreBlock(); bb.NextBlock()) {
    TopOpeBRepBuild_BlockIterator it = bb.BlockIterator();
    s += std::string(first ? "" : ",") + "[" + b(bb.CurrentBlockIsRegular());
    for (it.Initialize(); it.More(); it.Next()) s += "," + std::to_string(int(bb.Element(it).Orientation()));
    s += "]";
    first = false;
  }
  return s + "]";
}

static void sets_on(Calls& c, const Shape& s) {
  for (int i = 1; i <= s.faces.Extent(); i++) {
    const TopoDS_Face& f = s.f(i);
    c.add("wire_edge_set", std::to_string(i), [&] {
      TopOpeBRepBuild_WireEdgeSet wes(f);
      TopExp_Explorer x(f.Oriented(TopAbs_FORWARD), TopAbs_EDGE);
      for (; x.More(); x.Next()) wes.AddStartElement(x.Current());
      std::string r = blocks(wes);
      TopOpeBRepBuild_FaceBuilder fb(wes, f);
      r += ",[";
      bool first = true;
      for (fb.InitFace(); fb.MoreFace(); fb.NextFace()) {
        r += std::string(first ? "" : ",") + std::to_string(fb.InitWire());
        first = false;
      }
      return r + "]";
    });
  }
  if (s.s.ShapeType() > TopAbs_SOLID) return;
  // How many bodies as faces, and how many as shells: far from each other, then one in the other.
  for (int mode = 0; mode < 6; mode++) c.add("shell_face_set", std::to_string(mode), [&] {
    TopOpeBRepBuild_ShellFaceSet sfs;
    int as_faces = mode % 3 == 1 ? 1 : 2, as_shells = mode % 3;
    for (int k = 0; k < as_faces + as_shells; k++) {
      gp_Trsf t;
      if (mode < 3) t.SetTranslation(gp_Vec(100 * k, 0, 0));
      else t.SetScale(gp_Pnt(1, 1, 1.5), k == 0 ? 1.0 : 0.01 * k);
      TopoDS_Shape other = BRepBuilderAPI_Transform(s.s, t, true).Shape();
      for (TopExp_Explorer y(other, k < as_faces ? TopAbs_FACE : TopAbs_SHELL); y.More(); y.Next())
        if (k < as_faces) sfs.AddStartElement(y.Current());
        else sfs.AddShape(y.Current());
    }
    std::string r = blocks(sfs);
    TopOpeBRepBuild_SolidBuilder sb(sfs);
    r += ",[";
    bool first = true;
    for (sb.InitSolid(); sb.MoreSolid(); sb.NextSolid()) {
      r += std::string(first ? "" : ",") + "[" + std::to_string(sb.InitShell());
      for (; sb.MoreShell(); sb.NextShell()) r += "," + (sb.IsOldShell() ? std::string("0") : std::to_string(sb.InitFace()));
      r += "]";
      first = false;
    }
    return r + "]";
  });
}

static void paves_on(Calls& c, const Shape& s, oracle::Rng& r, int n) {
  for (int i = 0; i < n; i++) {
    int ie = 1 + int(r.next() % uint64_t(s.edges.Extent()));
    TopoDS_Edge e = TopoDS::Edge(s.e(ie).Oriented(TopAbs_FORWARD));
    if (BRep_Tool::Degenerated(e)) continue;
    double f, l;
    FUN_tool_bounds(e, f, l);
    int k = 1 + int(r.next() % 4);
    std::vector<double> par;
    std::vector<int> ori;
    for (int j = 0; j < k; j++) {
      double t = r.uniform(0, 1);
      if (r.next() % 8 == 0) t = 0;
      if (r.next() % 8 == 0) t = 1;
      par.push_back((1 - t) * f + t * l);
      ori.push_back(int(r.next() % 4));
    }
    std::string a = std::to_string(ie);
    for (int j = 0; j < k; j++) a += "," + num(par[j]) + "," + std::to_string(ori[j]);
    c.add("paves", a, [&] {
      TopOpeBRepBuild_PaveSet pvs(e);
      BRep_Builder B;
      for (int j = 0; j < k; j++) {
        TopoDS_Vertex v;
        B.MakeVertex(v, BRepAdaptor_Curve(e).Value(par[j]), 1e-7);
        // At an end, sometimes the vertex of the edge.
        TopoDS_Vertex vf, vl;
        TopExp::Vertices(e, vf, vl);
        if (j % 2 == 0 && par[j] == f) v = vf;
        if (j % 2 == 0 && par[j] == l) v = vl;
        v.Orientation(TopAbs_Orientation(ori[j]));
        pvs.Append(new TopOpeBRepBuild_Pave(v, par[j], false));
      }
      TopOpeBRepBuild_PaveClassifier vcl(e);
      bool eq = pvs.HasEqualParameters();
      if (eq) vcl.SetFirstParameter(pvs.EqualParameters());
      bool closed = pvs.ClosedVertices();
      vcl.ClosedVertices(closed);
      std::string s1 = b(eq) + "," + num(pvs.EqualParameters()) + "," + b(closed) + ",[";
      bool first = true;
      for (pvs.InitLoop(); pvs.MoreLoop(); pvs.NextLoop()) {
        occ::handle<TopOpeBRepBuild_Pave> pv = occ::down_cast<TopOpeBRepBuild_Pave>(pvs.Loop());
        s1 += std::string(first ? "" : ",") + num(pv->Parameter()) + "," + std::to_string(int(pv->Vertex().Orientation())) + "," +
              b(pv->IsShape());
        first = false;
      }
      s1 += "],[";
      TopOpeBRepBuild_EdgeBuilder ebu(pvs, vcl);
      first = true;
      for (ebu.InitEdge(); ebu.MoreEdge(); ebu.NextEdge()) {
        s1 += first ? "[" : ",[";
        first = false;
        bool ff = true;
        for (ebu.InitVertex(); ebu.MoreVertex(); ebu.NextVertex()) {
          s1 += std::string(ff ? "" : ",") + num(ebu.Parameter()) + "," + std::to_string(int(ebu.Vertex().Orientation()));
          ff = false;
        }
        s1 += "]";
      }
      return s1 + "]";
    });
  }
}

// ---------------------------------------------------------------------------------------------------------------------

// A square with wires in it, some in others, some with a vertex or an edge in common.
static TopoDS_Face many_wires() {
  auto pnt = [](double x, double y) { return gp_Pnt(x, y, 2); };
  auto vertex = [&](double x, double y) { return BRepBuilderAPI_MakeVertex(pnt(x, y)).Vertex(); };
  auto ring = [](const std::vector<TopoDS_Vertex>& v) {
    BRepBuilderAPI_MakeWire w;
    for (size_t i = 0; i < v.size(); i++) w.Add(BRepBuilderAPI_MakeEdge(v[i], v[(i + 1) % v.size()]).Edge());
    return w.Wire();
  };
  auto circle = [&](double x, double y, double r) {
    return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(pnt(x, y), gp_Dir(0, 0, 1)), r)).Edge()).Wire();
  };
  TopoDS_Vertex shared = vertex(4, 4);
  TopoDS_Face f = BRepBuilderAPI_MakeFace(gp_Pln(pnt(0, 0), gp_Dir(0, 0, 1)), ring({vertex(-10, -10), vertex(10, -10), vertex(10, 10), vertex(-10, 10)})).Face();
  BRep_Builder B;
  B.Add(f, circle(-5, -5, 3));
  B.Add(f, circle(-5, -5, 1).Reversed());
  B.Add(f, ring({shared, vertex(8, 4), vertex(6, 8)}));
  B.Add(f, ring({shared, vertex(0, 4), vertex(1, 1)}).Reversed());
  // Along an edge of the last but one, on its other side.
  B.Add(f, ring({shared, vertex(7, 4), vertex(6, 1)}));
  B.Add(f, ring({vertex(5.5, 5), vertex(6.5, 5), vertex(6, 6)}));
  return f;
}

static void rest_on(Calls& c, const Shape& s, const std::string& text, oracle::Rng& r, int n) {
  int nf = s.faces.Extent(), ne = s.edges.Extent(), nv = s.vertices.Extent();
  auto pick = [&](int k) { return 1 + int(r.next() % uint64_t(k)); };
  // The number and the orientation of a vertex or an edge.
  auto ref = [](const NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>& m, const TopoDS_Shape& x) {
    return std::to_string(m.FindIndex(x)) + "," + std::to_string(int(x.Orientation()));
  };
  for (int i = 0; i < n; i++) {
    int ie = pick(ne), iff = pick(nf), jf = pick(nf), iv = pick(nv);
    TopoDS_Edge e = s.e(ie);
    if (r.next() % 2) e.Reverse();
    TopoDS_Face f = s.f(iff), f2 = s.f(jf);
    // Mostly a vertex of the edge.
    TopExp_Explorer ofe(e, TopAbs_VERTEX);
    if (r.next() % 4 && ofe.More()) {
      TopoDS_Shape a = ofe.Current();
      ofe.Next();
      iv = s.vertices.FindIndex(r.next() % 2 && ofe.More() ? ofe.Current() : a);
    }
    TopoDS_Vertex v = TopoDS::Vertex(s.vertices(iv));
    bool degenerated = BRep_Tool::Degenerated(e), chk = r.next() % 2;
    double t = r.uniform(0, 1), a = 0, z = 0;
    if (!degenerated) FUN_tool_bounds(e, a, z);
    double par = (1 - t) * a + t * z;
    BRepAdaptor_Surface bas(f);
    gp_Pnt2d uv(r.uniform(bas.FirstUParameter(), bas.LastUParameter()), r.uniform(bas.FirstVParameter(), bas.LastVParameter()));
    gp_Vec off(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(-1, 1));
    gp_Pnt p = bas.Value(uv.X(), uv.Y()).Translated(off);
    std::string E = std::to_string(ie) + "," + std::to_string(int(e.Orientation()));
    std::string F = std::to_string(iff), F2 = std::to_string(jf), V = std::to_string(iv);

    c.add("value_f", F + "," + p2(uv), [&] {
      gp_Pnt q;
      bool ok = FUN_tool_value(uv, f, q);
      return b(ok) + "," + pt(q);
    });
    c.add("orient_v", V + "," + E, [&] { return std::to_string(FUN_tool_orientVinE(v, e)); });
    c.add("orient_in", V + "," + E + "," + F + "," + b(chk), [&] {
      auto in = [&](const TopoDS_Shape& x, const TopoDS_Shape& y) { return std::to_string(TopOpeBRepTool_TOOL::OriinSor(x, y, chk)); };
      return in(v, e) + "," + in(e, f) + "," + in(v, f) + "," + in(f, s.s) + "," + in(e, s.s);
    });
    c.add("closes", E + "," + F, [&] { return b(TopOpeBRepTool_TOOL::ClosedS(f)) + "," + b(TopOpeBRepTool_TOOL::IsClosingE(e, f)); });
    c.add("e_shared", V + "," + F + "," + F2, [&] {
      TopoDS_Shape x;
      return FUN_tool_Eshared(v, f, f2, x) ? ref(s.edges, x) : std::string("false");
    });
    c.add("p_on_f", F + "," + pt(p) + "," + b(chk), [&] {
      TopOpeBRepTool_ShapeClassifier k;
      k.SameDomain(chk);
      return std::to_string(int(FSC_StatePonFace(p, f, k)));
    });
    if (degenerated ? FC2D_HasCurveOnSurface(e, f) : lies_on(e, f)) c.add("set", E + "," + F, [&] {
      if (!degenerated) check_projection(e, f, true);
      TopOpeBRepBuild_WireEdgeSet w(f);
      return b(w.IsClosed(e)) + "," + b(w.IsUClosed(e)) + "," + b(w.IsVClosed(e));
    });
    int kind = int(r.next() % 6);
    c.add("classify", E + "," + F + "," + F2 + "," + V + "," + std::to_string(kind) + "," + vc(off) + "," + b(chk), [&] {
      gp_Trsf m;
      m.SetTranslation(off * 2);
      TopoDS_Shape moved = BRepBuilderAPI_Transform(s.s, m, true).Shape();
      TopoDS_Shape of = kind == 0 ? TopoDS_Shape(v) : kind == 1 ? TopoDS_Shape(e) : kind == 2 ? TopExp_Explorer(f, TopAbs_WIRE).Current() : kind == 3 ? TopoDS_Shape(f) : kind == 4 ? TopExp_Explorer(s.s, TopAbs_SHELL).Current() : s.s;
      TopOpeBRepTool_ShapeClassifier k;
      std::string l;
      auto told = [&](TopAbs_State st) {
        l += (l.empty() ? "" : ",") + std::to_string(int(st));
        try { l += "," + pt(k.P3D()); } catch (const Standard_Failure&) { l += ",null"; }
        try { l += "," + p2(k.P2D()); } catch (const Standard_Failure&) { l += ",null"; }
      };
      told(k.StateShapeShape(of, moved, 0));
      told(k.StateShapeShape(of, chk ? TopoDS_Shape(e) : TopoDS_Shape(f2), moved));
      NCollection_List<TopoDS_Shape> avoid;
      avoid.Append(chk ? TopoDS_Shape(e) : TopoDS_Shape(f2));
      avoid.Append(chk ? TopExp_Explorer(f, TopAbs_EDGE).Current() : TopoDS_Shape(f));
      told(k.StateShapeShape(of, avoid, moved));
      told(k.StateShapeShape(of, moved.Oriented(TopAbs_INTERNAL), 0));
      if (kind == 1 || kind == 3) {
        // In a face of the same domain: the edge or the first edge of the face lies on it.
        const TopoDS_Shape same = f;
        TopoDS_Edge on = kind == 3 ? TopoDS::Edge(TopExp_Explorer(f, TopAbs_EDGE).Current()) : e;
        if (!BRep_Tool::Degenerated(on) && lies_on(on, f)) told(k.StateShapeShape(of, same, 1));
      }
      return l;
    });
    if (degenerated) continue;
    c.add("ends", E, [&] {
      NCollection_Array1<TopoDS_Shape> l(1, 2);
      TopOpeBRepTool_TOOL::Vertices(e, l);
      return ref(s.vertices, l(1)) + "," + ref(s.vertices, l(2)) + "," + nums(TopOpeBRepTool_TOOL::ParE(1, e), TopOpeBRepTool_TOOL::ParE(2, e));
    });
    c.add("tg_inside", V + "," + E, [&] {
      gp_Vec tg;
      int ov = 0;
      bool ok = TopOpeBRepTool_TOOL::TgINSIDE(v, e, tg, ov);
      return b(ok) + "," + std::to_string(ov) + "," + vc(tg);
    });
    double far = i % 3 == 0 ? 0 : i % 3 == 1 ? 3e-8 : 1;
    c.add("par_v", V + "," + E + "," + vc(off * far), [&] {
      TopoDS_Vertex x = far == 0 ? v : BRepBuilderAPI_MakeVertex(BRep_Tool::Pnt(v).Translated(off * far)).Vertex();
      double q = 0;
      return FUN_tool_parVonE(x, e, q) ? num(q) : std::string("false");
    });
    c.add("proj_c", E + "," + pt(p), [&] {
      double q = 0, d = 0;
      return FUN_tool_projPonC(p, BRepAdaptor_Curve(e), q, d) ? nums(q, d) : std::string("false");
    });
    c.add("local_d1", E + "," + F + "," + V, [&] {
      gp_Pnt2d q;
      gp_Vec2d d;
      TopOpeBRepBuild_WireEdgeSet(f).LocalD1(f, e, v, q, d);
      return nums(d.X(), d.Y());
    });
    if (!lies_on(e, f)) continue;
    c.add("ng_at", E + "," + num(par) + "," + F, [&] {
      gp_Vec ng;
      check_projection(e, f, false);
      return FUN_tool_nggeomF(par, e, f, ng) ? vc(ng) : std::string("false");
    });
    c.add("ng_beside", E + "," + num(par) + "," + F, [&] {
      gp_Vec ng;
      return FUN_tool_nggeomF(par, bare(e), f, ng) ? vc(ng) : std::string("false");
    });
    c.add("par_f_near", E + "," + num(par) + "," + F, [&] {
      gp_Pnt2d q;
      return FUN_tool_parF(e, par, f, q) ? p2(q) : std::string("false");
    });
    c.add("move_uv", E + "," + F + "," + nums(off.X(), off.Y()), [&] {
      TopoDS_Shape again = read_back(text);
      NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> faces, edges;
      TopExp::MapShapes(again, TopAbs_FACE, faces);
      TopExp::MapShapes(again, TopAbs_EDGE, edges);
      TopoDS_Edge x = TopoDS::Edge(edges(ie).Oriented(e.Orientation()));
      TopoDS_Face y = TopoDS::Face(faces(iff));
      check_projection(x, y, false);
      bool ok = TopOpeBRepTool_TOOL::TrslUVModifE(gp_Vec2d(off.X(), off.Y()), y, x);
      double f1, l1;
      occ::handle<Geom2d_Curve> pc = BRep_Tool::CurveOnSurface(x, y, f1, l1);
      return b(ok) + "," + nums(f1, l1) + "," + curve(pc, f1, l1);
    });
  }
  for (int i = 1; i <= nf; i++) {
    const TopoDS_Face& f = s.f(i);
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> wires;
    TopExp::MapShapes(f, TopAbs_WIRE, wires);
    if (wires.Extent() < 2) continue;
    c.add("wires", std::to_string(i), [&] {
      TopOpeBRepBuild_BlockBuilder bb;
      TopOpeBRepBuild_WireEdgeClassifier k(f, bb);
      std::string l;
      for (int j = 1; j <= wires.Extent(); j++)
        for (int m = 1; m <= wires.Extent(); m++) {
          l += (l.empty() ? "" : ",") + std::to_string(int(k.CompareShapes(wires(j), wires(m))));
          TopoDS_Shape e = TopExp_Explorer(wires(j), TopAbs_EDGE).Current();
          l += "," + std::to_string(int(k.CompareShapes(e, wires(m)))) + "," + std::to_string(int(k.CompareElementToShape(e, wires(m))));
          if (m == j) continue;
          // A wire with the edges of both: those of the first do not decide.
          TopoDS_Wire both;
          BRep_Builder B;
          B.MakeWire(both);
          for (int w : {j, m}) for (TopExp_Explorer x(wires(w), TopAbs_EDGE); x.More(); x.Next()) B.Add(both, x.Current());
          l += "," + std::to_string(int(k.CompareShapes(wires(j), both))) + "," + std::to_string(int(k.CompareShapes(both, wires(j))));
        }
      return l;
    });
    c.add("wire_to_face", std::to_string(i), [&] {
      TopOpeBRepBuild_WireToFace w;
      for (int j = 1; j <= wires.Extent(); j++) w.AddWire(TopoDS::Wire(wires(j)));
      NCollection_List<TopoDS_Shape> l;
      w.MakeFaces(f, l);
      TopoDS_Compound all;
      BRep_Builder B;
      B.MakeCompound(all);
      for (const TopoDS_Shape& x : l) B.Add(all, x);
      return esc(text_of(all));
    });
  }
  // Circles on the faces, turned beyond the end of the period.
  for (int i = 0; i < 4 * n; i++) {
    int ie = pick(ne), iff = pick(nf);
    double turn = r.uniform(-7, 7), from = r.uniform(0, 1), to = r.uniform(0, 1);
    if (from > to) std::swap(from, to);
    const TopoDS_Edge& e = s.e(ie);
    if (BRep_Tool::Degenerated(e) || BRepAdaptor_Curve(e).GetType() != GeomAbs_Circle || !lies_on(e, s.f(iff))) continue;
    c.add("turned", std::to_string(ie) + "," + std::to_string(iff) + "," + nums(turn, from, to), [&] {
      double a, z;
      TopoDS_Edge x = bare(e);
      BRep_Tool::Range(x, a, z);
      BRep_Builder().Range(x, turn + (1 - from) * a + from * z, turn + (1 - to) * a + to * z);
      check_projection(x, s.f(iff), false);
      TopOpeBRepTool_CORRISO k(s.f(iff));
      std::string l = b(k.Init(x));
      for (bool onU : {true, false}) {
        double per = 0, p1 = 0;
        bool closed = k.Refclosed(onU ? 1 : 2, per);
        double tol = k.Tol(onU ? 1 : 2, 1e-7);
        int what = k.EdgeOUTofBoundsUV(x, onU, tol, p1);
        l += "," + b(closed) + "," + nums(per, tol) + "," + std::to_string(what) + "," + num(p1);
      }
      return l;
    });
  }
  c.add("boxes", "", [&] {
    TopOpeBRepTool_HBoxTool h;
    h.AddBoxes(s.s, TopAbs_FACE, TopAbs_SHAPE);
    int in_shell = h.Extent();
    h.AddBoxes(s.s, TopAbs_VERTEX, TopAbs_EDGE);
    std::string l = std::to_string(in_shell) + "," + std::to_string(h.Extent());
    auto told = [&](const TopoDS_Shape& x) {
      l += "," + b(h.HasBox(x)) + ",";
      double q[6];
      try { h.Box(x).Get(q[0], q[1], q[2], q[3], q[4], q[5]); } catch (const Standard_Failure&) { l += "null"; return; }
      l += nums(q[0], q[1], q[2], q[3], q[4], q[5]);
    };
    for (int i = 1; i <= nf; i++) told(s.f(i));
    for (int i = 1; i <= nf; i++) told(s.f(i).Reversed());
    for (int i = 1; i <= ne; i++) {
      if (i % 2 && !BRep_Tool::Degenerated(s.e(i))) h.AddBox(s.e(i));
      told(s.e(i));
    }
    h.AddBox(s.f(1));
    h.Clear();
    return l + "," + b(h.HasBox(s.f(1)));
  });
  if (s.s.ShapeType() > TopAbs_SOLID) return;
  c.add("shells", "", [&] {
    std::vector<TopoDS_Shape> shells;
    for (double k : {1.0, 0.25, 3.0}) for (double x : {0.0, 1.5, 60.0}) {
      gp_Trsf m, q;
      m.SetScale(gp_Pnt(1, 1, 1.5), k);
      q.SetTranslation(gp_Vec(x, 0.3 * x, 0));
      shells.push_back(TopExp_Explorer(BRepBuilderAPI_Transform(s.s, q * m, true).Shape(), TopAbs_SHELL).Current());
    }
    TopOpeBRepBuild_BlockBuilder bb;
    std::string l;
    for (const TopoDS_Shape& x : shells) for (const TopoDS_Shape& y : shells) {
      if (x.IsSame(y)) continue;
      TopOpeBRepBuild_ShellFaceClassifier k(bb);
      l += (l.empty() ? "" : ",") + std::to_string(int(k.CompareShapes(x, y))) + "," +
           std::to_string(int(k.CompareElementToShape(TopExp_Explorer(x, TopAbs_FACE).Current(), y)));
      k.Clear();
      l += "," + std::to_string(int(k.CompareShapes(y, x)));
    }
    return l;
  });
}

// Poles and knots.
static std::string bspline(const occ::handle<Geom_Curve>& c) {
  occ::handle<Geom_BSplineCurve> x = occ::down_cast<Geom_BSplineCurve>(c);
  if (x.IsNull()) return "null";
  std::string s;
  for (const gp_Pnt& p : x->Poles()) s += "," + pt(p);
  for (double k : x->Knots()) s += "," + num(k);
  return "[" + s.substr(1) + "]";
}
static std::string bspline(const occ::handle<Geom2d_Curve>& c) {
  occ::handle<Geom2d_BSplineCurve> x = occ::down_cast<Geom2d_BSplineCurve>(c);
  if (x.IsNull()) return "null";
  std::string s;
  for (const gp_Pnt2d& p : x->Poles()) s += "," + p2(p);
  for (double k : x->Knots()) s += "," + num(k);
  return "[" + s.substr(1) + "]";
}

// Does the call come back? OCCT ends the program in some.
static bool survives(const std::function<void()>& f) {
  std::fflush(stdout);
  pid_t pid = fork();
  if (pid == 0) {
    alarm(20);
    try { f(); } catch (const Standard_Failure&) {}
    _exit(0);
  }
  int status = 0;
  waitpid(pid, &status, 0);
  if (status != 0) std::fprintf(stderr, "a call that OCCT does not survive: %d\n", status);
  return status == 0;
}

// Lines of points approximated: some points lie on others, and some stick out of the line. When there are many points,
// the curves are replaced, and the second half is asked of those.
static void lines_on(Calls& c, const Shape& s, oracle::Rng& r, int n) {
  for (int i = 0; i < n; i++) {
    int iff = 1 + int(r.next() % uint64_t(s.faces.Extent())), jf = 1 + int(r.next() % uint64_t(s.faces.Extent()));
    int counts[] = {2, 3, 4, 7, 20, 60, 101, 130, 180};
    int np = counts[r.next() % (n > 5 ? 9 : 5)], flags = int(r.next() % 4), kind = int(r.next() % 4);
    BRepAdaptor_Surface a(s.f(iff)), z(s.f(jf));
    std::vector<double> q;
    for (int k = 0; k < 9; k++) q.push_back(r.uniform(0.05, 0.95));
    // kind 0: smooth; 1: with points on others; 2: with spikes; 3: turning back at the ends.
    auto along = [&](const BRepAdaptor_Surface& f, int k, double t, double bend) {
      double u = (1 - t) * q[size_t(k)] + t * q[size_t(k + 1)] + 0.04 * bend * std::sin(3 * t), v = (1 - t) * q[size_t(k + 2)] + t * q[size_t(k + 3)];
      return gp_Pnt2d(f.FirstUParameter() + u * (f.LastUParameter() - f.FirstUParameter()), f.FirstVParameter() + v * (f.LastVParameter() - f.FirstVParameter()));
    };
    std::vector<double> t;
    for (int k = 0; k < np; k++) t.push_back(double(k) / (np - 1));
    int at = 1 + int(r.next() % uint64_t(np));
    if (kind == 1) for (int k = 1; k + 1 < np; k++) if ((k + at) % 7 < 2) t[size_t(k)] = t[size_t(k - 1)] + (k % 2 ? 0 : 1e-10);
    if (kind == 2) for (int k = 1; k + 2 < np; k++) if ((k + at) % 11 == 0) t[size_t(k)] = t[size_t(k - 1)] + 3e-4, t[size_t(k + 1)] = t[size_t(k - 1)] + 1e-9;
    if (kind == 3 && np > 3) t[1] = -0.02, t[size_t(np - 2)] = 1.02;
    std::string args = std::to_string(iff) + "," + std::to_string(jf) + "," + std::to_string(flags);
    NCollection_Array1<gp_Pnt> p3(1, np);
    NCollection_Array1<gp_Pnt2d> q1(1, np), q2(1, np);
    for (int k = 0; k < np; k++) {
      q1(k + 1) = along(a, 0, t[size_t(k)], q[8]);
      q2(k + 1) = along(z, 4, t[size_t(k)], 0);
      p3(k + 1) = a.Value(q1(k + 1).X(), q1(k + 1).Y());
      args += "," + pt(p3(k + 1)) + "," + p2(q1(k + 1)) + "," + p2(q2(k + 1));
    }
    std::function<std::string()> made = [&] {
      TopOpeBRepTool_CurveTool ct(TopOpeBRepTool_GeomTool(TopOpeBRepTool_APPROX, true, flags & 1, flags & 2));
      occ::handle<Geom_Curve> C = ct.MakeBSpline1fromPnt(p3), Cnew;
      occ::handle<Geom2d_Curve> C1 = ct.MakeBSpline1fromPnt2d(q1), C2 = ct.MakeBSpline1fromPnt2d(q2), C1new, C2new;
      std::string l;
      double from = 1, to = np > 5 ? np / 2 : np;
      for (int half = 0; half < (np > 5 ? 2 : 1); half++) {
        double t3 = 0, t2 = 0;
        bool ok = ct.MakeCurves(from, to, C, C1, C2, s.f(iff), s.f(jf), Cnew, C1new, C2new, t3, t2);
        l += (l.empty() ? "" : ",") + b(ok) + "," + nums(t3, t2) + "," + bspline(Cnew) + "," + bspline(C1new) + "," + bspline(C2new) + "," +
             std::to_string(occ::down_cast<Geom_BSplineCurve>(C)->NbPoles()) + "," + bspline(C1);
        to = C->LastParameter();
        from = double(int(to) / 2);
      }
      return l;
    };
    if (survives([&] { made(); })) c.add("make_curves", args, made);
  }
}

// Faces from the edges of a face with some missing and some the wrong way round.
static void faces_on(Calls& c, const Shape& s, oracle::Rng& r, int n) {
  for (int i = 0; i < n; i++) {
    int iff = 1 + int(r.next() % uint64_t(s.faces.Extent()));
    const TopoDS_Face& f = s.f(iff);
    std::vector<TopoDS_Shape> edges;
    std::string args = std::to_string(iff);
    for (TopExp_Explorer x(f.Oriented(TopAbs_FORWARD), TopAbs_EDGE); x.More(); x.Next()) {
      if (r.next() % 12 == 0) continue;
      edges.push_back(r.next() % 4 ? x.Current() : x.Current().Reversed());
      args += "," + std::to_string(s.edges.FindIndex(edges.back())) + "," + std::to_string(int(edges.back().Orientation()));
    }
    c.add("make_faces", args, [&] {
      TopOpeBRepBuild_WireEdgeSet w(f);
      for (const TopoDS_Shape& e : edges) w.AddStartElement(e);
      TopOpeBRepBuild_FaceBuilder fb(w, f);
      TopOpeBRepBuild_Builder build{TopOpeBRepDS_BuildTool(TopOpeBRepTool_GeomTool(TopOpeBRepTool_BSPLINE1, true, true, true))};
      NCollection_List<TopoDS_Shape> l;
      build.MakeFaces(f, fb, l);
      TopoDS_Compound all;
      BRep_Builder B;
      B.MakeCompound(all);
      for (const TopoDS_Shape& x : l) B.Add(all, x);
      return esc(text_of(all));
    });
  }
}

// The curves that are remembered after FC2D_Prepare: made for an edge without vertices, moved to another edge of the
// face, and moved again; and for an edge that has only its curve on one face of the shape.
static void remembered_on(Calls& c, const Shape& s, oracle::Rng& r, int n) {
  auto pick = [&](int k) { return 1 + int(r.next() % uint64_t(k)); };
  for (int i = 0; i < n; i++) {
    int ie = pick(s.edges.Extent()), je = pick(s.edges.Extent()), iff = pick(s.faces.Extent()), jf = pick(s.faces.Extent());
    double u = r.uniform(-1, 1), v = r.uniform(-1, 1);
    const TopoDS_Edge &e = s.e(ie), &beside = s.e(je);
    const TopoDS_Face &f = s.f(iff), &f2 = s.f(jf);
    double a, z;
    std::string args = std::to_string(ie) + "," + std::to_string(iff) + "," + std::to_string(je) + "," + std::to_string(jf) + "," + nums(u, v);
    if (BRep_Tool::Degenerated(e) || !lies_on(e, f)) continue;
    if (!BRep_Tool::Degenerated(beside) && lies_on(beside, f) && BRepAdaptor_Surface(f).GetType() <= GeomAbs_Torus) c.add("remembered", args, [&] {
      FC2D_Prepare(s.s, s.s);
      TopoDS_Edge x = bare(e);
      check_projection(x, f, true);
      double tol;
      auto told = [&](const occ::handle<Geom2d_Curve>& pc) { return nums(a, z, tol) + "," + curve(pc, a, z); };
      std::string l = told(FC2D_CurveOnSurface(x, f, a, z, tol, true));
      l += "," + told(FC2D_CurveOnSurface(x, f, beside, a, z, tol, true));
      occ::handle<Geom2d_Curve> pc;
      l += "," + b(FC2D_HasNewCurveOnSurface(x, f, pc)) + "," + b(FC2D_HasOldCurveOnSurface(x, f, pc)) + "," + b(FC2D_HasCurveOnSurface(x, f));
      l += "," + told(FC2D_EditableCurveOnSurface(x, f, a, z, tol));
      bool ok = TopOpeBRepTool_TOOL::TrslUVModifE(gp_Vec2d(u, v), f, x);
      return l + "," + b(ok) + "," + told(FC2D_CurveOnSurface(x, f, a, z, tol));
    });
    if (!lies_on(e, f2) || BRepAdaptor_Surface(f).GetType() > GeomAbs_Torus || BRepAdaptor_Surface(f2).GetType() > GeomAbs_Torus) continue;
    c.add("without_c3d", args, [&] {
      double tol = 0;
      occ::handle<Geom2d_Curve> pc = BRep_Tool::CurveOnSurface(e, f, a, z);
      if (pc.IsNull()) return std::string("null");
      TopoDS_Edge x;
      BRep_Builder B;
      B.MakeEdge(x);
      B.UpdateEdge(x, pc, f, 1e-7);
      B.Range(x, a, z);
      TopoDS_Wire w;
      B.MakeWire(w);
      B.Add(w, x);
      TopoDS_Face with = TopoDS::Face(f.EmptyCopied());
      B.Add(with, w);
      FC2D_Prepare(with, s.s);
      std::string l = b(FC2D_HasC3D(x));
      if (f2.IsSame(f)) return l;
      l += "," + curve(FC2D_CurveOnSurface(x, f2, a, z, tol, true), a, z);
      l += "," + nums(a, z, tol);
      TopoDS_Edge y = TopoDS::Edge(x.EmptyCopied());
      return l + "," + b(FC2D_CurveOnSurface(y, f2, a, z, tol, true).IsNull());
    });
  }
}

// Curves whose first or last derivatives are zero, and the tolerances of two faces with all kinds of boxes.
static void rare_on(Calls& c, const Shape& s, oracle::Rng& r, int n) {
  for (int i = 0; i < n; i++) {
    int degree = 2 + int(r.next() % 4), same = 1 + int(r.next() % 4), last = int(r.next() % 2);
    same = std::min(same, degree - 1);
    std::string args = std::to_string(last);
    NCollection_Array1<gp_Pnt> p(1, degree + 1);
    for (int k = 1; k <= degree + 1; k++) p(k) = gp_Pnt(r.uniform(-5, 5), r.uniform(-5, 5), r.uniform(-5, 5));
    for (int k = 1; k <= same; k++) last ? p(degree + 1 - k) = p(degree + 1) : p(1 + k) = p(1);
    for (int k = 1; k <= degree + 1; k++) args += "," + pt(p(k));
    c.add("flat_end", args, [&] {
      TopoDS_Edge e;
      BRep_Builder().MakeEdge(e, new Geom_BezierCurve(p), 1e-7);
      BRep_Builder().Range(e, 0, 1);
      gp_Dir T(0, 0, 1), N(0, 0, 1);
      double C = 0;
      double tol = TopOpeBRepTool_ShapeTool::EdgeData(e, last ? 1.0 : 0.0, T, N, C);
      return nums(tol, T.X(), T.Y(), T.Z(), C);
    });
    int iff = 1 + int(r.next() % uint64_t(s.faces.Extent())), jf = 1 + int(r.next() % uint64_t(s.faces.Extent()));
    std::string boxes = std::to_string(iff) + "," + std::to_string(jf);
    Bnd_Box B[2];
    double size[] = {0.01, 1, 20, 3e7};
    for (Bnd_Box& x : B) {
      int kind = int(r.next() % 4);
      double q[6];
      for (int k = 0; k < 3; k++) q[k] = r.uniform(-1, 1), q[k + 3] = q[k] + r.uniform(0, 1) * size[r.next() % 4];
      if (kind != 1) x.Update(q[0], q[1], q[2], q[3], q[4], q[5]);
      if (kind == 2) x.OpenZmax();
      boxes += "," + std::to_string(kind) + "," + nums(q[0], q[1], q[2], q[3], q[4], q[5]);
    }
    c.add("tolerances", boxes, [&] {
      double t1, t2, d, uv;
      FTOL_FaceTolerances(B[0], B[1], s.f(iff), s.f(jf), BRepAdaptor_Surface(s.f(iff)), BRepAdaptor_Surface(s.f(jf)), t1, t2, d, uv);
      return nums(t1, t2, d, uv);
    });
  }
}

// The table of a boolean, filled by chance.
static void tables_on(Calls& c, oracle::Rng& r, int n) {
  for (int i = 0; i < n; i++) {
    bool q[9];
    std::string a;
    for (bool& x : q) x = r.next() % 2, a += (a.empty() ? "" : ",") + std::to_string(int(x));
    int t1 = int(r.next() % 8), t2 = int(r.next() % 8), c1 = int(r.next() % 3), c2 = int(r.next() % 3), at = int(r.next() % 9);
    a += "," + std::to_string(t1) + "," + std::to_string(t2) + "," + std::to_string(c1) + "," + std::to_string(c2) + "," + std::to_string(at);
    c.add("table", a, [&] {
      TopOpeBRepBuild_GTopo g(q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7], q[8], TopAbs_ShapeEnum(t1), TopAbs_ShapeEnum(t2), TopOpeBRepDS_Config(c1), TopOpeBRepDS_Config(c2));
      std::string l;
      auto bit = [&](const std::function<bool()>& f) {
        l += l.empty() ? "" : ",";
        try { l += b(f()); } catch (const Standard_Failure&) { l += "null"; }
      };
      auto told = [&] {
        TopAbs_ShapeEnum u1, u2;
        g.Type(u1, u2);
        l += (l.empty() ? "" : ",") + std::to_string(int(u1)) + "," + std::to_string(int(u2)) + "," + std::to_string(int(g.Config1())) + "," + std::to_string(int(g.Config2()));
        for (int k = 0; k <= 9; k++) bit([&] { return g.Value(k); });
        for (TopAbs_State x : {TopAbs_IN, TopAbs_OUT, TopAbs_ON, TopAbs_UNKNOWN}) for (TopAbs_State y : {TopAbs_IN, TopAbs_OUT, TopAbs_ON}) bit([&] { return g.Value(x, y); });
        bit([&] { return g.IsToReverse1(); });
        bit([&] { return g.IsToReverse2(); });
        bit([&] { return g.Reverse(); });
      };
      told();
      int i1, i2;
      g.Index(at, i1, i2);
      l += "," + std::to_string(i1) + "," + std::to_string(i2) + "," + std::to_string(int(g.GState(i1)));
      g.ChangeValue(i1, i2, !g.Value(i1, i2));
      g.ChangeValue(g.GState(i2), g.GState(i1), true);
      told();
      g.SetReverse(at % 2);
      g.ChangeType(TopAbs_ShapeEnum(t2), TopAbs_EDGE);
      g.ChangeConfig(TopOpeBRepDS_Config(c2), TopOpeBRepDS_SAMEORIENTED);
      g = g.CopyPermuted();
      told();
      g.Reset();
      g.Set(q[8], q[7], q[6], q[5], q[4], q[3], q[2], q[1], q[0]);
      told();
      return l;
    });
  }
}

int main(int argc, char** argv) {
  bool rest = argc > 1 && std::string(argv[1]) == "rest";
  if (rest) argc--, argv++;
  int n = argc > 1 ? std::atoi(argv[1]) : 6;
  oracle::Out out;
  out.begin("tob_tool");
  oracle::Rng r(20261225);
  auto l = shapes();
  if (rest) l.push_back({"many_wires", many_wires()});
  for (auto& [name, made] : l) {
    std::string t = text_of(made);
    Shape s;
    s.s = read_back(t);
    TopExp::MapShapes(s.s, TopAbs_FACE, s.faces);
    TopExp::MapShapes(s.s, TopAbs_EDGE, s.edges);
    TopExp::MapShapes(s.s, TopAbs_VERTEX, s.vertices);
    Calls c;
    if (rest) {
      // From here on curves are remembered, but not those of the shape before.
      FC2D_Prepare(TopoDS_Shape(), TopoDS_Shape());
      rest_on(c, s, t, r, n);
      tables_on(c, r, n / 4 + 1);
      lines_on(c, s, r, (n + 1) / 2);
      faces_on(c, s, r, name == "many_wires" ? 3 * n : n);
      remembered_on(c, s, r, 3 * n);
      rare_on(c, s, r, n / 3 + 1);
    } else {
      calls_on(c, s, r, n);
      sets_on(c, s);
      paves_on(c, s, r, 3 * n);
    }
    out.case_("{\"name\":\"" + name + "\",\"shape\":" + esc(t) + ",\"calls\":" + c.json + "]}");
  }
  out.end();
}
