// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Oracle for TopOpeBRepTool, as far as TopOpeBRepBuild_HBuilder reaches it, and for the classes of TopOpeBRepBuild
// that can be called alone. Each case is a shape (as the text of BRepTools::Write, read back first) with calls on its
// faces and edges. The argument is the number of calls per shape.
#include "oracle.hxx"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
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
#include <Geom_Surface.hxx>
#include <Precision.hxx>
#include <ProjLib_ProjectedCurve.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopOpeBRepBuild_ShapeListOfShape.hxx>
#include <TopOpeBRepBuild_WireEdgeSet.hxx>
#include <TopOpeBRepBuild_BlockBuilder.hxx>
#include <TopOpeBRepBuild_ShellFaceSet.hxx>
#include <TopOpeBRepBuild_SolidBuilder.hxx>
#include <TopOpeBRepBuild_FaceBuilder.hxx>
#include <TopOpeBRepBuild_Pave.hxx>
#include <TopOpeBRepBuild_PaveSet.hxx>
#include <TopOpeBRepBuild_PaveClassifier.hxx>
#include <TopOpeBRepBuild_EdgeBuilder.hxx>
#include <TopOpeBRepTool_2d.hxx>
#include <TopOpeBRepTool_CORRISO.hxx>
#include <TopOpeBRepTool_CurveTool.hxx>
#include <TopOpeBRepTool_GEOMETRY.hxx>
#include <TopOpeBRepTool_HBoxTool.hxx>
#include <TopOpeBRepTool_PROJECT.hxx>
#include <TopOpeBRepTool_ShapeClassifier.hxx>
#include <TopOpeBRepTool_ShapeTool.hxx>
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

int main(int argc, char** argv) {
  int n = argc > 1 ? std::atoi(argv[1]) : 6;
  oracle::Out out;
  out.begin("tob_tool");
  oracle::Rng r(20261225);
  for (auto& [name, made] : shapes()) {
    std::string t = text_of(made);
    Shape s;
    s.s = read_back(t);
    TopExp::MapShapes(s.s, TopAbs_FACE, s.faces);
    TopExp::MapShapes(s.s, TopAbs_EDGE, s.edges);
    TopExp::MapShapes(s.s, TopAbs_VERTEX, s.vertices);
    Calls c;
    calls_on(c, s, r, n);
    sets_on(c, s);
    paves_on(c, s, r, 3 * n);
    out.case_("{\"name\":\"" + name + "\",\"shape\":" + esc(t) + ",\"calls\":" + c.json + "]}");
  }
  out.end();
}
