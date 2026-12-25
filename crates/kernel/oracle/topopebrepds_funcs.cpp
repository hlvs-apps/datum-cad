// Oracle for TopTrans_SurfaceTransition, for the functions of TopOpeBRepDS that look at the geometry of an edge and its
// faces, and for TopOpeBRepDS_BuildTool.
//
//   make -C oracle bin/topopebrepds_funcs && oracle/bin/topopebrepds_funcs small > goldens/topopebrepds_funcs_small.json
//   oracle/bin/topopebrepds_funcs > $OCCT_GOLDENS/topopebrepds_funcs.json
//   oracle/bin/topopebrepds_funcs approx small > goldens/topopebrepds_approx_small.json
//   oracle/bin/topopebrepds_funcs approx > $OCCT_GOLDENS/topopebrepds_approx.json
//
// `kind` of a case: "transition" (steps of Reset and Compare, the states after each), "geometry" (a solid, and what the
// functions say of its faces and edges), "build" (a solid, and for each step the shapes that the tool makes). A shape is
// its index in TopExp::MapShapes of the solid; the BREP text is read anew for each step that changes shapes.
#include "oracle.hxx"
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Surface.hxx>
#include <NCollection_Array1.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopOpeBRepDS_BuildTool.hxx>
#include <TopOpeBRepDS_Curve.hxx>
#include <TopOpeBRepDS_CurvePointInterference.hxx>
#include <TopOpeBRepDS_EXPORT.hxx>
#include <TopOpeBRepDS_HDataStructure.hxx>
#include <TopOpeBRepDS_Point.hxx>
#include <TopOpeBRepDS_Surface.hxx>
#include <TopOpeBRepDS_SurfaceCurveInterference.hxx>
#include <TopOpeBRepTool_GeomTool.hxx>
#include <TopOpeBRepTool_PShapeClassifier.hxx>
#include <TopOpeBRepTool_ShapeClassifier.hxx>
#include <TopOpeBRepTool_TOOL.hxx>
#include <TopOpeBRepTool_TOPOLOGY.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTrans_SurfaceTransition.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <sstream>

using namespace oracle;

Standard_EXPORT bool FUN_Parameters(const gp_Pnt &Pnt, const TopoDS_Shape &F, double &u, double &v);
Standard_EXPORT void FUN_ComputeGeomData(const TopoDS_Shape &F, const gp_Pnt2d &uv, gp_Dir &Norm, gp_Dir &D1, gp_Dir &D2,
                                         double &Cur1, double &Cur2);
Standard_EXPORT bool FUN_mkTonF(const TopoDS_Face &F, const TopoDS_Face &FS, const TopoDS_Edge &E, TopOpeBRepDS_Transition &T);
Standard_EXPORT void FUN_UNKFstasta(const TopoDS_Face &FF, const TopoDS_Face &FS, const TopoDS_Edge &EE, const bool EEofFF,
                                    TopAbs_State &stateb, TopAbs_State &statea, TopOpeBRepTool_PShapeClassifier pClassif);
Standard_EXPORT bool FUN_edgeofface(const TopoDS_Shape &E, const TopoDS_Shape &F);
Standard_EXPORT bool FUN_vertexofedge(const TopoDS_Shape &V, const TopoDS_Shape &E);
TopAbs_State FUN_stateedgeface(const TopoDS_Shape &E, const TopoDS_Shape &F, gp_Pnt &P);

static std::string brep_text(const TopoDS_Shape &s) {
  std::ostringstream os;
  BRepTools::Write(s, os, false, false, TopTools_FormatVersion_VERSION_3);
  return os.str();
}
static TopoDS_Shape brep_read(const std::string &text) {
  std::istringstream is(text);
  TopoDS_Shape s;
  BRep_Builder B;
  BRepTools::Read(s, is, B);
  return s;
}
static std::string esc(const std::string &t) {
  std::string o = "\"";
  for (char c : t) {
    if (c == '\n') o += "\\n";
    else if (c == '"') o += "\\\"";
    else o += c;
  }
  return o + "\"";
}
static std::string I(int i) { return std::to_string(i); }
static std::string xyz(const gp_Dir &d) { return arr({d.X(), d.Y(), d.Z()}); }
static std::string xyz(const gp_Pnt &d) { return arr({d.X(), d.Y(), d.Z()}); }

static void transitions(Out &out, int n) {
  Rng g(77);
  for (int c = 0; c < n; ++c) {
    // a frame: along an axis, or anywhere
    gp_Dir T(0, 0, 1), N(1, 0, 0);
    if (g.next() % 3 == 0) {
      T = gp_Dir(g.uniform(-1, 1), g.uniform(-1, 1), g.uniform(0.1, 1));
      N = gp_Dir(gp_Dir(g.uniform(0.1, 1), g.uniform(-1, 1), g.uniform(-1, 1)) ^ T);
    }
    gp_Dir B = N ^ T;
    const double curvs[] = {0, 0, 0.1, -0.1, 0.5, -0.5, 1};
    auto curv = [&] { return g.next() % 4 ? curvs[g.next() % 7] : g.uniform(-1, 1); };
    // the normals of the other surfaces, in the plane normal to the curve
    const double angles[] = {0, M_PI / 2, M_PI, -M_PI / 2, M_PI / 4, -3 * M_PI / 4, 0.3, 2.5};
    auto normal = [&] {
      double a = g.next() % 5 ? angles[g.next() % 8] : g.uniform(-3, 3);
      return gp_Dir(N.XYZ() * std::cos(a) + B.XYZ() * std::sin(a));
    };
    bool flat = g.next() % 3 == 0;
    TopTrans_SurfaceTransition t;
    std::string s;
    auto states = [&] { return "[" + I((int)t.StateBefore()) + "," + I((int)t.StateAfter()) + "]"; };
    auto principal = [&](const gp_Dir &n, gp_Dir &a, gp_Dir &b) {
      a = n ^ T;
      b = T;
      if (g.next() % 2) std::swap(a, b);
      if (g.next() % 9 == 0) { gp_Dir x(a.XYZ() + b.XYZ()), y(a.XYZ() - b.XYZ()); a = x; b = y; }
    };
    if (flat) {
      t.Reset(T, N);
      s = "[0," + xyz(T) + "," + xyz(N) + "," + states() + "]";
    } else {
      gp_Dir a, b;
      principal(N, a, b);
      double x = curv(), y = curv();
      t.Reset(T, N, a, b, x, y);
      s = "[1," + xyz(T) + "," + xyz(N) + "," + xyz(a) + "," + xyz(b) + "," + num(x) + "," + num(y) + "," + states() + "]";
    }
    int k = 1 + (int)(g.next() % 4);
    for (int i = 0; i < k; ++i) {
      gp_Dir n = normal();
      TopAbs_Orientation S = (TopAbs_Orientation)(g.next() % 5 ? g.next() % 2 : g.next() % 4),
                         O = (TopAbs_Orientation)(g.next() % 5 ? g.next() % 2 : g.next() % 4);
      double tole = g.next() % 3 ? Precision::Angular() : (g.next() % 2 ? 0. : 1.e-4);
      std::string so = I((int)S) + "," + I((int)O);
      if (flat) {
        t.Compare(tole, n, S, O);
        s += ",[2," + num(tole) + "," + xyz(n) + "," + so + "," + states() + "]";
      } else {
        gp_Dir a, b;
        principal(n, a, b);
        double x = curv(), y = curv();
        t.Compare(tole, n, a, b, x, y, S, O);
        s += ",[3," + num(tole) + "," + xyz(n) + "," + xyz(a) + "," + xyz(b) + "," + num(x) + "," + num(y) + "," + so + "," + states() + "]";
      }
    }
    out.case_("{\"kind\":\"transition\",\"steps\":[" + s + "]}");
  }
}

static std::vector<std::pair<std::string, TopoDS_Shape>> solids() {
  std::vector<std::pair<std::string, TopoDS_Shape>> r;
  TopoDS_Shape box = BRepPrimAPI_MakeBox(10, 8, 6).Shape();
  r.push_back({"box", box});
  r.push_back({"cylinder", BRepPrimAPI_MakeCylinder(4, 10).Shape()});
  r.push_back({"half-cylinder", BRepPrimAPI_MakeCylinder(4, 10, M_PI).Shape()});
  r.push_back({"cone", BRepPrimAPI_MakeCone(5, 2, 7).Shape()});
  r.push_back({"pointed-cone", BRepPrimAPI_MakeCone(5, 0, 7).Shape()});
  r.push_back({"sphere", BRepPrimAPI_MakeSphere(5).Shape()});
  r.push_back({"cut-sphere", BRepPrimAPI_MakeSphere(5, -0.5, 0.9, 4).Shape()});
  r.push_back({"torus", BRepPrimAPI_MakeTorus(8, 2).Shape()});
  BRepFilletAPI_MakeFillet f(box);
  TopExp_Explorer e(box, TopAbs_EDGE);
  for (int i = 0; e.More(); e.Next(), ++i) if (i % 5 == 0) f.Add(1.5, TopoDS::Edge(e.Current()));
  r.push_back({"filleted-box", f.Shape()});
  gp_Trsf t;
  t.SetRotation(gp_Ax1(gp_Pnt(1, 2, 3), gp_Dir(1, 1, 2)), 0.8);
  r.push_back({"moved-cylinder", r[1].second.Moved(TopLoc_Location(t))});
  r.push_back({"moved-filleted-box", r[8].second.Moved(TopLoc_Location(t))});
  r.push_back({"reversed-half-cylinder", r[2].second.Reversed()});
  return r;
}

struct Shapes {
  TopoDS_Shape s;
  TopTools_IndexedMapOfShape m;
  std::vector<int> E, F, V;
  explicit Shapes(const std::string &text) {
    s = brep_read(text);
    TopExp::MapShapes(s, m);
    for (int i = 1; i <= m.Extent(); ++i) {
      TopAbs_ShapeEnum t = m(i).ShapeType();
      if (t == TopAbs_EDGE) E.push_back(i);
      if (t == TopAbs_FACE) F.push_back(i);
      if (t == TopAbs_VERTEX) V.push_back(i);
    }
  }
  std::vector<int> faces_of(int e) const {
    std::vector<int> r;
    for (int f : F)
      for (TopExp_Explorer x(m(f), TopAbs_EDGE); x.More(); x.Next())
        if (x.Current().IsSame(m(e))) { r.push_back(f); break; }
    return r;
  }
};

static void geometry(Out &out, const std::string &name, const std::string &text, uint64_t seed) {
  Rng g(seed);
  Shapes S(text);
  std::string s = "\"parameters\":[", sep;
  for (int f : S.F) {
    BRepAdaptor_Surface A(TopoDS::Face(S.m(f)));
    double u0 = A.FirstUParameter(), u1 = A.LastUParameter(), v0 = A.FirstVParameter(), v1 = A.LastVParameter();
    for (int k = 0; k < 6; ++k) {
      double off = k < 3 ? 0 : (k == 3 ? 1.e-5 : 3);
      gp_Pnt p = A.Value(g.uniform(u0, u1), g.uniform(v0, v1));
      p.Translate(gp_Vec(g.uniform(-off, off), g.uniform(-off, off), g.uniform(-off, off)));
      double u = 0, v = 0;
      bool ok = FUN_Parameters(p, S.m(f), u, v);
      s += sep + "[" + I(f) + "," + xyz(p) + "," + I(ok) + "," + num(u) + "," + num(v) + "]";
      sep = ",";
    }
  }
  s += "],\"data\":[";
  sep = "";
  for (int f : S.F) {
    BRepAdaptor_Surface A(TopoDS::Face(S.m(f)));
    double u0 = A.FirstUParameter(), u1 = A.LastUParameter(), v0 = A.FirstVParameter(), v1 = A.LastVParameter();
    for (int k = 0; k < 6; ++k) {
      gp_Pnt2d uv(k == 0 ? u0 : g.uniform(u0, u1), k == 1 ? v0 : k == 2 ? v1 : g.uniform(v0, v1));
      gp_Dir n, a, b;
      double x = 0, y = 0;
      std::string r;
      try {
        FUN_ComputeGeomData(S.m(f), uv, n, a, b, x, y);
        r = "[" + xyz(n) + "," + xyz(a) + "," + xyz(b) + "," + num(x) + "," + num(y) + "]";
      } catch (Standard_Failure const &) { r = "\"error\""; }
      s += sep + "[" + I(f) + "," + arr({uv.X(), uv.Y()}) + "," + r + "]";
      sep = ",";
    }
  }
  // faces at an edge, and faces that are not
  s += "],\"edges\":[";
  sep = "";
  for (int e : S.E) {
    const TopoDS_Edge E = TopoDS::Edge(S.m(e));
    std::vector<int> fs = S.faces_of(e);
    fs.push_back(S.F[g.next() % S.F.size()]);
    for (size_t i = 0; i < fs.size(); ++i) {
      int f1 = fs[i], f2 = fs[(i + 1) % fs.size()];
      const TopoDS_Face &F1 = TopoDS::Face(S.m(f1)), &F2 = TopoDS::Face(S.m(f2));
      std::string r;
      auto one = [&](auto &&f) {
        std::string x;
        try { x = f(); } catch (Standard_Failure const &) { x = "\"error\""; }
        r += "," + x;
      };
      bool dg = BRep_Tool::Degenerated(E);
      one([&] {
        TopOpeBRepDS_Transition T;
        bool ok = FUN_mkTonF(F1, F2, E, T);
        return "[" + I(ok) + "," + I((int)T.Before()) + "," + I((int)T.After()) + "]";
      });
      for (int of = 0; of < 2; ++of)
        one([&] {
          TopAbs_State b = TopAbs_UNKNOWN, a = TopAbs_UNKNOWN;
          // an edge that is not of the face has no curve on it to say so
          if (!dg && (of == 0 || FUN_edgeofface(E, F1))) FUN_UNKFstasta(F1, F2, E, of == 1, b, a, nullptr);
          return "[" + I((int)b) + "," + I((int)a) + "]";
        });
      one([&] {
        gp_Pnt P;
        if (dg) return std::string("[3,[0,0,0]]");
        TopAbs_State st = FUN_stateedgeface(E, F1, P);
        return "[" + I((int)st) + "," + xyz(P) + "]";
      });
      one([&] {
        TopOpeBRepDS_Config c = TopOpeBRepDS_UNSHGEOMETRY;
        int e2 = S.E[(e + f1 * 7) % S.E.size()];
        bool ok = !dg && !BRep_Tool::Degenerated(TopoDS::Edge(S.m(e2))) && FDS_Config3d(E, S.m(e2), c);
        return "[" + I(e2) + "," + I(ok) + "," + I((int)c) + "]";
      });
      one([&] { return "[" + I(FUN_edgeofface(E, F1)) + "," + I(FUN_vertexofedge(S.m(S.V[f1 % S.V.size()]), E)) + "]"; });
      // the vertices of an edge, and one that is not of it
      one([&] {
        std::string x = "[";
        for (int v : S.V) {
          double p = 0;
          int o = 0;
          gp_Vec t;
          bool ok = !dg && FUN_tool_parVonE(TopoDS::Vertex(S.m(v)), E, p);
          bool in = !dg && TopOpeBRepTool_TOOL::TgINSIDE(TopoDS::Vertex(S.m(v)), E, t, o);
          x += (x.size() > 1 ? "," : "") + std::string("[") + I(ok) + "," + num(p) + "," + I(FUN_tool_orientVinE(TopoDS::Vertex(S.m(v)), E)) +
               "," + I(in) + "," + I(o) + "," + arr({t.X(), t.Y(), t.Z()}) + "]";
        }
        return x + "]";
      });
      one([&] {
        double a, b;
        BRep_Tool::Range(E, a, b);
        double p = 0.3 * a + 0.7 * b;
        gp_Vec n;
        bool ok = !dg && FUN_tool_nggeomF(p, E, F1, n);
        return "[" + I(ok) + "," + arr({n.X(), n.Y(), n.Z()}) + "]";
      });
      one([&] {
        TopoDS_Shape x;
        bool ok = FUN_tool_Eshared(S.m(S.V[(e + f2) % S.V.size()]), F1, F2, x);
        return "[" + I(ok) + "," + I(ok ? S.m.FindIndex(x) : 0) + "]";
      });
      // the state of the face on both sides of a point of the edge, with other interferences on it
      one([&] {
        if (dg) return std::string("[]");
        TopOpeBRepDS_DataStructure D;
        D.AddShape(E, 1);
        D.AddShape(F1, 1);
        double a, b;
        BRep_Tool::Range(E, a, b);
        std::string x = "[";
        Rng h(e * 100 + f1);
        std::vector<double> ps = {a, b, h.uniform(a, b), h.uniform(a, b)};
        TopOpeBRepDS_Transition T(TopAbs_IN, TopAbs_OUT);
        T.Index(2);
        int G = 1;
        std::string in;
        for (double p : {h.uniform(a, b), h.uniform(a, b)}) {
          D.AddPoint(TopOpeBRepDS_Point(gp_Pnt(0, 0, 0), 1.e-7));
          D.AddShapeInterference(E, new TopOpeBRepDS_CurvePointInterference(T, TopOpeBRepDS_FACE, 2, TopOpeBRepDS_POINT, G++, p));
          in += (in.empty() ? "" : ",") + num(p);
        }
        for (double p : ps) {
          TopOpeBRepDS_Transition R;
          bool ok = FDS_stateEwithF2d(D, E, p, TopOpeBRepDS_POINT, 1, F1, R);
          double pb = 0, pa = 0, p1 = 0, p2 = 0;
          bool per = false;
          FDS_LOIinfsup(D, E, p, TopOpeBRepDS_POINT, 1, D.ShapeInterferences(E), pb, pa, per);
          FDS_parbefaft(D, E, p, pb, pa, per, p1, p2);
          x += (x.size() > 1 ? "," : "") + std::string("[") + num(p) + "," + I(ok) + "," + I((int)R.Before()) + "," + I((int)R.After()) +
               "," + arr({pb, pa, p1, p2}) + "," + I(per) + "]";
        }
        return "[[" + in + "]," + x + "]]";
      });
      s += sep + "[" + I(e) + "," + I(f1) + "," + I(f2) + r + "]";
      sep = ",";
    }
  }
  out.case_("{\"kind\":\"geometry\",\"name\":\"" + name + "\",\"text\":" + esc(text) + "," + s + "]}");
}

// Steps that each make shapes of the same solid
struct Steps {
  std::string text, s, sep;
  template <class F> void operator()(const char *what, const std::string &args, F &&f) {
    // the shapes that come out, in a compound
    Shapes S(text);
    TopoDS_Compound c;
    BRep_Builder B;
    B.MakeCompound(c);
    std::string r;
    try { std::string more = f(S, c); r = "\"out\":" + esc(brep_text(c)) + more; } catch (Standard_Failure const &x) { r = "\"error\":\"" + std::string(x.what()) + "\""; }
    s += sep + "{\"what\":\"" + what + "\",\"args\":[" + args + "]," + r + "}";
    sep = ",\n";
  }
  void print(Out &out, const std::string &name) const { out.case_("{\"kind\":\"build\",\"name\":\"" + name + "\",\"text\":" + esc(text) + ",\"steps\":[" + s + "]}"); }
};

// The points of a curve joined by lines, as the intersection of two faces gives them: a B-spline of degree 1
template <class C, class P, class H> static occ::handle<C> joined(const H &c, double p, double q, int n) {
  NCollection_Array1<P> poles(1, n);
  NCollection_Array1<double> knots(1, n);
  NCollection_Array1<int> mults(1, n);
  for (int i = 1; i <= n; ++i) {
    double t = (double)(i - 1) / (n - 1);
    poles(i) = c->Value((1 - t) * p + t * q);
    knots(i) = i;
    mults(i) = i == 1 || i == n ? 2 : 1;
  }
  return new C(poles, knots, mults, 1);
}

// The points of the edges between two faces, approximated
static void approximate(Out &out, const std::string &name, const std::string &text, uint64_t seed, bool few) {
  Rng g(seed);
  Shapes S0(text);
  Steps step{text, {}, {}};
  BRep_Builder B;
  TopOpeBRepDS_BuildTool T(TopOpeBRepTool_GeomTool(TopOpeBRepTool_BSPLINE1, true, true, true));
  for (int e : S0.E) {
    const TopoDS_Edge E0 = TopoDS::Edge(S0.m(e));
    std::vector<int> fs = S0.faces_of(e);
    if (BRep_Tool::Degenerated(E0) || fs.size() != 2) continue;
    // few points, some, and so many that the tool takes some out
    for (int k = 0; k < (few ? 1 : 4); ++k) {
      int n = few || k == 1 ? 12 + (int)(g.next() % 30) : k == 0 ? 2 + (int)(g.next() % 8) : k == 2 ? 42 + (int)(g.next() % 58) : 101 + (int)(g.next() % 60);
      bool c1 = few || g.next() % 4, c2 = few || g.next() % 4;
      step("approx", I(e) + "," + I(fs[0]) + "," + I(fs[1]) + "," + I(n) + "," + I(c1) + "," + I(c2), [&](Shapes &S, TopoDS_Compound &c) {
        double p, q, r, s;
        TopoDS_Edge E = TopoDS::Edge(S.m(e));
        TopoDS_Face F1 = TopoDS::Face(S.m(fs[0])), F2 = TopoDS::Face(S.m(fs[1]));
        occ::handle<Geom_Curve> EC = BRep_Tool::Curve(E, p, q);
        occ::handle<Geom2d_Curve> E1 = BRep_Tool::CurveOnSurface(E, F1, r, s), E2 = BRep_Tool::CurveOnSurface(E, F2, r, s);
        occ::handle<Geom_Curve> C3 = joined<Geom_BSplineCurve, gp_Pnt>(EC, p, q, n);
        occ::handle<Geom2d_Curve> P1 = joined<Geom2d_BSplineCurve, gp_Pnt2d>(E1, p, q, n), P2 = joined<Geom2d_BSplineCurve, gp_Pnt2d>(E2, p, q, n);
        occ::handle<TopOpeBRepDS_HDataStructure> H = new TopOpeBRepDS_HDataStructure();
        TopOpeBRepDS_DataStructure &D = H->ChangeDS();
        D.AddShape(F1, 1);
        D.AddShape(F2, 2);
        TopOpeBRepDS_Curve C(C3, 1.e-6, true);
        C.SetShapes(F1, F2);
        TopOpeBRepDS_Transition t(TopAbs_FORWARD);
        C.SetSCI(new TopOpeBRepDS_SurfaceCurveInterference(t, TopOpeBRepDS_FACE, 1, TopOpeBRepDS_CURVE, 1, P1),
                 new TopOpeBRepDS_SurfaceCurveInterference(t, TopOpeBRepDS_FACE, 2, TopOpeBRepDS_CURVE, 1, P2));
        D.AddCurve(C);
        TopoDS_Shape x;
        T.MakeEdge(x, C3, 1.e-6);
        TopoDS_Vertex a = TopExp::FirstVertex(E), b = TopExp::LastVertex(E);
        T.AddEdgeVertex(x, a.Oriented(TopAbs_FORWARD));
        T.Parameter(x, a.Oriented(TopAbs_FORWARD), 1);
        T.AddEdgeVertex(x, b.Oriented(TopAbs_REVERSED));
        T.Parameter(x, b.Oriented(TopAbs_REVERSED), n);
        TopOpeBRepDS_BuildTool X(TopOpeBRepTool_GeomTool(TopOpeBRepTool_APPROX, true, c1, c2));
        int inew = 0;
        X.RecomputeCurves(H->Curve(1), E, TopoDS::Edge(x), inew, H);
        double r0 = 0, r1 = 0;
        bool def = inew && H->Curve(inew).Range(r0, r1);
        B.Add(c, x);
        B.Add(c, F1);
        B.Add(c, F2);
        return ",\"new\":" + arr({(double)inew, (double)def, r0, r1, inew ? H->Curve(inew).Tolerance() : 0.});
      });
    }
  }
  step.print(out, name);
}

static void build(Out &out, const std::string &name, const std::string &text, uint64_t seed) {
  Rng g(seed);
  Shapes S0(text);
  Steps step{text, {}, {}};
  BRep_Builder B;
  TopOpeBRepDS_BuildTool T(TopOpeBRepTool_GeomTool(TopOpeBRepTool_BSPLINE1, true, true, true));
  for (int e : S0.E) {
    const TopoDS_Edge E0 = TopoDS::Edge(S0.m(e));
    std::vector<int> fs = S0.faces_of(e);
    bool dg = BRep_Tool::Degenerated(E0);
    // a copy of the edge with its vertices
    step("copy", I(e), [&](Shapes &S, TopoDS_Compound &c) {
      TopoDS_Shape n;
      T.CopyEdge(S.m(e), n);
      for (TopExp_Explorer x(S.m(e), TopAbs_VERTEX); x.More(); x.Next()) {
        TopoDS_Shape v = x.Current();
        if (e % 2) T.AddEdgeVertex(S.m(e), n, v);
        else {
          T.AddEdgeVertex(n, v);
          T.Parameter(n, v, BRep_Tool::Parameter(TopoDS::Vertex(v), TopoDS::Edge(S.m(e))));
        }
      }
      B.Add(c, n);
      return std::string();
    });
    if (dg) continue;
    double a, b;
    BRep_Tool::Range(E0, a, b);
    // the parameter of a vertex a period too early
    double shift = -2 * M_PI * (double)(g.next() % 2);
    step("parameter", I(e) + "," + num(shift), [&](Shapes &S, TopoDS_Compound &c) {
      TopoDS_Shape n;
      T.CopyEdge(S.m(e), n);
      for (TopExp_Explorer x(S.m(e), TopAbs_VERTEX); x.More(); x.Next()) {
        T.AddEdgeVertex(n, x.Current());
        T.Parameter(n, x.Current(), BRep_Tool::Parameter(TopoDS::Vertex(x.Current()), TopoDS::Edge(S.m(e))) + shift);
      }
      T.UpdateEdge(S.m(e), n);
      B.Add(c, n);
      return std::string();
    });
    step("parameter_on_curve", I(e), [&](Shapes &S, TopoDS_Compound &c) {
      TopLoc_Location L;
      double p, q;
      TopOpeBRepDS_Curve C(BRep_Tool::Curve(TopoDS::Edge(S.m(e)), p, q), 1.e-7);
      TopoDS_Shape n;
      T.MakeEdge(n, C);
      T.Range(n, p, q);
      for (TopExp_Explorer x(S.m(e), TopAbs_VERTEX); x.More(); x.Next()) {
        TopoDS_Shape v = x.Current();
        T.AddEdgeVertex(n, v);
        T.Parameter(C, n, v);
      }
      B.Add(c, n);
      return std::string();
    });
    for (int f : fs) {
      BRepAdaptor_Surface A(TopoDS::Face(S0.m(f)));
      // the curve on the face, moved by some periods or a little
      double du = 0, dv = 0;
      int way = (int)(g.next() % 4);
      if (way == 1 && A.IsUPeriodic()) du = A.UPeriod() * ((int)(g.next() % 3) - 1);
      if (way == 1 && A.IsVPeriodic()) dv = A.VPeriod() * ((int)(g.next() % 3) - 1);
      if (way == 2) { du = g.uniform(-0.1, 0.1); dv = g.uniform(-0.1, 0.1); }
      bool over = g.next() % 2, tran = g.next() % 4;
      int inner = (int)(g.next() % 3) == 0;
      step("pcurve", I(e) + "," + I(f) + "," + num(du) + "," + num(dv) + "," + I(over) + "," + I(tran) + "," + I(inner), [&](Shapes &S, TopoDS_Compound &c) {
        double p, q;
        TopoDS_Edge E = TopoDS::Edge(S.m(e));
        TopoDS_Shape F = S.m(f);
        occ::handle<Geom2d_Curve> PC = occ::down_cast<Geom2d_Curve>(BRep_Tool::CurveOnSurface(E, TopoDS::Face(F), p, q)->Copy());
        PC->Translate(gp_Vec2d(du, dv));
        TopoDS_Shape n;
        T.CopyEdge(E, n);
        for (TopExp_Explorer x(E, TopAbs_VERTEX); x.More(); x.Next()) T.AddEdgeVertex(E, n, x.Current());
        if (inner) {
          TopoDS_Vertex v;
          B.MakeVertex(v, BRep_Tool::Curve(E, p, q)->Value(0.4 * p + 0.6 * q), 1.e-7);
          v.Orientation(TopAbs_INTERNAL);
          B.Add(n, v);
          B.UpdateVertex(v, 0.4 * p + 0.6 * q, TopoDS::Edge(n), 1.e-7);
        }
        TopOpeBRepDS_BuildTool X(T);
        X.OverWrite(over);
        X.Translate(tran);
        X.PCurve(F, n, PC);
        B.Add(c, n);
        B.Add(c, F);
        return std::string();
      });
      // a curve of the data structure that starts elsewhere
      double from = g.next() % 2 ? a : a + g.uniform(-1, 1);
      step("pcurve_of_curve", I(e) + "," + I(f) + "," + num(from), [&](Shapes &S, TopoDS_Compound &c) {
        double p, q;
        TopoDS_Edge E = TopoDS::Edge(S.m(e));
        TopoDS_Shape F = S.m(f);
        occ::handle<Geom2d_Curve> PC = occ::down_cast<Geom2d_Curve>(BRep_Tool::CurveOnSurface(E, TopoDS::Face(F), p, q)->Copy());
        occ::handle<Geom_Curve> C3 = BRep_Tool::Curve(E, p, q);
        TopOpeBRepDS_Curve C(C3, 1.e-7);
        C.SetRange(from, from + (b - a));
        TopoDS_Shape n;
        T.MakeEdge(n, C3, 1.e-7);
        T.Range(n, p, q);
        T.PCurve(F, n, C, PC);
        gp_Pnt2d m = PC->Value(p);
        B.Add(c, n);
        B.Add(c, F);
        return ",\"at\":" + arr({m.X(), m.Y()});
      });
    }
    if (fs.empty()) continue;
    // new curves in the data structure
    int f1 = fs[0], f2 = fs.back();
    for (int mode = 0; mode < 5; ++mode) {
      int cc = mode != 1, c1 = mode != 2, c2 = mode != 3, walk = mode == 4;
      step("recompute", I(e) + "," + I(f1) + "," + I(f2) + "," + I(cc) + "," + I(c1) + "," + I(c2) + "," + I(walk), [&](Shapes &S, TopoDS_Compound &c) {
        double p, q;
        TopoDS_Edge E = TopoDS::Edge(S.m(e));
        occ::handle<TopOpeBRepDS_HDataStructure> H = new TopOpeBRepDS_HDataStructure();
        TopOpeBRepDS_DataStructure &D = H->ChangeDS();
        D.AddShape(S.m(f1), 1);
        D.AddShape(S.m(f2), 2);
        TopOpeBRepDS_Curve C(BRep_Tool::Curve(E, p, q), 1.e-6);
        C.SetShapes(S.m(f1), S.m(f2));
        TopOpeBRepDS_Transition t(TopAbs_FORWARD);
        C.SetSCI(new TopOpeBRepDS_SurfaceCurveInterference(t, TopOpeBRepDS_FACE, 1, TopOpeBRepDS_CURVE, 1, nullptr),
                 new TopOpeBRepDS_SurfaceCurveInterference(t, TopOpeBRepDS_FACE, 2, TopOpeBRepDS_CURVE, 1, nullptr));
        C.ChangeIsWalk(walk);
        if (walk) {
          // the curves are there and only go on to the edge
          double r, s;
          C.Curve1(BRep_Tool::CurveOnSurface(E, TopoDS::Face(S.m(f1)), r, s));
          C.Curve2(BRep_Tool::CurveOnSurface(E, TopoDS::Face(S.m(f2)), r, s));
        }
        D.AddCurve(C);
        TopoDS_Shape n;
        T.CopyEdge(E, n);
        for (TopExp_Explorer x(E, TopAbs_VERTEX); x.More(); x.Next()) T.AddEdgeVertex(E, n, x.Current());
        TopoDS_Vertex v;
        B.MakeVertex(v, BRep_Tool::Curve(E, p, q)->Value(0.4 * p + 0.6 * q), 1.e-7);
        v.Orientation(TopAbs_INTERNAL);
        B.Add(n, v);
        B.UpdateVertex(v, 0.4 * p + 0.6 * q, TopoDS::Edge(n), 1.e-7);
        TopOpeBRepDS_BuildTool X(TopOpeBRepTool_GeomTool(TopOpeBRepTool_BSPLINE1, cc, c1, c2));
        int inew = 0;
        X.RecomputeCurves(H->Curve(1), E, TopoDS::Edge(n), inew, H);
        double r0 = 0, r1 = 0;
        bool def = inew && H->Curve(inew).Range(r0, r1);
        B.Add(c, n);
        B.Add(c, S.m(f1));
        if (f1 != f2) B.Add(c, S.m(f2));
        return ",\"new\":" + arr({(double)inew, (double)def, r0, r1, inew ? H->Curve(inew).Tolerance() : 0.}) +
               ",\"interferences\":" + arr({(double)D.ShapeInterferences(1).Extent(), (double)D.ShapeInterferences(2).Extent()});
      });
    }
  }
  // the makers, and another surface for a face
  for (int f : S0.F)
    step("make", I(f), [&](Shapes &S, TopoDS_Compound &c) {
      TopoDS_Shape v, w, sh, so, F, C, d;
      T.MakeVertex(v, TopOpeBRepDS_Point(gp_Pnt(1, 2, 3), 1.e-3));
      occ::handle<Geom_Surface> su = BRep_Tool::Surface(TopoDS::Face(S.m(f)));
      T.MakeFace(F, TopOpeBRepDS_Surface(su, 1.e-5));
      T.CopyFace(S.m(f), C);
      T.UpdateSurface(C, su);
      T.MakeWire(w);
      for (TopExp_Explorer x(S.m(f), TopAbs_EDGE); x.More(); x.Next()) {
        T.UpdateSurface(x.Current(), S.m(f), C);
        T.AddWireEdge(w, x.Current());
      }
      T.Closed(w, true);
      T.AddFaceWire(C, w);
      T.MakeShell(sh);
      T.AddShellFace(sh, C);
      T.MakeSolid(so);
      T.AddSolidShell(so, sh);
      T.Orientation(so, TopAbs_REVERSED);
      // a degenerated edge with a curve on a surface of the data structure
      TopOpeBRepDS_DataStructure D;
      int is = D.AddSurface(TopOpeBRepDS_Surface(su, 1.e-4));
      TopOpeBRepDS_Curve cu;
      cu.SetSCI(new TopOpeBRepDS_SurfaceCurveInterference(TopOpeBRepDS_Transition(TopAbs_FORWARD), TopOpeBRepDS_SURFACE, is, TopOpeBRepDS_CURVE, 1,
                                                          new Geom2d_Line(gp_Pnt2d(0, 1), gp_Dir2d(1, 0))),
                occ::handle<TopOpeBRepDS_Interference>());
      T.MakeEdge(d, cu, D);
      T.Range(d, 0, 1);
      for (const TopoDS_Shape &x : {v, F, so, d}) B.Add(c, x);
      return std::string();
    });
  step.print(out, name);
}

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[argc - 1]) == "small";
  bool approx = argc > 1 && std::string(argv[1]) == "approx";
  Out out;
  out.begin(approx ? "topopebrepds_approx" : "topopebrepds_funcs");
  if (!approx) transitions(out, small ? 200 : 4000);
  uint64_t n = 0;
  for (auto &s : solids()) {
    ++n;
    if (small && s.first != "half-cylinder" && s.first != "cone") continue;
    std::string text = brep_text(s.second);
    if (approx) {
      approximate(out, s.first, text, n, small);
      continue;
    }
    geometry(out, s.first, text, n);
    if (!small || s.first == "cone") build(out, s.first, text, n);
  }
  out.end();
}
