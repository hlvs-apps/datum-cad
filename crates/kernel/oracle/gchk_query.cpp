// What the classes that measure and ask say about two bodies: points inside, rays, distances, extrema between faces,
// normals, lengths, splines, copies.
//   gchk_query json <kinds> <family>-<seed> ... > gchk_query.json   {a, b, q, o, and what OCCT makes of a}, as below, of
//   the pairs of gchk_pairs.hxx
//   gchk_query <a.brep> <b.brep> <seed> <kinds> <out>   writes <out>.q (the questions), <out>.o (OCCT's answers),
//   and <out>.<k>.brep, <out>.bin (what OCCT makes of the first body). A letter of <kinds> is a kind of question.
#include "gchk_pairs.hxx"
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_BuilderAlgo.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepClass3d.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepIntCurveSurface_Inter.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <BOPTools_AlgoTools.hxx>
#include <BOPTools_AlgoTools3D.hxx>
#include <BinTools.hxx>
#include <Bnd_Box.hxx>
#include <Extrema_ExtCS.hxx>
#include <Extrema_ExtPS.hxx>
#include <Extrema_ExtSS.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <GCPnts_UniformAbscissa.hxx>
#include <GProp_GProps.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <GeomConvert.hxx>
#include <GeomConvert_ApproxSurface.hxx>
#include <GeomConvert_BSplineSurfaceToBezierSurface.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <IntCurvesFace_Intersector.hxx>
#include <IntTools_Context.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Solid.hxx>
#include <fstream>

typedef NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> Map;
static std::string line;
static void put(double v) { char b[40]; std::snprintf(b, sizeof b, " %.17g", v); line += b; }
static void put(const gp_Pnt& p) { put(p.X()), put(p.Y()), put(p.Z()); }

static int one(const std::vector<std::string>& arg) {
  TopoDS_Shape s[2];
  for (int i = 0; i < 2; ++i) BRepTools::Read(s[i], arg[1 + i].c_str(), BRep_Builder());
  oracle::Rng r(std::atoll(arg[3].c_str()));
  const std::string kinds = arg[4], base = arg[5];
  std::ofstream q(base + ".q"), o(base + ".o");
  q.precision(17);
  Map F[2], E[2], V[2];
  for (int i = 0; i < 2; ++i) TopExp::MapShapes(s[i], TopAbs_FACE, F[i]), TopExp::MapShapes(s[i], TopAbs_EDGE, E[i]), TopExp::MapShapes(s[i], TopAbs_VERTEX, V[i]);
  Bnd_Box box;
  BRepBndLib::Add(s[0], box, false);
  double b[6];
  box.Get(b[0], b[1], b[2], b[3], b[4], b[5]);
  const double size = std::max({b[3] - b[0], b[4] - b[1], b[5] - b[2]});
  const auto within = [&]() { return gp_Pnt(r.uniform(b[0], b[3]), r.uniform(b[1], b[4]), r.uniform(b[2], b[5])); };
  const auto some = [&](int n) { return 1 + int(r.next() % n); };
  const auto uv = [&](int f, double& u, double& v) {
    double u1, u2, v1, v2;
    BRepTools::UVBounds(TopoDS::Face(F[0](f)), u1, u2, v1, v2);
    const int k = r.next() % 6;
    u = k == 0 ? u1 : k == 1 ? u2 : r.uniform(u1, u2), v = k == 2 ? v1 : k == 3 ? v2 : k == 4 ? (v1 + v2) / 2 : r.uniform(v1, v2);
  };
  // Points of every sort: at random, at corners, on edges and faces, on axes and centres, close to a face.
  const auto point = [&]() {
    switch (r.next() % 7) {
      case 0: case 1: return within();
      case 2: return BRep_Tool::Pnt(TopoDS::Vertex(V[0](some(V[0].Extent()))));
      case 3: {
        const TopoDS_Edge e = TopoDS::Edge(E[0](some(E[0].Extent())));
        if (BRep_Tool::Degenerated(e)) return within();
        const BRepAdaptor_Curve c(e);
        return c.Value(r.next() % 2 ? (c.FirstParameter() + c.LastParameter()) / 2 : r.uniform(c.FirstParameter(), c.LastParameter()));
      }
      case 4: {
        const BRepAdaptor_Surface a(TopoDS::Face(F[0](some(F[0].Extent()))));
        switch (a.GetType()) {
          case GeomAbs_Cylinder: return a.Cylinder().Location();
          case GeomAbs_Cone: return a.Cone().Apex();
          case GeomAbs_Sphere: return a.Sphere().Location();
          case GeomAbs_Torus: return a.Torus().Location();
          default: return within();
        }
      }
      default: {
        const int f = some(F[0].Extent());
        double u, v;
        uv(f, u, v);
        gp_Pnt p = BRepAdaptor_Surface(TopoDS::Face(F[0](f))).Value(u, v);
        const double e[] = {0, 1e-9, 1e-6, 1e-3, 0.1};
        return p.Translated(gp_Vec(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(-1, 1)) * e[r.next() % 5] * (size / 10));
      }
    }
  };
  const auto ask = [&](char k, auto question, auto answer) {
    line.clear();
    line += k;
    question();
    q << line << "\n";
    line.clear();
    line += k;
    try { answer(); } catch (const Standard_Failure& e) { line = std::string(1, k) + " exception"; }
    o << line << "\n";
    o.flush();
  };
  const auto has = [&](char k) { return kinds.find(k) != std::string::npos; };
  const auto surface = [&](int i, int f) {
    double u1, u2, v1, v2;
    BRepTools::UVBounds(TopoDS::Face(F[i](f)), u1, u2, v1, v2);
    return GeomAdaptor_Surface(BRep_Tool::Surface(TopoDS::Face(F[i](f))), u1, u2, v1, v2);
  };

  if (has('c')) for (int i = 0; i < 40; ++i) {  // Is a point inside?
    const gp_Pnt p = point();
    ask('c', [&] { put(p); }, [&] {
      for (TopExp_Explorer e(s[0], TopAbs_SOLID); e.More(); e.Next()) {
        BRepClass3d_SolidClassifier c(e.Current());
        c.Perform(p, 1e-7);
        put(int(c.State())), put(c.IsOnAFace());
      } });
  }
  if (has('f')) for (int i = 0; i < 12; ++i) {  // The nearest points of each face's surface.
    const gp_Pnt p = point();
    const int f = some(F[0].Extent());
    ask('f', [&] { put(f), put(p); }, [&] {
      const GeomAdaptor_Surface a = surface(0, f);
      const Extrema_ExtPS x(p, a, Precision::PConfusion(), Precision::PConfusion());
      put(x.IsDone());
      if (x.IsDone()) {
        put(x.NbExt());
        for (int n = 1; n <= x.NbExt(); ++n) { double u, v; x.Point(n).Parameter(u, v); put(x.SquareDistance(n)), put(u), put(v); }
      } });
  }
  if (has('l')) for (int i = 0; i < 25; ++i) {  // Lines through two points, or along an axis.
    const gp_Pnt p = point();
    gp_Vec d(p, point());
    const int k = r.next() % 6;
    if (k < 3) d = gp_Vec(k == 0, k == 1, k == 2);
    if (d.Magnitude() < 1e-6) d = gp_Vec(0, 0, 1);
    const gp_Dir n(d), w(n.X(), n.Y(), n.Z());  // The port makes it of the three numbers.
    ask('l', [&] { put(p), put(n.X()), put(n.Y()), put(n.Z()); }, [&] {
      for (BRepIntCurveSurface_Inter x = [&] { BRepIntCurveSurface_Inter y; y.Init(s[0], gp_Lin(p, w), 1e-7); return y; }(); x.More(); x.Next())
        put(F[0].FindIndex(x.Face())), put(x.W()), put(x.U()), put(x.V()), put(int(x.State())), put(int(x.Transition())); });
    const int f = some(F[0].Extent());
    // Once as BRepClass3d uses it, and once as it is made by default: with the tolerance of the borders.
    for (const bool wide : {false, true})
      ask(wide ? 'I' : 'i', [&] { put(f), put(p), put(n.X()), put(n.Y()), put(n.Z()); }, [&] {
        IntCurvesFace_Intersector x(TopoDS::Face(F[0](f)), 1e-7, true, wide);
        x.Perform(gp_Lin(p, w), -RealLast(), RealLast());
        put(x.IsDone());
        if (x.IsDone()) for (int n = 1; n <= x.NbPnt(); ++n) put(x.WParameter(n)), put(x.UParameter(n)), put(x.VParameter(n)), put(int(x.State(n))), put(int(x.Transition(n))); });
  }
  if (has('d')) {
    const auto dist = [&](const TopoDS_Shape& x, const TopoDS_Shape& y) {
      BRepExtrema_DistShapeShape d(x, y, Extrema_ExtFlag_MIN, Extrema_ExtAlgo_Grad);
      put(d.IsDone());
      if (d.IsDone()) {
        put(d.InnerSolution()), put(d.Value()), put(d.NbSolution());
        for (int n = 1; n <= std::min(d.NbSolution(), 4); ++n) put(d.PointOnShape1(n)), put(d.PointOnShape2(n));
      }
    };
    ask('d', [&] {}, [&] { dist(s[0], s[1]); });
    for (int i = 0; i < 4; ++i) {  // The second body, moved away.
      const gp_Vec m(r.uniform(-1, 1) * size * 1.5, r.uniform(-1, 1) * size * 1.5, r.next() % 2 ? 0 : r.uniform(-1, 1) * size * 1.5);
      ask('D', [&] { put(m.X()), put(m.Y()), put(m.Z()); }, [&] { gp_Trsf t; t.SetTranslation(m); dist(s[0], s[1].Moved(TopLoc_Location(t))); });
    }
    for (int i = 0; i < 8; ++i) {
      const gp_Pnt p = point();
      ask('v', [&] { put(p); }, [&] { dist(BRepBuilderAPI_MakeVertex(p).Vertex(), s[0]); });
    }
  }
  if (has('n')) for (int f = 1; f <= std::min(F[0].Extent(), 30); ++f) for (int i = 0; i < 3; ++i) {  // Normals and bends.
    double u, v;
    uv(f, u, v);
    ask('n', [&] { put(f), put(u), put(v); }, [&] {
      const BRepAdaptor_Surface a(TopoDS::Face(F[0](f)));
      BRepLProp_SLProps x(a, u, v, 2, 1e-7);
      put(x.Value()), put(x.IsNormalDefined());
      if (x.IsNormalDefined()) { const gp_Dir n = x.Normal(); put(n.X()), put(n.Y()), put(n.Z()); put(x.IsCurvatureDefined()); if (x.IsCurvatureDefined()) put(x.MinCurvature()), put(x.MaxCurvature()); } });
  }
  if (has('2')) for (int f = 1; f <= std::min(F[0].Extent(), 30); ++f) for (int i = 0; i < 6; ++i) {  // Inside a face?
    double u, v;
    uv(f, u, v);
    ask('2', [&] { put(f), put(u), put(v); }, [&] {
      const TopoDS_Face g = TopoDS::Face(F[0](f));
      BRepClass_FaceClassifier c(g, gp_Pnt2d(u, v), 1e-7);
      put(int(c.State()));
      put(int(BRepTopAdaptor_FClass2d(g, 1e-7).Perform(gp_Pnt2d(u, v)))); });
  }
  if (has('p')) for (int f = 1; f <= F[0].Extent(); ++f)  // A point in the face, its borders, whether its surface is flat.
    ask('p', [&] { put(f); }, [&] {
      const TopoDS_Face g = TopoDS::Face(F[0](f));
      double u1, u2, v1, v2;
      BRepTools::UVBounds(g, u1, u2, v1, v2);
      put(u1), put(u2), put(v1), put(v2);
      gp_Pnt p;
      gp_Pnt2d t;
      put(BOPTools_AlgoTools3D::PointInFace(g, p, t, new IntTools_Context)), put(p);
      const TopoDS_Wire w = BRepTools::OuterWire(g);
      for (BRepTools_WireExplorer e(w, g); e.More(); e.Next()) put(E[0].FindIndex(e.Current())), put(int(e.Orientation())); });
  if (has('g')) for (int e = 1; e <= std::min(E[0].Extent(), 40); ++e) {  // Lengths and points along edges.
    if (BRep_Tool::Degenerated(TopoDS::Edge(E[0](e)))) continue;
    const double d = size * std::pow(10, r.uniform(-4, -1.5));
    const int n = 2 + r.next() % 9;
    ask('g', [&] { put(e), put(d), put(n); }, [&] {
      const BRepAdaptor_Curve c(TopoDS::Edge(E[0](e)));
      const double l = GCPnts_AbscissaPoint::Length(c);
      put(l);
      const GCPnts_AbscissaPoint a(c, l * 0.3, c.FirstParameter());
      put(a.IsDone() ? a.Parameter() : -1);
      const GCPnts_QuasiUniformDeflection x(c, d);
      put(x.IsDone() ? x.NbPoints() : -1);
      if (x.IsDone()) for (int i = 1; i <= std::min(x.NbPoints(), 6); ++i) put(x.Parameter(i));
      const GCPnts_UniformAbscissa y(c, n);
      put(y.IsDone() ? y.NbPoints() : -1);
      if (y.IsDone()) for (int i = 1; i <= y.NbPoints(); ++i) put(y.Parameter(i));
      const GCPnts_TangentialDeflection z(c, 0.2, d);
      put(z.NbPoints()); });
  }
  if (has('s')) for (int i = 0; i < 10; ++i) {  // Between the surfaces of two faces.
    const int f = some(F[0].Extent()), g = some(F[1].Extent());
    ask('s', [&] { put(f), put(g); }, [&] {
      const GeomAdaptor_Surface a = surface(0, f), c = surface(1, g);
      const Extrema_ExtSS x(a, c, 1e-7, 1e-7);
      put(x.IsDone());
      if (x.IsDone()) {
        put(x.IsParallel());
        put(x.NbExt());
        for (int n = 1; n <= std::min(x.NbExt(), 5); ++n) put(x.SquareDistance(n));
      } });
    const int e = some(E[0].Extent());
    if (BRep_Tool::Degenerated(TopoDS::Edge(E[0](e)))) continue;
    ask('x', [&] { put(e), put(g); }, [&] {
      const GeomAdaptor_Surface c = surface(1, g);
      double t1, t2;
      const occ::handle<Geom_Curve> k = BRep_Tool::Curve(TopoDS::Edge(E[0](e)), t1, t2);
      const GeomAdaptor_Curve a(k, t1, t2);
      const Extrema_ExtCS x(a, c, 1e-7, 1e-7);
      put(x.IsDone());
      if (x.IsDone()) {
        put(x.IsParallel());
        put(x.NbExt());
        for (int n = 1; n <= std::min(x.NbExt(), 5); ++n) put(x.SquareDistance(n));
      } });
  }
  if (has('k')) for (int i = 0; i < 6; ++i) {  // Faces and edges as splines.
    const int f = some(F[0].Extent());
    ask('k', [&] { put(f); }, [&] {
      double u1, u2, v1, v2;
      BRepTools::UVBounds(TopoDS::Face(F[0](f)), u1, u2, v1, v2);
      const occ::handle<Geom_Surface> t = new Geom_RectangularTrimmedSurface(BRep_Tool::Surface(TopoDS::Face(F[0](f))), u1, u2, v1, v2);
      const occ::handle<Geom_BSplineSurface> x = GeomConvert::SurfaceToBSplineSurface(t);
      put(x->UDegree()), put(x->VDegree()), put(x->NbUPoles()), put(x->NbVPoles());
      for (int m = 0; m < 4; ++m) put(x->Value(u1 + (u2 - u1) * (0.1 + 0.27 * m), v1 + (v2 - v1) * (0.15 + 0.2 * m)));
      GeomConvert_BSplineSurfaceToBezierSurface y(x);
      put(y.NbUPatches()), put(y.NbVPatches());
      put(y.Patch(y.NbUPatches(), 1)->Pole(1, 1)); });
    const int e = some(E[0].Extent());
    if (BRep_Tool::Degenerated(TopoDS::Edge(E[0](e)))) continue;
    ask('j', [&] { put(e); }, [&] {
      double t1, t2;
      const occ::handle<Geom_Curve> k = BRep_Tool::Curve(TopoDS::Edge(E[0](e)), t1, t2);
      const occ::handle<Geom_BSplineCurve> x = GeomConvert::CurveToBSplineCurve(new Geom_TrimmedCurve(k, t1, t2));
      put(x->Degree()), put(x->NbPoles());
      for (int m = 0; m < 4; ++m) put(x->Value(t1 + (t2 - t1) * (0.1 + 0.27 * m))); });
  }
  const auto count = [&](const TopoDS_Shape& x) {
    Map m;
    TopExp::MapShapes(x, m);
    int n[9] = {0};
    for (int i = 1; i <= m.Extent(); ++i) ++n[m(i).ShapeType()];
    for (int i = 0; i < 8; ++i) put(n[i]);
    GProp_GProps v, a;
    BRepGProp::VolumeProperties(x, v), BRepGProp::SurfaceProperties(x, a);
    put(v.Mass()), put(a.Mass());
  };
  if (has('a')) {  // All against all, and the first cut into pieces by the second.
    ask('a', [&] {}, [&] {
      NCollection_List<TopoDS_Shape> l;
      l.Append(s[0]), l.Append(s[1]);
      BRepAlgoAPI_BuilderAlgo x;
      x.SetArguments(l), x.SetRunParallel(false), x.SetNonDestructive(true), x.Build();
      if (x.HasErrors()) put(-1); else count(x.Shape()); });
    ask('A', [&] {}, [&] {
      NCollection_List<TopoDS_Shape> l, m;
      l.Append(s[0]), m.Append(s[1]);
      BRepAlgoAPI_Splitter x;
      x.SetArguments(l), x.SetTools(m), x.SetRunParallel(false), x.SetNonDestructive(true), x.Build();
      if (x.HasErrors()) put(-1); else count(x.Shape()); });
  }
  if (has('P')) for (int i = 0; i < 6; ++i) {  // The lines in which a plane without borders cuts the body, as datum asks.
    const gp_Pnt p = point();
    const int k = r.next() % 6;
    const gp_Dir n(k == 0 || k > 2 ? r.uniform(k ? -1 : 1, 1) : 0, k == 1 || k > 2 ? r.uniform(k > 1 ? -1 : 1, 1) : 0, k >= 2 ? 1 : 0), w(n.X(), n.Y(), n.Z());
    for (const bool splines : {true, false})
      ask('P', [&] { put(p), put(n.X()), put(n.Y()), put(n.Z()), put(splines); }, [&] {
        BRepAlgoAPI_Section x(s[0], gp_Pln(p, w), false);
        x.Approximation(splines);
        x.SetRunParallel(false), x.SetNonDestructive(true);
        x.Build();
        put(x.IsDone());
        if (!x.IsDone()) return;
        Map e, v;
        TopExp::MapShapes(x.Shape(), TopAbs_EDGE, e), TopExp::MapShapes(x.Shape(), TopAbs_VERTEX, v);
        put(e.Extent()), put(v.Extent());
        for (int j = 1; j <= e.Extent(); ++j) {
          const BRepAdaptor_Curve c(TopoDS::Edge(e(j)));
          put(int(c.GetType())), put(c.FirstParameter()), put(c.LastParameter()), put(c.Value((c.FirstParameter() + c.LastParameter()) / 2));
        } });
  }
  if (has('m')) {  // Copies: mirrored, larger, as splines, as bytes.
    const auto keep = [&](const char* k, const TopoDS_Shape& x) { BRepTools::Write(x, (base + "." + k + ".brep").c_str()); };
    gp_Trsf t, u;
    t.SetMirror(gp_Ax2(gp_Pnt(1, 2, 3), gp_Dir(1, 2, 2)));
    u.SetScale(gp_Pnt(1, 0, 2), 1.7);
    keep("mirror", BRepBuilderAPI_Transform(s[0], t, true).Shape());
    keep("both", BRepBuilderAPI_Transform(s[0], u * t, false).Shape());
    keep("copy", BRepBuilderAPI_Copy(s[0], true).Shape());
    try { keep("nurbs", BRepBuilderAPI_NurbsConvert(s[0], true).Shape()); } catch (const Standard_Failure&) {}
    BinTools::Write(s[0], (base + ".bin").c_str());
    ask('o', [&] {}, [&] {
      for (TopExp_Explorer e(s[0], TopAbs_SOLID); e.More(); e.Next()) {
        Map m;
        TopExp::MapShapes(e.Current(), TopAbs_SHELL, m);
        put(m.FindIndex(BRepClass3d::OuterShell(TopoDS::Solid(e.Current())))), put(BOPTools_AlgoTools::IsInvertedSolid(TopoDS::Solid(e.Current())));
        put(BOPTools_AlgoTools::IsInvertedSolid(TopoDS::Solid(e.Current().Reversed())));
      } });
  }
  return 0;
}

/// The content of a file as a string of JSON.
static std::string text(const std::string& file, bool remove) {
  std::ifstream in(file);
  if (!in) return "null";
  std::string o = "\"";
  for (char c; in.get(c);) o += c == '\n' ? std::string("\\n") : std::string(1, c);
  if (remove) std::remove(file.c_str());
  return o + "\"";
}

int main(int count, char** v) {
  if (std::string(v[1]) != "json") return one(std::vector<std::string>(v, v + count));
  const char* folder = std::getenv("TMPDIR");
  const std::string base = std::string(folder ? folder : "/tmp") + "/gchk-" + std::to_string(getpid());
  oracle::Out out;
  out.begin("gchk_query");
  for (int i = 3; i < count; ++i) {
    const std::string name = v[i];
    const gchk::Case pair = gchk::make(std::atoi(name.c_str()), std::atoll(name.c_str() + name.find('-') + 1));
    BRepTools::Write(pair.a.s, (base + ".a").c_str()), BRepTools::Write(pair.tools[0].s, (base + ".b").c_str());
    one({"", base + ".a", base + ".b", std::to_string(i), v[2], base});
    std::string c = "{\"name\":\"" + name + "\",\"a\":" + text(base + ".a", true) + ",\"b\":" + text(base + ".b", true);
    for (const char* k : {"q", "o", "mirror.brep", "both.brep", "copy.brep", "nurbs.brep"}) c += std::string(",\"") + k + "\":" + text(base + "." + k, true);
    std::remove((base + ".bin").c_str());
    out.case_(c + "}");
  }
  out.end();
  return 0;
}
