// BRepOffsetAPI_MakeFilling: a face of a solid taken away and filled again from the edges and faces round it; contours
// of Bezier strips with common or only close vertices; parts of the contour left to a face; edges and points inside;
// initial faces; orders that OCCT refuses.
// Inputs: "in" a compound of all shapes used, "set" [degree, points on curve, rounds, tol2d, tol3d, tol ang, tol curv,
// max degree, max segments], "ops" one line per Add: [0, edge, order, bound], [1, edge, face, order, bound],
// [2, face, order], [3, x, y, z], [4, u, v, face, order], [5, face] the initial face; "n" the number of builds.
// Answers: "ret" what each Add gives, "done", "err", "out" the face as text, "gen" for each edge and vertex of the
// boundary the place of its image among the shapes of the face and its orientation, "in2" the compound afterwards when
// it has changed. "x" is set when OCCT throws, "crash" when its process dies.
#include "geomplate_common.hxx"
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_MakeFilling.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <chrono>

struct In {
  std::vector<TopoDS_Shape> shapes;
  std::vector<gpl::V> ops;
  int add(const TopoDS_Shape &s) {
    for (size_t i = 0; i < shapes.size(); ++i) if (shapes[i].IsEqual(s)) return (int)i;
    shapes.push_back(s);
    return (int)shapes.size() - 1;
  }
};

static TopoDS_Shape solid(oracle::Rng &r, bool &curved) {
  double a = r.uniform(1, 20), b = r.uniform(1, 20), c = r.uniform(1, 20);
  TopoDS_Shape s;
  curved = true;
  switch (r.next() % 6) {
    case 0: s = BRepPrimAPI_MakeWedge(a, b, c, a * r.uniform(0.2, 0.9)).Shape(); curved = false; break;
    case 1: s = BRepPrimAPI_MakeCylinder(a, b, r.next() % 2 ? 2 * M_PI : r.uniform(0.5, 5)).Shape(); break;
    case 2: s = BRepPrimAPI_MakeCone(a, a * r.uniform(0.2, 0.8), b, r.next() % 2 ? 2 * M_PI : r.uniform(0.5, 3)).Shape(); break;
    case 3: {
      // A prism on a contour with a spline.
      NCollection_Array1<gp_Pnt> p(1, 4);
      p(1) = gp_Pnt(a, 0, 0); p(2) = gp_Pnt(a * 1.1, b * 0.3, 0); p(3) = gp_Pnt(a * 0.8, b * 0.7, 0); p(4) = gp_Pnt(a, b, 0);
      TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(p));
      BRepBuilderAPI_MakePolygon q(gp_Pnt(a, b, 0), gp_Pnt(0, b, 0), gp_Pnt(0, 0, 0), gp_Pnt(a, 0, 0));
      BRepBuilderAPI_MakeWire w(e);
      w.Add(q.Wire());
      s = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w.Wire()).Shape(), gp_Vec(0, c * 0.2, c)).Shape();
      break;
    }
    case 4: s = BRepPrimAPI_MakeSphere(a, r.uniform(-1.2, -0.2), r.uniform(0.2, 1.2), r.uniform(0.5, 3)).Shape(); break;
    default: {
      TopoDS_Shape x = BRepPrimAPI_MakeBox(a, b, c).Shape();
      BRepFilletAPI_MakeFillet f(x);
      double q = 0.2 * std::min(a, std::min(b, c));
      int i = 0;
      for (TopExp_Explorer e(x, TopAbs_EDGE); e.More(); e.Next()) if (++i % 3 == 0) f.Add(q, TopoDS::Edge(e.Current()));
      try { s = f.Shape(); } catch (const Standard_Failure &) { s = x; curved = false; }
    }
  }
  if (r.next() % 2) s.Move(TopLoc_Location(ba::rigid(r)));
  return s;
}

static int order(oracle::Rng &r, int most) {
  static const int o[8] = {0, 1, 1, 0, 1, 2, 2, 3};
  return o[r.next() % most];
}

/// A face of a solid taken away.
static void hole(oracle::Rng &r, In &in, bool missing, bool init) {
  bool curved;
  TopoDS_Shape s = solid(r, curved);
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(s, TopAbs_FACE, faces);
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher> anc;
  TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, anc);
  TopoDS_Face gone = TopoDS::Face(faces(1 + (int)(r.next() % faces.Extent())));
  std::vector<TopoDS_Edge> es;
  TopExp_Explorer wx(gone, TopAbs_WIRE);
  for (TopExp_Explorer e(wx.Current(), TopAbs_EDGE); e.More(); e.Next()) if (!BRep_Tool::Degenerated(TopoDS::Edge(e.Current()))) es.push_back(TopoDS::Edge(e.Current()));
  in.add(s);
  if (init) in.ops.push_back({5, (double)in.add(gone)});
  if (r.next() % 2) for (size_t i = es.size(); i > 1; --i) std::swap(es[i - 1], es[r.next() % i]);
  int skip = missing && es.size() > 2 ? (int)(r.next() % es.size()) : -1, most = r.next() % 3 ? 5 : r.next() % 4 ? 7 : 8;
  int same = r.next() % 2 ? order(r, most) : -1;
  for (size_t i = 0; i < es.size(); ++i) {
    TopoDS_Face side;
    if (anc.Contains(es[i])) for (const TopoDS_Shape &f : anc.FindFromKey(es[i])) if (!f.IsSame(gone)) side = TopoDS::Face(f);
    int o = same >= 0 ? same : order(r, most);
    if (side.IsNull()) in.ops.push_back({0, (double)in.add(es[i]), 0, 1});
    else if ((int)i == skip) in.ops.push_back({2, (double)in.add(side), (double)o});
    else if (r.next() % 5 == 0) in.ops.push_back({0, (double)in.add(es[i]), (double)(r.next() % 4 ? 0 : o), 1});
    else in.ops.push_back({1, (double)in.add(es[i]), (double)in.add(side), (double)o, 1});
  }
  // Points on the lost face, and on it the diagonal between two vertices.
  double u0, u1, v0, v1;
  BRepTools::UVBounds(gone, u0, u1, v0, v1);
  for (int k = (int)(r.next() % 3); k > 0; --k) {
    double u = r.uniform(u0, u1), v = r.uniform(v0, v1);
    if (r.next() % 2) in.ops.push_back({4, u, v, (double)in.add(gone), (double)order(r, 5)});
    else { gp_Pnt p = BRepAdaptor_Surface(gone, false).Value(u, v); in.ops.push_back({3, p.X(), p.Y(), p.Z()}); }
  }
  if (r.next() % 4 == 0) {
    TopTools_IndexedMapOfShape vs;
    TopExp::MapShapes(gone, TopAbs_VERTEX, vs);
    if (vs.Extent() > 2) {
      gp_Pnt a = BRep_Tool::Pnt(TopoDS::Vertex(vs(1))), b = BRep_Tool::Pnt(TopoDS::Vertex(vs(vs.Extent() / 2 + 1)));
      gp_Vec d(a, b);
      if (d.Magnitude() > 0.1) in.ops.push_back({0, (double)in.add(BRepBuilderAPI_MakeEdge(a.Translated(d * 0.2), b.Translated(d * -0.2)).Edge()), 0, 0});
    }
  }
}

/// Bezier strips and free curves whose edges share their vertices or have close ones.
static void strips(oracle::Rng &r, In &in, bool open, bool common, bool init) {
  int n = 3 + (int)(r.next() % 4);
  std::vector<gpl::Side> sides = gpl::contour(r, n, 0.15, 0.08, 0.3, open, 3, r.next() % 2, false);
  double vtol = common ? 1e-7 : std::pow(10., r.uniform(-6, -3));
  BRep_Builder B;
  std::vector<TopoDS_Vertex> vs;
  for (int i = 0; i < n; ++i) vs.push_back(TopoDS_Vertex());
  std::vector<TopoDS_Edge> es;
  std::vector<TopoDS_Face> fs;
  auto vertex = [&](const gp_Pnt &p) {
    if (common) for (TopoDS_Vertex &v : vs) if (!v.IsNull() && BRep_Tool::Pnt(v).Distance(p) < 1e-6) return v;
    TopoDS_Vertex v;
    B.MakeVertex(v, common ? p : gpl::jitter(r, p, 0.2 * vtol), vtol);
    for (TopoDS_Vertex &w : vs) if (w.IsNull()) { w = v; break; }
    return v;
  };
  for (gpl::Side &s : sides) {
    occ::handle<Adaptor3d_Curve> a = gpl::adaptor(s);
    TopoDS_Vertex v1 = vertex(a->Value(s.f)), v2 = vertex(a->Value(s.l));
    TopoDS_Edge e;
    TopoDS_Face f;
    if (s.s.IsNull()) B.MakeEdge(e, s.c3d, 1e-7);
    else {
      B.MakeFace(f, s.s, 1e-7);
      B.NaturalRestriction(f, true);
      B.MakeEdge(e);
      B.UpdateEdge(e, s.c2d, f, 1e-7);
    }
    B.Range(e, s.f, s.l);
    B.Add(e, v1.Oriented(TopAbs_FORWARD));
    B.Add(e, v2.Oriented(TopAbs_REVERSED));
    if (!f.IsNull() && r.next() % 2) BRepLib::BuildCurves3d(e);
    if (r.next() % 3 == 0) e.Reverse();
    es.push_back(e);
    fs.push_back(f);
  }
  if (r.next() % 2) for (size_t i = es.size(); i > 1; --i) { size_t j = r.next() % i; std::swap(es[i - 1], es[j]); std::swap(fs[i - 1], fs[j]); }
  if (init) {
    // The plane of the contour before it was turned is not known here: a B-spline surface through three ends.
    gp_Pnt a = BRep_Tool::Pnt(vs[0]), b = BRep_Tool::Pnt(vs[1]), c = BRep_Tool::Pnt(vs[2]);
    gp_Vec x(a, b), y(a, c);
    if (x.Crossed(y).Magnitude() > 1e-3) {
      gp_Vec nn = x.Crossed(y).Normalized(), e1 = x.Normalized(), e2 = nn.Crossed(e1);
      double R = 8 * std::max(x.Magnitude(), y.Magnitude());
      NCollection_Array2<gp_Pnt> po(1, 3, 1, 3);
      for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) po(i + 1, j + 1) = a.Translated(e1 * (R * (i - 1)) + e2 * (R * (j - 1)) + nn * (0.02 * R * r.uniform(-1, 1)));
      TopoDS_Face f;
      B.MakeFace(f, new Geom_BezierSurface(po), 1e-7);
      in.ops.push_back({5, (double)in.add(f)});
    }
  }
  int most = r.next() % 2 ? 5 : 7;
  for (size_t i = 0; i < es.size(); ++i) {
    bool bound = i < 3 || r.next() % 12;
    if (fs[i].IsNull()) in.ops.push_back({0, (double)in.add(es[i]), 0, (double)bound});
    else if (r.next() % 8 == 0) in.ops.push_back({0, (double)in.add(es[i]), (double)order(r, most), (double)bound});
    else in.ops.push_back({1, (double)in.add(es[i]), (double)in.add(fs[i]), (double)order(r, most), (double)bound});
  }
  for (int k = (int)(r.next() % 3); k > 0; --k) {
    gp_XYZ m(0, 0, 0);
    for (TopoDS_Vertex &v : vs) m += BRep_Tool::Pnt(v).XYZ() / (double)n;
    gp_Pnt p = gpl::jitter(r, gp_Pnt(m), 0.3);
    in.ops.push_back({3, p.X(), p.Y(), p.Z()});
  }
}

/// Builds the filling of `in` and gives the line of the case. `set` replaces the random settings.
static std::string finish(oracle::Rng &r, int c, int kind, In &in, bool build, const gpl::V *set = nullptr) {
  BRep_Builder B;
  TopoDS_Compound cp;
  B.MakeCompound(cp);
  for (const TopoDS_Shape &s : in.shapes) B.Add(cp, s);
  std::string text;
  TopoDS_Shape rb = ba::roundTrip(cp, text);
  std::vector<TopoDS_Shape> sh;
  for (TopoDS_Iterator it(rb); it.More(); it.Next()) sh.push_back(it.Value());
  bool dflt = r.next() % 2;
  int degree = dflt ? 3 : 2 + (int)(r.next() % 3), npc = dflt ? 15 : 5 + (int)(r.next() % 12), nit = dflt ? 2 : 1 + (int)(r.next() % 3);
  double tol3d = dflt ? 1e-4 : std::pow(10., r.uniform(-5, -2)), tang = dflt ? 1e-2 : r.uniform(1e-3, 0.1);
  int mdeg = dflt ? 8 : 5 + (int)(r.next() % 6), mseg = dflt ? 9 : 1 + (int)(r.next() % 12), builds = r.next() % 10 == 0 ? 2 : 1;
  double tol2d = 1e-5, tcurv = 0.1;
  if (set) { const gpl::V &p = *set; degree = (int)p[0]; npc = (int)p[1]; nit = (int)p[2]; tol2d = p[3]; tol3d = p[4]; tang = p[5]; tcurv = p[6]; mdeg = (int)p[7]; mseg = (int)p[8]; }
  gpl::Obj o;
  std::string ops = "[";
  for (size_t i = 0; i < in.ops.size(); ++i) ops += (i ? "," : "") + oracle::arr(in.ops[i]);
  o.i("c", c).i("kind", kind).raw("in", ba::jstr(text)).a("set", {(double)degree, (double)npc, (double)nit, tol2d, tol3d, tang, tcurv, (double)mdeg, (double)mseg}).raw("ops", ops + "]").i("n", builds);
  if (!build) return o.i("crash", 1).done();
  gpl::V ret, gen;
  std::vector<TopoDS_Edge> bounds;
  try {
    BRepOffsetAPI_MakeFilling f(degree, npc, nit, false, tol2d, tol3d, tang, tcurv, mdeg, mseg);
    for (const gpl::V &p : in.ops) {
      auto ord = [&](int i) { return (GeomAbs_Shape)(int)p[i]; };
      switch ((int)p[0]) {
        case 0: ret.push_back(f.Add(TopoDS::Edge(sh[(int)p[1]]), ord(2), p[3] != 0)); if (p[3] != 0) bounds.push_back(TopoDS::Edge(sh[(int)p[1]])); break;
        case 1: ret.push_back(f.Add(TopoDS::Edge(sh[(int)p[1]]), TopoDS::Face(sh[(int)p[2]]), ord(3), p[4] != 0)); if (p[4] != 0) bounds.push_back(TopoDS::Edge(sh[(int)p[1]])); break;
        case 2: ret.push_back(f.Add(TopoDS::Face(sh[(int)p[1]]), ord(2))); break;
        case 3: ret.push_back(f.Add(gp_Pnt(p[1], p[2], p[3]))); break;
        case 4: ret.push_back(f.Add(p[1], p[2], TopoDS::Face(sh[(int)p[3]]), ord(4))); break;
        default: f.LoadInitSurface(TopoDS::Face(sh[(int)p[1]])); break;
      }
    }
    auto t0 = std::chrono::steady_clock::now();
    for (int k = 0; k < builds; ++k) f.Build();
    if (std::getenv("GPL_TIME")) std::fprintf(stderr, "case %d: %.6f s\n", c, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    o.i("done", f.IsDone());
    if (f.IsDone()) {
      std::string out;
      ba::roundTrip(f.Shape(), out);
      TopTools_IndexedMapOfShape m;
      TopExp::MapShapes(f.Shape(), m);
      TopTools_IndexedMapOfShape olds;
      for (const TopoDS_Edge &e : bounds) TopExp::MapShapes(e, olds);
      for (const TopoDS_Shape &s : olds) {
        const auto &l = f.Generated(s);
        gen.push_back(l.IsEmpty() ? -1 : m.FindIndex(l.First()));
        gen.push_back(l.IsEmpty() ? -1 : (int)l.First().Orientation());
      }
      o.a("err", {f.G0Error(), f.G1Error(), f.G2Error()}).a("gen", gen).raw("out", ba::jstr(out));
    }
  } catch (const Standard_Failure &e) {
    if (std::getenv("GPL_TIME")) std::fprintf(stderr, "case %d kind %d: %s %s\n", c, kind, typeid(e).name(), e.what());
    o.i("x", 1);
  }
  o.a("ret", ret);
  std::string after;
  ba::roundTrip(rb, after);
  if (after != text) o.raw("in2", ba::jstr(after));
  return o.done();
}

static std::string run(int c, bool build) {
  oracle::Rng r(0xf111 + 7919 * c);
  int kind = c % 8;
  In in;
  if (kind <= 1) hole(r, in, false, false);
  else if (kind == 2) hole(r, in, true, false);
  else if (kind == 3) hole(r, in, r.next() % 2, true);
  else if (kind == 4) strips(r, in, false, true, false);
  else if (kind == 5) strips(r, in, false, false, false);
  else if (kind == 6) strips(r, in, true, r.next() % 2, false);
  else strips(r, in, r.next() % 4 == 0, r.next() % 2, true);
  return finish(r, c, kind, in, build);
}

#ifndef FILLING_NO_MAIN
int main(int argc, char **argv) { gpl::cases(argc > 1 ? std::atoi(argv[1]) : 240, argc > 2 ? std::atoi(argv[2]) : -1, [](int c) { return run(c, true); }, [](int c) { return run(c, false); }); }
#endif
