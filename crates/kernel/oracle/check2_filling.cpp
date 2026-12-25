// BRepOffsetAPI_MakeFilling on inputs that brepfill_filling.cpp and check_filling.cpp do not have. The lines are the same.
// Kinds: 0 a face of a boolean of two bodies in any position taken away; 1 two faces side by side taken away, the second
// filled against the filling of the first; 2 contours of polylines and splines with corners, as B-splines, some with a
// plane or cylinder behind them; 3 a lost face far from the origin; 4 edges inside that touch, cross or lie on the contour,
// circles inside, points on the contour; 5 outlines on a sphere, a cylinder, a torus or a cone with the surface behind each
// edge; 6 arcs of circles and ellipses as rational B-splines, lines with parameters far from 0; 7 contours with a very short
// edge or a very sharp corner.
#define main check_filling_main
#include "check_filling.cpp"
#undef main
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepPrimAPI_MakeWedge.hxx>
#include <Geom2dAPI_PointsToBSpline.hxx>
#include <GeomConvert.hxx>
#include <Geom_Ellipse.hxx>

static TopoDS_Shape body(oracle::Rng &r) {
  double a = r.uniform(4, 10), b = r.uniform(4, 10), c = r.uniform(4, 10);
  TopoDS_Shape s;
  switch (r.next() % 6) {
    case 0: s = BRepPrimAPI_MakeBox(gp_Pnt(-a / 2, -b / 2, -c / 2), a, b, c).Shape(); break;
    case 1: s = cyl(0, 0, -c, gp_Dir(0, 0, 1), a / 2, 2 * c); break;
    case 2: s = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, -c / 2), gp_Dir(0, 0, 1)), a, a * r.uniform(0, 0.8), c).Shape(); break;
    case 3: s = BRepPrimAPI_MakeSphere(a * 0.7).Shape(); break;
    case 4: s = BRepPrimAPI_MakeTorus(a, a * r.uniform(0.2, 0.6)).Shape(); break;
    default: s = BRepPrimAPI_MakeWedge(a, b, c, a * r.uniform(0.1, 0.9)).Shape();
  }
  gp_Trsf t = ba::rigid(r);
  t.SetTranslationPart(gp_Vec(r.uniform(-3, 3), r.uniform(-3, 3), r.uniform(-3, 3)));
  return BRepBuilderAPI_Transform(s, t, true).Shape();
}

static TopoDS_Shape twoBodies(oracle::Rng &r) {
  TopoDS_Shape x = body(r), y = body(r);
  switch (r.next() % 3) {
    case 0: return BRepAlgoAPI_Fuse(x, y).Shape();
    case 1: return BRepAlgoAPI_Cut(x, y).Shape();
    default: return BRepAlgoAPI_Common(x, y).Shape();
  }
}

static bool takeAway(oracle::Rng &r, In &in, const TopoDS_Shape &s) {
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(s, TopAbs_FACE, faces);
  if (faces.IsEmpty()) return false;
  TopoDS_Face gone = TopoDS::Face(faces(1 + (int)(r.next() % faces.Extent())));
  in.add(s);
  if (r.next() % 5 == 0) in.ops.push_back({5, (double)in.add(gone)});
  return rim(r, in, s, gone);
}

static void sideBySide(oracle::Rng &r, In &in) {
  TopoDS_Shape s = r.next() % 2 ? design(r) : twoBodies(r);
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher> anc;
  TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, anc);
  for (int tries = 0; tries < 20 && anc.Extent() > 0; ++tries) {
    int k = 1 + (int)(r.next() % anc.Extent());
    if (anc(k).Extent() != 2) continue;
    TopoDS_Edge common = TopoDS::Edge(anc.FindKey(k));
    TopoDS_Face g1 = TopoDS::Face(anc(k).First()), g2 = TopoDS::Face(anc(k).Last());
    if (g1.IsSame(g2) || BRep_Tool::Degenerated(common)) continue;
    BRepOffsetAPI_MakeFilling f;
    int n = 0;
    for (TopExp_Explorer e(BRepTools::OuterWire(g1), TopAbs_EDGE); e.More(); e.Next()) if (!BRep_Tool::Degenerated(TopoDS::Edge(e.Current())) && ++n < 12) f.Add(TopoDS::Edge(e.Current()), GeomAbs_C0);
    try { f.Build(); } catch (const Standard_Failure &) { continue; }
    if (!f.IsDone()) continue;
    TopoDS_Face filled = TopoDS::Face(f.Shape());
    in.add(filled);
    int o = (int)(r.next() % 3);
    n = 0;
    for (TopExp_Explorer e(BRepTools::OuterWire(g2), TopAbs_EDGE); e.More(); e.Next()) {
      const TopoDS_Edge &E = TopoDS::Edge(e.Current());
      if (BRep_Tool::Degenerated(E) || ++n > 14) continue;
      if (E.IsSame(common) && !f.Generated(E).IsEmpty()) {
        in.ops.push_back({1, (double)in.add(f.Generated(E).First()), (double)in.add(filled), (double)o, 1});
        continue;
      }
      TopoDS_Face side;
      for (const TopoDS_Shape &x : anc.FindFromKey(E)) if (!x.IsSame(g2)) side = TopoDS::Face(x);
      if (side.IsNull()) in.ops.push_back({0, (double)in.add(E), 0, 1});
      else in.ops.push_back({1, (double)in.add(E), (double)in.add(side), (double)(r.next() % 3 ? o : 0), 1});
    }
    return;
  }
}

/// A B-spline through `p` of degree 1, or with cubic pieces and corners between them.
static occ::handle<Geom_BSplineCurve> cornered(const std::vector<gp_Pnt> &p, int deg) {
  int spans = ((int)p.size() - 1) / deg;
  NCollection_Array1<gp_Pnt> q(1, spans * deg + 1);
  for (int i = 1; i <= q.Upper(); ++i) q(i) = p[i - 1];
  NCollection_Array1<double> k(1, spans + 1);
  NCollection_Array1<int> m(1, spans + 1);
  for (int i = 1; i <= spans + 1; ++i) { k(i) = 0.7 * i; m(i) = i == 1 || i == spans + 1 ? deg + 1 : deg; }
  return new Geom_BSplineCurve(q, k, m, deg);
}

static void polylines(oracle::Rng &r, In &in) {
  int n = 2 + (int)(r.next() % 4), deg = 1 + (int)(r.next() % 3), per = deg * (1 + (int)(r.next() % 4));
  double size = std::pow(10., r.uniform(-1, 3)), high = r.next() % 3 ? 0.1 : 0, rad = size * r.uniform(1.2, 4);
  int behind = (int)(r.next() % 3), o = (int)(r.next() % 3);
  gp_Trsf t = ba::rigid(r);
  BRep_Builder B;
  std::vector<gp_Pnt2d> flat;
  for (int i = 0; i < n * per; ++i) { double w = 2 * M_PI * i / (n * per), q = size * r.uniform(0.75, 1.1); flat.push_back(gp_Pnt2d(q * std::cos(w), q * std::sin(w))); }
  occ::handle<Geom_Surface> s;
  if (behind == 1) s = new Geom_Plane(gp_Ax3());
  else if (behind == 2) s = new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(0, 0, -rad), gp_Dir(1, 0, 0), gp_Dir(0, 0, 1)), rad);
  if (!s.IsNull()) s->Transform(t);
  std::vector<TopoDS_Vertex> v(n);
  auto on = [&](const gp_Pnt2d &p) { return behind == 2 ? gp_Pnt2d(p.Y() / rad, p.X()) : p; };
  auto place = [&](int i) { const gp_Pnt2d &p = flat[i % flat.size()]; if (!s.IsNull()) { gp_Pnt2d q = on(p); return s->Value(q.X(), q.Y()); } return gp_Pnt(p.X(), p.Y(), high * size * std::sin(1.7 * (i % flat.size()))).Transformed(t); };
  for (int i = 0; i < n; ++i) B.MakeVertex(v[i], place(i * per), 1e-7);
  TopoDS_Face f;
  if (!s.IsNull()) { B.MakeFace(f, s, 1e-7); B.NaturalRestriction(f, true); }
  for (int i = 0; i < n; ++i) {
    TopoDS_Edge e;
    if (s.IsNull()) {
      std::vector<gp_Pnt> p;
      for (int k = 0; k <= per; ++k) p.push_back(place(i * per + k));
      occ::handle<Geom_BSplineCurve> c = cornered(p, deg);
      B.MakeEdge(e, c, 1e-7);
      B.Range(e, c->FirstParameter(), c->LastParameter());
    } else {
      std::vector<gp_Pnt> p;
      for (int k = 0; k <= per; ++k) { gp_Pnt2d q = on(flat[(i * per + k) % flat.size()]); p.push_back(gp_Pnt(q.X(), q.Y(), 0)); }
      occ::handle<Geom_BSplineCurve> c = cornered(p, deg);
      NCollection_Array1<gp_Pnt2d> q(1, c->NbPoles());
      for (int k = 1; k <= c->NbPoles(); ++k) q(k) = gp_Pnt2d(c->Pole(k).X(), c->Pole(k).Y());
      occ::handle<Geom2d_BSplineCurve> c2 = new Geom2d_BSplineCurve(q, c->Knots(), c->Multiplicities(), deg);
      B.MakeEdge(e);
      B.UpdateEdge(e, c2, f, 1e-7);
      B.Range(e, c2->FirstParameter(), c2->LastParameter());
    }
    B.Add(e, v[i].Oriented(TopAbs_FORWARD));
    B.Add(e, v[(i + 1) % n].Oriented(TopAbs_REVERSED));
    if (!f.IsNull() && r.next() % 3) BRepLib::BuildCurves3d(e);
    if (r.next() % 3 == 0) e.Reverse();
    if (s.IsNull()) in.ops.push_back({0, (double)in.add(e), 0, 1});
    else in.ops.push_back({1, (double)in.add(e), (double)in.add(f), (double)o, 1});
  }
}

static void farAway(oracle::Rng &r, In &in) {
  gp_Trsf t = ba::rigid(r);
  double d = std::pow(10., r.uniform(3, 6));
  t.SetTranslationPart(gp_Vec(d * r.uniform(-1, 1), d * r.uniform(-1, 1), d));
  TopoDS_Shape s = r.next() % 2 ? design(r) : twoBodies(r);
  if (r.next() % 2) s.Move(TopLoc_Location(t));
  else s = BRepBuilderAPI_Transform(s, t, true).Shape();
  takeAway(r, in, s);
}

static void inside(oracle::Rng &r, In &in) {
  int n = 3 + (int)(r.next() % 4);
  double q = std::pow(10., r.uniform(-1, 2)), h = r.next() % 2 ? 0.1 * q : 0;
  gp_Trsf t = ba::rigid(r);
  std::vector<gp_Pnt> p;
  for (int i = 0; i < n; ++i) { double w = 2 * M_PI * (i + r.uniform(-0.2, 0.2)) / n; p.push_back(gp_Pnt(q * std::cos(w), q * std::sin(w), h * r.uniform(-1, 1))); }
  std::vector<TopoDS_Vertex> v;
  for (const gp_Pnt &x : p) v.push_back(BRepBuilderAPI_MakeVertex(x.Transformed(t)));
  for (int i = 0; i < n; ++i) in.ops.push_back({0, (double)in.add(BRepBuilderAPI_MakeEdge(v[i], v[(i + 1) % n]).Edge()), 0, 1});
  auto mix = [&](int i, double k) { return gp_Pnt(p[i].XYZ() * (1 - k) + p[(i + 1) % n].XYZ() * k); };
  for (int k = 1 + (int)(r.next() % 3); k > 0; --k) {
    gp_Pnt a = mix(0, r.uniform(0.2, 0.8)), b = mix(1 + (int)(r.next() % (n - 1)), r.uniform(0.2, 0.8));
    switch (r.next() % 6) {
      case 0: in.ops.push_back({0, (double)in.add(seg(a.Transformed(t), b.Transformed(t))), 0, 0}); break;             // from side to side
      case 1: in.ops.push_back({0, (double)in.add(seg(p[0].Transformed(t), p[n / 2].Transformed(t))), 0, 0}); break;   // a diagonal
      case 2: { gp_Vec w(a, b); in.ops.push_back({0, (double)in.add(seg(a.Translated(w * -0.2).Transformed(t), b.Translated(w * 0.2).Transformed(t))), 0, 0}); break; }  // over the contour
      case 3: in.ops.push_back({0, (double)in.add(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0, 0, h * 0.5), gp_Dir(0, 0, 1)), 0.3 * q).Transformed(t)).Edge()), 0, 0}); break;
      case 4: { gp_Pnt x = a.Transformed(t); in.ops.push_back({3, x.X(), x.Y(), x.Z()}); break; }                      // a point on the contour
      default: { gp_Pnt x = p[0].Transformed(t); in.ops.push_back({3, x.X(), x.Y(), x.Z() + (r.next() % 2 ? 0 : 1e-5)}); }  // at a corner
    }
  }
}

static void outlineOn(oracle::Rng &r, In &in) {
  double q = std::pow(10., r.uniform(-1, 2));
  gp_Ax3 ax(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
  if (r.next() % 3 == 0) ax.YReverse();
  ax.Transform(ba::rigid(r));
  occ::handle<Geom_Surface> s;
  double u = r.uniform(0.5, 5.5), v = r.uniform(-0.5, 0.5), du = r.uniform(0.1, 0.5), dv = du;
  switch (r.next() % 4) {
    case 0: s = new Geom_SphericalSurface(ax, q); break;
    case 1: s = new Geom_CylindricalSurface(ax, q); v *= q; dv *= q; break;
    case 2: s = new Geom_ToroidalSurface(ax, 3 * q, q); du /= 3; break;
    default: s = new Geom_ConicalSurface(ax, 0.5, 3 * q); v *= q; dv *= q; du /= 3;
  }
  int n = 3 + (int)(r.next() % 5), o = (int)(r.next() % 3);
  double wave = r.next() % 2 ? 0 : 0.1;
  BRep_Builder B;
  TopoDS_Face f;
  B.MakeFace(f, s, 1e-7);
  B.NaturalRestriction(f, true);
  auto at = [&](double k) { double w = 2 * M_PI * k / n, z = 1 + wave * std::sin(5 * w); return gp_Pnt2d(u + du * z * std::cos(w), v + dv * z * std::sin(w)); };
  std::vector<TopoDS_Vertex> vs(n);
  for (int i = 0; i < n; ++i) { gp_Pnt2d p = at(i); B.MakeVertex(vs[i], s->Value(p.X(), p.Y()), 1e-7); }
  for (int i = 0; i < n; ++i) {
    NCollection_Array1<gp_Pnt2d> p(1, 6);
    for (int k = 0; k < 6; ++k) p(k + 1) = at(k == 5 ? (i + 1) % n : i + k / 5.);
    occ::handle<Geom2d_BSplineCurve> c = Geom2dAPI_PointsToBSpline(p, 3, 5, GeomAbs_C2, 1e-6).Curve();
    TopoDS_Edge e;
    B.MakeEdge(e);
    B.UpdateEdge(e, c, f, 1e-7);
    B.Range(e, c->FirstParameter(), c->LastParameter());
    B.Add(e, vs[i].Oriented(TopAbs_FORWARD));
    B.Add(e, vs[(i + 1) % n].Oriented(TopAbs_REVERSED));
    if (r.next() % 2) BRepLib::BuildCurves3d(e);
    in.ops.push_back({1, (double)in.add(e), (double)in.add(f), (double)o, 1});
  }
}

static void rational(oracle::Rng &r, In &in) {
  double q = std::pow(10., r.uniform(-1, 2)), m = q * r.uniform(0.3, 1);
  gp_Ax2 ax(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
  gp_Trsf t = ba::rigid(r);
  int n = 1 + (int)(r.next() % 4);
  occ::handle<Geom_Curve> whole;
  if (r.next() % 2) whole = new Geom_Ellipse(ax, q, m); else whole = new Geom_Circle(ax, q);
  whole->Transform(t);
  double turn = r.uniform(0, 6);
  std::vector<TopoDS_Vertex> v;
  for (int i = 0; i < n; ++i) v.push_back(BRepBuilderAPI_MakeVertex(whole->Value(turn + 2 * M_PI * i / n)));
  bool half = n == 2 && r.next() % 2, bspline = r.next() % 3;
  for (int i = 0; i < n; ++i) {
    TopoDS_Edge e;
    BRep_Builder B;
    if (half && i == 1) {  // a line with its zero far away
      gp_Pnt a = BRep_Tool::Pnt(v[1]), b = BRep_Tool::Pnt(v[0]);
      gp_Dir d(gp_Vec(a, b));
      double far = std::pow(10., r.uniform(2, 5));
      occ::handle<Geom_Line> l = new Geom_Line(a.Translated(gp_Vec(d) * -far), d);
      B.MakeEdge(e, l, 1e-7);
      B.Range(e, far, far + a.Distance(b));
    } else {
      occ::handle<Geom_Curve> c = new Geom_TrimmedCurve(whole, turn + 2 * M_PI * i / n, turn + 2 * M_PI * (i + 1) / n);
      if (bspline) c = GeomConvert::CurveToBSplineCurve(c, r.next() % 2 ? Convert_TgtThetaOver2 : Convert_RationalC1);
      B.MakeEdge(e, c, 1e-7);
      B.Range(e, c->FirstParameter(), c->LastParameter());
    }
    B.Add(e, v[i].Oriented(TopAbs_FORWARD));
    B.Add(e, v[(i + 1) % n].Oriented(TopAbs_REVERSED));
    in.ops.push_back({0, (double)in.add(e), 0, 1});
  }
  if (r.next() % 2) { gp_Pnt p = gp_Pnt(0, 0, 0.2 * q * r.uniform(-1, 1)).Transformed(t); in.ops.push_back({3, p.X(), p.Y(), p.Z()}); }
}

static void sharp(oracle::Rng &r, In &in) {
  double q = std::pow(10., r.uniform(-1, 2)), w = q * std::pow(10., r.uniform(-6, -1)), h = r.next() % 2 ? 0 : 0.1 * q;
  gp_Trsf t = ba::rigid(r);
  std::vector<gp_Pnt> p;
  switch (r.next() % 4) {
    case 0: p = {{0, 0, 0}, {q, 0, 0}, {q, w, 0}, {0.4 * q, 0.8 * q, h}}; break;           // a short side
    case 1: p = {{0, 0, 0}, {q, 0, 0}, {2 * q, w, h}, {q, 2 * w, 0}}; break;               // a needle
    case 2: p = {{0, 0, 0}, {q, 0, 0}, {q, q, h}, {q / 2 + w, q, 0}, {q / 2, w, 0}, {q / 2 - w, q, 0}, {0, q, 0}}; break;  // a notch
    default: p = {{0, 0, 0}, {q, w, 0}, {2 * q, 0, 0}, {2 * q, q, h}, {q, q - w, 0}, {0, q, 0}};  // almost straight corners
  }
  std::vector<TopoDS_Vertex> v;
  for (const gp_Pnt &x : p) v.push_back(BRepBuilderAPI_MakeVertex(x.Transformed(t)));
  for (size_t i = 0; i < p.size(); ++i) { TopoDS_Edge e = BRepBuilderAPI_MakeEdge(v[i], v[(i + 1) % p.size()]); in.ops.push_back({0, (double)in.add(e), 0, 1}); }
}

static std::string second(int c, bool build) {
  oracle::Rng r(0x5ec04d + 1299709 * (uint64_t)c);
  int kind = c % 8;
  In in;
  try {
    switch (kind) {
      case 0: takeAway(r, in, twoBodies(r)); break;
      case 1: sideBySide(r, in); break;
      case 2: polylines(r, in); break;
      case 3: farAway(r, in); break;
      case 4: inside(r, in); break;
      case 5: outlineOn(r, in); break;
      case 6: rational(r, in); break;
      default: sharp(r, in);
    }
  } catch (const Standard_Failure &e) { if (std::getenv("GPL_TIME")) std::fprintf(stderr, "case %d kind %d: no input, %s\n", c, kind, e.what()); return ""; }
  if (in.ops.empty()) return "";
  return finish(r, c, kind, in, build);
}

int main(int argc, char **argv) { gpl::cases(argc > 1 ? std::atoi(argv[1]) : 240, argc > 2 ? std::atoi(argv[2]) : -1, [](int c) { return second(c, true); }, [](int c) { return second(c, false); }); }
