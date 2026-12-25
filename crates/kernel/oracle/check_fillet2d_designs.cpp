// BRepFilletAPI_MakeFillet2d on outlines that no other oracle makes: stars of many corners, gears, threads, plane
// booleans, offset outlines, plane faces of drilled and cut bodies, wires with locations of their own inside moved
// faces, planes of the left hand, faces with slits, inner and closed edges, open outlines, vertices with large
// tolerances. Corners are rounded one by one, or all of them as datum's fillet_profile does, also twice in a row.
// Case: {"family", "face": text, "ops": [[operation, arguments...], ...], "status": see below, "shape": text of Shape()
//        or "" where OCCT throws, "new": per NewEdges(I) its place in the map of the result, 0 for none, "modified": per
//        edge of the last face the place of its descendant, -1 for none}. "api": made by BRepFilletAPI_MakeFillet2d,
//        else by ChFi2d_Builder.
// Operations, on the vertices of the last face given to Init and on the fillets and chamfers there are: 0 vertex
// radius: AddFillet | 1 vertex d1 d2 how: AddChamfer(E1, E2, ..), how: 1 swaps the edges, 2 turns them round | 2 vertex
// first d angle: AddChamfer(E, V, ..) | 3 fillet radius: ModifyFillet | 4 fillet: RemoveFillet | 5 chamfer first d1 d2:
// ModifyChamfer(.., E1, E2, ..) | 6 chamfer: RemoveChamfer | 7 chamfer first d angle: ModifyChamfer(.., E, ..) |
// 8 radius: every corner that is not smooth, as datum does; writes one status per corner and stops where one is not
// done | 9: Init(Result()) | 10: Init(last face, Result()) | 11: Build().
// "status": one number per operation (8 writes more), -1 where OCCT throws, which ends the case, -2 for nothing to
// work on, 100 + IsDone for Build.
// In the goldens "fault" marks cases of a kind that has a test of its own.
// Arguments: number of cases (default 24), seed, and only these cases of it. Run it with MALLOC_PERTURB_=255 and
// GLIBC_TUNABLES=glibc.malloc.tcache_count=0: without the second one the memory that OCCT reads and never wrote (see
// check_fillet2d_profiles.cpp) is not filled, and it throws where it should say that there is no fillet.
#include "check_fillet2d.hxx"
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeFillet2d.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <ChFi2d.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Plane.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <cstdlib>
#include <gp_Circ.hxx>
#include <gp_Pln.hxx>

using oracle::Rng;
using V = std::vector<double>;
using Map = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
using P = gp_Pnt2d;

static int pick(Rng &r, int n) { return (int)(r.next() % n); }
static gp_Pnt at(P p) { return gp_Pnt(p.X(), p.Y(), 0); }
static P polar(double q, double u) { return P(q * std::cos(u), q * std::sin(u)); }
static TopoDS_Edge line(P a, P b) { return BRepBuilderAPI_MakeEdge(at(a), at(b)); }
static TopoDS_Edge arc3(P a, P m, P b) { return BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(at(a), at(m), at(b)).Value()); }
static TopoDS_Edge bezier(const std::vector<P> &p) {
  NCollection_Array1<gp_Pnt> q(1, (int)p.size());
  for (size_t i = 0; i < p.size(); i++) q((int)i + 1) = at(p[i]);
  return BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(q));
}
static TopoDS_Wire wire(const std::vector<TopoDS_Edge> &e) {
  BRepBuilderAPI_MakeWire w;
  for (auto &x : e) w.Add(x);
  return w.Wire();
}
static TopoDS_Wire polygon(const std::vector<P> &p, bool closed = true) {
  std::vector<TopoDS_Edge> e;
  for (size_t i = 0; i + (closed ? 0 : 1) < p.size(); i++) e.push_back(line(p[i], p[(i + 1) % p.size()]));
  return wire(e);
}
static TopoDS_Face face_of(const TopoDS_Wire &w, const gp_Pln &pl = gp_Pln()) { return BRepBuilderAPI_MakeFace(pl, w).Face(); }
static std::vector<P> star(Rng &r, int most) {
  int n = 3 + pick(r, most - 2);
  double low = r.uniform(0.1, 0.95), a = r.uniform(0, 6);
  std::vector<P> p;
  for (int i = 0; i < n; i++) p.push_back(polar(10 * r.uniform(low, 1), a + (i + r.uniform(-0.4, 0.4)) * 2 * M_PI / n));
  if (pick(r, 2)) std::reverse(p.begin(), p.end());
  return p;
}
/// Teeth with straight or curved flanks between arcs about the middle.
static TopoDS_Face gear(Rng &r) {
  int n = 4 + pick(r, 12), flank = pick(r, 3);
  double root = r.uniform(5, 8), tip = 10, step = 2 * M_PI / n, w = r.uniform(0.15, 0.45), slope = r.uniform(0, 0.12);
  bool chords = pick(r, 3) == 0;
  std::vector<TopoDS_Edge> e;
  auto round = [&](double q, double u, double v) {
    e.push_back(chords ? line(polar(q, u), polar(q, v)) : arc3(polar(q, u), polar(q, 0.5 * (u + v)), polar(q, v)));
  };
  auto side = [&](P a, P b, double s) {
    if (flank != 2) { e.push_back(line(a, b)); return; }
    gp_Vec2d t(a, b), m(-t.Y(), t.X());
    e.push_back(bezier({a, a.Translated(0.4 * t + 0.1 * s * m), b}));
  };
  for (int i = 0; i < n; i++) {
    double u = i * step, a = u + slope * step, b = u + (w + slope) * step, c = u + (w + 2 * slope) * step;
    side(polar(root, u), polar(tip, a), 1);
    round(tip, a, b);
    side(polar(tip, b), polar(root, c), 1);
    round(root, c, i + 1 == n ? 2 * M_PI : u + step);
  }
  // The last arc ends at the first point.
  return face_of(wire(e));
}
/// A thread's profile along the X axis over a straight back.
static TopoDS_Face thread(Rng &r) {
  int n = 2 + pick(r, 12);
  double p = 0.25 * (1 + pick(r, 8)), h = p * std::sqrt(3.) / 2, crest = p / 8, bottom = p / 4;
  std::vector<P> q{P(0, 5)};
  double x = 0;
  for (int i = 0; i < n; i++) {
    q.push_back(P(x + bottom, 5));
    q.push_back(P(x + bottom + (p - crest - bottom) / 2, 5 + 5 * h / 8));
    q.push_back(P(x + bottom + (p - crest - bottom) / 2 + crest, 5 + 5 * h / 8));
    q.push_back(P(x + p, 5));
    x += p;
  }
  q.push_back(P(x + bottom, 5));
  q.push_back(P(x + bottom, 0));
  q.push_back(P(0, 0));
  return face_of(polygon(q));
}
static TopoDS_Face disc(P c, double q, double turn) {
  gp_Circ k(gp_Ax2(at(c), gp::DZ(), gp_Dir(std::cos(turn), std::sin(turn), 0)), q);
  return face_of(wire({BRepBuilderAPI_MakeEdge(k)}));
}
static std::vector<TopoDS_Face> plane_faces(const TopoDS_Shape &s) {
  std::vector<TopoDS_Face> all;
  if (s.IsNull()) return all;
  for (TopExp_Explorer x(s, TopAbs_FACE); x.More(); x.Next())
    if (BRepAdaptor_Surface(TopoDS::Face(x.Current())).GetType() == GeomAbs_Plane) all.push_back(TopoDS::Face(x.Current()));
  return all;
}
static TopoDS_Face largest(Rng &r, const std::vector<TopoDS_Face> &all) {
  TopoDS_Face best;
  int most = -1;
  for (const auto &f : all) {
    Map m;
    TopExp::MapShapes(f, TopAbs_VERTEX, m);
    int n = m.Extent() + pick(r, 3);
    if (n > most) { most = n; best = f; }
  }
  return best;
}
/// Discs, rectangles and stars joined and cut in the plane.
static TopoDS_Face plane_boolean(Rng &r) {
  TopoDS_Shape s = pick(r, 2) ? face_of(polygon(star(r, 8))) : face_of(polygon({P(-8, -6), P(8, -6), P(8, 6), P(-8, 6)}));
  int n = 1 + pick(r, 4);
  for (int i = 0; i < n; i++) {
    P c(pick(r, 13) - 6., pick(r, 13) - 6.);
    TopoDS_Face t = pick(r, 3) ? disc(c, 0.5 * (2 + pick(r, 8)), pick(r, 2) ? 0 : r.uniform(-3, 3))
      : face_of(polygon({c, P(c.X() + 5, c.Y()), P(c.X() + 5, c.Y() + 4), P(c.X() + r.uniform(-1, 1), c.Y() + 4)}));
    int op = pick(r, 3);
    TopoDS_Shape u = op == 0 ? BRepAlgoAPI_Cut(s, t).Shape() : op == 1 ? BRepAlgoAPI_Fuse(s, t).Shape() : BRepAlgoAPI_Common(s, t).Shape();
    if (!plane_faces(u).empty()) s = u;
  }
  return largest(r, plane_faces(s));
}
static TopoDS_Face offset_outline(Rng &r) {
  TopoDS_Face f = pick(r, 2) ? face_of(polygon(star(r, 9))) : gear(r);
  BRepOffsetAPI_MakeOffset m(f, pick(r, 3) ? GeomAbs_Arc : GeomAbs_Intersection);
  m.Perform(pick(r, 2) ? r.uniform(0.05, 1.5) : -r.uniform(0.05, 1));
  std::vector<TopoDS_Face> all;
  for (TopExp_Explorer x(m.Shape(), TopAbs_WIRE); x.More(); x.Next()) all.push_back(face_of(TopoDS::Wire(x.Current())));
  return largest(r, all);
}
/// Plane faces of a body with bores askew, spheres and ribs: arcs, ellipses and splines.
static TopoDS_Face body_face(Rng &r) {
  TopoDS_Shape s = pick(r, 2) ? BRepPrimAPI_MakeBox(gp_Pnt(-6, -5, 0), gp_Pnt(6, 5, 4)).Shape()
                              : BRepPrimAPI_MakePrism(face_of(polygon(star(r, 8))), gp_Vec(0, 0, 4)).Shape();
  int n = 1 + pick(r, 3);
  for (int i = 0; i < n; i++) {
    double x = pick(r, 11) - 5, y = pick(r, 11) - 5;
    TopoDS_Shape t;
    switch (pick(r, 4)) {
      case 0: t = BRepPrimAPI_MakeSphere(gp_Pnt(x, y, pick(r, 5)), 1 + 0.5 * pick(r, 6)).Shape(); break;
      case 1: t = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, -4), gp_Dir(r.uniform(-0.6, 0.6), r.uniform(-0.6, 0.6), 1)), 1.5, 14).Shape(); break;
      case 2: t = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, -1), gp::DZ(), gp_Dir(r.uniform(-1, 1), 0.3, 0)), 1 + 0.5 * pick(r, 5), 7).Shape(); break;
      default: t = BRepPrimAPI_MakeBox(gp_Pnt(x, y, 1), gp_Pnt(x + 1 + pick(r, 6), y + 1 + pick(r, 6), 5)).Shape();
    }
    int op = pick(r, 4);
    TopoDS_Shape u = op < 2 ? BRepAlgoAPI_Cut(s, t).Shape() : op < 3 ? BRepAlgoAPI_Fuse(s, t).Shape() : BRepAlgoAPI_Common(s, t).Shape();
    if (!plane_faces(u).empty()) s = u;
  }
  return largest(r, plane_faces(s));
}
static gp_Trsf motion(Rng &r) {
  gp_Trsf t, u;
  t.SetRotation(gp_Ax1(gp_Pnt(r.uniform(-5, 5), 2, 3), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), 0.7)), r.uniform(-3, 3));
  if (pick(r, 2)) return t;
  u.SetTranslation(gp_Vec(pick(r, 9) - 4, 0.5, 7));
  return u * t;
}
/// An outline that lies in a frame of its own, in a face with a frame of its own; the edges may have one, too.
static TopoDS_Face nested(Rng &r) {
  std::vector<P> p = star(r, 7);
  size_t n = p.size();
  BRep_Builder B;
  std::vector<TopoDS_Vertex> v(n);
  TopLoc_Location le(motion(r)), lw(motion(r)), lf(motion(r));
  gp_Trsf all = lw.Transformation() * le.Transformation();
  for (size_t i = 0; i < n; i++) B.MakeVertex(v[i], at(p[i]), 1e-7);
  TopoDS_Wire w;
  B.MakeWire(w);
  for (size_t i = 0; i < n; i++) {
    size_t j = (i + 1) % n;
    gp_Vec2d t(p[i], p[j]), m(-t.Y(), t.X());
    TopoDS_Edge e;
    if (pick(r, 3)) e = BRepBuilderAPI_MakeEdge(v[i], v[j]);
    else e = BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(at(p[i]), at(p[i].Translated(0.5 * t + r.uniform(-0.3, 0.3) * m)), at(p[j])).Value(), v[i], v[j]);
    B.Add(w, e.Moved(le));
  }
  w.Closed(true);
  TopoDS_Face f = face_of(TopoDS::Wire(w.Moved(lw)), gp_Pln().Transformed(all));
  if (pick(r, 2)) f.Move(lf);
  return f;
}
/// A plane whose axes are of the left hand.
static TopoDS_Face left_hand(Rng &r) {
  gp_Trsf t = motion(r);
  gp_Ax3 a;
  if (pick(r, 2)) a.YReverse(); else a.XReverse();
  std::vector<P> p = star(r, 8);
  std::vector<TopoDS_Edge> e;
  size_t n = p.size();
  for (size_t i = 0; i < n; i++) {
    gp_Vec2d d(p[i], p[(i + 1) % n]), m(-d.Y(), d.X());
    e.push_back(pick(r, 3) ? line(p[i], p[(i + 1) % n]) : arc3(p[i], p[i].Translated(0.5 * d + r.uniform(-0.3, 0.3) * m), p[(i + 1) % n]));
  }
  TopoDS_Wire w = TopoDS::Wire(BRepBuilderAPI_Transform(wire(e), t, true).Shape());
  return face_of(w, gp_Pln(a.Transformed(t)));
}
/// A face with a slit or a rib that ends in it, an edge that is inside or outside of it, or one closed edge.
static TopoDS_Face odd(Rng &r) {
  BRep_Builder B;
  if (pick(r, 5) == 0) return disc(P(1, 1), 3, r.uniform(-3, 3));
  std::vector<P> p{P(0, 0), P(10, 0), P(10, 8), P(0, 8)};
  std::vector<TopoDS_Vertex> v(5);
  for (int i = 0; i < 4; i++) B.MakeVertex(v[i], at(p[i]), 1e-7);
  B.MakeVertex(v[4], at(P(r.uniform(2, 8), r.uniform(2, 6))), 1e-7);
  TopoDS_Face f;
  B.MakeFace(f, new Geom_Plane(gp_Pln()), 1e-7);
  TopoDS_Wire w;
  B.MakeWire(w);
  for (int i = 0; i < 4; i++) B.Add(w, BRepBuilderAPI_MakeEdge(v[i], v[(i + 1) % 4]).Edge());
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(v[pick(r, 4)], v[4]).Edge();
  switch (pick(r, 3)) {
    case 0: B.Add(w, e); B.Add(w, e.Reversed()); break;
    case 1: B.Add(w, e.Oriented(TopAbs_INTERNAL)); break;
    default: B.Add(w, e.Oriented(TopAbs_EXTERNAL));
  }
  w.Closed(true);
  B.Add(f, w);
  return f;
}
static TopoDS_Face open_outline(Rng &r) {
  std::vector<P> p = star(r, 9);
  std::vector<TopoDS_Edge> e;
  for (size_t i = 0; i + 1 < p.size(); i++) {
    gp_Vec2d d(p[i], p[i + 1]), m(-d.Y(), d.X());
    e.push_back(pick(r, 2) ? line(p[i], p[i + 1]) : arc3(p[i], p[i].Translated(0.5 * d + r.uniform(-0.45, 0.45) * m), p[i + 1]));
  }
  if (pick(r, 3) == 0) for (auto &x : e) if (pick(r, 2)) x.Reverse();
  return face_of(wire(e));
}
/// Edges that miss each other by a little inside vertices with large tolerances.
static TopoDS_Face loose(Rng &r) {
  static const double t[] = {1e-6, 1e-5, 1e-4, 1e-3, 1e-2};
  double tol = t[pick(r, 5)];
  std::vector<P> p = star(r, 7);
  size_t n = p.size();
  BRep_Builder B;
  std::vector<TopoDS_Vertex> v(n);
  for (size_t i = 0; i < n; i++) B.MakeVertex(v[i], at(p[i]), tol);
  TopoDS_Wire w;
  B.MakeWire(w);
  auto near = [&](P q) { return P(q.X() + r.uniform(-0.4, 0.4) * tol, q.Y() + r.uniform(-0.4, 0.4) * tol); };
  for (size_t i = 0; i < n; i++) {
    P a = near(p[i]), b = near(p[(i + 1) % n]);
    gp_Vec2d d(a, b), m(-d.Y(), d.X());
    occ::handle<Geom_Curve> c;
    double u, x;
    TopoDS_Edge o = pick(r, 3) ? line(a, b) : arc3(a, a.Translated(0.5 * d + r.uniform(-0.3, 0.3) * m), b);
    c = BRep_Tool::Curve(o, u, x);
    TopoDS_Edge e;
    B.MakeEdge(e, c, 1e-7);
    B.Range(e, u, x);
    B.Add(e, v[i].Oriented(TopAbs_FORWARD));
    B.Add(e, v[(i + 1) % n].Oriented(TopAbs_REVERSED));
    B.Add(w, e);
  }
  w.Closed(true);
  return face_of(w);
}

static const char *NAMES[] = {"star", "gear", "thread", "boolean", "offset", "body", "nested", "left hand", "odd", "open", "loose", "again"};
static TopoDS_Face outline(Rng &r, int family) {
  switch (family) {
    case 0: return face_of(polygon(star(r, 40)));
    case 1: return gear(r);
    case 2: return thread(r);
    case 3: return plane_boolean(r);
    case 4: return offset_outline(r);
    case 5: return body_face(r);
    case 6: return nested(r);
    case 7: return left_hand(r);
    case 8: return odd(r);
    case 9: return open_outline(r);
    case 10: return loose(r);
    default: return face_of(polygon(star(r, 7)));
  }
}
static TopoDS_Face placed(Rng &r, TopoDS_Face f, double &scale) {
  gp_Trsf t;
  static const double s[] = {1e-4, 1e-3, 0.03, 25.4, 1e3, 1e5};
  switch (pick(r, 8)) {
    case 0: f.Move(TopLoc_Location(motion(r))); break;
    case 1: scale = s[pick(r, 6)]; t.SetScale(gp_Pnt(1, 0, 0), scale); f = TopoDS::Face(BRepBuilderAPI_Transform(f, t, true).Shape()); break;
    case 2: t.SetMirror(gp_Ax2(gp_Pnt(0, 1, 0), gp_Dir(r.uniform(-1, 1), 1, 0))); f = TopoDS::Face(BRepBuilderAPI_Transform(f, t, true).Shape()); break;
    case 3: t.SetTranslation(gp_Vec(1e5 * (pick(r, 3) - 1), 4e4, 0)); f = TopoDS::Face(BRepBuilderAPI_Transform(f, t, true).Shape()); break;
    default: break;
  }
  if (pick(r, 4) == 0) f.Reverse();
  return f;
}
static double size(Rng &r) {
  static const double odd[] = {1e-8, 1e-5, 1e-3, 50, -1, 0};
  int k = pick(r, 16);
  return k == 0 ? odd[pick(r, 6)] : k < 5 ? 0.25 * (1 + pick(r, 8)) : k < 11 ? r.uniform(0.01, 0.6) : r.uniform(0.1, 3);
}
static gp_Vec tangent(const TopoDS_Edge &e, const TopoDS_Vertex &v) {
  gp_Pnt p;
  gp_Vec d;
  BRepAdaptor_Curve(e).D1(BRep_Tool::Parameter(v, e), p, d);
  return d;
}

/// The face as it is now; null when BRepFilletAPI_MakeFillet2d has none to show.
static TopoDS_Face now(ChFi2d_Builder &m) { return m.Result(); }
static TopoDS_Face now(BRepFilletAPI_MakeFillet2d &m) {
  m.Build();
  return m.IsDone() ? TopoDS::Face(m.Shape()) : TopoDS_Face();
}
static double done(ChFi2d_Builder &) { return -2; }
static double done(BRepFilletAPI_MakeFillet2d &m) { m.Build(); return 100. + m.IsDone(); }
static TopoDS_Shape last(ChFi2d_Builder &m) { return m.Result(); }
static TopoDS_Shape last(BRepFilletAPI_MakeFillet2d &m) { return m.Shape(); }

/// Does the operation; false when there is nothing to work on.
template <class M> bool apply(M &m, TopoDS_Face &face, const V &o, V &status) {
  int k = (int)o[0];
  Map verts;
  TopExp::MapShapes(face, TopAbs_VERTEX, verts);
  TopoDS_Edge e1, e2;
  if (k <= 2) {
    TopoDS_Vertex v = TopoDS::Vertex(verts((int)o[1] % verts.Extent() + 1));
    if (k == 0) { m.AddFillet(v, o[2]); return true; }
    ChFi2d::FindConnectedEdges(now(m), v, e1, e2);
    if (e1.IsNull() || e2.IsNull()) return false;
    if (k == 1) {
      int how = (int)o[4];
      if (how & 1) std::swap(e1, e2);
      if (how & 2) { e1.Reverse(); e2.Reverse(); }
      m.AddChamfer(e1, e2, o[2], o[3]);
    } else {
      m.AddChamfer(o[2] ? e1 : e2, v, o[3], o[4]);
    }
    return true;
  }
  if (k <= 4) {
    if (!m.NbFillet()) return false;
    TopoDS_Edge fillet = TopoDS::Edge(m.FilletEdges()((int)o[1] % m.NbFillet() + 1));
    if (k == 3) m.ModifyFillet(fillet, o[2]);
    else m.RemoveFillet(fillet);
    return true;
  }
  if (k <= 7) {
    if (!m.NbChamfer()) return false;
    TopoDS_Edge chamfer = TopoDS::Edge(m.ChamferEdges()((int)o[1] % m.NbChamfer() + 1));
    if (k == 6) { m.RemoveChamfer(chamfer); return true; }
    TopoDS_Vertex f, l;
    TopExp::Vertices(chamfer, f, l);
    TopoDS_Edge n[2];
    TopoDS_Face at = now(m);
    for (int i = 0; i < 2; i++) {
      TopoDS_Edge a, b;
      if (ChFi2d::FindConnectedEdges(at, i ? l : f, a, b) == ChFi2d_IsDone) n[i] = m.BasisEdge(a.IsSame(chamfer) ? b : a);
    }
    int i = o[2] ? 0 : 1;
    if (k == 5) m.ModifyChamfer(chamfer, n[i], n[1 - i], o[3], o[4]);
    else m.ModifyChamfer(chamfer, n[i], o[3], o[4]);
    return true;
  }
  if (k == 8) {
    NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher> at;
    TopExp::MapShapesAndAncestors(face, TopAbs_VERTEX, TopAbs_EDGE, at);
    for (int i = 1; i <= at.Extent(); i++) {
      TopoDS_Vertex v = TopoDS::Vertex(at.FindKey(i));
      if (at(i).Extent() != 2) continue;
      TopoDS_Edge a = TopoDS::Edge(at(i).First()), b = TopoDS::Edge(at(i).Last());
      if (a.IsSame(b)) continue;
      gp_Vec t = tangent(a, v), u = tangent(b, v);
      double g = t.Magnitude() * u.Magnitude();
      if (g <= 0 || (t ^ u).Magnitude() / g < 1e-6) continue;
      m.AddFillet(v, o[1]);
      status.push_back((double)m.Status());
      if (m.Status() != ChFi2d_IsDone) break;
    }
    return true;
  }
  if (k == 11) { status.push_back(done(m)); return true; }
  TopoDS_Face f = now(m);
  if (f.IsNull()) return false;
  if (k == 9) { face = f; m.Init(face); }
  else m.Init(face, f);
  return true;
}

template <class M> std::string run(M &m, TopoDS_Face face, const std::vector<V> &ops) {
  V status, made, modified;
  std::string shape;
  try {
    for (const V &o : ops) status.push_back(apply(m, face, o, status) ? (double)m.Status() : -2.);
    TopoDS_Shape s;
    Map after, edges;
    try { s = last(m); shape = text(s); } catch (Standard_Failure &) {}
    if (!s.IsNull()) TopExp::MapShapes(s, TopAbs_EDGE, after);
    TopExp::MapShapes(face, TopAbs_EDGE, edges);
    for (int i = 1; i <= m.NbFillet(); i++) made.push_back((double)after.FindIndex(m.FilletEdges()(i)));
    for (int i = 1; i <= m.NbChamfer(); i++) made.push_back((double)after.FindIndex(m.ChamferEdges()(i)));
    for (int i = 1; i <= edges.Extent(); i++) {
      TopoDS_Edge e = TopoDS::Edge(edges(i));
      modified.push_back(m.HasDescendant(e) ? (double)after.FindIndex(m.DescendantEdge(e)) : -1.);
    }
  } catch (Standard_Failure &) {
    status.push_back(-1.);
  }
  return "\"status\":" + oracle::arr(status) + ",\"new\":" + oracle::arr(made) + ",\"modified\":" + oracle::arr(modified) + ",\"shape\":" + json_text(shape);
}

static std::string one(int c, uint64_t seed) {
  Rng r(seed * 1000003 + 6151 * (uint64_t)c);
  int family = c % 12;
  double scale = 1;
  TopoDS_Face first = outline(r, family);
  if (first.IsNull()) return "";
  std::string start = text(placed(r, first, scale));
  if (start.find("nan") != std::string::npos) return "";
  std::vector<V> ops;
  if (family == 11 || pick(r, 3) == 0) {
    ops.push_back({8, scale * size(r)});
    for (int i = pick(r, 3); i >= 0; i--) { ops.push_back({pick(r, 3) ? 9. : 10.}); ops.push_back({8, scale * size(r) * 0.3}); }
  }
  int n = pick(r, 9);
  for (int i = 0; i < n; i++) {
    int k = pick(r, 30);
    double v = (double)pick(r, 64), a = scale * size(r), b = pick(r, 3) ? a : scale * size(r), u = (double)pick(r, 5), w = (double)pick(r, 2);
    double angle = pick(r, 3) ? r.uniform(0.02, 3.1) : M_PI / 4;
    if (k < 13) ops.push_back({0, v, a});
    else if (k < 17) ops.push_back({1, v, a, b, (double)pick(r, 4)});
    else if (k < 20) ops.push_back({2, v, w, a, angle});
    else if (k < 22) ops.push_back({3, u, a});
    else if (k < 23) ops.push_back({4, u});
    else if (k < 25) ops.push_back({5, u, w, a, b});
    else if (k < 26) ops.push_back({6, u});
    else if (k < 28) ops.push_back({7, u, w, a, angle});
    else ops.push_back({9. + pick(r, 3)});
  }
  if (ops.empty()) ops.push_back({8, scale * size(r)});
  bool api = pick(r, 2) == 0;
  std::string s = std::string("{\"family\":\"") + NAMES[family] + "\",\"api\":" + (api ? "true" : "false") + ",\"scale\":" + oracle::num(scale) + ",\"face\":" + json_text(start) + ",\"ops\":[";
  for (size_t i = 0; i < ops.size(); i++) s += (i ? "," : "") + oracle::arr(ops[i]);

  TopoDS_Shape shape;
  BRep_Builder B;
  std::istringstream is(start);
  BRepTools::Read(shape, is, B);
  TopoDS_Face face = TopoDS::Face(shape);
  s += "],";
  if (api) { BRepFilletAPI_MakeFillet2d m(face); return s + run(m, face, ops) + "}"; }
  ChFi2d_Builder m(face);
  return s + run(m, face, ops) + "}";
}

int main(int argc, char **argv) {
  int cases = argc > 1 ? std::atoi(argv[1]) : 24;
  uint64_t seed = argc > 2 ? std::strtoull(argv[2], nullptr, 10) : 1;
  oracle::Out out;
  out.begin("check_fillet2d_designs");
  std::vector<int> which;
  for (int i = 3; i < argc; i++) which.push_back(std::atoi(argv[i]));
  if (which.empty()) for (int c = 0; c < cases; c++) which.push_back(c);
  for (int c : which) {
    std::string s = apart([&] { return one(c, seed); });
    if (!s.empty()) out.case_(s);
    else std::fprintf(stderr, "no case %d (%s)\n", c, NAMES[c % 12]);
  }
  out.end();
}
