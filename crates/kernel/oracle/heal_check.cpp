// heal_check <folder> [first seed] [seeds] [family ...]: random designs like those datum makes, cut into pieces that belong
// together again, moved, mirrored, scaled and broken. One B-rep file each, and <name>.vol with the volume that the formula
// of the design gives. Every body in a process of its own.
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools_ReShape.hxx>
#include <BRep_TEdge.hxx>
#include <BRep_TFace.hxx>
#include <BRep_TVertex.hxx>
#include <BRep_Tool.hxx>
#include <GCE2d_MakeSegment.hxx>
#include <Geom2dAPI_PointsToBSpline.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_OffsetCurve.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <GeomConvert.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Line.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <NCollection_HArray1.hxx>
#include <NCollection_List.hxx>
#include <Standard_ErrorHandler.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_CompSolid.hxx>
#include <TopoDS_Iterator.hxx>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <functional>
#include <set>

#include "heal_common.hxx"

using Rng = oracle::Rng;
using S = TopoDS_Shape;
static BRep_Builder B;
static const double NONE = std::nan("");
static bool chance(Rng &r, double p) { return r.uniform(0, 1) < p; }
static int pick(Rng &r, int n) { return int(r.next() % n); }
static S fuse(const S &a, const S &b) { return BRepAlgoAPI_Fuse(a, b).Shape(); }
static S cut(const S &a, const S &b) { return BRepAlgoAPI_Cut(a, b).Shape(); }
static S common(const S &a, const S &b) { return BRepAlgoAPI_Common(a, b).Shape(); }
static gp_Dir any_dir(Rng &r) {
  for (;;) {
    double x = r.uniform(-1, 1), y = r.uniform(-1, 1), z = r.uniform(-1, 1), n = x * x + y * y + z * z;
    if (n > 0.05 && n < 1) return gp_Dir(x, y, z);
  }
}
static S box(double x, double y, double z, double a, double b, double c) { return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), a, b, c).Shape(); }
static S cyl(double x, double y, double z, double r, double h, double turn = 0) {
  return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z), gp_Dir(0, 0, 1), gp_Dir(std::cos(turn), std::sin(turn), 0)), r, h).Shape();
}
/// A large box one side of which is the plane through p with the normal d.
static S half(const gp_Pnt &p, const gp_Dir &d, double size = 1000) {
  gp_Trsf t;
  t.SetTransformation(gp_Ax3(p, d), gp_Ax3());
  return BRepBuilderAPI_Transform(box(-size, -size, 0, 2 * size, 2 * size, size), t, true).Shape();
}
/// The body cut along planes and joined again: the pieces lie on the same surfaces.
static S pieces(S s, Rng &r, int n, const gp_Pnt &mid, double spread, bool straight) {
  for (int i = 0; i < n; ++i) {
    gp_Dir d = straight ? (pick(r, 2) ? gp_Dir(1, 0, 0) : pick(r, 2) ? gp_Dir(0, 1, 0) : gp_Dir(0, 0, 1)) : any_dir(r);
    gp_Pnt p(mid.X() + r.uniform(-spread, spread), mid.Y() + r.uniform(-spread, spread), mid.Z() + r.uniform(-spread, spread));
    if (pick(r, 4) == 0) p = mid;
    S h = half(p, d);
    s = fuse(common(s, h), cut(s, h));
  }
  return s;
}
static std::vector<S> all(const S &s, TopAbs_ShapeEnum t) {
  TopTools_IndexedMapOfShape m;
  TopExp::MapShapes(s, t, m);
  std::vector<S> v;
  for (int i = 1; i <= m.Extent(); ++i) v.push_back(m(i));
  return v;
}
static TopoDS_Wire polygon(const std::vector<gp_Pnt> &p) {
  BRepBuilderAPI_MakePolygon m;
  for (const auto &q : p) m.Add(q);
  m.Close();
  return m.Wire();
}
static TopoDS_Wire loop(Rng &r, double cx, double cy, double z, double rad, int n, bool periodic) {
  occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, n);
  double off = r.uniform(0, 6);
  for (int i = 1; i <= n; ++i) {
    double a = off + 2 * M_PI * (i - 1) / n, q = rad * r.uniform(0.75, 1.2);
    p->SetValue(i, gp_Pnt(cx + q * std::cos(a), cy + q * std::sin(a), z));
  }
  GeomAPI_Interpolate g(p, true, 1e-7);
  g.Perform();
  if (periodic) return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(g.Curve()).Edge()).Wire();
  occ::handle<Geom_BSplineCurve> c = g.Curve();
  double a = c->FirstParameter(), b = c->LastParameter(), m = a + (b - a) * 0.37;
  return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c, a, m).Edge(), BRepBuilderAPI_MakeEdge(c, m, b).Edge()).Wire();
}

struct Design { S s; double v; };
using Family = std::function<Design(Rng &)>;

static std::vector<std::pair<std::string, Family>> families() {
  std::vector<std::pair<std::string, Family>> f;
  // A plate of tiles, with bores on a grid of its own (they cross the joints of the tiles) and bosses above.
  f.push_back({"tiles", [](Rng &r) {
    int nx = 1 + pick(r, 3), ny = 1 + pick(r, 3);
    double a = r.uniform(8, 25), b = r.uniform(8, 25), h = r.uniform(2, 6), v = nx * ny * a * b * h;
    S s;
    for (int i = 0; i < nx; ++i) for (int j = 0; j < ny; ++j) {
      S t = box(i * a, j * b, 0, a, b, h);
      s = s.IsNull() ? t : fuse(s, t);
    }
    int mx = 1 + pick(r, 3), my = 1 + pick(r, 2);
    double px = nx * a / mx, py = ny * b / my, lim = std::min(px, py) / 2;
    for (int i = 0; i < mx; ++i) for (int j = 0; j < my; ++j) {
      double q = r.uniform(0.2, 0.75) * lim, x = (i + 0.5) * px, y = (j + 0.5) * py, turn = r.uniform(0, 6);
      if (chance(r, 0.6)) { s = cut(s, cyl(x, y, -1, q, h + 2, turn)); v -= M_PI * q * q * h; }
      else {
        double k = r.uniform(1, 8);
        s = fuse(s, cyl(x, y, h, q, k, turn));
        v += M_PI * q * q * k;
        if (chance(r, 0.6)) { s = cut(s, cyl(x, y, -1, q * 0.5, h + k + 2, turn + 1)); v -= M_PI * q * q * 0.25 * (h + k); }
      }
    }
    return Design{s, v};
  }});
  // A turned part of cylinders and cones, cut along planes through and beside its axis.
  f.push_back({"turned", [](Rng &r) {
    int n = 1 + pick(r, 4);
    double z = 0, v = 0, r0 = r.uniform(3, 9);
    S s;
    for (int i = 0; i < n; ++i) {
      double h = r.uniform(1.5, 8), r1 = chance(r, 0.5) ? r0 : r.uniform(1, 10);
      if (std::abs(r1 - r0) < 0.3) r1 = r0;
      if (i == n - 1 && chance(r, 0.3)) r1 = 0;
      gp_Ax2 ax(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1), gp_Dir(std::cos(i * 1.3), std::sin(i * 1.3), 0));
      S t = r1 == r0 ? BRepPrimAPI_MakeCylinder(ax, r0, h).Shape() : BRepPrimAPI_MakeCone(ax, r0, r1, h).Shape();
      v += M_PI * h * (r0 * r0 + r0 * r1 + r1 * r1) / 3;
      s = s.IsNull() ? t : fuse(s, t);
      z += h;
      r0 = r1 < 0.5 ? 0.5 : chance(r, 0.5) ? r1 : r.uniform(2, 9);
      if (r1 == 0) break;
    }
    return Design{pieces(s, r, 1 + pick(r, 3), gp_Pnt(0, 0, z / 2), 2, chance(r, 0.6)), v};
  }});
  // Balls, rings and cones in pieces: seams and poles lie at random against the cuts.
  f.push_back({"round", [](Rng &r) {
    gp_Ax2 ax(gp_Pnt(r.uniform(-3, 3), 0, 1), chance(r, 0.5) ? gp_Dir(0, 0, 1) : any_dir(r));
    double a = r.uniform(3, 9), b = r.uniform(0.8, 2.8);
    int k = pick(r, 3);
    S s = k == 0 ? BRepPrimAPI_MakeSphere(ax, a).Shape() : k == 1 ? BRepPrimAPI_MakeTorus(ax, a, b).Shape() : BRepPrimAPI_MakeCone(ax, a, chance(r, 0.5) ? 0 : b, 7).Shape();
    double v = k == 0 ? 4 * M_PI * a * a * a / 3 : k == 1 ? 2 * M_PI * M_PI * a * b * b : NONE;
    return Design{pieces(s, r, 1 + pick(r, 3), gp_Pnt(ax.Location()), chance(r, 0.5) ? 0 : 2, chance(r, 0.5)), v};
  }});
  // The same ring, ball or tube from parts whose axes and starts of angles differ.
  f.push_back({"other_axes", [](Rng &r) {
    int k = pick(r, 3);
    double a = r.uniform(4, 9), b = r.uniform(0.8, 2.5), t = r.uniform(0.3, 5.5), turn = r.uniform(0, 6);
    gp_Ax2 u(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), d(gp_Pnt(0, 0, 0), chance(r, 0.5) ? gp_Dir(0, 0, 1) : gp_Dir(0, 0, -1), gp_Dir(std::cos(turn), std::sin(turn), 0));
    S x, y;
    double v = NONE;
    if (k == 0) {
      gp_Ax2 e(gp_Pnt(0, 0, 5), gp_Dir(0, 0, -1), gp_Dir(std::cos(turn), std::sin(turn), 0));
      return Design{pieces(fuse(BRepPrimAPI_MakeCylinder(e, a, 5).Shape(), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 5), gp_Dir(0, 0, 1)), a, 4).Shape()), r, pick(r, 2), gp_Pnt(0, 0, 4), 1, true), M_PI * a * a * 9};
    }
    S w = k == 1 ? BRepPrimAPI_MakeSphere(u, a).Shape() : BRepPrimAPI_MakeTorus(u, a, b).Shape(), q = k == 1 ? BRepPrimAPI_MakeSphere(d, a).Shape() : BRepPrimAPI_MakeTorus(d, a, b).Shape();
    v = k == 1 ? 4 * M_PI * a * a * a / 3 : 2 * M_PI * M_PI * a * b * b;
    S h = half(gp_Pnt(0, 0, 0), gp_Dir(std::cos(t), std::sin(t), 0));
    return Design{fuse(common(w, h), cut(q, h)), v};
  }});
  // Outlines of splines, lifted; also with a spline hole; cut into pieces.
  f.push_back({"outline", [](Rng &r) {
    BRepBuilderAPI_MakeFace m(loop(r, 0, 0, 0, 9, 5 + pick(r, 6), chance(r, 0.6)), true);
    if (chance(r, 0.6)) m.Add(TopoDS::Wire(loop(r, 0.5, 0, 0, 3.5, 5, chance(r, 0.6)).Reversed()));
    S s = BRepPrimAPI_MakePrism(m.Face(), chance(r, 0.7) ? gp_Vec(0, 0, 7) : gp_Vec(2, 1, 7)).Shape();
    return Design{pieces(s, r, 1 + pick(r, 2), gp_Pnt(0.3, 0.2, 3), 3, chance(r, 0.6)), NONE};
  }});
  // A spline turned round an axis: periodic faces that are no cylinders. Sometimes as splines, sometimes a part of the turn.
  f.push_back({"vase", [](Rng &r) {
    int n = 4 + pick(r, 4);
    NCollection_Array1<gp_Pnt> p(1, n);
    for (int i = 1; i <= n; ++i) p(i) = gp_Pnt(r.uniform(3, 7), 0, 2.5 * i);
    TopoDS_Edge e = BRepBuilderAPI_MakeEdge(GeomAPI_PointsToBSpline(p).Curve());
    gp_Pnt a(0, 0, 2.5), b(0, 0, 2.5 * n);
    BRepBuilderAPI_MakeWire w(e);
    w.Add(BRepBuilderAPI_MakeEdge(p(n), b)); w.Add(BRepBuilderAPI_MakeEdge(b, a)); w.Add(BRepBuilderAPI_MakeEdge(a, p(1)));
    TopoDS_Face face = BRepBuilderAPI_MakeFace(w.Wire(), true);
    S s = chance(r, 0.7) ? BRepPrimAPI_MakeRevol(face, gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))).Shape() : BRepPrimAPI_MakeRevol(face, gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), r.uniform(0.7, 5.5)).Shape();
    if (chance(r, 0.4)) s = BRepBuilderAPI_NurbsConvert(s, true).Shape();
    return Design{pieces(s, r, 1 + pick(r, 2), gp_Pnt(0, 0, 1.2 * n), 1.5, chance(r, 0.7)), NONE};
  }});
  // Bodies turned into splines and then cut.
  f.push_back({"nurbs", [](Rng &r) {
    int k = pick(r, 4);
    S s = k == 0 ? BRepPrimAPI_MakeCylinder(5, 12).Shape() : k == 1 ? BRepPrimAPI_MakeSphere(6).Shape() : k == 2 ? BRepPrimAPI_MakeTorus(8, 2.5).Shape() : BRepPrimAPI_MakeCone(6, 2, 9).Shape();
    double v = k == 0 ? M_PI * 300 : k == 1 ? 288 * M_PI : k == 2 ? 2 * M_PI * M_PI * 50 : M_PI * 3 * 52;
    return Design{pieces(BRepBuilderAPI_NurbsConvert(s, true).Shape(), r, 1 + pick(r, 2), gp_Pnt(0, 0, 0.7), 1.5, chance(r, 0.6)), v};
  }});
  // A housing with rounded edges, hollow, open above, with bores in its walls.
  f.push_back({"housing", [](Rng &r) {
    double a = r.uniform(20, 40), b = r.uniform(15, 30), h = r.uniform(8, 20), q = r.uniform(1, 4), t = r.uniform(0.8, 2);
    S s = BRepPrimAPI_MakeBox(a, b, h).Shape();
    BRepFilletAPI_MakeFillet m(s);
    bool bottom = chance(r, 0.6);
    for (const auto &e : all(s, TopAbs_EDGE)) {
      TopoDS_Vertex x, y;
      TopExp::Vertices(TopoDS::Edge(e), x, y);
      double z0 = BRep_Tool::Pnt(x).Z(), z1 = BRep_Tool::Pnt(y).Z();
      if (std::abs(z0 - z1) > 1 || (bottom && z0 < 0.1 && z1 < 0.1)) m.Add(q, TopoDS::Edge(e));
    }
    s = m.Shape();
    S inner = cut(s, box(-5, -5, h - 1, 100, 100, 100));
    if (chance(r, 0.7)) {
      NCollection_List<TopoDS_Shape> open;
      for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) {
        occ::handle<Geom_Plane> g = occ::down_cast<Geom_Plane>(BRep_Tool::Surface(TopoDS::Face(e.Current())));
        if (!g.IsNull() && std::abs(g->Position().Direction().Z()) > 0.9 && g->Location().Z() > h / 2) open.Append(e.Current());
      }
      BRepOffsetAPI_MakeThickSolid k;
      k.MakeThickSolidByJoin(s, open, -t, 1e-4);
      if (k.IsDone()) s = k.Shape();
    }
    int n = pick(r, 4);
    for (int i = 0; i < n; ++i) {
      double c = r.uniform(0.5, 2.5);
      s = cut(s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-1, r.uniform(4, b - 4), r.uniform(4, h - 3)), gp_Dir(1, 0, 0)), c, 100).Shape());
    }
    if (chance(r, 0.5)) s = pieces(s, r, 1, gp_Pnt(a / 2, b / 2, h / 2), 3, chance(r, 0.8));
    return Design{s, NONE};
  }});
  // A shaft with ribs and a slot, joined from many coplanar parts.
  f.push_back({"ribs", [](Rng &r) {
    double a = r.uniform(5, 9), h = r.uniform(10, 20);
    S s = cyl(0, 0, 0, a, h, r.uniform(0, 6));
    int n = 2 + pick(r, 5);
    for (int i = 0; i < n; ++i) {
      gp_Trsf t;
      t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 2 * M_PI * i / n);
      s = fuse(s, BRepBuilderAPI_Transform(box(a * 0.5, -0.7, 0, a, 1.4, h * (chance(r, 0.5) ? 1 : 0.6)), t, true).Shape());
    }
    if (chance(r, 0.6)) s = cut(s, cyl(0, 0, -1, a * 0.4, h + 2));
    if (chance(r, 0.5)) s = cut(s, box(-50, -1, h * 0.8, 100, 2, 50));
    return Design{s, NONE};
  }});
  // Letters: outlines with corners and splines, raised from a plate, sunk into it, or wrapped into a cylinder.
  f.push_back({"letters", [](Rng &r) {
    double h = 3;
    bool on_tube = chance(r, 0.4), sunk = chance(r, 0.5);
    S s = on_tube ? BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-5, 5, -20), gp_Dir(1, 0, 0)), 20 + h, 60).Shape() : box(-3, -3, 0, 50, 16, h);
    int n = 1 + pick(r, 3);
    for (int i = 0; i < n; ++i) {
      double x = 2 + i * 14;
      S g;
      int k = pick(r, 4);
      auto lift = [&](const TopoDS_Face &q) { return BRepPrimAPI_MakePrism(q, gp_Vec(0, 0, sunk ? 5 : 4)).Shape(); };
      double z = sunk ? h - 1 : h - 2;
      if (k == 0) {
        TopoDS_Face q = BRepBuilderAPI_MakeFace(polygon({{x, 0, z}, {x + 2, 0, z}, {x + 5, 7, z}, {x + 8, 0, z}, {x + 10, 0, z}, {x + 6, 10, z}, {x + 4, 10, z}}), true);
        g = lift(q);
      }
      if (k == 1) {
        BRepBuilderAPI_MakeFace m(loop(r, x + 5, 5, z, 4.5, 8, true), true);
        m.Add(TopoDS::Wire(loop(r, x + 5, 5, z, 2, 6, true).Reversed()));
        g = lift(m.Face());
      }
      if (k == 2) g = lift(BRepBuilderAPI_MakeFace(polygon({{x, 0, z}, {x + 9, 0, z}, {x + 9, 2, z}, {x + 2, 2, z}, {x + 2, 4, z}, {x + 7, 4, z}, {x + 7, 6, z}, {x + 2, 6, z}, {x + 2, 8, z}, {x + 9, 8, z}, {x + 9, 10, z}, {x, 10, z}}), true));
      if (k == 3) {
        BRepBuilderAPI_MakeFace m(polygon({{x, 0, z}, {x + 9, 0, z}, {x + 9, 10, z}, {x, 10, z}}), true);
        m.Add(TopoDS::Wire(polygon({{x + 2, 2, z}, {x + 7, 2, z}, {x + 7, 4, z}, {x + 2, 4, z}}).Reversed()));
        m.Add(TopoDS::Wire(polygon({{x + 2, 6, z}, {x + 7, 6, z}, {x + 7, 8, z}, {x + 2, 8, z}}).Reversed()));
        g = lift(m.Face());
      }
      s = sunk ? cut(s, g) : fuse(s, g);
    }
    return Design{s, NONE};
  }});
  // A ridge along a helix on a rod, as a thread.
  f.push_back({"thread", [](Rng &r) {
    double a = r.uniform(4, 8), pitch = r.uniform(1.5, 3), turns = r.uniform(1.2, 3.2);
    occ::handle<Geom_CylindricalSurface> g = new Geom_CylindricalSurface(gp_Ax3(), a);
    occ::handle<Geom2d_TrimmedCurve> l = GCE2d_MakeSegment(gp_Pnt2d(0, 0), gp_Pnt2d(2 * M_PI * turns, pitch * turns)).Value();
    TopoDS_Edge e = BRepBuilderAPI_MakeEdge(l, g);
    BRepLib::BuildCurve3d(e);
    BRepOffsetAPI_MakePipeShell m(BRepBuilderAPI_MakeWire(e).Wire());
    m.SetMode(gp_Dir(0, 0, 1));
    double w = pitch * 0.3, d = 0.6;
    m.Add(polygon({{a - 0.3, 0, -w}, {a + d, 0, -w * 0.4}, {a + d, 0, w * 0.4}, {a - 0.3, 0, w}}));
    m.Build();
    m.MakeSolid();
    return Design{fuse(cyl(0, 0, -pitch, a, pitch * (turns + 2)), m.Shape()), NONE};
  }});
  // Lofts between outlines, ruled and smooth.
  f.push_back({"loft", [](Rng &r) {
    bool ruled = chance(r, 0.5);
    BRepOffsetAPI_ThruSections m(true, ruled, 1e-6);
    int n = 2 + pick(r, 3), k = pick(r, 2), c = 5 + pick(r, 4);
    for (int i = 0; i < n; ++i) {
      double z = i * 5.;
      if (k == 0) m.AddWire(loop(r, 0, 0, z, 6 + i % 2, c, true));
      else {
        std::vector<gp_Pnt> p;
        double t = r.uniform(0, 0.4);
        for (int j = 0; j < c; ++j) p.push_back(gp_Pnt((6 + i % 2) * std::cos(t + 2 * M_PI * j / c), (6 - i % 2) * std::sin(t + 2 * M_PI * j / c), z));
        m.AddWire(polygon(p));
      }
    }
    m.Build();
    S s = m.Shape();
    if (chance(r, 0.6)) s = pieces(s, r, 1, gp_Pnt(0, 0, 2.5 * (n - 1)), 1, chance(r, 0.7));
    return Design{s, NONE};
  }});
  // Rods that touch or cross, bores through a ball and through its poles.
  f.push_back({"crossing", [](Rng &r) {
    int k = pick(r, 5);
    if (k == 0) return Design{fuse(cyl(0, 0, 0, 4, 10), cyl(8, 0, 0, 4, 10)), 2 * M_PI * 160};
    if (k == 1) { double a = r.uniform(5, 9), q = r.uniform(1, 4); return Design{cut(BRepPrimAPI_MakeSphere(a).Shape(), cyl(0, 0, -20, q, 40)), 4 * M_PI / 3 * std::pow(a * a - q * q, 1.5)}; }
    if (k == 2) { double a = r.uniform(5, 9); return Design{cut(BRepPrimAPI_MakeSphere(a).Shape(), cyl(a * 0.5, 0, -20, a * 0.5, 40)), NONE}; }
    if (k == 3) { double a = 5; S x = cyl(0, 0, -12, a, 24), y = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-12, 0, 0), gp_Dir(1, 0, 0)), a, 24).Shape(); return Design{fuse(x, y), 2 * M_PI * 25 * 24 - 16. * 125 / 3}; }
    return Design{cut(BRepPrimAPI_MakeTorus(9, 3).Shape(), cyl(9, 0, -20, r.uniform(0.5, 2.5), 40)), NONE};
  }});
  // Several solids with shared faces; a compound of them.
  f.push_back({"solids", [](Rng &r) {
    S s = chance(r, 0.5) ? box(0, 0, 0, 10, 12, 8) : chance(r, 0.5) ? cyl(5, 5, 0, 6, 8) : BRepPrimAPI_MakeSphere(gp_Pnt(5, 5, 4), 6).Shape();
    NCollection_List<TopoDS_Shape> a, t;
    a.Append(s);
    int n = 1 + pick(r, 3);
    for (int i = 0; i < n; ++i) t.Append(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(5 + r.uniform(-2, 2), 5 + r.uniform(-2, 2), 4), chance(r, 0.5) ? gp_Dir(1, 0, 0) : any_dir(r)), -40, 40, -40, 40).Face());
    BRepAlgoAPI_Splitter p;
    p.SetArguments(a); p.SetTools(t);
    p.Build();
    return Design{p.Shape(), NONE};
  }});
  // Faces on surfaces that datum does not make itself: offsets, trimmed, extrusions of circles, turned lines.
  f.push_back({"odd_surfaces", [](Rng &r) {
    TopoDS_Compound c;
    B.MakeCompound(c);
    gp_Ax3 ax(gp_Pnt(1, 2, 3), any_dir(r));
    if (chance(r, 0.5)) ax.YReverse();
    occ::handle<Geom_Surface> q[] = {
        new Geom_OffsetSurface(new Geom_CylindricalSurface(ax, 5), r.uniform(-2, 2)),
        new Geom_OffsetSurface(new Geom_SphericalSurface(ax, 5), r.uniform(-2, 2)),
        new Geom_SurfaceOfLinearExtrusion(new Geom_Circle(ax.Ax2(), 4), ax.Direction()),
        new Geom_SurfaceOfLinearExtrusion(new Geom_Ellipse(ax.Ax2(), 6, 3), ax.Direction()),
        new Geom_SurfaceOfRevolution(new Geom_Line(ax.Location().Translated(gp_Vec(ax.XDirection()) * 5), ax.Direction()), ax.Axis()),
        new Geom_SurfaceOfRevolution(new Geom_Line(ax.Location().Translated(gp_Vec(ax.XDirection()) * 5), gp_Dir(gp_Vec(ax.Direction()) + gp_Vec(ax.XDirection()) * 0.4)), ax.Axis()),
        new Geom_SurfaceOfRevolution(new Geom_Circle(gp_Ax2(ax.Location().Translated(gp_Vec(ax.XDirection()) * 7), ax.YDirection()), 2), ax.Axis()),
        new Geom_RectangularTrimmedSurface(new Geom_ToroidalSurface(ax, 7, 2), 0.5, 4., 1., 5.),
        new Geom_ConicalSurface(ax, chance(r, 0.5) ? 0.4 : -0.4, 5)};
    for (const auto &g : q) {
      if (chance(r, 0.5)) continue;
      double a, b, d, e;
      g->Bounds(a, b, d, e);
      if (std::abs(d) > 1e50) { d = -3; e = 6; }
      double mid = a + (b - a) * r.uniform(0.2, 0.8);
      bool whole = chance(r, 0.4);
      BRepBuilderAPI_MakeFace m(g, a, whole ? b : mid, d, e, 1e-7);
      if (!m.IsDone()) continue;
      B.Add(c, m.Face());
      if (!whole) { BRepBuilderAPI_MakeFace m2(g, mid, b, d, e, 1e-7); if (m2.IsDone()) B.Add(c, m2.Face()); }
    }
    return Design{c, NONE};
  }});
  // Single faces as a STEP file has them: edges over poles, without pcurves; loops, spikes, crossings and gaps in the outline.
  f.push_back({"outlines", [](Rng &r) {
    TopoDS_Compound c;
    B.MakeCompound(c);
    auto vertex = [&](const gp_Pnt &p, double tol) { TopoDS_Vertex v; B.MakeVertex(v, p, tol); return v; };
    auto edge = [&](const occ::handle<Geom_Curve> &g, double a, double b, const TopoDS_Vertex &v, const TopoDS_Vertex &w) {
      TopoDS_Edge e;
      B.MakeEdge(e, g, 1e-7);
      B.Add(e, v.Oriented(TopAbs_FORWARD)); B.Add(e, w.Oriented(TopAbs_REVERSED));
      B.Range(e, a, b);
      return e;
    };
    auto face = [&](const occ::handle<Geom_Surface> &g, const std::vector<TopoDS_Edge> &es) {
      TopoDS_Face f;
      B.MakeFace(f, g, 1e-7);
      TopoDS_Wire w;
      B.MakeWire(w);
      for (const auto &e : es) B.Add(w, e);
      B.Add(f, w);
      B.Add(c, f);
    };
    double q = r.uniform(3, 8), turn = r.uniform(0, 6);
    gp_Ax3 ax(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(std::cos(turn), std::sin(turn), 0));
    {
      // a half and a quarter of a ball, bounded by circles over the poles
      occ::handle<Geom_Surface> g = new Geom_SphericalSurface(ax, q);
      double t = chance(r, 0.4) ? 0 : r.uniform(0, 6);
      occ::handle<Geom_Circle> m = new Geom_Circle(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(std::sin(t), -std::cos(t), 0), gp_Dir(std::cos(t), std::sin(t), 0)), q);
      double s0 = r.uniform(0.2, 1.2);
      TopoDS_Vertex a = vertex(m->Value(s0), 1e-6), b = vertex(m->Value(s0 + M_PI), 1e-6);
      if (chance(r, 0.5)) face(g, {edge(m, s0, s0 + M_PI, a, b), edge(m, s0 + M_PI, s0 + 2 * M_PI, b, a)});
      else face(g, {edge(m, s0, s0 + 2 * M_PI, a, a)});
      occ::handle<Geom_Circle> e = new Geom_Circle(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(std::cos(t), std::sin(t), 0)), q);
      TopoDS_Vertex x = vertex(m->Value(0), 1e-6), y = vertex(m->Value(M_PI), 1e-6);
      face(g, {edge(e, 0, M_PI, x, y), TopoDS::Edge(edge(m, 0, M_PI, x, y).Reversed())});
    }
    {
      // a cone cut by a plane through its axis, up to the apex and beyond
      double h = r.uniform(2, 6), k = r.uniform(0.2, 0.8);
      occ::handle<Geom_Surface> g = new Geom_ConicalSurface(ax, k, 0);
      gp_Pnt o(0, 0, 0), p(h * std::tan(k), 0, h), n(-h * std::tan(k), 0, h);
      occ::handle<Geom_Circle> e = new Geom_Circle(gp_Ax2(gp_Pnt(0, 0, h), gp_Dir(0, 0, 1)), h * std::tan(k));
      TopoDS_Vertex vp = vertex(p, 1e-6), vn = vertex(n, 1e-6), vo = vertex(o, 1e-6);
      double l = o.Distance(p);
      face(g, {edge(new Geom_Line(o, gp_Dir(gp_Vec(o, p))), 0, l, vo, vp), edge(e, 0, M_PI, vp, vn), TopoDS::Edge(edge(new Geom_Line(o, gp_Dir(gp_Vec(o, n))), 0, l, vo, vn).Reversed())});
    }
    occ::handle<Geom_Surface> flat = new Geom_Plane(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)));
    for (int k = 0; k < 4; ++k) {
      // polygons whose corners do not meet, with spikes, slits, crossing sides, small sides and an arc or a spline among them
      int n = 4 + pick(r, 6);
      double gap = chance(r, 0.6) ? std::pow(10., r.uniform(-5, -1.5)) : 0, x0 = 30. * (k + 1);
      std::vector<gp_Pnt> p;
      for (int i = 0; i < n; ++i) {
        double a = 2 * M_PI * i / n, h = r.uniform(4, 8);
        p.push_back(gp_Pnt(x0 + h * std::cos(a), h * std::sin(a), 0));
        if (chance(r, 0.2)) { gp_Pnt z = p.back(); double w = std::pow(10., r.uniform(-5, -2)); p.push_back(gp_Pnt(x0 + 1.5 * (z.X() - x0), 1.5 * z.Y(), 0)); p.push_back(gp_Pnt(z.X() + w, z.Y() - w, 0)); }
        if (chance(r, 0.15)) p.push_back(gp_Pnt(p.back().X() + 1e-5, p.back().Y(), 0));
      }
      if (chance(r, 0.35)) std::swap(p[1], p[2]);
      if (chance(r, 0.3)) std::swap(p[0], p[p.size() / 2]);
      n = int(p.size());
      std::vector<TopoDS_Vertex> v;
      for (const auto &z : p) v.push_back(vertex(z, std::max(1e-7, 2 * gap)));
      std::vector<TopoDS_Edge> es;
      for (int i = 0; i < n; ++i) {
        gp_Pnt a = p[i], b = p[(i + 1) % n];
        a.Translate(gp_Vec(r.uniform(-gap, gap), r.uniform(-gap, gap), chance(r, 0.3) ? r.uniform(-gap, gap) : 0));
        b.Translate(gp_Vec(r.uniform(-gap, gap), r.uniform(-gap, gap), 0));
        double d = a.Distance(b);
        if (d < 1e-7) continue;
        int kind = pick(r, 5);
        gp_Pnt m((a.X() + b.X()) / 2 + 0.3 * (b.Y() - a.Y()), (a.Y() + b.Y()) / 2 - 0.3 * (b.X() - a.X()), 0);
        occ::handle<Geom_Curve> g;
        double f = 0, l = d;
        if (kind == 0 && d > 0.1) { g = GC_MakeArcOfCircle(a, m, b).Value(); g = occ::down_cast<Geom_TrimmedCurve>(g)->BasisCurve(); f = GeomAPI_ProjectPointOnCurve(a, g).LowerDistanceParameter(); l = GeomAPI_ProjectPointOnCurve(b, g).LowerDistanceParameter(); if (l < f) l += 2 * M_PI; }
        else if (kind == 1 && d > 0.1) {
          // a spline, sometimes with a loop in it
          NCollection_Array1<gp_Pnt> z(1, 6);
          z(1) = a; z(6) = b;
          double w = chance(r, 0.4) ? 1.4 : 0.6;
          z(2) = gp_Pnt(a.X() + w * (b.X() - a.X()), a.Y() + w * (b.Y() - a.Y()), 0);
          z(3) = gp_Pnt(m.X(), m.Y(), 0);
          z(4) = gp_Pnt(2 * a.X() - m.X() + (b.X() - a.X()) * 0.8, 2 * a.Y() - m.Y() + (b.Y() - a.Y()) * 0.8, 0);
          z(5) = gp_Pnt(a.X() + (1 - w * 0.5) * (b.X() - a.X()), a.Y() + (1 - w * 0.5) * (b.Y() - a.Y()), 0);
          NCollection_Array1<double> t(1, 4);
          NCollection_Array1<int> u(1, 4);
          for (int j = 1; j <= 4; ++j) { t(j) = j; u(j) = j == 1 || j == 4 ? 4 : 1; }
          NCollection_Array1<gp_Pnt> zz(1, 6);
          for (int j = 1; j <= 6; ++j) zz(j) = z(j);
          g = new Geom_BSplineCurve(zz, t, u, 3);
          f = 1; l = 4;
        }
        else g = new Geom_Line(a, gp_Dir(gp_Vec(a, b)));
        es.push_back(edge(g, f, l, v[i], v[(i + 1) % n]));
      }
      if (chance(r, 0.25) && es.size() > 4) es.erase(es.begin() + 2);
      face(flat, es);
    }
    {
      // a patch of a ring whose pcurves lie a turn away, and one of a cylinder that goes over the seam
      occ::handle<Geom_Surface> g = new Geom_ToroidalSurface(ax, 9, 2.5);
      double u0 = r.uniform(4, 6), u1 = u0 + r.uniform(1, 3), v0 = r.uniform(4, 6), v1 = v0 + r.uniform(1, 3);
      TopoDS_Face f;
      B.MakeFace(f, g, 1e-7);
      gp_Pnt2d p[4] = {{u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}};
      TopoDS_Vertex v[4];
      for (int i = 0; i < 4; ++i) v[i] = vertex(g->Value(p[i].X(), p[i].Y()), 1e-6);
      TopoDS_Wire w;
      B.MakeWire(w);
      for (int i = 0; i < 4; ++i) {
        TopoDS_Edge e;
        B.MakeEdge(e);
        gp_Vec2d by(2 * M_PI * (pick(r, 3) - 1), 2 * M_PI * (pick(r, 3) - 1));
        gp_Pnt2d a = p[i].Translated(by), b = p[(i + 1) % 4].Translated(by);
        B.UpdateEdge(e, new Geom2d_Line(a, gp_Dir2d(gp_Vec2d(a, b))), f, 1e-7);
        B.Range(e, 0, a.Distance(b));
        BRepLib::BuildCurve3d(e);
        B.Add(e, v[i].Oriented(TopAbs_FORWARD)); B.Add(e, v[(i + 1) % 4].Oriented(TopAbs_REVERSED));
        B.Range(e, 0, a.Distance(b));
        B.Add(w, e);
      }
      B.Add(f, w);
      B.Add(c, f);
    }
    return Design{c, NONE};
  }});
  // Bezier curves and surfaces, rational or not, lifted, turned and offset; offset curves as pcurves; indirect axes.
  f.push_back({"beziers", [](Rng &r) {
    TopoDS_Compound c;
    B.MakeCompound(c);
    auto curve = [&](int n, double x0, double z, bool plane) {
      NCollection_Array1<gp_Pnt> p(1, n);
      NCollection_Array1<double> w(1, n);
      for (int i = 1; i <= n; ++i) { p(i) = gp_Pnt(x0 + 2. * i + r.uniform(-0.5, 0.5), plane ? 0 : r.uniform(-3, 3), z + r.uniform(-2, 2)); w(i) = r.uniform(0.5, 2); }
      return chance(r, 0.5) ? new Geom_BezierCurve(p) : new Geom_BezierCurve(p, w);
    };
    auto put = [&](const occ::handle<Geom_Surface> &g, double a, double b, double d, double e) {
      BRepBuilderAPI_MakeFace m(g, a, b, d, e, 1e-7);
      if (m.IsDone()) B.Add(c, chance(r, 0.3) ? m.Face().Reversed() : S(m.Face()));
    };
    for (int k = 0; k < 2; ++k) {
      int nu = 3 + pick(r, 4), nv = 2 + pick(r, 4);
      NCollection_Array2<gp_Pnt> p(1, nu, 1, nv);
      NCollection_Array2<double> w(1, nu, 1, nv);
      for (int i = 1; i <= nu; ++i) for (int j = 1; j <= nv; ++j) { p(i, j) = gp_Pnt(3 * i, 3 * j + 20 * k, r.uniform(-2, 2)); w(i, j) = r.uniform(0.6, 1.6); }
      occ::handle<Geom_BezierSurface> g = chance(r, 0.5) ? new Geom_BezierSurface(p) : new Geom_BezierSurface(p, w);
      put(g, 0, 1, 0, 1);
      if (chance(r, 0.4)) put(new Geom_OffsetSurface(g, r.uniform(-0.3, 0.3)), 0.1, 0.8, 0, 1);
      if (chance(r, 0.4)) put(new Geom_RectangularTrimmedSurface(g, 0.2, 0.7, 0.1, 0.9), 0.2, 0.7, 0.1, 0.9);
    }
    put(new Geom_SurfaceOfLinearExtrusion(curve(4, 30, 0, false), gp_Dir(0, 1, 0.3)), 0, 1, -2, 5);
    put(new Geom_SurfaceOfRevolution(curve(5, 3, 0, true), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))), 0, chance(r, 0.5) ? 2 * M_PI : r.uniform(1, 5), 0, 1);
    put(new Geom_SurfaceOfRevolution(new Geom_TrimmedCurve(new Geom_Line(gp_Pnt(3, 0, 0), gp_Dir(chance(r, 0.5) ? 0.3 : 0, 0, 1)), 0, 5), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))), 0.3, 4, 0, 5);
    {
      gp_Ax3 ax(gp_Pnt(0, 0, 40), any_dir(r));
      ax.YReverse();
      put(new Geom_CylindricalSurface(ax, 3), 0.5, 3, 0, 4);
      put(new Geom_ConicalSurface(ax, 0.3, 3), 0, 2 * M_PI, 1, 4);
      put(new Geom_ToroidalSurface(ax, 6, 1.5), 0.5, 3, 0, 2 * M_PI);
      put(new Geom_SphericalSurface(ax, 4), 0.5, 3, -1, 1);
    }
    {
      // edges on Bezier curves and on an offset curve round a plane face
      occ::handle<Geom_BezierCurve> a = curve(4, 60, 0, true);
      gp_Pnt p = a->StartPoint(), q = a->EndPoint(), t(q.X(), 0, 12), u(p.X(), 0, 12);
      BRepBuilderAPI_MakeWire w(BRepBuilderAPI_MakeEdge(a).Edge());
      w.Add(BRepBuilderAPI_MakeEdge(q, t)); w.Add(BRepBuilderAPI_MakeEdge(t, u)); w.Add(BRepBuilderAPI_MakeEdge(u, p));
      TopoDS_Face face = BRepBuilderAPI_MakeFace(w.Wire(), true);
      B.Add(c, BRepPrimAPI_MakePrism(face, gp_Vec(0, 5, 0)).Shape());
      occ::handle<Geom_OffsetCurve> o = new Geom_OffsetCurve(a, 0.2, gp_Dir(0, 1, 0));
      put(new Geom_SurfaceOfLinearExtrusion(o, gp_Dir(0, 1, 0)), 0, 1, 10, 14);
      // a pcurve that is an offset curve
      occ::handle<Geom_CylindricalSurface> g = new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(0, 0, 80), gp_Dir(0, 0, 1)), 5);
      TopoDS_Face f;
      B.MakeFace(f, g, 1e-7);
      NCollection_Array1<gp_Pnt2d> z(1, 4);
      for (int i = 1; i <= 4; ++i) z(i) = gp_Pnt2d(i, r.uniform(0, 2));
      occ::handle<Geom2d_Curve> h = new Geom2d_OffsetCurve(new Geom2d_BezierCurve(z), r.uniform(-0.2, 0.2));
      gp_Pnt2d m = h->Value(0), n = h->Value(1);
      TopoDS_Vertex v1, v2, v3, v4;
      B.MakeVertex(v1, g->Value(m.X(), m.Y()), 1e-6); B.MakeVertex(v2, g->Value(n.X(), n.Y()), 1e-6);
      B.MakeVertex(v3, g->Value(n.X(), 6), 1e-6); B.MakeVertex(v4, g->Value(m.X(), 6), 1e-6);
      TopoDS_Wire wire;
      B.MakeWire(wire);
      auto side = [&](const occ::handle<Geom2d_Curve> &k, double from, double to, const TopoDS_Vertex &a1, const TopoDS_Vertex &a2) {
        TopoDS_Edge e;
        B.MakeEdge(e);
        B.UpdateEdge(e, k, f, 1e-6);
        B.Range(e, from, to);
        BRepLib::BuildCurve3d(e);
        B.Add(e, a1.Oriented(TopAbs_FORWARD)); B.Add(e, a2.Oriented(TopAbs_REVERSED));
        B.Range(e, from, to);
        B.Add(wire, e);
      };
      side(h, 0, 1, v1, v2);
      side(new Geom2d_Line(n, gp_Dir2d(0, 1)), 0, 6 - n.Y(), v2, v3);
      side(new Geom2d_Line(gp_Pnt2d(n.X(), 6), gp_Dir2d(-1, 0)), 0, n.X() - m.X(), v3, v4);
      side(new Geom2d_Line(gp_Pnt2d(m.X(), 6), gp_Dir2d(0, -1)), 0, 6 - m.Y(), v4, v1);
      B.Add(f, wire);
      B.Add(c, f);
    }
    return Design{c, NONE};
  }});
  return f;
}

// ---- moving ----
struct Move { const char *name; std::function<S(const S &, Rng &)> f; double scale; };
static gp_Trsf turned(Rng &r, double far) {
  gp_Trsf t, u;
  t.SetRotation(gp_Ax1(gp_Pnt(1, 2, 3), any_dir(r)), r.uniform(-3, 3));
  u.SetTranslation(gp_Vec(r.uniform(-far, far), r.uniform(-far, far), r.uniform(-far, far)));
  return u * t;
}
static std::vector<Move> moves() {
  auto scaled = [](double k) { return [k](const S &s, Rng &) { gp_Trsf t; t.SetScale(gp_Pnt(0, 0, 0), k); return BRepBuilderAPI_Transform(s, t, true).Shape(); }; };
  return {
      {"here", [](const S &s, Rng &) { return s; }, 1},
      {"turned", [](const S &s, Rng &r) { return BRepBuilderAPI_Transform(s, turned(r, 30), true).Shape(); }, 1},
      {"placed", [](const S &s, Rng &r) { return s.Moved(TopLoc_Location(turned(r, 30))); }, 1},
      {"mirrored", [](const S &s, Rng &r) { gp_Trsf t; t.SetMirror(gp_Ax2(gp_Pnt(1, 1, 1), any_dir(r))); return BRepBuilderAPI_Transform(s, t, true).Shape(); }, 1},
      {"far", [](const S &s, Rng &r) { return BRepBuilderAPI_Transform(s, turned(r, 20000), true).Shape(); }, 1},
      {"small", scaled(1e-2), 1e-2},
      {"tiny", scaled(1e-3), 1e-3},
      {"large", scaled(1e3), 1e3},
      {"nested", [](const S &s, Rng &r) {
         TopoDS_Compound c, d;
         B.MakeCompound(c); B.MakeCompound(d);
         B.Add(c, s.Moved(TopLoc_Location(turned(r, 5))));
         B.Add(c, s.Moved(TopLoc_Location(turned(r, 200))).Reversed());
         B.Add(d, c.Moved(TopLoc_Location(turned(r, 30))));
         return S(d);
       }, NONE},
  };
}

// ---- breaking ----
static S copy(const S &s) { return BRepBuilderAPI_Copy(s, true).Shape(); }
using Wires = std::vector<std::vector<S>>;
static S rewire(const S &s, const std::function<Wires(const TopoDS_Face &, Wires)> &f) {
  BRepTools_ReShape rs;
  for (const auto &x : all(s, TopAbs_FACE)) {
    TopoDS_Face face = TopoDS::Face(x.Oriented(TopAbs_FORWARD));
    Wires ws;
    for (TopoDS_Iterator w(face, false); w.More(); w.Next()) {
      if (w.Value().ShapeType() != TopAbs_WIRE) continue;
      ws.push_back({});
      for (TopoDS_Iterator e(w.Value()); e.More(); e.Next()) ws.back().push_back(e.Value());
    }
    TopoDS_Face n = TopoDS::Face(face.EmptyCopied());
    for (const auto &l : f(face, ws)) {
      TopoDS_Wire w;
      B.MakeWire(w);
      for (const auto &e : l) B.Add(w, e);
      w.Closed(BRep_Tool::IsClosed(w));
      B.Add(n, w);
    }
    rs.Replace(face, n);
  }
  return rs.Apply(s);
}
struct Break { const char *name; std::function<S(const S &, Rng &)> f; };
static std::vector<Break> breaks() {
  return {
      {"sound", [](const S &s, Rng &) { return s; }},
      // Tolerances far too small, or large, at random.
      {"tolerances", [](const S &s0, Rng &r) {
         S s = copy(s0);
         for (auto k : {TopAbs_VERTEX, TopAbs_EDGE, TopAbs_FACE})
           for (const auto &x : all(s, k)) {
             if (!chance(r, 0.5)) continue;
             double t = std::pow(10., r.uniform(-9, -1.5));
             if (k == TopAbs_VERTEX) occ::down_cast<BRep_TVertex>(x.TShape())->Tolerance(t);
             if (k == TopAbs_EDGE) occ::down_cast<BRep_TEdge>(x.TShape())->Tolerance(t);
             if (k == TopAbs_FACE) occ::down_cast<BRep_TFace>(x.TShape())->Tolerance(t);
           }
         return s;
       }},
      // The two pcurves of a seam change places, or both are the same.
      {"seams", [](const S &s0, Rng &r) {
         S s = copy(s0);
         for (const auto &f : all(s, TopAbs_FACE)) for (const auto &x : all(f.Oriented(TopAbs_FORWARD), TopAbs_EDGE)) {
           TopoDS_Edge e = TopoDS::Edge(x.Oriented(TopAbs_FORWARD));
           TopoDS_Face g = TopoDS::Face(f.Oriented(TopAbs_FORWARD));
           if (!BRep_Tool::IsClosed(e, g)) continue;
           double a, b;
           occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(e, g, a, b), d = BRep_Tool::CurveOnSurface(TopoDS::Edge(e.Reversed()), g, a, b);
           int k = pick(r, 3);
           if (k == 0) B.UpdateEdge(e, d, c, g, 0);
           if (k == 1) B.UpdateEdge(e, c, c, g, 0);
           B.Range(e, g, a, b);
         }
         return s;
       }},
      // Pcurves that run at another speed, or the other way.
      {"speed", [](const S &s0, Rng &r) {
         S s = copy(s0);
         for (const auto &f : all(s, TopAbs_FACE)) {
           TopoDS_Face g = TopoDS::Face(f.Oriented(TopAbs_FORWARD));
           for (const auto &x : all(g, TopAbs_EDGE)) {
             TopoDS_Edge e = TopoDS::Edge(x.Oriented(TopAbs_FORWARD));
             if (!chance(r, 0.35) || BRep_Tool::IsClosed(e, g) || BRep_Tool::Degenerated(e)) continue;
             double a, b;
             occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(e, g, a, b);
             if (c.IsNull() || std::abs(a) > 1e50 || std::abs(b) > 1e50) continue;
             bool back = chance(r, 0.3);
             NCollection_Array1<gp_Pnt2d> p(1, 9);
             for (int i = 0; i < 9; ++i) { double t = i / 8.; t = t + 0.08 * std::sin(M_PI * 2 * t); p(i + 1) = c->Value(back ? b + (a - b) * t : a + (b - a) * t); }
             NCollection_Array1<double> k(1, 9);
             NCollection_Array1<int> m(1, 9);
             for (int i = 1; i <= 9; ++i) { k(i) = i; m(i) = i == 1 || i == 9 ? 2 : 1; }
             B.UpdateEdge(e, new Geom2d_BSplineCurve(p, k, m, 1), g, 0);
             B.Range(e, g, 1, 9);
             B.SameParameter(e, false);
             B.SameRange(e, false);
           }
         }
         return s;
       }},
      // The wires of a face stand in another order, some of them the wrong way round.
      {"wireorder", [](const S &s, Rng &r) {
         return rewire(copy(s), [&](const TopoDS_Face &, Wires w) {
           for (size_t i = w.size(); i > 1; --i) std::swap(w[i - 1], w[r.next() % i]);
           for (auto &l : w) if (chance(r, 0.3)) { std::reverse(l.begin(), l.end()); for (auto &e : l) e.Reverse(); }
           return w;
         });
       }},
      // All edges of a face in one wire, mixed.
      {"onewire", [](const S &s, Rng &r) {
         return rewire(copy(s), [&](const TopoDS_Face &, Wires w) {
           Wires o(1);
           for (auto &l : w) for (auto &e : l) o[0].push_back(e);
           for (size_t i = o[0].size(); i > 1; --i) if (chance(r, 0.5)) std::swap(o[0][i - 1], o[0][r.next() % i]);
           return o;
         });
       }},
      // Every edge in a wire of its own.
      {"manywires", [](const S &s, Rng &) {
         return rewire(copy(s), [&](const TopoDS_Face &, Wires w) {
           Wires o;
           for (auto &l : w) for (auto &e : l) o.push_back({e});
           return o;
         });
       }},
      // An edge stands twice, there and back or twice the same way.
      {"twice", [](const S &s, Rng &r) {
         return rewire(copy(s), [&](const TopoDS_Face &, Wires w) {
           for (auto &l : w) {
             if (!chance(r, 0.4)) continue;
             size_t i = r.next() % l.size();
             S e = l[i], b = chance(r, 0.6) ? e.Reversed() : e;
             l.insert(l.begin() + i + 1, b);
             if (chance(r, 0.6)) l.insert(l.begin() + i + 2, e);
           }
           return w;
         });
       }},
      // A slit into the face, from a corner.
      {"slit", [](const S &s, Rng &r) {
         return rewire(copy(s), [&](const TopoDS_Face &f, Wires w) {
           for (auto &l : w) {
             if (!chance(r, 0.4)) continue;
             size_t i = r.next() % l.size();
             TopoDS_Edge e = TopoDS::Edge(l[i]);
             double a, b;
             occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(e, f, a, b);
             if (c.IsNull() || BRep_Tool::Degenerated(e)) continue;
             gp_Pnt2d p = c->Value(e.Orientation() == TopAbs_REVERSED ? a : b);
             TopoDS_Vertex v = TopExp::LastVertex(e, true), n;
             if (v.IsNull()) continue;
             gp_Pnt2d q(p.X() + r.uniform(-0.3, 0.3), p.Y() + r.uniform(-0.3, 0.3));
             B.MakeVertex(n, BRep_Tool::Surface(f)->Value(q.X(), q.Y()), 1e-7);
             BRepBuilderAPI_MakeEdge m(new Geom2d_Line(p, gp_Dir2d(gp_Vec2d(p, q))), BRep_Tool::Surface(f), v, n, 0, p.Distance(q));
             if (!m.IsDone()) continue;
             TopoDS_Edge t = m.Edge();
             BRepLib::BuildCurve3d(t);
             l.insert(l.begin() + i + 1, t);
             l.insert(l.begin() + i + 2, t.Reversed());
           }
           return w;
         });
       }},
      // Every face moved a little, on its own.
      {"loose", [](const S &s, Rng &r) {
         TopoDS_Shell n;
         B.MakeShell(n);
         double h = std::pow(10., r.uniform(-6, -3));
         for (const auto &f : all(s, TopAbs_FACE)) {
           gp_Trsf t;
           t.SetTranslation(gp_Vec(r.uniform(-h, h), r.uniform(-h, h), r.uniform(-h, h)));
           S g = BRepBuilderAPI_Transform(f, t, true).Shape();
           B.Add(n, chance(r, 0.3) ? g.Reversed() : g);
         }
         return S(n);
       }},
      // Edges and vertices inside the body, and pieces that belong to nothing.
      {"guests", [](const S &s, Rng &r) {
         TopoDS_Compound c;
         B.MakeCompound(c);
         S k = copy(s);
         B.Add(c, k);
         auto fs = all(k, TopAbs_FACE), es = all(k, TopAbs_EDGE), vs = all(k, TopAbs_VERTEX);
         if (!fs.empty()) B.Add(c, fs[r.next() % fs.size()]);
         if (!es.empty()) { B.Add(c, es[r.next() % es.size()].Reversed()); B.Add(c, es[r.next() % es.size()].Oriented(TopAbs_INTERNAL)); }
         if (!vs.empty()) B.Add(c, vs[r.next() % vs.size()].Oriented(TopAbs_EXTERNAL));
         TopoDS_Wire w; B.MakeWire(w); B.Add(c, w);
         TopoDS_Shell h; B.MakeShell(h); B.Add(c, h);
         TopoDS_Compound d; B.MakeCompound(d); B.Add(c, d);
         TopoDS_Solid o; B.MakeSolid(o); B.Add(c, o);
         return S(c);
       }},
      // Internal edges and vertices in the faces.
      {"internal", [](const S &s0, Rng &r) {
         S s = copy(s0);
         BRepTools_ReShape rs;
         for (const auto &x : all(s, TopAbs_FACE)) {
           TopoDS_Face f = TopoDS::Face(x.Oriented(TopAbs_FORWARD));
           if (!chance(r, 0.5)) continue;
           double a = 1e100, b = -1e100, c = 1e100, d = -1e100;
           for (TopExp_Explorer e(f, TopAbs_EDGE); e.More(); e.Next()) {
             double p, q;
             occ::handle<Geom2d_Curve> g = BRep_Tool::CurveOnSurface(TopoDS::Edge(e.Current()), f, p, q);
             if (g.IsNull()) continue;
             for (int i = 0; i <= 8; ++i) { gp_Pnt2d z = g->Value(p + (q - p) * i / 8); a = std::min(a, z.X()); b = std::max(b, z.X()); c = std::min(c, z.Y()); d = std::max(d, z.Y()); }
           }
           if (a > b || c > d) continue;
           gp_Pnt2d p(a + (b - a) * 0.2, c + (d - c) * 0.3), q(a + (b - a) * 0.6, c + (d - c) * 0.7);
           if (p.Distance(q) < 1e-6) continue;
           TopoDS_Edge e = BRepBuilderAPI_MakeEdge(GCE2d_MakeSegment(p, q).Value(), BRep_Tool::Surface(f));
           BRepLib::BuildCurve3d(e);
           TopoDS_Wire w;
           B.MakeWire(w);
           B.Add(w, e.Oriented(TopAbs_INTERNAL));
           TopoDS_Face n = TopoDS::Face(f.EmptyCopied());
           for (TopoDS_Iterator i(f, false); i.More(); i.Next()) B.Add(n, i.Value());
           B.Add(n, w);
           if (chance(r, 0.5)) { TopoDS_Vertex v; B.MakeVertex(v, BRep_Tool::Surface(f)->Value(p.X(), q.Y()), 1e-6); B.Add(n, v.Oriented(TopAbs_INTERNAL)); }
           rs.Replace(f, n);
         }
         return rs.Apply(s);
       }},
      // All edges cut at random places, in each face for itself: neighbours no longer share edges.
      {"cutedges", [](const S &s, Rng &r) {
         return rewire(copy(s), [&](const TopoDS_Face &f, Wires w) {
           for (auto &l : w) {
             std::vector<S> o;
             for (auto &x : l) {
               TopoDS_Edge e = TopoDS::Edge(x.Oriented(TopAbs_FORWARD));
               double a, b;
               occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, b);
               TopoDS_Vertex v1, v2, m;
               TopExp::Vertices(e, v1, v2);
               if (!chance(r, 0.4) || c.IsNull() || v1.IsNull() || v2.IsNull() || BRep_Tool::IsClosed(e, f)) { o.push_back(x); continue; }
               double t = a + (b - a) * (chance(r, 0.3) ? 1e-6 : r.uniform(0.1, 0.9));
               B.MakeVertex(m, c->Value(t), 1e-7);
               TopoDS_Edge e1 = TopoDS::Edge(e.EmptyCopied()), e2 = TopoDS::Edge(e.EmptyCopied());
               B.Add(e1, v1.Oriented(TopAbs_FORWARD)); B.Add(e1, m.Oriented(TopAbs_REVERSED)); B.Range(e1, a, t);
               B.Add(e2, m.Oriented(TopAbs_FORWARD)); B.Add(e2, v2.Oriented(TopAbs_REVERSED)); B.Range(e2, t, b);
               if (x.Orientation() == TopAbs_REVERSED) { o.push_back(e2.Reversed()); o.push_back(e1.Reversed()); }
               else { o.push_back(e1); o.push_back(e2); }
             }
             l = o;
           }
           return w;
         });
       }},
      // Planar polygons that cross themselves.
      {"eight", [](const S &s, Rng &r) {
         TopoDS_Compound c;
         B.MakeCompound(c);
         B.Add(c, copy(s));
         for (int i = 0; i < 3; ++i) {
           double z = 60 + 5 * i, q = r.uniform(3, 9);
           int n = 4 + pick(r, 5);
           std::vector<gp_Pnt> p;
           for (int j = 0; j < n; ++j) p.push_back(gp_Pnt(r.uniform(-q, q), r.uniform(-q, q), z));
           B.Add(c, BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1)), polygon(p), true).Face());
         }
         return S(c);
       }},
      // Narrow strips and tiny faces beside the body.
      {"slivers", [](const S &s, Rng &r) {
         TopoDS_Shell n;
         B.MakeShell(n);
         for (const auto &f : all(copy(s), TopAbs_FACE)) B.Add(n, f);
         for (int i = 0; i < 4; ++i) {
           double w = std::pow(10., r.uniform(-6, -2.5)), h = chance(r, 0.6) ? r.uniform(1, 9) : std::pow(10., r.uniform(-6, -3)), x = 40 + 3 * i;
           B.Add(n, BRepBuilderAPI_MakeFace(polygon({{x, 0, 0}, {x + w, 0, 0}, {x + w * r.uniform(0, 1.2), h, 0}, {x, h, 0}}), true).Face());
         }
         B.Add(n, BRepBuilderAPI_MakeFace(new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(70, 0, 0), gp_Dir(0, 0, 1)), 3), 0, 4e-4, 0, 5, 1e-7).Face());
         B.Add(n, BRepBuilderAPI_MakeFace(new Geom_SphericalSurface(gp_Ax3(gp_Pnt(80, 0, 0), gp_Dir(0, 0, 1)), 3), 0, 1e-4, -1.5707963267948966, 1.5707963267948966, 1e-7).Face());
         return S(n);
       }},
      // The faces of a solid spread over two shells, one of them inside out.
      {"twoshells", [](const S &s, Rng &r) {
         TopoDS_Shell a, b;
         B.MakeShell(a); B.MakeShell(b);
         for (TopExp_Explorer f(copy(s), TopAbs_FACE); f.More(); f.Next()) if (chance(r, 0.5)) B.Add(a, f.Current()); else B.Add(b, f.Current().Reversed());
         TopoDS_Solid o;
         B.MakeSolid(o);
         B.Add(o, a); B.Add(o, b);
         return S(o);
       }},
      // Faces without any wire, on their whole surface; solids without a shell around them.
      {"bare", [](const S &s, Rng &r) {
         return rewire(copy(s), [&](const TopoDS_Face &, Wires w) { if (chance(r, 0.4)) w.clear(); return w; });
       }},
      // A vertex so large that it swallows a short edge.
      {"swallow", [](const S &s0, Rng &r) {
         S s = copy(s0);
         for (const auto &x : all(s, TopAbs_EDGE)) {
           if (!chance(r, 0.15)) continue;
           TopoDS_Vertex a, b;
           TopExp::Vertices(TopoDS::Edge(x), a, b);
           if (a.IsNull() || b.IsNull() || a.IsSame(b)) continue;
           B.UpdateVertex(a, BRep_Tool::Pnt(a).Distance(BRep_Tool::Pnt(b)) * r.uniform(0.3, 1.1));
         }
         return s;
       }},
      // Pcurves gone and tolerances of the edges set back, as from a STEP file of another system; edges cut off by 1e-3.
      {"foreign", [](const S &s0, Rng &r) {
         S s = copy(s0);
         for (const auto &f : all(s, TopAbs_FACE)) {
           TopoDS_Face g = TopoDS::Face(f.Oriented(TopAbs_FORWARD));
           if (!occ::down_cast<Geom_Plane>(BRep_Tool::Surface(g)).IsNull()) continue;
           for (const auto &x : all(g, TopAbs_EDGE)) {
             TopoDS_Edge e = TopoDS::Edge(x);
             if (BRep_Tool::Degenerated(e)) continue;
             occ::handle<Geom2d_Curve> n;
             if (BRep_Tool::IsClosed(e, g)) B.UpdateEdge(e, n, n, g, 0); else B.UpdateEdge(e, n, g, 0);
           }
         }
         for (const auto &v : all(s, TopAbs_VERTEX)) if (chance(r, 0.5)) {
           gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(v));
           B.UpdateVertex(TopoDS::Vertex(v), gp_Pnt(p.X() + r.uniform(-1e-3, 1e-3), p.Y() + r.uniform(-1e-3, 1e-3), p.Z() + r.uniform(-1e-3, 1e-3)), 0);
         }
         return rewire(s, [](const TopoDS_Face &, Wires w) {
           for (auto &l : w) l.erase(std::remove_if(l.begin(), l.end(), [](const S &e) { return BRep_Tool::Degenerated(TopoDS::Edge(e)); }), l.end());
           return w;
         });
       }},
      // Smooth pcurves over another range; lines that begin elsewhere; some of them the other way.
      {"smooth", [](const S &s0, Rng &r) {
         S s = copy(s0);
         for (const auto &f : all(s, TopAbs_FACE)) {
           TopoDS_Face g = TopoDS::Face(f.Oriented(TopAbs_FORWARD));
           for (const auto &x : all(g, TopAbs_EDGE)) {
             TopoDS_Edge e = TopoDS::Edge(x.Oriented(TopAbs_FORWARD));
             if (!chance(r, 0.4) || BRep_Tool::IsClosed(e, g) || BRep_Tool::Degenerated(e)) continue;
             double a, b, c0 = r.uniform(-5, 5), k = r.uniform(0.3, 3);
             occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(e, g, a, b);
             if (c.IsNull() || std::abs(a) > 1e50 || std::abs(b) > 1e50) continue;
             bool back = chance(r, 0.25);
             NCollection_Array1<gp_Pnt2d> p(1, 12);
             NCollection_Array1<double> t(1, 12);
             double warp = chance(r, 0.5) ? 0.05 : 0;
             for (int i = 0; i < 12; ++i) { double q = i / 11.; t(i + 1) = c0 + k * q; q = q + warp * std::sin(M_PI * 2 * q); p(i + 1) = c->Value(back ? b + (a - b) * q : a + (b - a) * q); }
             occ::handle<Geom2d_BSplineCurve> n = Geom2dAPI_PointsToBSpline(p, t, 3, 8, GeomAbs_C2, 1e-9).Curve();
             if (n.IsNull()) continue;
             B.UpdateEdge(e, n, g, 0);
             B.Range(e, g, n->FirstParameter(), n->LastParameter());
             B.SameParameter(e, false);
             B.SameRange(e, false);
           }
         }
         return s;
       }},
      // Edges without pcurves and cut in two, so that joining them meets missing pcurves.
      {"cut_nopc", [](const S &s0, Rng &r) {
         S s = copy(s0);
         BRepTools_ReShape rs;
         for (const auto &y : all(s, TopAbs_EDGE)) {
           TopoDS_Edge e = TopoDS::Edge(y.Oriented(TopAbs_FORWARD));
           if (BRep_Tool::Degenerated(e) || !chance(r, 0.6)) continue;
           double a, b;
           occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, b);
           TopoDS_Vertex v1, v2, m;
           TopExp::Vertices(e, v1, v2);
           if (c.IsNull() || v1.IsNull() || v2.IsNull()) continue;
           double t = a + (b - a) * r.uniform(0.2, 0.8);
           B.MakeVertex(m, c->Value(t), 1e-7);
           TopoDS_Edge e1, e2;
           if (chance(r, 0.4)) { B.MakeEdge(e1, c, 1e-7); B.MakeEdge(e2, c, 1e-7); }
           else { e1 = TopoDS::Edge(e.EmptyCopied()); e2 = TopoDS::Edge(e.EmptyCopied()); }
           B.Add(e1, v1); B.Add(e1, m.Oriented(TopAbs_REVERSED)); B.Range(e1, a, t);
           B.Add(e2, m); B.Add(e2, v2.Oriented(TopAbs_REVERSED)); B.Range(e2, t, b);
           TopoDS_Wire w;
           B.MakeWire(w);
           B.Add(w, e1); B.Add(w, e2);
           rs.Replace(e, w);
         }
         return rs.Apply(s);
       }},
      // Trimmed curves.
      {"trimmed_curves", [](const S &s0, Rng &r) {
         S s = copy(s0);
         for (const auto &y : all(s, TopAbs_EDGE)) {
           TopoDS_Edge e = TopoDS::Edge(y);
           double a, b;
           occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, b);
           if (c.IsNull() || !chance(r, 0.4)) continue;
           c = new Geom_TrimmedCurve(c, a, b);
           if (c->Value(a).Distance(BRep_Tool::Curve(e, a, b)->Value(a)) > 1e-9) continue;
           B.UpdateEdge(e, c, 0);
           B.Range(e, a, b);
         }
         return s;
       }},
      // Circles as offsets of circles.
      {"offset_curves", [](const S &s0, Rng &r) {
         S s = copy(s0);
         for (const auto &y : all(s, TopAbs_EDGE)) {
           TopoDS_Edge e = TopoDS::Edge(y);
           double a, b;
           occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, b);
           if (c.IsNull() || !chance(r, 0.4)) continue;
           if (c->IsKind(STANDARD_TYPE(Geom_Circle))) c = new Geom_OffsetCurve(new Geom_Circle(gp_Ax2(occ::down_cast<Geom_Circle>(c)->Circ().Position()), occ::down_cast<Geom_Circle>(c)->Radius() + 1), -1, occ::down_cast<Geom_Circle>(c)->Circ().Axis().Direction());
           if (c->Value(a).Distance(BRep_Tool::Curve(e, a, b)->Value(a)) > 1e-9) continue;
           B.UpdateEdge(e, c, 0);
           B.Range(e, a, b);
         }
         return s;
       }},
      // Trimmed surfaces.
      {"trimmed", [](const S &s0, Rng &r) {
         S s = copy(s0);
         for (const auto &x : all(s, TopAbs_FACE)) {
           TopoDS_Face f = TopoDS::Face(x);
           occ::handle<Geom_Surface> g = BRep_Tool::Surface(f);
           if (!chance(r, 0.4) || !g->IsUPeriodic() || g->IsVPeriodic()) continue;
           // another surface under the same pcurves
           TopLoc_Location l;
           occ::handle<Geom_Surface> q = BRep_Tool::Surface(f, l);
           double tol = BRep_Tool::Tolerance(f);
           occ::handle<Geom_Surface> n = new Geom_RectangularTrimmedSurface(q, -100., 100., false, true);
           (void)tol;
           for (const auto &y : all(f.Oriented(TopAbs_FORWARD), TopAbs_EDGE)) {
             TopoDS_Edge e = TopoDS::Edge(y.Oriented(TopAbs_FORWARD));
             double a, b;
             occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(e, TopoDS::Face(f.Oriented(TopAbs_FORWARD)), a, b), d = BRep_Tool::CurveOnSurface(TopoDS::Edge(e.Reversed()), TopoDS::Face(f.Oriented(TopAbs_FORWARD)), a, b);
             if (c.IsNull()) continue;
             if (c == d) B.UpdateEdge(e, c, n, l, 0); else B.UpdateEdge(e, c, d, n, l, 0);
             B.Range(e, n, l, a, b);
           }
           B.UpdateFace(f, n, l, tol);
         }
         return s;
       }},
      // Numbers that are none, and ranges without an end.
      {"numbers", [](const S &s0, Rng &r) {
         S s = copy(s0);
         auto es = all(s, TopAbs_EDGE), vs = all(s, TopAbs_VERTEX);
         int k = pick(r, 4);
         if (k == 0 && !vs.empty()) B.UpdateVertex(TopoDS::Vertex(vs[r.next() % vs.size()]), gp_Pnt(1e30, 0, 0), 0);
         if (k == 1 && !es.empty()) B.Range(TopoDS::Edge(es[r.next() % es.size()]), 1, 1);
         if (k == 2 && !es.empty()) B.Range(TopoDS::Edge(es[r.next() % es.size()]), 2, 1);
         if (k == 3 && !es.empty()) B.Range(TopoDS::Edge(es[r.next() % es.size()]), -2e100, 2e100);
         return s;
       }},
      // The body inside itself, inside out, as a hole; and a second one that shares a face with it.
      {"holes", [](const S &s, Rng &r) {
         TopoDS_Solid o;
         B.MakeSolid(o);
         gp_Trsf t;
         t.SetScale(gp_Pnt(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(0, 3)), 0.1);
         S a = copy(s), b = BRepBuilderAPI_Transform(s, t, true).Shape();
         for (TopExp_Explorer h(b, TopAbs_SHELL); h.More(); h.Next()) B.Add(o, h.Current());
         for (TopExp_Explorer h(a, TopAbs_SHELL); h.More(); h.Next()) B.Add(o, chance(r, 0.5) ? h.Current() : h.Current().Reversed());
         return S(o);
       }},
  };
}

int main(int argc, char **argv) {
  // BREAKS=<name>,<name>: these instead of the three that the seed picks
  std::vector<std::string> wanted;
  if (const char *w = std::getenv("BREAKS")) { std::istringstream l(w); for (std::string o; std::getline(l, o, ',');) wanted.push_back(o); }
  std::string dir = argv[1];
  uint64_t from = argc > 2 ? std::atoi(argv[2]) : 1, n = argc > 3 ? std::atoi(argv[3]) : 20;
  std::set<std::string> only(argv + std::min(argc, 4), argv + argc);
  auto fs = families();
  auto ms = moves();
  auto bs = breaks();
  for (size_t i = 0; i < fs.size(); ++i)
    for (uint64_t k = from; k < from + n; ++k) {
      if (!only.empty() && !only.count(fs[i].first)) continue;
      pid_t p = fork();
      if (p == 0) {
        alarm(60);
        Rng r(k * 1000003 + i * 7919);
        for (int j = 0; j < 5; ++j) r.next();
        try {
          Design d = fs[i].second(r);
          if (d.s.IsNull()) _exit(1);
          std::string plain = heal::text(d.s);
          // the design itself, moved in one way, and two of the breakages on one or the other
          const Move &m = ms[k % ms.size()];
          S moved = heal::read(heal::text(m.f(heal::read(plain), r)));
          std::string base = fs[i].first + std::to_string(k) + "_" + m.name;
          std::vector<Break> use;
          if (wanted.empty()) for (int j = 0; j < 3; ++j) use.push_back(j == 0 ? bs[0] : bs[1 + (k * 2 + j + i) % 18]);
          for (const auto &b : bs) if (std::find(wanted.begin(), wanted.end(), b.name) != wanted.end()) use.push_back(b);
          for (const Break &b : use) {
            try {
              std::string t = heal::text(b.f(heal::read(heal::text(moved)), r));
              heal::save(dir + "/" + base + "_" + b.name + ".brep", t);
              if (!std::isnan(d.v) && !std::isnan(m.scale)) heal::save(dir + "/" + base + "_" + b.name + ".vol", oracle::num(d.v * m.scale * m.scale * m.scale) + "\n");
            } catch (const Standard_Failure &e) { std::fprintf(stderr, "%s_%s: %s\n", base.c_str(), b.name, e.what()); }
          }
        } catch (const Standard_Failure &e) { std::fprintf(stderr, "%s%d: %s\n", fs[i].first.c_str(), int(k), e.what()); }
        _exit(0);
      }
      int st;
      waitpid(p, &st, 0);
      if (WIFSIGNALED(st)) std::fprintf(stderr, "%s%d: signal %d\n", fs[i].first.c_str(), int(k), WTERMSIG(st));
    }
}
