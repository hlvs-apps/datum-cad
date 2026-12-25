// Solids for the checks of the blend layer, made from a number: plates with bores, bosses with ribs, rounded housings,
// cones with their tips, spheres cut through their poles, pieces of tori, turned and drawn splines, lofts, cylinders that
// touch or cross, bodies that have fillets already, flat and sharp wedges, threads, letters and offsets. Some of them are
// then moved, mirrored, turned inside out or made of B-splines.
#pragma once
#include "oracle.hxx"
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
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
#include <GC_MakeArcOfCircle.hxx>
#include <Geom2d_Line.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <NCollection_HArray1.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_GTrsf.hxx>
#include <gp_Trsf.hxx>

namespace nasty {
constexpr double kPi = 3.14159265358979323846;
constexpr int kFamilies = 20;

struct Maker {
  oracle::Rng rng;
  explicit Maker(uint64_t seed) : rng(seed * 7919 + 17) {}
  double u(double a, double b) { return rng.uniform(a, b); }
  int pick(int n) { return (int)(rng.next() % (uint64_t)n); }

  static TopoDS_Shape box(double x, double y, double z, double a, double b, double c) { return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), a, b, c).Solid(); }
  static TopoDS_Shape cyl(gp_Pnt p, gp_Dir d, double r, double h) { return BRepPrimAPI_MakeCylinder(gp_Ax2(p, d), r, h).Solid(); }
  static TopoDS_Shape fuse(const TopoDS_Shape& a, const TopoDS_Shape& b) { return BRepAlgoAPI_Fuse(a, b).Shape(); }
  static TopoDS_Shape cut(const TopoDS_Shape& a, const TopoDS_Shape& b) { return BRepAlgoAPI_Cut(a, b).Shape(); }
  static TopoDS_Shape common(const TopoDS_Shape& a, const TopoDS_Shape& b) { return BRepAlgoAPI_Common(a, b).Shape(); }

  /// A rectangle with corners of radius r (sharp for 0).
  static TopoDS_Wire rounded(double cx, double cy, double z, double a, double b, double r) {
    BRepBuilderAPI_MakeWire w;
    if (r <= 0) {
      BRepBuilderAPI_MakePolygon p;
      p.Add(gp_Pnt(cx - a, cy - b, z)); p.Add(gp_Pnt(cx + a, cy - b, z)); p.Add(gp_Pnt(cx + a, cy + b, z)); p.Add(gp_Pnt(cx - a, cy + b, z));
      p.Close();
      return p.Wire();
    }
    double q = r * std::sqrt(0.5);
    auto P = [&](double x, double y) { return gp_Pnt(cx + x, cy + y, z); };
    auto line = [&](gp_Pnt s, gp_Pnt e) { if (s.Distance(e) > 1e-6) w.Add(BRepBuilderAPI_MakeEdge(s, e).Edge()); };
    auto arc = [&](gp_Pnt s, gp_Pnt m, gp_Pnt e) { w.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(s, m, e).Value()).Edge()); };
    line(P(-a + r, -b), P(a - r, -b));
    arc(P(a - r, -b), P(a - r + q, -b + r - q), P(a, -b + r));
    line(P(a, -b + r), P(a, b - r));
    arc(P(a, b - r), P(a - r + q, b - r + q), P(a - r, b));
    line(P(a - r, b), P(-a + r, b));
    arc(P(-a + r, b), P(-a + r - q, b - r + q), P(-a, b - r));
    line(P(-a, b - r), P(-a, -b + r));
    arc(P(-a, -b + r), P(-a + r - q, -b + r - q), P(-a + r, -b));
    return w.Wire();
  }
  static TopoDS_Shape prism(const TopoDS_Wire& w, gp_Vec v) { return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w, true).Face(), v).Shape(); }

  /// A closed curve through n points round a centre.
  TopoDS_Wire blob(double z, double r, double wobble, int n) {
    occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, n);
    for (int i = 0; i < n; i++) {
      double a = 2 * kPi * i / n, q = r * (1 + u(-wobble, wobble));
      p->SetValue(i + 1, gp_Pnt(q * std::cos(a), q * std::sin(a), z));
    }
    GeomAPI_Interpolate it(p, true, 1e-7);
    it.Perform();
    return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(it.Curve()).Edge()).Wire();
  }
  /// An open curve through points in the plane y = 0, turned round the z axis.
  TopoDS_Shape turned(bool touches, double angle) {
    int n = 4 + pick(3);
    occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, n);
    for (int i = 0; i < n; i++) {
      double x = (touches && i == 0) ? 0 : u(3, 7);
      p->SetValue(i + 1, gp_Pnt(x, 0, 3.0 * i));
    }
    GeomAPI_Interpolate it(p, false, 1e-7);
    it.Perform();
    gp_Pnt a = p->Value(1), b = p->Value(n), b0(0, 0, b.Z()), a0(0, 0, a.Z());
    BRepBuilderAPI_MakeWire w;
    w.Add(BRepBuilderAPI_MakeEdge(it.Curve()).Edge());
    w.Add(BRepBuilderAPI_MakeEdge(b, b0).Edge());
    w.Add(BRepBuilderAPI_MakeEdge(b0, a0).Edge());
    if (!touches) w.Add(BRepBuilderAPI_MakeEdge(a0, a).Edge());
    return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w.Wire()).Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), angle).Shape();
  }

  TopoDS_Shape make(int family, std::string& name) {
    switch (family) {
      case 0: {
        name = "plate";
        TopoDS_Shape s = box(0, 0, 0, u(14, 24), u(12, 20), u(2, 8));
        for (int i = 0, n = 2 + pick(3); i < n; i++) s = cut(s, cyl(gp_Pnt(u(2, 16), u(2, 14), -1), gp_Dir(0, 0, 1), u(0.8, 2.5), pick(2) ? 20 : u(2, 5)));
        return s;
      }
      case 1: {
        name = "boss";
        TopoDS_Shape s = box(-10, -8, 0, 20, 16, u(2, 4));
        double r = u(2, 4), h = u(6, 12);
        s = fuse(s, cyl(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), r, h));
        double t = u(0.6, 1.5);
        s = fuse(s, box(-8, -t, 0, 16, 2 * t, h - u(0.5, 3)));
        return cut(s, cyl(gp_Pnt(0, 0, 1), gp_Dir(0, 0, 1), r * u(0.4, 0.8), 20));
      }
      case 2: {
        name = "housing";
        double a = u(6, 10), b = u(5, 8), h = u(5, 9), r = u(1, 3), t = u(0.8, 1.6);
        TopoDS_Shape s = prism(rounded(0, 0, 0, a, b, r), gp_Vec(0, 0, h));
        return cut(s, prism(rounded(0, 0, t, a - t, b - t, pick(2) ? std::max(0.0, r - t) : 0.0), gp_Vec(0, 0, h)));
      }
      case 3: {
        name = "tip";
        TopoDS_Shape c = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), u(4, 7), 0, u(5, 12)).Solid();
        if (pick(2)) return cut(c, box(-20, 0, -1, 40, 20, 40));  // the plane goes through the tip
        return cut(c, box(-20, u(0.5, 2), -1, 40, 20, 40));
      }
      case 4: {
        name = "poles";
        double r = u(4, 7);
        TopoDS_Shape s = BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), r).Solid();
        int k = pick(4);
        if (k == 0) return cut(s, box(-20, 0, -20, 40, 20, 40));
        if (k == 1) return common(s, box(0, 0, -20, 20, 20, 40));
        if (k == 2) return common(s, box(0, 0, 0, 20, 20, 20));
        return cut(s, cyl(gp_Pnt(0, 0, -20), gp_Dir(0, u(0, 0.4), 1), u(1, 3), 40));
      }
      case 5: {
        name = "torus";
        TopoDS_Shape s = BRepPrimAPI_MakeTorus(u(5, 8), u(1.5, 3)).Solid();
        int k = pick(3);
        if (k == 0) return common(s, box(0, 0, -20, 20, 20, 40));
        if (k == 1) return common(s, box(-20, -20, u(-0.5, 0.5), 40, 40, 20));
        return fuse(s, cyl(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1), u(5, 8), 2));
      }
      case 6: name = "vase"; return turned(pick(2), 2 * kPi);
      case 7: name = "vase_part"; return turned(pick(2), u(0.6, 5));
      case 8: name = "blob"; return prism(blob(0, u(5, 8), 0.2, 5 + pick(4)), gp_Vec(u(-2, 2), u(-2, 2), u(4, 9)));
      case 9: {
        name = "loft";
        BRepOffsetAPI_ThruSections t(true, pick(2));
        int k = pick(3);
        double z = 0;
        for (int i = 0; i < 3; i++, z += u(3, 6)) {
          if (k == 0) t.AddWire(rounded(u(-1, 1), u(-1, 1), z, u(4, 8), u(4, 7), 0));
          else if (k == 1) t.AddWire(rounded(u(-1, 1), u(-1, 1), z, u(5, 8), u(5, 7), u(1, 2)));
          else t.AddWire(blob(z, u(4, 7), 0.12, 6));
        }
        t.Build();
        return t.Shape();
      }
      case 10: {
        name = "cross";
        double r = u(3, 5);
        int k = pick(3);
        double q = k == 0 ? r : r * u(0.5, 0.95);  // the same radius: the lines cross each other
        TopoDS_Shape a = cyl(gp_Pnt(0, 0, -9), gp_Dir(0, 0, 1), r, 18);
        TopoDS_Shape b = cyl(gp_Pnt(k == 1 ? -9 : 0, u(-0.5, 0.5) * (k == 0 ? 0 : 1), 0), gp_Dir(1, 0, k == 2 ? u(0.1, 0.8) : 0), q, k == 1 ? 18 : 12);
        return pick(2) ? fuse(a, b) : cut(a, b);
      }
      case 11: {
        name = "filleted";
        TopoDS_Shape s = box(0, 0, 0, u(8, 16), u(8, 14), u(4, 9));
        BRepFilletAPI_MakeFillet f(s);
        TopTools_IndexedMapOfShape e;
        TopExp::MapShapes(s, TopAbs_EDGE, e);
        int k = 1 + pick(12);
        f.Add(u(0.8, 1.8), TopoDS::Edge(e(k)));
        int m = 1 + pick(12);
        if (m != k) f.Add(u(0.8, 1.8), TopoDS::Edge(e(m)));
        f.Build();
        return f.IsDone() ? f.Shape() : s;
      }
      case 12: {
        name = "wedge";
        double a = pick(2) ? u(3, 12) : u(168, 177), L = 12;
        a *= kPi / 180;
        BRepBuilderAPI_MakePolygon p;
        p.Add(gp_Pnt(0, 0, 0)); p.Add(gp_Pnt(L, 0, 0)); p.Add(gp_Pnt(L * std::cos(a), L * std::sin(a), 0));
        if (a > 1.6) p.Add(gp_Pnt(0, L, 0));
        p.Close();
        return prism(p.Wire(), gp_Vec(u(-3, 3), 0, u(5, 10)));
      }
      case 13: {
        name = "thread";
        // A bar with a groove along a helix.
        double r = u(4, 6), pitch = u(2.5, 4), turns = 1.3, d = u(0.6, 1.0);
        occ::handle<Geom_CylindricalSurface> cs = new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(0, 0, 3), gp_Dir(0, 0, 1)), r);
        occ::handle<Geom2d_Line> l = new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(2 * kPi, pitch));
        TopoDS_Edge he = BRepBuilderAPI_MakeEdge(l, cs, 0, turns * std::hypot(2 * kPi, pitch)).Edge();
        BRepLib::BuildCurves3d(he);
        TopoDS_Wire spine = BRepBuilderAPI_MakeWire(he).Wire();
        BRepBuilderAPI_MakePolygon p;
        p.Add(gp_Pnt(r - d, 0, 3)); p.Add(gp_Pnt(r + 0.5, 0, 3 - d)); p.Add(gp_Pnt(r + 0.5, 0, 3 + d));
        p.Close();
        BRepOffsetAPI_MakePipeShell sh(spine);
        sh.SetMode(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)));
        sh.Add(p.Wire());
        sh.Build();
        sh.MakeSolid();
        return cut(cyl(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), r, 14), sh.Shape());
      }
      case 14: {
        name = "letter";
        // The outline of a letter as fonts have it: lines and Bezier curves, with a hole.
        auto bez = [](std::initializer_list<gp_Pnt> l) {
          NCollection_Array1<gp_Pnt> p(1, (int)l.size());
          int i = 1;
          for (const gp_Pnt& q : l) p(i++) = q;
          return BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(p)).Edge();
        };
        double w = u(4, 7), h = u(8, 12), t = u(1.2, 2);
        auto D = [&](double o, double z) {
          BRepBuilderAPI_MakeWire q;
          gp_Pnt a(o, o, z), b(o, h - o, z), c(w * 0.4, h - o, z), e(w - o, h * 0.5, z), f(w * 0.4, o, z);
          q.Add(BRepBuilderAPI_MakeEdge(a, b).Edge());
          q.Add(BRepBuilderAPI_MakeEdge(b, c).Edge());
          q.Add(bez({c, gp_Pnt(w - o, h - o, z), e}));
          q.Add(bez({e, gp_Pnt(w - o, h * 0.2, z), gp_Pnt(w * 0.7, o, z), f}));
          q.Add(BRepBuilderAPI_MakeEdge(f, a).Edge());
          return q.Wire();
        };
        double z = u(1, 4);
        TopoDS_Shape s = cut(prism(D(0, 0), gp_Vec(0, 0, z)), prism(D(t, -1), gp_Vec(0, 0, z + 2)));
        return pick(2) ? s : fuse(box(-3, -3, -3, w + 6, h + 6, 3), s);
      }
      case 15: {
        name = "offset";
        // The walls of a drawn spline moved outwards are offset surfaces.
        TopoDS_Shape s = pick(2) ? prism(blob(0, u(5, 7), 0.1, 6), gp_Vec(0, 0, u(4, 7))) : turned(false, 2 * kPi);
        TopTools_ListOfShape open;
        for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
          BRepAdaptor_Surface a(TopoDS::Face(ex.Current()));
          if (a.GetType() == GeomAbs_Plane) { open.Append(ex.Current()); break; }
        }
        BRepOffsetAPI_MakeThickSolid t;
        t.MakeThickSolidByJoin(s, open, pick(2) ? 0.8 : -0.8, 1e-4);
        return t.IsDone() ? t.Shape() : s;
      }
      case 16: {
        name = "slot";
        // Half cylinders that go smoothly into planes, and a pocket.
        double r = u(2, 4), a = r + u(3, 7);
        TopoDS_Shape s = prism(rounded(0, 0, 0, a, r, r * 0.999999), gp_Vec(0, 0, u(3, 8)));
        return cut(s, prism(rounded(0, 0, u(1, 2), a - 1.2, r - 1.2, (r - 1.2) * 0.999999), gp_Vec(0, 0, 9)));
      }
      case 17: {
        name = "tangent";
        // A cylinder that touches a wall and one that sticks out of it by little.
        double r = u(2, 4);
        TopoDS_Shape s = box(0, 0, 0, 16, 10, 4);
        s = fuse(s, cyl(gp_Pnt(r + 1, r, 0), gp_Dir(0, 0, 1), r, u(7, 10)));
        double q = u(1.5, 3);
        return fuse(s, cyl(gp_Pnt(11, 10 - q + u(0.001, 0.2), 0), gp_Dir(0, 0, 1), q, 4));
      }
      case 18: {
        name = "ellipse";
        gp_Ax2 at(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
        double a = u(6, 9), b = u(3, 5.5);
        TopoDS_Wire w = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(new Geom_Ellipse(at, a, b)).Edge()).Wire();
        TopoDS_Shape s = prism(w, gp_Vec(u(-2, 2), 0, u(4, 8)));
        return pick(2) ? s : cut(s, BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1)), 1.2, 3, 12).Solid());
      }
      default: {
        name = "chamfered";
        TopoDS_Shape s = cyl(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), u(4, 7), u(4, 9));
        s = cut(s, box(-20, u(1, 3), -1, 40, 20, 20));
        BRepFilletAPI_MakeChamfer f(s);
        TopTools_IndexedMapOfShape e;
        TopExp::MapShapes(s, TopAbs_EDGE, e);
        f.Add(u(0.5, 1.2), TopoDS::Edge(e(1 + pick(e.Extent()))));
        f.Build();
        return f.IsDone() ? f.Shape() : s;
      }
    }
  }

  /// The body in another place, mirrored, inside out, or with B-splines for its surfaces.
  TopoDS_Shape change(TopoDS_Shape s, std::string& name) {
    if (pick(6) == 0) {
      s = BRepBuilderAPI_NurbsConvert(s, true).Shape();
      name += "_nurbs";
    } else if (pick(8) == 0) {
      gp_GTrsf g;
      g.SetVectorialPart(gp_Mat(1.0, 0, 0, 0, u(0.7, 1.3), 0, 0, u(-0.2, 0.2), u(0.8, 1.2)));
      s = BRepBuilderAPI_GTransform(s, g, true).Shape();
      name += "_squeezed";
    }
    if (pick(2)) {
      gp_Trsf a, b;
      a.SetRotation(gp_Ax1(gp_Pnt(u(-5, 5), u(-5, 5), u(-5, 5)), gp_Dir(u(-1, 1), u(-1, 1), u(0.1, 1))), u(-3, 3));
      b.SetTranslation(gp_Vec(u(-50, 50), u(-50, 50), u(-50, 50)));
      s = BRepBuilderAPI_Transform(s, b * a, pick(2)).Shape();
      name += "_moved";
    }
    if (pick(4) == 0) {
      gp_Trsf m;
      m.SetMirror(gp_Ax2(gp_Pnt(1, 2, 3), gp_Dir(u(-1, 1), u(-1, 1), u(0.1, 1))));
      s = BRepBuilderAPI_Transform(s, m, pick(2)).Shape();
      name += "_mirrored";
    }
    if (pick(8) == 0) {
      s.Reverse();
      name += "_reversed";
    }
    return s;
  }
};

/// Bodies on which something meets exactly: a pole, a seam or an edge under the contact of a ball of radius 0.6 or 1.3,
/// faces that go on smoothly or flat, walls as thick as the radius, very long bodies and bodies far away.
constexpr int kExact = 1000, kExactEnd = 1020;
inline TopoDS_Shape exact(int k, std::string& name) {
  using M = Maker;
  auto sphereWithPole = [](double r, double off) {
    // The pole of the sphere lies on the circle along which the ball touches it.
    double R = 5, h = 3, d = std::sqrt((R + r) * (R + r) - (h - r) * (h - r));
    double a = std::atan2(r - h, d) + off;
    TopoDS_Shape s = BRepPrimAPI_MakeSphere(gp_Ax2(gp_Pnt(0, 0, h), gp_Dir(std::cos(a), 0, std::sin(a))), R).Solid();
    return M::fuse(M::box(-10, -10, -4, 20, 20, 4), s);
  };
  switch (k) {
    case 0: name = "pole_06"; return sphereWithPole(0.6, 0);
    case 1: name = "pole_13"; return sphereWithPole(1.3, 0);
    case 2: name = "pole_near"; return sphereWithPole(0.6, 1e-5);
    case 3: {
      // The seam of the cylinder is where the ball between it and a rib touches it.
      name = "seam";
      double R = 5, t = 1, r = 0.6, a = std::asin((t + r) / (R + r));
      gp_Ax2 at(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(std::cos(a), std::sin(a), 0));
      return M::fuse(BRepPrimAPI_MakeCylinder(at, R, 8).Solid(), M::box(0, -t, 0, 9, 2 * t, 8));
    }
    case 4: {
      name = "capsule";
      TopoDS_Shape s = M::fuse(M::cyl(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 4, 8), BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 8), 4).Solid());
      return M::cut(s, M::box(-10, 1, -1, 20, 20, 30));
    }
    case 5: name = "flat_joint"; return M::fuse(M::box(0, 0, 0, 10, 10, 5), M::box(10, 0, 0, 10, 10, 5));
    case 6: name = "thin"; return M::box(0, 0, 0, 20, 10, 0.01);
    case 7: name = "as_thick"; return M::box(0, 0, 0, 20, 0.6, 1.2);
    case 8: name = "twice"; return M::box(0, 0, 0, 20, 1.2, 2.6);
    case 9: name = "long"; return M::box(0, 0, 0, 5000, 2, 3);
    case 10: name = "far"; return M::fuse(M::box(1e5, -2e5, 3e4, 12, 12, 4), M::cyl(gp_Pnt(1e5 + 6, -2e5 + 6, 3e4), gp_Dir(0, 0, 1), 3, 9));
    case 11: name = "cylinder_as_ball"; return M::fuse(M::box(-6, -6, 0, 12, 12, 3), M::cyl(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 0.6, 9));
    case 12: name = "bore_as_ball"; return M::cut(M::box(-6, -6, 0, 12, 12, 3), M::cyl(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1), 0.6, 9));
    case 13: name = "whole_cone"; return BRepPrimAPI_MakeCone(5, 0, 5).Solid();
    case 14: name = "spindle"; return M::common(BRepPrimAPI_MakeTorus(2, 3).Solid(), M::box(-10, 0, -10, 20, 10, 20));
    case 15: name = "touching"; return M::fuse(M::cyl(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 3, 6), M::cyl(gp_Pnt(6, 0, 0), gp_Dir(0, 0, 1), 3, 6));
    case 16: name = "lens"; return M::common(BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), 6).Solid(), BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 4), 6).Solid());
    case 17: name = "nut"; {
      BRepBuilderAPI_MakePolygon p;
      for (int i = 0; i < 6; i++) p.Add(gp_Pnt(6 * std::cos(i * kPi / 3), 6 * std::sin(i * kPi / 3), 0));
      p.Close();
      TopoDS_Shape s = M::common(M::prism(p.Wire(), gp_Vec(0, 0, 5)), BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, -4.5), gp_Dir(0, 0, 1)), 14, 0, 14).Solid());
      return M::cut(s, M::cyl(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1), 2.5, 9));
    }
    case 18: name = "tee"; return M::fuse(M::cyl(gp_Pnt(0, 0, -8), gp_Dir(0, 0, 1), 4, 16), M::cyl(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0), 4, 10));
    default: name = "tent"; {
      BRepBuilderAPI_MakePolygon p;
      double a = 1e-3;  // the two roofs are almost one plane
      p.Add(gp_Pnt(0, 0, 0)); p.Add(gp_Pnt(20, 0, 0)); p.Add(gp_Pnt(20, 0, 5)); p.Add(gp_Pnt(10, 0, 5 + 10 * a)); p.Add(gp_Pnt(0, 0, 5));
      p.Close();
      return M::prism(p.Wire(), gp_Vec(0, 12, 0));
    }
  }
}

}  // namespace nasty
#include "blend_more.hxx"
namespace nasty {
/// The solid of a number: null when OCCT cannot make it. From 2000 on they come from blend_more.hxx.
inline TopoDS_Shape solid(int seed, std::string& name) {
  if (seed >= kMore) return moreSolid(seed, name);
  if (seed >= kExact) {
    try { return seed < kExactEnd ? exact(seed - kExact, name) : TopoDS_Shape(); } catch (Standard_Failure const&) { return TopoDS_Shape(); }
  }
  Maker m((uint64_t)seed);
  try {
    TopoDS_Shape s = m.make(seed % kFamilies, name);
    if (s.IsNull()) return s;
    s = m.change(s, name);
    name += "_" + std::to_string(seed);
    return s;
  } catch (Standard_Failure const&) { return TopoDS_Shape(); }
}
}  // namespace nasty
