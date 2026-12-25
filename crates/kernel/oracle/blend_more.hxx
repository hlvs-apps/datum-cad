// More solids for the checks of the blend layer, made from a number: plates with counterbores and countersinks that
// overlap, tubes with ribs, gears, elbows, splines with kinks, free-form tops, conic walls, turned parts, prisms with
// draft and twist, letters on a cylinder, shells, flush faces, slanted cuts, fillets with changing radii, thin sheets
// and springs. blend_nasty.hxx moves, mirrors and turns them.
#pragma once
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <GC_MakeCircle.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_Parabola.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <gp_Elips.hxx>
#include <gp_Hypr.hxx>
#include <gp_Parab.hxx>

namespace nasty {
constexpr int kMore = 2000, kMoreFamilies = 22;

struct More : Maker {
  using Maker::Maker;
  static TopoDS_Edge seg(gp_Pnt a, gp_Pnt b) { return BRepBuilderAPI_MakeEdge(a, b).Edge(); }
  static TopoDS_Shape polygonPrism(const std::vector<gp_Pnt>& l, gp_Vec v) {
    BRepBuilderAPI_MakePolygon p;
    for (const gp_Pnt& q : l) p.Add(q);
    p.Close();
    return prism(p.Wire(), v);
  }
  static TopoDS_Shape cone(gp_Pnt p, gp_Dir d, double a, double b, double h) { return BRepPrimAPI_MakeCone(gp_Ax2(p, d), a, b, h).Solid(); }
  static TopoDS_Shape turn(const TopoDS_Shape& s, double a) {
    gp_Trsf t;
    t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), a);
    return BRepBuilderAPI_Transform(s, t).Shape();
  }
  /// A wire in the half plane y = 0, x >= 0 turned round the z axis.
  static TopoDS_Shape lathe(const TopoDS_Wire& w, double angle) {
    return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w, true).Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), angle).Shape();
  }
  /// A free-form patch over the square from -a to a, about h high.
  occ::handle<Geom_BSplineSurface> patch(double a, double h, double wave, int nu, int nv, int du, int dv, bool rational) {
    NCollection_Array2<gp_Pnt> p(1, nu, 1, nv);
    NCollection_Array2<double> w(1, nu, 1, nv);
    for (int i = 1; i <= nu; i++)
      for (int j = 1; j <= nv; j++) {
        p(i, j) = gp_Pnt(-a + 2 * a * (i - 1) / (nu - 1), -a + 2 * a * (j - 1) / (nv - 1), h + u(-wave, wave));
        w(i, j) = rational ? u(0.6, 1.7) : 1;
      }
    auto knots = [](int n, int d, NCollection_Array1<double>& k, NCollection_Array1<int>& m) {
      for (int i = k.Lower(); i <= k.Upper(); i++) { k(i) = i - 1; m(i) = (i == k.Lower() || i == k.Upper()) ? d + 1 : 1; }
      (void)n;
    };
    NCollection_Array1<double> ku(1, nu - du + 1), kv(1, nv - dv + 1);
    NCollection_Array1<int> mu(1, nu - du + 1), mv(1, nv - dv + 1);
    knots(nu, du, ku, mu);
    knots(nv, dv, kv, mv);
    return new Geom_BSplineSurface(p, w, ku, kv, mu, mv, du, dv);
  }

  TopoDS_Shape make(int family, std::string& name) {
    const gp_Dir Z(0, 0, 1);
    switch (family) {
      case 0: {
        name = "counterbores";
        double a = u(16, 26), b = u(12, 18), h = u(3, 6);
        TopoDS_Shape s = box(0, 0, 0, a, b, h);
        for (int i = 0, n = 1 + pick(4); i < n; i++) {
          gp_Pnt at(u(1, a - 1), u(1, b - 1), 0);
          double r = u(0.7, 1.8);
          s = cut(s, cyl(gp_Pnt(at.X(), at.Y(), -1), Z, r, h + 2));
          if (pick(2)) s = cut(s, cyl(gp_Pnt(at.X(), at.Y(), h * u(0.4, 0.8)), Z, r * u(1.3, 2.2), h));
          else s = cut(s, cone(gp_Pnt(at.X(), at.Y(), h - r), Z, r, 2 * r, r));
        }
        return s;
      }
      case 1: {
        name = "ribbed_tube";
        double r = u(3, 5), h = u(8, 12), t = u(0.4, 0.9), foot = r + u(2, 5);
        TopoDS_Shape s = cyl(gp_Pnt(0, 0, 0), Z, r, h);
        if (pick(2)) s = fuse(s, cyl(gp_Pnt(0, 0, 0), Z, foot + 1, u(1, 2)));
        int n = 1 + pick(5);
        double top = u(0.5, 0.95) * h;
        TopoDS_Shape rib = polygonPrism({gp_Pnt(0, -t, 0), gp_Pnt(foot, -t, 0), gp_Pnt(foot, -t, 0.3 * top), gp_Pnt(r * 0.9, -t, top), gp_Pnt(0, -t, top)}, gp_Vec(0, 2 * t, 0));
        for (int i = 0; i < n; i++) s = fuse(s, turn(rib, 2 * kPi * i / n + 0.1));
        return pick(2) ? s : cut(s, cyl(gp_Pnt(0, 0, -1), Z, r * u(0.4, 0.85), 30));
      }
      case 2: {
        name = "gear";
        int n = 5 + pick(6);
        double r = u(5, 7), d = u(0.8, 2), skew = u(-1, 1) * (pick(3) == 0);
        std::vector<gp_Pnt> l;
        for (int i = 0; i < n; i++)
          for (int k = 0; k < 4; k++) {
            double a = 2 * kPi * (i + 0.25 * k - 0.05 * (k % 3 == 0 ? -1 : 1)) / n, q = k == 1 || k == 2 ? r + d : r;
            l.push_back(gp_Pnt(q * std::cos(a), q * std::sin(a), 0));
          }
        TopoDS_Shape s = polygonPrism(l, gp_Vec(skew, 0, u(2, 6)));
        return cut(s, cyl(gp_Pnt(0, 0, -1), Z, r * u(0.2, 0.7), 20));
      }
      case 3: {
        name = "elbow";
        // A pipe: straight, bent, straight. The parts join smoothly.
        double r = u(1.5, 3), R = r + u(0.3, 5), a = u(0.4, 2.8), L = u(2, 6);
        auto pipe = [&](double q, double more) {
          TopoDS_Wire w = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(R, 0, 0), gp_Dir(0, 1, 0)), q)).Edge()).Wire();
          TopoDS_Shape bend = lathe(w, a);
          TopoDS_Shape one = cyl(gp_Pnt(R, 0, 0), gp_Dir(0, -1, 0), q, L + more);
          TopoDS_Shape two = cyl(gp_Pnt(R * std::cos(a), R * std::sin(a), 0), gp_Dir(-std::sin(a), std::cos(a), 0), q, L + more);
          return fuse(fuse(bend, one), two);
        };
        TopoDS_Shape s = pipe(r, 0);
        if (pick(2)) s = fuse(s, cyl(gp_Pnt(R, -L, 0), gp_Dir(0, 1, 0), r + u(0.5, 1.5), u(0.6, 1.4)));
        return s;
      }
      case 4: {
        name = "kinks";
        // A wall along a spline of degree 3 or 2 with inner knots of any multiplicity: C2 down to C0.
        int d = 2 + pick(2), inner = 1 + pick(3);
        NCollection_Array1<double> k(1, inner + 2);
        NCollection_Array1<int> m(1, inner + 2);
        int poles = d + 1;
        for (int i = 1; i <= inner + 2; i++) {
          k(i) = i - 1;
          m(i) = i == 1 || i == inner + 2 ? d + 1 : 1 + pick(d);
          if (m(i) <= d) poles += m(i);
        }
        NCollection_Array1<gp_Pnt> p(1, poles);
        for (int i = 1; i <= poles; i++) p(i) = gp_Pnt(16.0 * (i - 1) / (poles - 1), i == 1 || i == poles ? 0 : u(-2, 2), 0);
        BRepBuilderAPI_MakeWire w;
        w.Add(BRepBuilderAPI_MakeEdge(new Geom_BSplineCurve(p, k, m, d)).Edge());
        w.Add(seg(gp_Pnt(16, 0, 0), gp_Pnt(16, 9, 0)));
        w.Add(seg(gp_Pnt(16, 9, 0), gp_Pnt(0, 9, 0)));
        w.Add(seg(gp_Pnt(0, 9, 0), gp_Pnt(0, 0, 0)));
        return prism(w.Wire(), gp_Vec(u(-1, 1), u(-1, 1), u(4, 8)));
      }
      case 5: {
        name = "free_top";
        // Bodies under a free-form top, whose degrees are 1 to 4 and which may be rational.
        int du = 1 + pick(4), dv = 1 + pick(4);
        occ::handle<Geom_BSplineSurface> f = patch(14, 6, u(0.3, 1.6), du + 1 + pick(3), dv + 1 + pick(3), du, dv, pick(2));
        TopoDS_Shape under = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(f, 1e-6).Face(), gp_Vec(0, 0, -20)).Shape();
        int k = pick(3);
        if (k == 0) return common(under, box(-6, -5, 0, 12, 10, 20));
        if (k == 1) return common(under, cyl(gp_Pnt(u(-2, 2), 0, 0), gp_Dir(u(-0.2, 0.2), 0, 1), u(3, 5), 20));
        return cut(box(-6, -5, 0, 12, 10, 12), under);
      }
      case 6: {
        name = "conics";
        // Walls along an arc of an ellipse, a parabola or a hyperbola.
        gp_Ax2 at(gp_Pnt(0, 0, 0), Z);
        int k = pick(3);
        TopoDS_Edge e;
        gp_Pnt a, b;
        double t = u(0.6, 1.3);
        occ::handle<Geom_Curve> c;
        if (k == 0) c = new Geom_Ellipse(at, u(6, 9), u(2, 5));
        else if (k == 1) c = new Geom_Parabola(at, u(0.5, 1.5));
        else c = new Geom_Hyperbola(at, u(2, 4), u(2, 4));
        if (k == 1) t *= 4;
        a = c->Value(-t);
        b = c->Value(t);
        BRepBuilderAPI_MakeWire w;
        w.Add(BRepBuilderAPI_MakeEdge(new Geom_TrimmedCurve(c, -t, t)).Edge());
        w.Add(seg(b, a));
        TopoDS_Shape s = prism(w.Wire(), gp_Vec(u(-2, 2), u(-2, 2), u(3, 7)));
        return pick(2) ? s : fuse(box(-3, -9, -2, 14, 18, 2), s);
      }
      case 7: {
        name = "turned_conic";
        // An arc of an ellipse, a circle beside the axis or a parabola turned round the z axis.
        BRepBuilderAPI_MakeWire w;
        int k = pick(3);
        double x = u(2, 5), a = u(2, 4), b = u(1, 3);
        gp_Ax2 at(gp_Pnt(x, 0, 0), gp_Dir(0, -1, 0), gp_Dir(k == 2 ? -1 : 0, 0, k == 2 ? 0 : 1));
        occ::handle<Geom_Curve> c;
        double t0, t1;
        if (k == 0) { c = new Geom_Ellipse(at, std::max(a, b + 0.1), b); t0 = 0; t1 = kPi; }
        else if (k == 1) { c = new Geom_Circle(at, a); t0 = 0.2; t1 = kPi - u(0.1, 0.9); }
        else { c = new Geom_Parabola(gp_Ax2(gp_Pnt(x + 4, 0, 0), gp_Dir(0, -1, 0), gp_Dir(-1, 0, 0)), 1.0); t0 = -3; t1 = 3; }
        gp_Pnt p = c->Value(t0), q = c->Value(t1);
        if (p.X() < 0.1 || q.X() < 0.1) return TopoDS_Shape();
        w.Add(BRepBuilderAPI_MakeEdge(new Geom_TrimmedCurve(c, t0, t1)).Edge());
        w.Add(seg(q, gp_Pnt(0, 0, q.Z())));
        w.Add(seg(gp_Pnt(0, 0, q.Z()), gp_Pnt(0, 0, p.Z())));
        w.Add(seg(gp_Pnt(0, 0, p.Z()), p));
        return lathe(w.Wire(), pick(2) ? 2 * kPi : u(1, 5.5));
      }
      case 8: {
        name = "lathe";
        // Steps, tapers and quarter rounds.
        BRepBuilderAPI_MakeWire w;
        gp_Pnt at(0, 0, 0), next(u(4, 7), 0, 0);
        w.Add(seg(at, next));
        at = next;
        for (int i = 0, n = 2 + pick(4); i < n; i++) {
          int k = pick(4);
          if (k == 0) next = gp_Pnt(at.X(), 0, at.Z() + u(1, 3));
          else if (k == 1) next = gp_Pnt(std::max(1.5, at.X() + u(-1.5, 1.2)), 0, at.Z() + u(0.8, 3));
          else if (k == 2 && at.X() > 3) next = gp_Pnt(at.X() - u(0.5, 1.2), 0, at.Z());
          else {
            double r = std::min(1.2, 0.4 * at.X());
            next = gp_Pnt(at.X() - r, 0, at.Z() + r);
            double q = r * (1 - std::sqrt(0.5));
            w.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(at, gp_Pnt(at.X() - q, 0, at.Z() + r - q), next).Value()).Edge());
            at = next;
            continue;
          }
          w.Add(seg(at, next));
          at = next;
        }
        w.Add(seg(at, gp_Pnt(at.X(), 0, at.Z() + 1)));
        at.SetZ(at.Z() + 1);
        w.Add(seg(at, gp_Pnt(0, 0, at.Z())));
        w.Add(seg(gp_Pnt(0, 0, at.Z()), gp_Pnt(0, 0, 0)));
        return lathe(w.Wire(), pick(3) ? 2 * kPi : u(1, 6));
      }
      case 9: {
        name = "shaft";
        double r = u(3, 5), h = u(8, 14);
        TopoDS_Shape s = cyl(gp_Pnt(0, 0, 0), Z, r, h);
        double t = u(0.4, 1), deep = r * u(0.6, 0.9);
        s = cut(s, box(deep, -t, h * u(0.2, 0.5), r, 2 * t, h));
        if (pick(2)) s = cut(s, box(-3 * r, -3 * r, h * 0.7, 2.3 * r, 6 * r, h));
        std::vector<gp_Pnt> hex;
        double q = r * u(0.3, 0.5);
        for (int i = 0; i < 6; i++) hex.push_back(gp_Pnt(q * std::cos(i * kPi / 3), q * std::sin(i * kPi / 3), -1));
        return cut(s, polygonPrism(hex, gp_Vec(0, 0, u(2, 4))));
      }
      case 10: {
        name = "quadrics";
        double r = u(3, 5);
        int k = pick(5);
        TopoDS_Shape a = pick(2) ? cyl(gp_Pnt(0, 0, -8), Z, r, 16) : cone(gp_Pnt(0, 0, -8), Z, r + 1, r - 1, 16), b;
        gp_Pnt at(u(0, 3), u(-1, 1), u(-1, 1));
        gp_Dir d(1, u(-0.3, 0.3), u(-0.5, 0.5));
        if (k == 0) b = BRepPrimAPI_MakeSphere(gp_Pnt(r * u(0.6, 1.4), 0, 0), u(2, 4)).Solid();
        else if (k == 1) b = cone(at, d, u(2, 2.8), u(0.5, 1.8), 10);
        else if (k == 2) b = BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(0, 0, 0), Z), r + u(-0.5, 0.5), u(0.5, 1.4)).Solid();
        else if (k == 3) b = BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(r, 0, 0), gp_Dir(0, 1, 0)), u(2, 4), u(0.5, 1.4)).Solid();
        else b = cone(gp_Pnt(0, 0, -3), Z, 0, u(4, 9), u(4, 9));
        return pick(2) ? fuse(a, b) : cut(a, b);
      }
      case 11: {
        name = "spring";
        // A round wire along a helix: a tube of splines with flat ends.
        double R = u(3, 5), pitch = u(2, 4), r = u(0.5, 0.9), turns = u(0.4, 1.4);
        occ::handle<Geom_CylindricalSurface> cs = new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(0, 0, 0), Z), R);
        occ::handle<Geom2d_Line> l = new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(2 * kPi, pitch));
        TopoDS_Edge he = BRepBuilderAPI_MakeEdge(l, cs, 0, turns * std::hypot(2 * kPi, pitch)).Edge();
        BRepLib::BuildCurves3d(he);
        BRepOffsetAPI_MakePipeShell sh(BRepBuilderAPI_MakeWire(he).Wire());
        sh.SetMode(gp_Ax2(gp_Pnt(0, 0, 0), Z));
        gp_Dir along(0, 2 * kPi * R, pitch);
        sh.Add(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(R, 0, 0), along), r)).Edge()).Wire());
        sh.Build();
        sh.MakeSolid();
        return sh.Shape();
      }
      case 12: {
        name = "twist";
        // Two polygons with ruled walls between them, one turned: planes, or bilinear walls.
        BRepOffsetAPI_ThruSections t(true, true);
        int n = 3 + pick(4);
        double a = u(4, 6), b = u(2, 6), by = pick(3) ? u(-0.7, 0.7) : 0, h = u(3, 9);
        for (int k = 0; k < 2; k++) {
          BRepBuilderAPI_MakePolygon p;
          for (int i = 0; i < n; i++) {
            double w = 2 * kPi * i / n + k * by, q = k ? b : a;
            p.Add(gp_Pnt(q * std::cos(w), q * std::sin(w), k * h));
          }
          p.Close();
          t.AddWire(p.Wire());
        }
        t.Build();
        return t.Shape();
      }
      case 13: {
        name = "letter_o";
        // A letter O of Bezier curves on a plate, or cut into a cylinder.
        auto ring = [&](double a, double b, double z) {
          BRepBuilderAPI_MakeWire w;
          const double k = 0.5523;
          gp_Pnt c[4] = {gp_Pnt(a, 0, z), gp_Pnt(0, b, z), gp_Pnt(-a, 0, z), gp_Pnt(0, -b, z)};
          for (int i = 0; i < 4; i++) {
            gp_Pnt p = c[i], q = c[(i + 1) % 4];
            NCollection_Array1<gp_Pnt> l(1, 4);
            l(1) = p;
            l(4) = q;
            if (i % 2 == 0) { l(2) = gp_Pnt(p.X(), q.Y() * k, z); l(3) = gp_Pnt(p.X() * k, q.Y(), z); }
            else { l(2) = gp_Pnt(q.X() * k, p.Y(), z); l(3) = gp_Pnt(q.X(), p.Y() * k, z); }
            w.Add(BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(l)).Edge());
          }
          return w.Wire();
        };
        double a = u(2.5, 4), b = u(3, 5), t = u(0.7, 1.5);
        bool plate = pick(2);
        TopoDS_Shape o = cut(prism(ring(a, b, plate ? 0 : 3), gp_Vec(0, 0, plate ? u(0.5, 3) : 9)), prism(ring(a - t, b - t, -1), gp_Vec(0, 0, 20)));
        if (plate) return fuse(box(-6, -7, -2, 12, 14, 2), o);
        TopoDS_Shape bar = cyl(gp_Pnt(-8, 0, 0), gp_Dir(1, 0, 0), u(5.5, 8), 16);
        return pick(2) ? cut(bar, o) : fuse(bar, o);
      }
      case 14: {
        name = "shell";
        TopoDS_Shape s = pick(2) ? prism(rounded(0, 0, 0, u(6, 9), u(5, 7), u(1.2, 3)), gp_Vec(0, 0, u(4, 7))) : fuse(cyl(gp_Pnt(0, 0, 0), Z, u(4, 6), 5), cone(gp_Pnt(0, 0, 5), Z, 4, 2, 3));
        TopTools_ListOfShape open;
        TopExp_Explorer ex(s, TopAbs_FACE);
        for (int skip = pick(3); skip > 0 && ex.More(); skip--) ex.Next();
        if (ex.More()) open.Append(ex.Current());
        BRepOffsetAPI_MakeThickSolid t;
        t.MakeThickSolidByJoin(s, open, u(0.3, 0.8) * (pick(2) ? 1 : -1), 1e-4, BRepOffset_Skin, false, false, pick(2) ? GeomAbs_Arc : GeomAbs_Intersection);
        return t.IsDone() ? t.Shape() : s;
      }
      case 15: {
        name = "rings";
        double R = u(3, 6), r = u(0.6, 2.5);
        TopoDS_Shape s = BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(0, 0, 0), Z), R, r).Solid();
        int k = pick(4);
        if (k == 0) return cut(s, box(-20, -20, u(-0.9, 0.9) * r, 40, 40, 20));
        if (k == 1) return cut(s, box(R + r * u(-0.9, 0.9), -20, -20, 20, 40, 40));
        if (k == 2) return cut(s, cyl(gp_Pnt(R, 0, -9), gp_Dir(0, u(-0.3, 0.3), 1), r * u(0.3, 0.9), 18));
        return fuse(s, cyl(gp_Pnt(0, 0, 0), gp_Dir(1, u(-0.2, 0.2), 0), r * u(0.3, 0.9), R));
      }
      case 16: {
        name = "flush";
        // Faces in one plane, one cylinder shared by two bodies, and corners that meet in a point.
        double r = u(2, 4), h = u(3, 6);
        TopoDS_Shape s = box(0, 0, 0, 12, 10, h);
        s = fuse(s, cyl(gp_Pnt(12, 5, 0), Z, r, h));
        s = fuse(s, cyl(gp_Pnt(12, 5, 0), Z, r, h + u(1, 4)));
        if (pick(2)) s = fuse(s, box(3, 10, 0, 4, 3, h * (pick(2) ? 1 : 0.5)));
        return pick(2) ? s : cut(s, box(2, 2, h - 1, 3, 3, 1));
      }
      case 17: {
        name = "slanted";
        double r = u(3, 6);
        TopoDS_Shape s = pick(2) ? cyl(gp_Pnt(0, 0, 0), Z, r, 14) : cone(gp_Pnt(0, 0, 0), Z, r, r * u(0.3, 0.8), 14);
        gp_Dir n(u(-1, 1), u(-1, 1), u(0.4, 1.5));
        gp_Ax3 at(gp_Pnt(0, 0, u(4, 9)), n);
        gp_Pln p(at);
        gp_Vec up(n);
        return cut(s, BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(p, -30, 30, -30, 30).Face(), up * 30).Shape());
      }
      case 18: {
        name = "split";
        // Seams between faces of one surface and smooth steps.
        TopoDS_Shape s = box(0, 0, 0, u(5, 9), 10, 5);
        s = fuse(s, box(3, 2, 0, 12, 8, 5));
        double r = u(1, 2.4);
        return fuse(s, fuse(cyl(gp_Pnt(6, 6, 5), Z, r, 3), cyl(gp_Pnt(6, 6, 8), Z, r, u(1, 3))));
      }
      case 19: {
        name = "rounded_box";
        // Fillets with changing radii and corners, then a chamfer.
        TopoDS_Shape s = pick(2) ? box(0, 0, 0, u(9, 14), u(8, 12), u(5, 9)) : prism(rounded(0, 0, 0, 7, 6, 2), gp_Vec(0, 0, 6));
        BRepFilletAPI_MakeFillet f(s);
        TopTools_IndexedMapOfShape e;
        TopExp::MapShapes(s, TopAbs_EDGE, e);
        for (int i = 0, n = 1 + pick(3); i < n; i++) {
          const TopoDS_Edge ed = TopoDS::Edge(e(1 + pick(e.Extent())));
          if (f.Contour(ed)) continue;
          if (pick(2)) f.Add(u(0.5, 1.4), u(0.5, 1.4), ed);
          else f.Add(u(0.5, 1.4), ed);
        }
        f.Build();
        return f.IsDone() ? f.Shape() : s;
      }
      case 20: {
        name = "sheet";
        double t = u(0.2, 0.6);
        TopoDS_Shape s = box(0, 0, 0, u(120, 300), u(80, 200), t);
        for (int i = 0; i < 3; i++) s = cut(s, cyl(gp_Pnt(u(5, 110), u(5, 75), -1), Z, pick(2) ? u(0.2, 1) : u(5, 20), 5));
        return s;
      }
      default: {
        name = "draft";
        TopoDS_Shape s = pick(2) ? box(0, 0, 0, 10, 8, 6) : prism(rounded(0, 0, 0, 6, 5, 1.5), gp_Vec(0, 0, 6));
        BRepOffsetAPI_DraftAngle d(s);
        double a = u(0.02, 0.25) * (pick(2) ? 1 : -1);
        for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
          TopoDS_Face f = TopoDS::Face(ex.Current());
          BRepAdaptor_Surface q(f);
          if (q.GetType() == GeomAbs_Plane && std::abs(q.Plane().Axis().Direction().Z()) > 0.9) continue;
          d.Add(f, Z, a, gp_Pln(gp_Pnt(0, 0, 0), Z));
          if (!d.AddDone()) return s;
        }
        d.Build();
        return d.IsDone() ? d.Shape() : s;
      }
    }
  }

  /// `change` of the other solids, and faces that lie at a place of their own, reflected in a point or stretched far.
  TopoDS_Shape place(TopoDS_Shape s, std::string& name) {
    int k = pick(12);
    if (k == 0) {
      gp_Trsf t;
      t.SetMirror(gp_Pnt(u(-3, 3), u(-3, 3), u(-3, 3)));
      name += "_point";
      return BRepBuilderAPI_Transform(s, t, pick(2)).Shape();
    }
    if (k == 1) {
      gp_Trsf t;
      t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(pick(2), pick(2), 1)), kPi / 2 * (1 + pick(3)));
      name += "_quarter";
      return s.Moved(TopLoc_Location(t));
    }
    if (k == 2) {
      gp_Trsf t;
      t.SetTranslation(gp_Vec(u(-1, 1) * 1e4, u(-1, 1) * 1e4, u(-1, 1) * 1e3));
      name += "_away";
      return BRepBuilderAPI_Transform(s, t, pick(2)).Shape();
    }
    return change(s, name);
  }
};

inline TopoDS_Shape moreSolid(int seed, std::string& name) {
  More m((uint64_t)seed);
  try {
    TopoDS_Shape s = m.make((seed - kMore) % kMoreFamilies, name);
    if (s.IsNull()) return s;
    s = m.place(s, name);
    name += "_" + std::to_string(seed);
    return s;
  } catch (Standard_Failure const&) { return TopoDS_Shape(); }
}
}  // namespace nasty
