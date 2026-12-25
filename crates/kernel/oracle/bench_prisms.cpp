// Faces on free-form, swept and offset surfaces, drawn out along a direction into solids. Every point S(u, v) + t d with
// 0 < t < length is inside, and with t < 0 or t > length near it outside: known without a kernel. "in" and "out" are such
// points, "occt" what BRepClass3d_SolidClassifier says about them (i, o, n), "volume" BRepGProp's, "fine" that with a tolerance, "right" the volume as a
// sum over the parameters.
#include "gp_common.hxx"
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <GProp_GProps.hxx>
#include <GeomConvert.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Line.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <BRep_Tool.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <sstream>
#include <cmath>

using gpo::V;
using gpo::put;
using oracle::Rng;
using HS = occ::handle<Geom_Surface>;
using HC = occ::handle<Geom_Curve>;

static std::string lines(const std::string &s) {
  std::string o;
  for (char c : s) { if (c == '\n') o += "\\n"; else o += c; }
  return oracle::str(o);
}
static const gp_Ax2 HOME(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));

/// A hilly sheet over a rectangle, a spline or a Bezier surface.
static HS hills(Rng &r, bool bezier) {
  const int du = 1 + r.next() % 3, dv = 1 + r.next() % 3, su = bezier ? 1 : 1 + r.next() % 5, sv = bezier ? 1 : 1 + r.next() % 5, nu = du + su, nv = dv + sv;
  NCollection_Array2<gp_Pnt> p(1, nu, 1, nv);
  for (int i = 1; i <= nu; ++i) for (int j = 1; j <= nv; ++j) p(i, j) = gp_Pnt(3 * i, 2.5 * j, r.uniform(-1.2, 1.2));
  if (bezier) return new Geom_BezierSurface(p);
  NCollection_Array1<double> ku(1, su + 1), kv(1, sv + 1); NCollection_Array1<int> mu(1, su + 1), mv(1, sv + 1); mu.Init(1); mv.Init(1);
  mu(1) = mu(su + 1) = du + 1; mv(1) = mv(sv + 1) = dv + 1;
  for (int i = 1; i <= su + 1; ++i) ku(i) = i;
  for (int i = 1; i <= sv + 1; ++i) kv(i) = i;
  return new Geom_BSplineSurface(p, ku, kv, mu, mv, du, dv);
}
/// A wavy curve over the x axis, with many or few spans.
static HC wave(Rng &r) {
  const int d = 2 + r.next() % 3, spans = 1 + r.next() % 30, n = d + spans;
  NCollection_Array1<gp_Pnt> p(1, n); NCollection_Array1<double> k(1, spans + 1); NCollection_Array1<int> m(1, spans + 1); m.Init(1); m(1) = m(spans + 1) = d + 1;
  const double step = 20. / n;
  for (int i = 1; i <= n; ++i) p(i) = gp_Pnt(step * i, 0, 8 + r.uniform(-0.4, 0.4) * step);
  for (int i = 1; i <= spans + 1; ++i) k(i) = i;
  return new Geom_BSplineCurve(p, k, m, d);
}

/// Places and weights for an integral from a to b: three points in each of `n` pieces between whole numbers, where the
/// knots lie. Those of a closed spline do not: it needs many pieces.
static std::vector<std::pair<double, double>> places(double a, double b, int n) {
  std::vector<double> cut{a}; std::vector<std::pair<double, double>> o;
  for (double k = std::floor(a) + 1; k < b; ++k) if (k - cut.back() > 1e-9) cut.push_back(k);
  if (b - cut.back() > 1e-9) cut.push_back(b);
  const double q = std::sqrt(0.6);
  for (size_t i = 1; i < cut.size(); ++i) for (int j = 0; j < n; ++j) {
    const double h = (cut[i] - cut[i - 1]) / (2 * n), m = cut[i - 1] + h * (2 * j + 1);
    o.push_back({m - h * q, h * 5 / 9}); o.push_back({m, h * 8 / 9}); o.push_back({m + h * q, h * 5 / 9}); }
  return o;
}

/// A patch of a barrel of the radius `radius` + `grown`: a face on the offset of a closed spline, also over the end of its period.
static TopoDS_Face grownBarrel(const occ::handle<Geom_BSplineSurface> &basis, const HS &s, double radius, double grown, double u1, double u2, double v1, double v2) {
  BRep_Builder B; TopoDS_Face f; B.MakeFace(f, s, 1e-7); TopoDS_Wire wire; B.MakeWire(wire); const TopLoc_Location home; TopoDS_Vertex corner[2][2];
  auto round = [&](double v) { HC c = basis->VIso(v); gp_Trsf t; const gp_Pnt middle(0, 0, basis->Value(u1, v).Z()); t.SetScale(middle, (radius + grown) / radius); c->Transform(t); return c; };
  const HC low = round(v1), high = round(v2);
  for (int j = 0; j < 2; ++j) { const HC &c = j ? high : low; B.MakeVertex(corner[0][j], c->Value(u1), 1e-7); B.MakeVertex(corner[1][j], c->Value(u2), 1e-7); }
  auto add = [&](TopoDS_Edge &e, gp_Pnt2d o, gp_Dir2d d, double a, double b, const TopoDS_Vertex &p, const TopoDS_Vertex &q, bool turned) {
    B.UpdateEdge(e, new Geom2d_Line(o, d), s, home, 1e-7); B.Range(e, a, b); B.Add(e, p.Oriented(TopAbs_FORWARD)); B.Add(e, q.Oriented(TopAbs_REVERSED)); B.SameParameter(e, true); B.SameRange(e, true); B.Add(wire, turned ? e.Reversed() : TopoDS_Shape(e)); };
  for (int j = 0; j < 2; ++j) { TopoDS_Edge e; B.MakeEdge(e, j ? high : low, 1e-7); add(e, gp_Pnt2d(0, j ? v2 : v1), gp_Dir2d(1, 0), u1, u2, corner[0][j], corner[1][j], j == 1); }
  for (int i = 0; i < 2; ++i) { TopoDS_Edge e; const gp_Pnt p = BRep_Tool::Pnt(corner[i][0]), q = BRep_Tool::Pnt(corner[i][1]);
    B.MakeEdge(e, new Geom_Line(p.Translated(gp_Vec(p, q) * (-v1 / (v2 - v1))), gp_Dir(gp_Vec(p, q))), 1e-7); add(e, gp_Pnt2d(i ? u2 : u1, 0), gp_Dir2d(0, 1), v1, v2, corner[i][0], corner[i][1], i == 0); }
  wire.Closed(true); B.Add(f, wire); return f;
}

int main() {
  gpo::Writer w("bench_prisms"); Rng r(0x9121);
  const int KINDS = 11;
  for (int i = 0; i < 880; ++i) {
    const int kind = i % KINDS; std::string js;
    try {
      HS s; double u1, u2, v1, v2; gp_Dir d(r.uniform(-0.3, 0.3), r.uniform(-0.3, 0.3), 1); const double length = r.uniform(0.3, 5);
      auto part = [&](double a, double b, double &x, double &y) { x = a, y = b; if (r.next() % 2) { x = a + (b - a) * r.uniform(0, 0.4); y = b - (b - a) * r.uniform(0, 0.4); } };
      double a, b, c, e;
      // Round about the z axis: a patch about the end of the period, drawn out sideways.
      auto over = [&] { const double half = r.uniform(0.3, 1.1); u1 = 2 * M_PI - half; u2 = 2 * M_PI + half * r.uniform(0.3, 1); d = gp_Dir(1, r.uniform(-0.1, 0.1), r.uniform(-0.1, 0.1)); };
      const double radius = kind == 10 ? 50 : 5;
      const HS barrel = new Geom_RectangularTrimmedSurface(new Geom_CylindricalSurface(HOME, radius), 0., 2 * M_PI, 0., 2 * radius);
      occ::handle<Geom_BSplineSurface> tube; const double grown = r.uniform(-1, 2);
      switch (kind) {
        case 0: case 1: s = hills(r, kind == 0); break;
        case 2: s = new Geom_OffsetSurface(hills(r, r.next() % 2), r.uniform(-0.3, 0.3)); break;
        case 3: s = new Geom_SurfaceOfLinearExtrusion(wave(r), gp_Dir(r.uniform(-0.3, 0.3), 1, r.uniform(-0.2, 0.2))); break;
        case 4: s = new Geom_SurfaceOfRevolution(wave(r), gp::OX()); break;
        case 5: s = GeomConvert::SurfaceToBSplineSurface(barrel); break;
        case 6: case 10: tube = GeomConvert::SurfaceToBSplineSurface(barrel); s = new Geom_OffsetSurface(tube, grown); break;
        case 7: s = new Geom_OffsetSurface(new Geom_SurfaceOfLinearExtrusion(wave(r), gp_Dir(0, 1, 0)), r.uniform(-0.2, 0.2)); break;
        case 8: s = new Geom_SurfaceOfLinearExtrusion(new Geom_Ellipse(HOME, 6, 4), gp_Dir(0, 0, 1)); break;
        default: s = GeomConvert::SurfaceToBSplineSurface(new Geom_ToroidalSurface(HOME, 8, 2)); break;
      }
      s->Bounds(a, b, c, e);
      if (Precision::IsInfinite(c)) c = 0, e = r.uniform(2, 15);
      part(a, b, u1, u2); part(c, e, v1, v2);
      if (kind == 4) { u1 = r.uniform(-1, -0.2); u2 = r.uniform(0.2, 1); d = gp_Dir(r.uniform(-0.1, 0.1), r.uniform(-0.1, 0.1), 1); }
      if (kind == 5 || kind == 6 || kind == 8 || kind == 10) over();
      if (kind == 9) { over(); v1 = 2 * M_PI - r.uniform(0.2, 0.9); v2 = 2 * M_PI + r.uniform(0.2, 0.9); }
      // Only where the face looks along d everywhere: then the solid does not run through itself.
      double sum = 0, least = 1e9, most = -1e9;
      const bool closed = kind == 5 || kind == 6 || kind == 9 || kind == 10;
      const auto xs = places(u1, u2, closed ? 100 : 6), ys = places(v1, v2, kind == 9 ? 100 : kind == 10 ? 1 : 6);
      for (auto [x, wx] : xs) for (auto [y, wy] : ys) {
        gp_Pnt q; gp_Vec su, sv; s->D1(x, y, q, su, sv);
        const gp_Vec n = su.Crossed(sv); const double f = n.Dot(gp_Vec(d)); sum += f * wx * wy; least = std::min(least, f / n.Magnitude()); most = std::max(most, f / n.Magnitude()); }
      if (!(least > 0.2 || most < -0.2)) continue;
      TopoDS_Shape f = kind == 6 || kind == 10 ? grownBarrel(tube, s, radius, grown, u1, u2, v1, v2) : BRepBuilderAPI_MakeFace(s, u1, u2, v1, v2, 1e-7).Face();
      TopoDS_Shape solid = BRepPrimAPI_MakePrism(f, gp_Vec(d) * length).Shape();
      gp_Trsf t; if (r.next() % 2) t.SetRotation(gp_Ax1(gp_Pnt(r.uniform(-9, 9), 1, 2), gp_Dir(r.uniform(-1, 1), 1, r.uniform(-1, 1))), r.uniform(-3, 3));
      if (r.next() % 4 == 0) { gp_Trsf q; q.SetMirror(gp_Ax2(gp_Pnt(1, 2, 3), gp_Dir(1, r.uniform(-1, 1), 0))); t.Multiply(q); }
      solid = BRepBuilderAPI_Transform(solid, t, true).Shape();
      std::ostringstream os; BRepTools::Write(solid, os, false, false, TopTools_FormatVersion_CURRENT);
      TopoDS_Shape S; std::istringstream is(os.str()); BRep_Builder B; BRepTools::Read(S, is, B);
      GProp_GProps g, fine; BRepGProp::VolumeProperties(S, g); BRepGProp::VolumeProperties(S, fine, 1e-6);
      js = "{\"kind\":" + std::to_string(kind) + ",\"brep\":" + lines(os.str()) + ",\"volume\":" + oracle::num(g.Mass()) + ",\"fine\":" + oracle::num(fine.Mass()) + ",\"right\":" + oracle::num(std::fabs(sum) * length);
      V in, out; std::string said;
      BRepClass3d_SolidClassifier k(S);
      for (int q = 0; q < 40; ++q) {
        const bool inside = q < 24; const double x = r.uniform(0.02, 0.98), y = r.uniform(0.02, 0.98);
        // On the big barrel all points lie close to its bulge, at the end of the period.
        const bool close = kind == 10; const double hair = r.uniform(0.003, 0.1);
        const double h = close ? inside ? hair : -hair : inside ? length * r.uniform(0.03, 0.97) : q % 2 ? -length * r.uniform(0.03, 0.3) : length * r.uniform(1.03, 1.3);
        const gp_Pnt p = s->Value(close ? 2 * M_PI + r.uniform(-0.05, 0.05) : u1 + (u2 - u1) * x, v1 + (v2 - v1) * y).Translated(gp_Vec(d) * h).Transformed(t);
        put(inside ? in : out, p); k.Perform(p, 1e-7); said += k.State() == TopAbs_IN ? 'i' : k.State() == TopAbs_OUT ? 'o' : k.State() == TopAbs_ON ? 'n' : '?';
      }
      js += ",\"in\":" + oracle::arr(in) + ",\"out\":" + oracle::arr(out) + ",\"occt\":" + oracle::str(said) + "}";
    } catch (const Standard_Failure &) { continue; }
    w.out.case_(js); w.counts[std::to_string(kind)]++;
  }
}
