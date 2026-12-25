// BRepBndLib::Add and BRepGProp::SurfaceProperties on faces of free-form, swept, offset, trimmed and elementary
// surfaces: splines with and without weights and periods, extrusions and revolutions of every kind of curve (trimmed
// twice and offset too), offsets of all of them, parts of the parameter range (also over the end of a period), moved,
// mirrored and scaled. "brep" is the face, "r" the raw box, "area" its area, "p" points on the face.
#include "bnd_common.hxx"
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <GProp_GProps.hxx>
#include <GeomConvert.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_Line.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Parabola.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <sstream>

using namespace bndo;
using HC = occ::handle<Geom_Curve>;
using HS = occ::handle<Geom_Surface>;

static std::string lines(const std::string &s) {
  std::string o;
  for (char c : s) { if (c == '\n') o += "\\n"; else o += c; }
  return oracle::str(o);
}
static double size = 1;  // of the whole case
static gp_Pnt pt(Rng &r, double s = 10) { return gp_Pnt(size * r.uniform(-s, s), size * r.uniform(-s, s), size * r.uniform(-s, s)); }
static double len(Rng &r, double a, double b) { return size * r.uniform(a, b); }
static gp_Ax2 ax(Rng &r) {
  gp_Dir n = bdir(r), x;
  do x = bdir(r); while (n.IsParallel(x, 1e-3));
  return gp_Ax2(pt(r), n, x);
}
static HC curve(Rng &r, int depth = 0) {
  switch (r.next() % (depth ? 9 : 11)) {
    case 0: return new Geom_TrimmedCurve(new Geom_Line(pt(r), bdir(r)), r.uniform(-3, 0), r.uniform(1, 4));
    case 1: return new Geom_Circle(ax(r), len(r, 0.2, 9));
    case 2: { double a = len(r, 0.5, 9); return new Geom_Ellipse(ax(r), a, a * r.uniform(0.1, 1)); }
    case 3: { HC c = r.next() % 2 ? HC(new Geom_Parabola(ax(r), len(r, 0.2, 4))) : HC(new Geom_Hyperbola(ax(r), len(r, 0.5, 4), len(r, 0.5, 4))); return new Geom_TrimmedCurve(c, r.uniform(-1.5, 0), r.uniform(0.2, 1.5)); }
    case 4: case 5: {
      int n = 2 + r.next() % 6; NCollection_Array1<gp_Pnt> p(1, n); NCollection_Array1<double> w(1, n);
      for (int i = 1; i <= n; ++i) p(i) = pt(r), w(i) = r.uniform(0.3, 3);
      return r.next() % 2 ? new Geom_BezierCurve(p) : new Geom_BezierCurve(p, w);
    }
    case 6: case 7: case 8: {
      const bool periodic = r.next() % 3 == 0; const int d = 1 + r.next() % 5, spans = (periodic ? d + 2 : 1) + r.next() % 5;
      NCollection_Array1<double> k(1, spans + 1); NCollection_Array1<int> m(1, spans + 1); int sum = 0;
      for (int i = 1; i <= spans + 1; ++i) k(i) = i == 1 ? r.uniform(-2, 2) : k(i - 1) + r.uniform(0.2, 2), m(i) = i > 1 && i <= spans && d > 1 ? 1 + r.next() % (d - 1) : 1;
      if (!periodic) m(1) = m(spans + 1) = d + 1;
      for (int i = 1; i <= spans + 1; ++i) sum += m(i);
      const int n = periodic ? sum - m(1) : sum - d - 1;
      NCollection_Array1<gp_Pnt> p(1, n); NCollection_Array1<double> w(1, n);
      for (int i = 1; i <= n; ++i) p(i) = pt(r), w(i) = r.uniform(0.3, 3);
      return r.next() % 2 ? new Geom_BSplineCurve(p, k, m, d, periodic) : new Geom_BSplineCurve(p, w, k, m, d, periodic);
    }
    case 9: { HC c = curve(r, 1); double f = c->FirstParameter(), l = c->LastParameter(), a = f + (l - f) * r.uniform(0, 0.4), b = f + (l - f) * r.uniform(0.6, 1); HC t = new Geom_TrimmedCurve(c, a, b); return t; }
    default: { HC c = curve(r, 1); if (!c->IsCN(1)) return c; return new Geom_OffsetCurve(c, len(r, -0.5, 0.5), bdir(r)); }
  }
}
static HS surface(Rng &r, int kind) {
  switch (kind) {
    case 0: {
      int nu = 2 + r.next() % 5, nv = 2 + r.next() % 5; NCollection_Array2<gp_Pnt> p(1, nu, 1, nv); NCollection_Array2<double> w(1, nu, 1, nv);
      for (int i = 1; i <= nu; ++i) for (int j = 1; j <= nv; ++j) p(i, j) = pt(r), w(i, j) = r.uniform(0.3, 3);
      return r.next() % 2 ? new Geom_BezierSurface(p) : new Geom_BezierSurface(p, w);
    }
    case 1: { HC c = curve(r); return new Geom_SurfaceOfLinearExtrusion(c, bdir(r)); }
    case 2: { HC c = curve(r); return new Geom_SurfaceOfRevolution(c, gp_Ax1(pt(r), bdir(r))); }
    case 3: {  // a spline, closed ones with a period
      HS s;
      switch (r.next() % 5) {
        case 0: s = new Geom_CylindricalSurface(ax(r), len(r, 0.5, 9)); s = new Geom_RectangularTrimmedSurface(s, 0, 2 * M_PI, 0, len(r, 1, 9)); break;
        case 1: s = new Geom_ToroidalSurface(ax(r), len(r, 5, 9), len(r, 0.5, 4)); break;
        case 2: s = new Geom_SphericalSurface(ax(r), len(r, 1, 9)); break;
        case 3: { HC c = curve(r); s = new Geom_SurfaceOfRevolution(c, gp_Ax1(pt(r), bdir(r))); break; }
        default: { HC c = curve(r); s = new Geom_RectangularTrimmedSurface(new Geom_SurfaceOfLinearExtrusion(c, bdir(r)), 0, len(r, 1, 9), false, true); }
      }
      return GeomConvert::SurfaceToBSplineSurface(s);
    }
    case 4: {  // a spline of its own
      auto way = [&](NCollection_Array1<double> *&k, NCollection_Array1<int> *&m, int &d, bool &periodic, int &n) {
        periodic = r.next() % 3 == 0; d = 1 + r.next() % 4; const int spans = (periodic ? d + 2 : 1) + r.next() % 4; int sum = 0;
        k = new NCollection_Array1<double>(1, spans + 1); m = new NCollection_Array1<int>(1, spans + 1);
        for (int i = 1; i <= spans + 1; ++i) (*k)(i) = i == 1 ? r.uniform(-2, 2) : (*k)(i - 1) + r.uniform(0.2, 2), (*m)(i) = i > 1 && i <= spans && d > 1 ? 1 + r.next() % (d - 1) : 1;
        if (!periodic) (*m)(1) = (*m)(spans + 1) = d + 1;
        for (int i = 1; i <= spans + 1; ++i) sum += (*m)(i);
        n = periodic ? sum - (*m)(1) : sum - d - 1; };
      NCollection_Array1<double> *ku, *kv; NCollection_Array1<int> *mu, *mv; int du, dv, nu, nv; bool pu, pv; way(ku, mu, du, pu, nu); way(kv, mv, dv, pv, nv);
      NCollection_Array2<gp_Pnt> p(1, nu, 1, nv); NCollection_Array2<double> w(1, nu, 1, nv);
      for (int i = 1; i <= nu; ++i) for (int j = 1; j <= nv; ++j) p(i, j) = pt(r), w(i, j) = r.uniform(0.3, 3);
      return r.next() % 2 ? new Geom_BSplineSurface(p, *ku, *kv, *mu, *mv, du, dv, pu, pv) : new Geom_BSplineSurface(p, w, *ku, *kv, *mu, *mv, du, dv, pu, pv);
    }
    case 5: { HS s = surface(r, r.next() % 5); if (!s->IsCNu(1) || !s->IsCNv(1)) return s; return new Geom_OffsetSurface(s, len(r, -0.8, 0.8)); }
    case 6: {
      switch (r.next() % 5) {
        case 0: return new Geom_Plane(ax(r));
        case 1: return new Geom_CylindricalSurface(ax(r), len(r, 0.2, 9));
        case 2: return new Geom_ConicalSurface(ax(r), r.uniform(0.1, 1.3), len(r, 0, 5));
        case 3: return new Geom_SphericalSurface(ax(r), len(r, 0.2, 9));
        default: { double a = len(r, 0.5, 9); return new Geom_ToroidalSurface(ax(r), a, a * r.uniform(0.05, 1.5)); }
      }
    }
    default: {
      HS s = surface(r, r.next() % 7); double a, b, c, d; s->Bounds(a, b, c, d);
      auto finite = [&](double &x, double &y) { if (Precision::IsInfinite(x)) x = len(r, -5, 0); if (Precision::IsInfinite(y)) y = x + len(r, 1, 9); };
      finite(a, b); finite(c, d);
      double u = b - a, v = d - c; s = new Geom_RectangularTrimmedSurface(s, a + u * r.uniform(0, 0.3), b - u * r.uniform(0, 0.3), c + v * r.uniform(0, 0.3), d - v * r.uniform(0, 0.3));
      return r.next() % 3 ? s : HS(new Geom_OffsetSurface(s, len(r, -0.5, 0.5)));
    }
  }
}
static TopoDS_Face face(Rng &r, int kind) {
  HS s = surface(r, kind); double a, b, c, d; s->Bounds(a, b, c, d);
  auto range = [&](double &x, double &y, bool periodic) {
    if (Precision::IsInfinite(x)) x = len(r, -5, 0);
    if (Precision::IsInfinite(y)) y = x + len(r, 1, 9);
    const double w = y - x;
    switch (r.next() % 3) {
      case 0: break;
      case 1: { const double q = x + w * r.uniform(0, 0.5); y = q + w * r.uniform(0.05, 0.5); x = q; break; }
      default: if (periodic) { const double q = x + w * r.uniform(0.2, 0.9); y = q + w * r.uniform(0.2, 0.95); x = q; } } };
  range(a, b, s->IsUPeriodic()); range(c, d, s->IsVPeriodic());
  BRepBuilderAPI_MakeFace m(s, a, b, c, d, 1e-7);
  if (!m.IsDone()) throw Standard_Failure("face");
  TopoDS_Shape f = m.Face(); gp_Trsf t;
  switch (r.next() % 6) {
    case 0: t.SetRotation(gp_Ax1(pt(r), bdir(r)), r.uniform(-3, 3)); f = f.Moved(TopLoc_Location(t)); break;
    case 1: t.SetTranslation(gp_Vec(pt(r).XYZ())); f = f.Moved(TopLoc_Location(t)); break;
    case 2: t.SetMirror(ax(r)); f = BRepBuilderAPI_Transform(f, t, true).Shape(); break;
    case 3: t.SetScale(pt(r), r.uniform(0.2, 4)); f = BRepBuilderAPI_Transform(f, t, true).Shape(); break;
    default: break;
  }
  if (r.next() % 3 == 0) f.Reverse();
  return TopoDS::Face(f);
}

int main() {
  gpo::Writer w("bnd_faces"); Rng r(0xFACE5);
  for (int i = 0; i < 4000; ++i) {
    size = i % 10 == 8 ? 1e-2 : i % 10 == 9 ? 1e3 : 1; std::string text; TopoDS_Shape S; bool made = false;
    const int kind = i % 8;
    try {
      std::ostringstream os; BRepTools::Write(face(r, kind), os, false, false, TopTools_FormatVersion_CURRENT); text = os.str();
      std::istringstream is(text); BRep_Builder B; BRepTools::Read(S, is, B); made = !S.IsNull();
    } catch (const Standard_Failure &) {}
    if (!made) continue;
    std::string js = "{\"kind\":" + std::to_string(kind) + ",\"brep\":" + lines(text);
    Bnd_Box b; V o, a, p; bool points = true;
    try { BRepBndLib::Add(S, b); raw(o, b); js += ",\"r\":" + oracle::arr(o); } catch (const Standard_Failure &) { js += ",\"e\":1"; }
    try { GProp_GProps g; BRepGProp::SurfaceProperties(S, g); GProp_GProps q; BRepGProp::VolumeProperties(S, q); a = {g.Mass(), g.CentreOfMass().X(), q.Mass()}; js += ",\"area\":" + oracle::arr(a); } catch (const Standard_Failure &) { js += ",\"area_e\":1"; }
    try {
      BRepAdaptor_Surface f(TopoDS::Face(S)); const double u = f.FirstUParameter(), v = f.FirstVParameter(), du = f.LastUParameter() - u, dv = f.LastVParameter() - v;
      for (int k = 0; k < 60; ++k) { gp_Pnt q = f.Value(u + du * (k < 4 ? k & 1 : r.uniform(0, 1)), v + dv * (k < 4 ? k >> 1 : r.uniform(0, 1))); put(p, q); }
    } catch (const Standard_Failure &) { points = false; }
    if (points) js += ",\"p\":" + oracle::arr(p);
    w.out.case_(js + "}"); w.counts[std::to_string(kind)]++;
  }
}
