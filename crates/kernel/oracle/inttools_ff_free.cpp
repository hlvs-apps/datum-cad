// IntTools_FaceFace on random pairs of free faces: waves, walls over a spline, ruled and twisted walls, each with
// another one, with a face on the very same surface, and with planes, cylinders, cones, balls and rings.
//   inttools_ff_free [count]
// A case: "f1", "f2" (.brep texts), "fuzz"; "error", or "tangent", "points" (x y z tolerance) and "curves", each with
// "tol" (tolerance, tangential tolerance), "c" (3D), "p1", "p2" (2D): "spline" [degree, periodic, knots, multiplicities,
// poles, weights] as one list with the sizes before it, or null where the curve is no spline.
#include "oracle.hxx"
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <GeomConvert.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <IntTools_Curve.hxx>
#include <IntTools_FaceFace.hxx>
#include <IntTools_PntOn2Faces.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS.hxx>
#include <sstream>

using std::string;
using std::vector;
using Surface = occ::handle<Geom_Surface>;

static oracle::Rng r(4711);
static double u(double a, double b) { return r.uniform(a, b); }
static int below(int n) { return int(r.next() % n); }

// The text of the face, for the answer. The face becomes what the text says, which has fewer digits here and there.
static string text(TopoDS_Face& f) {
  std::stringstream o;
  BRepTools::Write(f, o);
  string t;
  for (char c : o.str()) t += c == '\n' ? string("\\n") : string(1, c);
  TopoDS_Shape back;
  BRepTools::Read(back, o, BRep_Builder());
  f = TopoDS::Face(back);
  return "\"" + t + "\"";
}

static void clamp(int poles, int degree, NCollection_Array1<double>& k, NCollection_Array1<int>& m) {
  const int n = poles - degree + 1;
  k.Resize(1, n, false);
  m.Resize(1, n, false);
  for (int i = 1; i <= n; ++i) { k(i) = i - 1 + ((i > 1 && i < n) ? u(-0.3, 0.3) : 0); m(i) = i == 1 || i == n ? degree + 1 : 1; }
}

static Surface spline(const NCollection_Array2<gp_Pnt>& p, int du, int dv) {
  NCollection_Array1<double> ku(1, 1), kv(1, 1);
  NCollection_Array1<int> mu(1, 1), mv(1, 1);
  clamp(p.ColLength(), du, ku, mu);
  clamp(p.RowLength(), dv, kv, mv);
  return new Geom_BSplineSurface(p, ku, kv, mu, mv, du, dv);
}

// About the origin, some 10 across.
static Surface free_surface() {
  const int kind = below(4), nu = kind ? 2 : 4 + below(4), nv = 5 + below(8), dv = 2 + below(kind == 3 ? 9 : 2);
  const int poles = std::max(nv, dv + 1);
  NCollection_Array2<gp_Pnt> p(1, nu, 1, poles);
  const double wave = u(0.3, 3), turn = kind == 2 ? u(-0.8, 0.8) : 0, height = u(4, 10);
  for (int j = 1; j <= poles; ++j) {
    const double y = 12. * (j - 1) / (poles - 1) - 6, z = wave * u(-1, 1);
    for (int i = 1; i <= nu; ++i) {
      if (!kind) { p(i, j) = gp_Pnt(12. * (i - 1) / (nu - 1) - 6, y, wave * u(-1, 1)); continue; }
      const double t = height * (i - 1.5), a = turn * (i - 1.5);
      p(i, j) = gp_Pnt(z * cos(a) - y * sin(a), z * sin(a) + y * cos(a), t);
    }
  }
  return spline(p, kind ? 1 : 3, dv);
}

// A wall over a curve that crosses itself.
static Surface loop_surface() {
  const int poles = 9;
  NCollection_Array2<gp_Pnt> p(1, 2, 1, poles);
  for (int j = 1; j <= poles; ++j) {
    const double a = -0.75 * M_PI + 1.5 * M_PI * (j - 1) / (poles - 1), d = u(4, 6);
    for (int i = 1; i <= 2; ++i) p(i, j) = gp_Pnt(d * sin(a) + (i - 1.5) * u(-0.4, 0.4), d * sin(2 * a), 8 * (i - 1.5));
  }
  return spline(p, 1, 3);
}

static gp_Trsf place(double far) {
  gp_Trsf t, s;
  t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(u(-1, 1), u(-1, 1), u(0.1, 1))), u(-3, 3));
  s.SetTranslation(gp_Vec(u(-far, far), u(-far, far), u(-far, far)));
  return s * t;
}

static TopoDS_Face face(const Surface& s, bool part) {
  double u1, u2, v1, v2;
  s->Bounds(u1, u2, v1, v2);
  if (Precision::IsInfinite(u1)) { u1 = -6; u2 = 6; }
  if (Precision::IsInfinite(v1)) { v1 = -6; v2 = 6; }
  if (part) {
    const double a = u(0, 0.45), b = u(0.55, 1), c = u(0, 0.45), d = u(0.55, 1), du = u2 - u1, dv = v2 - v1;
    return BRepBuilderAPI_MakeFace(s, u1 + a * du, u1 + b * du, v1 + c * dv, v1 + d * dv, 1e-7).Face();
  }
  return BRepBuilderAPI_MakeFace(s, u1, u2, v1, v2, 1e-7).Face();
}

static Surface named() {
  const gp_Ax3 a;
  switch (below(5)) {
    case 0: return new Geom_Plane(a);
    case 1: return new Geom_CylindricalSurface(a, u(1, 5));
    case 2: return new Geom_ConicalSurface(a, u(0.1, 0.6), u(4, 5));
    case 3: return new Geom_SphericalSurface(a, u(2, 6));
    default: return new Geom_ToroidalSurface(a, u(3, 5), u(0.5, 2));
  }
}

template <class C> static string curve(const occ::handle<C>& c, bool flat) {
  if (c.IsNull()) return "null";
  vector<double> v;
  auto add = [&](auto q) {
    if (q.IsNull()) return false;
    v = {double(q->Degree()), double(q->IsPeriodic()), double(q->NbKnots()), double(q->NbPoles())};
    for (int i = 1; i <= q->NbKnots(); ++i) { v.push_back(q->Knot(i)); v.push_back(q->Multiplicity(i)); }
    for (int i = 1; i <= q->NbPoles(); ++i) {
      for (int k = 1; k <= (flat ? 2 : 3); ++k) v.push_back(q->Pole(i).Coord(k));
      v.push_back(q->Weight(i));
    }
    return true;
  };
  if constexpr (std::is_same_v<C, Geom_Curve>) { if (!add(occ::down_cast<Geom_BSplineCurve>(c))) return "\"" + string(c->DynamicType()->Name()) + "\""; }
  else if (!add(occ::down_cast<Geom2d_BSplineCurve>(c))) return "\"" + string(c->DynamicType()->Name()) + "\"";
  return oracle::arr(v);
}

static string one() {
  TopoDS_Face f[2];
  const int kind = below(10);
  if (kind < 2) {
    const Surface s = loop_surface();
    double a, b, c, d;
    s->Bounds(a, b, c, d);
    const double m = c + (d - c) * u(0.35, 0.65);
    f[0] = BRepBuilderAPI_MakeFace(s, a, b, c, m, 1e-7).Face();
    f[1] = BRepBuilderAPI_MakeFace(s, a, b, m, d, 1e-7).Face();
  } else {
    const bool parts = below(2);
    f[0] = face(free_surface(), parts);
    Surface s = kind < 7 ? free_surface() : named();
    s->Transform(place(3));
    f[1] = face(s, parts);
  }
  if (below(2)) std::swap(f[0], f[1]);
  const double fuzz = below(3) ? 0 : u(1e-6, 1e-4);
  string j = "{\"f1\":" + text(f[0]) + ",\"f2\":" + text(f[1]) + ",\"fuzz\":" + oracle::num(fuzz);
  auto run = [&] {
    IntTools_FaceFace ff;
    ff.SetParameters(true, true, true, 1e-7);
    ff.SetFuzzyValue(fuzz);
    ff.Perform(f[0], f[1]);
    if (!ff.IsDone()) return string(",\"error\":\"not done\"");
    string s = ",\"tangent\":" + string(ff.TangentFaces() ? "true" : "false") + ",\"points\":[";
    for (int i = 1; i <= ff.Points().Length(); ++i) {
      const gp_Pnt p = ff.Points()(i).P1().Pnt();
      s += (i > 1 ? "," : "") + oracle::arr({p.X(), p.Y(), p.Z()});
    }
    s += "],\"curves\":[";
    for (int i = 1; i <= ff.Lines().Length(); ++i) {
      const IntTools_Curve& c = ff.Lines()(i);
      s += string(i > 1 ? "," : "") + "{\"tol\":" + oracle::arr({c.Tolerance(), c.TangentialTolerance()}) + ",\"c\":" + curve(c.Curve(), false)
           + ",\"p1\":" + curve(c.FirstCurve2d(), true) + ",\"p2\":" + curve(c.SecondCurve2d(), true) + "}";
    }
    return s + "]";
  };
  if (oracle::tooSlow([&] { run(); }, 10)) return "";
  try { j += run(); } catch (const Standard_Failure& e) { j += ",\"error\":\"" + string(e.what()) + "\""; }
  return j + "}";
}

int main(int argc, char** argv) {
  oracle::Out out;
  out.begin("inttools_ff_free");
  for (int i = 0, n = argc > 1 ? atoi(argv[1]) : 12; i < n; ++i) {
    const string j = one();
    if (!j.empty()) out.case_(j);
  }
  out.end();
}
