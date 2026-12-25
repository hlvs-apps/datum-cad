// What GeomToStep makes of curves, surfaces, placements and transformations, as the text of a file.
// {"input":BREP,"unit":UNIT,"output":[TEXT or null for each part of the input]}. An edge stands for its curve in space, a
// face with a surface for that surface, a face with one wire for the curve in the plane of the only edge, a vertex for the
// transformation of its location and for some axes and lines that it moves.
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GeomConvert.hxx>
#include <GeomToStep_MakeAxis1Placement.hxx>
#include <GeomToStep_MakeAxis2Placement2d.hxx>
#include <GeomToStep_MakeAxis2Placement3d.hxx>
#include <GeomToStep_MakeCartesianTransformationOperator.hxx>
#include <GeomToStep_MakeCurve.hxx>
#include <GeomToStep_MakePolyline.hxx>
#include <GeomToStep_MakeSurface.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2d_Hyperbola.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_OffsetCurve.hxx>
#include <Geom2d_Parabola.hxx>
#include <Geom2d_TrimmedCurve.hxx>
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
#include <STEPControl_Reader.hxx>
#include <STEPEdit.hxx>
#include <StepData_Factors.hxx>
#include <StepData_Protocol.hxx>
#include <StepData_StepModel.hxx>
#include <StepData_StepWriter.hxx>
#include <StepGeom_Axis1Placement.hxx>
#include <StepGeom_Axis2Placement2d.hxx>
#include <StepGeom_Axis2Placement3d.hxx>
#include <StepGeom_CartesianTransformationOperator3d.hxx>
#include <StepGeom_Curve.hxx>
#include <StepGeom_Polyline.hxx>
#include <StepGeom_Surface.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>

#include "heal_common.hxx"
#include "step_common.hxx"

static oracle::Rng R(20261225);
static double u(double a, double b) { return R.uniform(a, b); }
static int pick(int n) { return int(R.next() % n); }
static gp_Pnt pnt() { return gp_Pnt(u(-50, 50), u(-50, 50), u(-50, 50)); }
static gp_Pnt2d pnt2d() { return gp_Pnt2d(u(-50, 50), u(-50, 50)); }
static gp_Dir dir() { return pick(3) == 0 ? gp_Dir(gp_Dir::D(pick(6))) : gp_Dir(u(-1, 1), u(-1, 1), u(-1, 1)); }
static gp_Dir2d dir2d() { return gp_Dir2d(u(-1, 1), u(-1, 1)); }
static gp_Ax2 ax2() { return gp_Ax2(pnt(), dir()); }
static gp_Ax22d ax22d() { return gp_Ax22d(pnt2d(), dir2d(), pick(2) == 0); }
static gp_Ax3 ax3() {
  gp_Ax3 a(ax2());
  if (pick(3) == 0) a.YReverse();
  return a;
}

// Knots from 0 on for `poles` poles, or for a closed curve with that many.
static void knots(int poles, int degree, bool periodic, int kind, NCollection_Array1<double> &k, NCollection_Array1<int> &m) {
  std::vector<double> kv;
  std::vector<int> mv;
  double at = u(-2, 2);
  auto add = [&](int mult) {
    kv.push_back(at);
    mv.push_back(mult);
    at += kind == 0 ? u(0.1, 3) : 1;
  };
  if (periodic) {
    const int first = kind == 0 ? 1 + pick(degree) : 1;
    add(first);
    for (int left = poles - first; left > 0;) {
      const int mult = kind == 0 ? std::min(left, 1 + pick(degree)) : 1;
      add(mult);
      left -= mult;
    }
    add(first);
  } else {
    const int end = kind == 2 ? 1 : degree + 1;
    int left = poles + degree + 1 - 2 * end;
    add(end);
    while (left > 0) {
      const int mult = kind == 3 ? std::min(left, degree) : kind == 0 ? std::min(left, 1 + pick(degree)) : 1;
      add(mult);
      left -= mult;
    }
    add(end);
  }
  k.Resize(1, int(kv.size()), false);
  m.Resize(1, int(kv.size()), false);
  for (int i = 0; i < int(kv.size()); ++i) k(i + 1) = kv[i], m(i + 1) = mv[i];
}

template <class C, class P, class F> static occ::handle<C> spline(F point) {
  const int degree = 1 + pick(5);
  const bool periodic = pick(3) == 0;
  const int kind = pick(4);
  const int nb = degree + 1 + pick(6);
  NCollection_Array1<double> k(1, 1);
  NCollection_Array1<int> m(1, 1);
  knots(nb, degree, periodic, kind, k, m);
  NCollection_Array1<P> p(1, nb);
  NCollection_Array1<double> w(1, nb);
  for (int i = 1; i <= nb; ++i) p(i) = point(), w(i) = u(0.2, 3);
  if (!periodic && pick(4) == 0) p(nb) = p(1);
  if (pick(2) == 0) return new C(p, k, m, degree, periodic);
  return new C(p, w, k, m, degree, periodic);
}

static occ::handle<Geom_Curve> curve(int kind);
static occ::handle<Geom_Curve> trimmed(const occ::handle<Geom_Curve> &c) {
  double a = c->FirstParameter(), b = c->LastParameter();
  if (Precision::IsInfinite(a)) a = -3, b = 4;
  const double f = a + (b - a) * u(0, 0.4), l = a + (b - a) * u(0.5, 1);
  return new Geom_TrimmedCurve(c, f, l);
}
static occ::handle<Geom_Curve> curve(int kind) {
  switch (kind) {
    case 0: return new Geom_Line(pnt(), dir());
    case 1: return new Geom_Circle(ax2(), u(0.1, 40));
    case 2: { const double a = u(1, 40); return new Geom_Ellipse(ax2(), a, a * u(0.1, 1)); }
    case 3: return new Geom_Hyperbola(ax2(), u(1, 40), u(1, 40));
    case 4: return new Geom_Parabola(ax2(), u(1, 40));
    case 5: {
      const int nb = 2 + pick(6);
      NCollection_Array1<gp_Pnt> p(1, nb);
      NCollection_Array1<double> w(1, nb);
      for (int i = 1; i <= nb; ++i) p(i) = pnt(), w(i) = u(0.2, 3);
      return pick(2) == 0 ? new Geom_BezierCurve(p) : new Geom_BezierCurve(p, w);
    }
    case 6: return spline<Geom_BSplineCurve, gp_Pnt>(pnt);
    case 7: return trimmed(curve(pick(7)));
    default: return new Geom_OffsetCurve(curve(1 + pick(3)), u(-3, 3), dir());
  }
}
static occ::handle<Geom2d_Curve> curve2d(int kind) {
  switch (kind) {
    case 0: return new Geom2d_Line(pnt2d(), dir2d());
    case 1: return new Geom2d_Circle(ax22d(), u(0.1, 40));
    case 2: { const double a = u(1, 40); return new Geom2d_Ellipse(ax22d(), a, a * u(0.1, 1)); }
    case 3: return new Geom2d_Hyperbola(ax22d(), u(1, 40), u(1, 40));
    case 4: return new Geom2d_Parabola(ax22d(), u(1, 40));
    case 5: {
      const int nb = 2 + pick(6);
      NCollection_Array1<gp_Pnt2d> p(1, nb);
      NCollection_Array1<double> w(1, nb);
      for (int i = 1; i <= nb; ++i) p(i) = pnt2d(), w(i) = u(0.2, 3);
      return pick(2) == 0 ? new Geom2d_BezierCurve(p) : new Geom2d_BezierCurve(p, w);
    }
    case 6: return spline<Geom2d_BSplineCurve, gp_Pnt2d>(pnt2d);
    case 7: return new Geom2d_TrimmedCurve(curve2d(pick(5)), 0.25, 1.5);
    default: return new Geom2d_OffsetCurve(curve2d(1 + pick(3)), u(-3, 3));
  }
}
static occ::handle<Geom_BSplineSurface> spline_surface() {
  const int du = 1 + pick(4), dv = 1 + pick(4), nu = du + 1 + pick(4), nv = dv + 1 + pick(4);
  const bool pu = pick(3) == 0, pv = pick(3) == 0;
  NCollection_Array1<double> ku(1, 1), kv(1, 1);
  NCollection_Array1<int> mu(1, 1), mv(1, 1);
  const int kind = pick(4);
  knots(nu, du, pu, kind, ku, mu);
  knots(nv, dv, pv, pick(3) == 0 ? pick(4) : kind, kv, mv);
  NCollection_Array2<gp_Pnt> p(1, nu, 1, nv);
  NCollection_Array2<double> w(1, nu, 1, nv);
  for (int i = 1; i <= nu; ++i)
    for (int j = 1; j <= nv; ++j) p(i, j) = pnt(), w(i, j) = u(0.2, 3);
  if (pick(4) == 0)
    for (int j = 1; j <= nv; ++j) p(nu, j) = p(1, j);
  if (pick(2) == 0) return new Geom_BSplineSurface(p, ku, kv, mu, mv, du, dv, pu, pv);
  return new Geom_BSplineSurface(p, w, ku, kv, mu, mv, du, dv, pu, pv);
}
static occ::handle<Geom_Surface> surface(int kind) {
  switch (kind) {
    case 0: return new Geom_Plane(ax3());
    case 1: return new Geom_CylindricalSurface(ax3(), u(0.1, 40));
    case 2: return new Geom_ConicalSurface(ax3(), u(0.05, 1.5) * (pick(4) == 0 ? -1 : 1), u(0, 40));
    case 3: return new Geom_SphericalSurface(ax3(), u(0.1, 40));
    case 4: { const double a = u(1, 40); return new Geom_ToroidalSurface(ax3(), a, a * u(0.1, 0.9)); }
    case 5: {
      const int nu = 2 + pick(4), nv = 2 + pick(4);
      NCollection_Array2<gp_Pnt> p(1, nu, 1, nv);
      NCollection_Array2<double> w(1, nu, 1, nv);
      for (int i = 1; i <= nu; ++i)
        for (int j = 1; j <= nv; ++j) p(i, j) = pnt(), w(i, j) = u(0.2, 3);
      return pick(2) == 0 ? new Geom_BezierSurface(p) : new Geom_BezierSurface(p, w);
    }
    case 6: return spline_surface();
    case 7: return new Geom_SurfaceOfLinearExtrusion(curve(pick(9)), dir());
    case 8: return new Geom_SurfaceOfRevolution(curve(pick(9)), gp_Ax1(pnt(), dir()));
    case 9: {
      occ::handle<Geom_Surface> s = surface(pick(5));
      return new Geom_RectangularTrimmedSurface(s, u(0.1, 0.5), u(0.7, 1.4), u(0.1, 0.5), u(0.7, 1.4));
    }
    case 10: {
      occ::handle<Geom_Surface> s = new Geom_SurfaceOfRevolution(new Geom_Line(pnt(), dir()), gp_Ax1(pnt(), dir()));
      return new Geom_RectangularTrimmedSurface(s, 0.1, u(0.7, 1.4), 0.1, u(0.7, 1.4));
    }
    default: return new Geom_OffsetSurface(surface(pick(5)), u(-3, 3));
  }
}

static std::string written(const occ::handle<Standard_Transient> &entity) {
  if (entity.IsNull()) return "null";
  occ::handle<StepData_StepModel> model = new StepData_StepModel;
  const occ::handle<StepData_Protocol> protocol = occ::down_cast<StepData_Protocol>(STEPEdit::Protocol());
  model->SetProtocol(protocol);
  model->AddWithRefs(entity);
  return step::json(step::text(model));
}

static std::string answer(const TopoDS_Shape &s, const StepData_Factors &factors) {
  try {
    if (s.ShapeType() == TopAbs_EDGE) {
      double f, l;
      TopLoc_Location loc;
      const occ::handle<Geom_Curve> c = BRep_Tool::Curve(TopoDS::Edge(s), loc, f, l);
      GeomToStep_MakeCurve made(c, factors);
      return written(made.Value());
    }
    if (s.ShapeType() == TopAbs_VERTEX) {
      const gp_Trsf t = s.Location().Transformation();
      GeomToStep_MakeAxis2Placement3d placement(t, factors);
      GeomToStep_MakeCartesianTransformationOperator op(t, factors);
      // The classes that no writer of shapes uses.
      gp_Ax2 a(gp_Pnt(1, 2, 3), gp_Dir(1, 2, 2));
      a.Transform(t);
      const gp_Pnt2d p(a.Location().X(), a.Location().Y());
      const gp_Dir2d d(a.XDirection().X() + 2, a.XDirection().Y());
      GeomToStep_MakeAxis1Placement axis(gp_Ax2d(p, d), factors);
      GeomToStep_MakeAxis2Placement2d flat(a, factors);
      NCollection_Array1<gp_Pnt> points(1, 2);
      points(1) = a.Location();
      points(2) = gp_Pnt(4, 5, 6).Transformed(t);
      NCollection_Array1<gp_Pnt2d> points2d(1, 2);
      points2d(1) = p;
      points2d(2) = gp_Pnt2d(points(2).X(), points(2).Z());
      GeomToStep_MakePolyline line(points, factors), line2d(points2d, factors);
      std::string all = "[" + written(placement.Value()) + "," + written(op.Value());
      for (const occ::handle<Standard_Transient> &e : {occ::handle<Standard_Transient>(axis.Value()), occ::handle<Standard_Transient>(flat.Value()),
                                                       occ::handle<Standard_Transient>(line.Value()), occ::handle<Standard_Transient>(line2d.Value())})
        all += "," + written(e);
      return all + "]";
    }
    const TopoDS_Face face = TopoDS::Face(s);
    TopExp_Explorer e(face, TopAbs_EDGE);
    if (e.More()) {
      double f, l;
      const occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(TopoDS::Edge(e.Current()), face, f, l);
      GeomToStep_MakeCurve made(c, factors);
      return written(made.Value());
    }
    TopLoc_Location loc;
    GeomToStep_MakeSurface made(BRep_Tool::Surface(face, loc), factors);
    return written(made.Value());
  } catch (const Standard_Failure &e) {
    return step::json(std::string("EXCEPTION ") + e.what());
  }
}

int main(int argc, char **argv) {
  const int rounds = argc > 1 ? std::atoi(argv[1]) : 2;
  STEPControl_Reader keep;
  std::printf("{\"oracle\":\"step_geom_write\",\"occt\":\"8.0.2\",\"cases\":[");
  const char *sep = "\n";
  BRep_Builder b;
  for (int round = 0; round < rounds; ++round) {
    TopoDS_Compound all;
    b.MakeCompound(all);
    for (int kind = 0; kind < 9; ++kind)
      for (int i = 0; i < (kind > 4 ? 4 : 2); ++i) {
        TopoDS_Edge e;
        const occ::handle<Geom_Curve> c = curve(kind);
        b.MakeEdge(e, c, 1e-7);
        b.Range(e, c->FirstParameter(), c->LastParameter());
        b.Add(all, e);
      }
    for (int kind = 0; kind < 9; ++kind)
      for (int i = 0; i < (kind > 4 ? 4 : 3); ++i) {
        TopoDS_Edge e;
        TopoDS_Face f;
        TopoDS_Wire w;
        b.MakeFace(f, new Geom_Plane(ax3()), 1e-7);
        const occ::handle<Geom2d_Curve> c = curve2d(kind);
        b.MakeEdge(e);
        b.UpdateEdge(e, c, f, 1e-7);
        b.Range(e, f, c->FirstParameter(), c->LastParameter());
        b.MakeWire(w);
        b.Add(w, e);
        b.Add(f, w);
        b.Add(all, f);
      }
    for (int kind = 0; kind < 12; ++kind)
      for (int i = 0; i < (kind > 4 ? 4 : 3); ++i) {
        TopoDS_Face f;
        b.MakeFace(f, surface(kind), 1e-7);
        b.Add(all, f);
      }
    for (int i = 0; i < 12; ++i) {
      gp_Trsf t;
      if (i % 4 == 0) t.SetTranslation(gp_Vec(pnt(), pnt()));
      if (i % 4 == 1) t.SetRotation(gp_Ax1(pnt(), dir()), u(-3, 3));
      if (i % 4 == 2) t.SetMirror(ax2());
      if (i % 4 == 3) {
        gp_Trsf r;
        r.SetRotation(gp_Ax1(pnt(), dir()), u(-3, 3));
        t.SetScale(pnt(), u(0.2, 4));
        t = t * r;
      }
      TopoDS_Vertex v;
      b.MakeVertex(v, pnt(), 1e-7);
      v.Location(TopLoc_Location(t), false);
      b.Add(all, v);
    }
    const std::string input = heal::text(all);
    const TopoDS_Shape read = heal::read(input);
    StepData_Factors factors;
    const double unit = round % 2 == 0 ? 1. : 25.4;
    factors.InitializeFactors(unit, 1., 1.);
    std::printf("%s{\"input\":%s,\"unit\":%s,\"output\":[", sep, step::json(input).c_str(), oracle::num(unit).c_str());
    sep = ",\n";
    const char *between = "";
    for (TopoDS_Iterator it(read); it.More(); it.Next()) {
      std::printf("%s%s", between, answer(it.Value(), factors).c_str());
      between = ",\n";
    }
    std::printf("]}");
  }
  std::printf("\n]}\n");
}
