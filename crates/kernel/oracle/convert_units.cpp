// GeomConvert_Units on curves in the parameters of surfaces.
// {"input":BREP,"length":L,"angle":A,"output":[[POINTS of RadianToDegree],[DegreeToRadian],[MirrorPCurve]] per face}; each
// face of the input has one edge, POINTS are five points of its curve.
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GeomConvert_Units.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2d_Hyperbola.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_Parabola.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Line.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Wire.hxx>

#include "heal_common.hxx"

static oracle::Rng R(7);
static double u(double a, double b) { return R.uniform(a, b); }

static occ::handle<Geom_Surface> surface(int kind) {
  const gp_Ax3 a(gp_Pnt(1, 2, 3), gp_Dir(1, 2, 2));
  switch (kind) {
    case 0: return new Geom_Plane(a);
    case 1: return new Geom_CylindricalSurface(a, 3);
    case 2: return new Geom_ConicalSurface(a, u(-1.2, 1.2), 3);
    case 3: return new Geom_SphericalSurface(a, 3);
    case 4: return new Geom_ToroidalSurface(a, 3, 1);
    case 5: return new Geom_SurfaceOfRevolution(new Geom_Line(gp_Pnt(3, 0, 0), gp_Dir(0, 1, 1)), gp_Ax1(gp_Pnt(), gp_Dir(0, 0, 1)));
    case 6: return new Geom_SurfaceOfLinearExtrusion(new Geom_Line(gp_Pnt(3, 0, 0), gp_Dir(0, 1, 1)), gp_Dir(0, 0, 1));
    default: return new Geom_OffsetSurface(new Geom_SphericalSurface(a, 3), 1);
  }
}
static occ::handle<Geom2d_Curve> curve(int kind) {
  const gp_Ax22d a(gp_Pnt2d(u(-3, 3), u(-3, 3)), gp_Dir2d(u(-1, 1), u(-1, 1)), R.next() % 2 == 0);
  switch (kind) {
    case 0: return new Geom2d_Line(gp_Pnt2d(u(-3, 3), u(-3, 3)), gp_Dir2d(u(-1, 1), u(-1, 1)));
    case 1: return new Geom2d_Circle(a, u(0.1, 3));
    case 2: return new Geom2d_Ellipse(a, 3, u(0.1, 3));
    case 3: return new Geom2d_Hyperbola(a, 3, u(0.1, 3));
    case 4: return new Geom2d_Parabola(a, u(0.1, 3));
    case 5: return new Geom2d_TrimmedCurve(new Geom2d_Circle(a, u(0.1, 3)), 0.5, 1.5);
    default: {
      NCollection_Array1<gp_Pnt2d> p(1, 4);
      NCollection_Array1<double> w(1, 4);
      for (int i = 1; i <= 4; ++i) p(i) = gp_Pnt2d(u(-3, 3), u(-3, 3)), w(i) = u(0.5, 2);
      if (kind == 6) return new Geom2d_BezierCurve(p, w);
      NCollection_Array1<double> k(1, 2);
      NCollection_Array1<int> m(1, 2);
      k(1) = 0, k(2) = 1, m(1) = m(2) = 4;
      return new Geom2d_BSplineCurve(p, w, k, m, 3);
    }
  }
}
static std::string points(const occ::handle<Geom2d_Curve> &c) {
  std::vector<double> v;
  for (const double t : {0.1, 0.3, 0.5, 0.7, 0.9}) {
    const gp_Pnt2d p = c->Value(t);
    v.push_back(p.X());
    v.push_back(p.Y());
  }
  return oracle::arr(v);
}

int main() {
  oracle::Out out;
  out.begin("convert_units");
  BRep_Builder b;
  for (int round = 0; round < 3; ++round) {
    TopoDS_Compound all;
    b.MakeCompound(all);
    for (int s = 0; s < 8; ++s)
      for (int k = 0; k < 8; ++k) {
        TopoDS_Edge e;
        TopoDS_Face f;
        TopoDS_Wire w;
        b.MakeFace(f, surface(s), 1e-7);
        b.MakeEdge(e);
        b.UpdateEdge(e, curve(k), f, 1e-7);
        b.Range(e, f, 0.1, 0.9);
        b.MakeWire(w);
        b.Add(w, e);
        b.Add(f, w);
        b.Add(all, f);
      }
    const std::string input = heal::text(all);
    const double length = round == 0 ? 1. : round == 1 ? 25.4 : 0.001, angle = round == 0 ? 1. : 180. / M_PI;
    std::string answers = "[";
    const TopoDS_Shape read = heal::read(input);
    for (TopoDS_Iterator it(read); it.More(); it.Next()) {
      const TopoDS_Face face = TopoDS::Face(it.Value());
      TopExp_Explorer e(face, TopAbs_EDGE);
      double f, l;
      const occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(TopoDS::Edge(e.Current()), face, f, l);
      const occ::handle<Geom_Surface> s = BRep_Tool::Surface(face);
      if (answers.size() > 1) answers += ",\n";
      answers += "[" + points(GeomConvert_Units::RadianToDegree(c, s, length, angle)) + "," + points(GeomConvert_Units::DegreeToRadian(c, s, length, angle)) +
                 "," + points(GeomConvert_Units::MirrorPCurve(c)) + "]";
    }
    std::string text = "\"";
    for (const char c : input) text += c == '\n' ? std::string("\\n") : std::string(1, c);
    out.case_("{\"input\":" + text + "\",\"length\":" + oracle::num(length) + ",\"angle\":" + oracle::num(angle) + ",\"output\":" + answers + "]}");
  }
  out.end();
}
