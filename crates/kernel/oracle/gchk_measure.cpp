// Volumes and areas of bodies pulled up from a spline outline, or turned about an axis, whose right values come from
// integrals along the outline: Gauss points on each span of the curve, no kernel but its values and derivatives.
//   gchk_measure <n> > gchk_measure.json     {name, brep, volume, area, occt: [volume, area], eps: [volume, area]}
#include "gchk_bodies.hxx"
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <sstream>
#include <Standard_Failure.hxx>
using namespace gchk;
int main(int, char** v) {
  oracle::Out out;
  out.begin("gchk_measure");
  static const double X[] = {0.1488743389816312, 0.4333953941292472, 0.6794095682990244, 0.8650633666889845, 0.9739065285171717};
  static const double W[] = {0.2955242247147529, 0.2692667193099963, 0.2190863625159820, 0.1494513491505806, 0.0666713443086881};
  for (int i = 0; i < std::atoi(v[1]); ++i) {
    rng = oracle::Rng(i + 5000);
    const bool turn = i % 2, whole_turn = i % 4 == 1;
    const double h = real(2, 9), angle = whole_turn ? 2 * M_PI : real(0.5, 6);
    try {
    const Outline o = blob(turn ? 12 : 0, 0, real(2, 7), i % 3 != 0);
    double area = 0, moment = 0, length = 0, swept = 0;  // of the outline: area, area times radius, length, length times radius
    for (TopExp_Explorer e(o.w, TopAbs_EDGE); e.More(); e.Next()) {
      double a, b;
      const occ::handle<Geom_BSplineCurve> c = occ::down_cast<Geom_BSplineCurve>(BRep_Tool::Curve(TopoDS::Edge(e.Current()), a, b));
      for (int k = c->FirstUKnotIndex(); k < c->LastUKnotIndex(); ++k) {
        const double p = c->Knot(k), q = c->Knot(k + 1);
        if (p < a - 1e-9 || q > b + 1e-9) continue;
        for (int part = 0; part < 40; ++part)
          for (int g = 0; g < 10; ++g) {
            const double l = (q - p) / 40, m = p + l * (part + 0.5 + (g < 5 ? -0.5 : 0.5) * X[g % 5]), w = W[g % 5] * l / 2;
            gp_Pnt x;
            gp_Vec d;
            c->D1(m, x, d);
            area += w * (x.X() * d.Y() - x.Y() * d.X()) / 2;
            moment += w * x.X() * x.X() * d.Y() / 2;
            length += w * d.Magnitude();
            swept += w * d.Magnitude() * x.X();
          }
      }
    }
    area = std::abs(area), moment = std::abs(moment);
    const Body b = turn ? turned(o, angle) : up({o}, 0, h);
    const double V = turn ? moment * angle : area * h, A = turn ? swept * angle + (whole_turn ? 0 : 2 * area) : length * h + 2 * area;
    GProp_GProps x[4];
    std::ostringstream t;
    BRepTools::Write(b.s, t);
    std::string s;
    for (const char c : t.str()) s += c == '\n' ? "\\n" : std::string(1, c);
    BRepGProp::VolumeProperties(b.s, x[0]), BRepGProp::SurfaceProperties(b.s, x[1]);
    BRepGProp::VolumeProperties(b.s, x[2], 1e-6), BRepGProp::SurfaceProperties(b.s, x[3], 1e-6);
    out.case_("{\"name\":\"" + std::string(turn ? "turned" : "pulled") + std::to_string(i) + "\",\"brep\":\"" + s + "\",\"volume\":" + oracle::num(V) + ",\"area\":" + oracle::num(A) + ",\"occt\":" + oracle::arr({x[0].Mass(), x[1].Mass()}) + ",\"eps\":" + oracle::arr({x[2].Mass(), x[3].Mass()}) + "}");
    } catch (const Standard_Failure&) {}
  }
  out.end();
}
