// Golden generator for BRepIntCurveSurface_Inter and BRepLProp_SLProps: every body is met by lines, circles and splines
// that go through its box, and has its curvatures measured on every face.
//   classify_inter a.brep ... > goldens/classify_inter.json
//   classify_inter bodies > $OCCT_GOLDENS/classify_inter_bodies.json   the bodies of classify_common.hxx
#include "classify_common.hxx"
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepIntCurveSurface_Inter.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Line.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <fstream>
#include <sstream>

namespace {
template <class T> using H = occ::handle<T>;

std::string escaped(const std::string& s) {
  std::string o;
  for (const char c : s) o += c == '\n' ? std::string("\\n") : std::string(1, c);
  return o;
}
}  // namespace

int main(int n, char** a) {
  oracle::Out out;
  out.begin("classify_inter");
  oracle::Rng r(20261225);
  std::vector<std::pair<std::string, std::string>> texts;  // name, .brep
  if (n == 2 && a[1] == std::string("bodies")) {
    for (const cls::Named& b : cls::solids(r, 8)) texts.emplace_back(b.name, b.text);
  } else {
    for (int i = 1; i < n; ++i) {
      std::stringstream f;
      f << std::ifstream(a[i]).rdbuf();
      const std::string name = a[i];
      texts.emplace_back(name.substr(name.rfind('/') + 1), f.str());
    }
  }
  for (const auto& [name, text] : texts) {
    TopoDS_Shape s;
    std::istringstream is(text);
    BRepTools::Read(s, is, BRep_Builder());
    Bnd_Box b;
    BRepBndLib::Add(s, b);
    double x0, y0, z0, x1, y1, z1;
    b.Get(x0, y0, z0, x1, y1, z1);
    const auto in = [&] { return gp_Pnt(r.uniform(x0, x1), r.uniform(y0, y1), r.uniform(z0, z1)); };
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> faces;
    TopExp::MapShapes(s, TopAbs_FACE, faces);
    std::string q;
    for (int k = 0; k < 24; ++k) {
      std::vector<double> c;
      H<Geom_Curve> curve;
      double first = 0, last = 0;
      const gp_Pnt p1 = in(), p2 = in(), p3 = in();
      const auto put = [&](const gp_Pnt& p) { c.insert(c.end(), {p.X(), p.Y(), p.Z()}); };
      put(p1), put(p2), put(p3);
      if (k < 12) {
        curve = new Geom_Line(p1, gp_Dir(gp_Vec(p1, p2)));
        first = -RealLast(), last = RealLast();
      } else if (k < 18) {
        curve = new Geom_Circle(gp_Ax2(p1, gp_Dir(gp_Vec(p1, p2)), gp_Dir(gp_Vec(p1, p3))), p1.Distance(p3));
        first = 0, last = k % 2 ? 6.2 : 2.9;
      } else {
        NCollection_Array1<gp_Pnt> poles(1, 5);
        poles(1) = p1, poles(2) = p2, poles(3) = p3, poles(4) = in(), poles(5) = in();
        put(poles(4)), put(poles(5));
        NCollection_Array1<double> kn(1, 3);
        NCollection_Array1<int> mu(1, 3);
        kn(1) = 0, kn(2) = 0.6, kn(3) = 1, mu(1) = mu(3) = 4, mu(2) = 1;
        curve = new Geom_BSplineCurve(poles, kn, mu, 3);
        first = 0, last = 1;
      }
      const GeomAdaptor_Curve ac = k < 12 ? GeomAdaptor_Curve(curve) : GeomAdaptor_Curve(curve, first, last);
      BRepIntCurveSurface_Inter inter;
      std::vector<double> v;
      const double tol = k % 3 ? 1e-7 : 1e-4;
      for (inter.Init(s, ac, tol); inter.More(); inter.Next()) {
        const gp_Pnt p = inter.Pnt();
        for (const double x : {double(faces.FindIndex(inter.Face())), inter.U(), inter.V(), inter.W(), p.X(), p.Y(), p.Z(),
                               double(inter.State()), double(inter.Transition())})
          v.push_back(x);
      }
      q += std::string(k ? "," : "") + "{\"c\":" + oracle::arr(c) + ",\"t\":" + oracle::num(tol) + ",\"v\":" + oracle::arr(v) + "}";
    }
    std::string l;
    for (int k = 1; k <= faces.Extent(); ++k) {
      const BRepAdaptor_Surface surf(TopoDS::Face(faces(k)));
      const double u0 = surf.FirstUParameter(), u1 = surf.LastUParameter(), v0 = surf.FirstVParameter(), v1 = surf.LastVParameter();
      for (int j = 0; j < 5; ++j) {
        // The corners too: a pole or a tip may be there.
        const double u = j == 0 ? u0 : r.uniform(u0, u1), v = j == 0 ? v0 : j == 1 ? v1 : r.uniform(v0, v1);
        BRepLProp_SLProps p(surf, u, v, j % 3, 1e-7);
        std::vector<double> x = {double(k), u, v, double(j % 3)};
        const auto put = [&](const gp_Dir& d) { x.insert(x.end(), {d.X(), d.Y(), d.Z()}); };
        gp_Dir d1, d2;
        x.push_back(p.IsTangentUDefined());
        if (p.IsTangentUDefined()) p.TangentU(d1), put(d1);
        x.push_back(p.IsTangentVDefined());
        if (p.IsTangentVDefined()) p.TangentV(d1), put(d1);
        x.push_back(p.IsNormalDefined());
        if (p.IsNormalDefined()) put(p.Normal());
        x.push_back(p.IsCurvatureDefined());
        if (p.IsCurvatureDefined()) {
          x.insert(x.end(), {p.MinCurvature(), p.MaxCurvature(), p.MeanCurvature(), p.GaussianCurvature(), double(p.IsUmbilic())});
          p.CurvatureDirections(d1, d2);
          put(d1), put(d2);
        }
        l += std::string(l.empty() ? "" : ",") + oracle::arr(x);
      }
    }
    out.case_("{\"name\":" + oracle::str(name) + ",\"brep\":\"" + escaped(text) + "\",\"q\":[" + q + "],\"l\":[" + l + "]}");
  }
  out.end();
}
