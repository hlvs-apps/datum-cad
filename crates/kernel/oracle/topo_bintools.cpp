// Golden generator for occt_topo::bin_tools and brep_tools::write. A shape with a curve or a surface of every kind,
// and the .brep texts given as arguments, are written with BinTools in every version of the format: without a mesh, and
// the texts a second time with one.
// The bytes are given as their number and their hash (FNV-1a, 64 bit); so is the text of what BinTools reads again.
//   topo_bintools a.brep ... > goldens/topo_bintools.json
//   topo_bintools bodies > $OCCT_GOLDENS/topo_bintools_bodies.json   the bodies of classify_common.hxx
#include "classify_common.hxx"
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BinTools.hxx>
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
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <fstream>
#include <iostream>
#include <sstream>

namespace {
template <class T> using H = occ::handle<T>;
using P1 = NCollection_Array1<gp_Pnt>;
using P1d = NCollection_Array1<gp_Pnt2d>;
using R1 = NCollection_Array1<double>;
using I1 = NCollection_Array1<int>;

std::vector<H<Geom_Curve>> curves() {
  const gp_Ax2 a(gp_Pnt(0.1, -2.3, 1. / 3.), gp_Dir(1, 2, 3), gp_Dir(3, -1, 0.2));
  P1 p(1, 4);
  R1 w(1, 4);
  for (int i = 1; i <= 4; ++i) p(i) = gp_Pnt(i * 0.7, std::sin(i), 1. / i), w(i) = 1. + 0.1 * i * i;
  R1 k(1, 3), kp(1, 5);
  I1 m(1, 3), mp(1, 5);
  k(1) = -0.3, k(2) = 0.4, k(3) = 2.;
  m(1) = 3, m(2) = 1, m(3) = 3;
  for (int i = 1; i <= 5; ++i) kp(i) = i * 0.9, mp(i) = 1;
  std::vector<H<Geom_Curve>> c = {
      new Geom_Line(gp_Pnt(1, 2, 3), gp_Dir(1, 1, 7)), new Geom_Circle(a, 2.5), new Geom_Ellipse(a, 3.1, 1.7),
      new Geom_Parabola(a, 0.35), new Geom_Hyperbola(a, 1.1, 2.2), new Geom_BezierCurve(p), new Geom_BezierCurve(p, w),
      new Geom_BSplineCurve(p, k, m, 2), new Geom_BSplineCurve(p, w, k, m, 2), new Geom_BSplineCurve(p, w, kp, mp, 3, true)};
  c.push_back(new Geom_TrimmedCurve(c[1], 0.3, 5.1));
  c.push_back(new Geom_OffsetCurve(c[2], 0.25, gp_Dir(0.1, 0.2, 0.9)));
  return c;
}

std::vector<H<Geom2d_Curve>> pcurves() {
  const gp_Ax22d a(gp_Pnt2d(0.1, -2.3), gp_Dir2d(1, 2), gp_Dir2d(2, -1));
  P1d p(1, 4);
  R1 w(1, 4);
  for (int i = 1; i <= 4; ++i) p(i) = gp_Pnt2d(i * 0.7, std::sin(i)), w(i) = 1. + 0.1 * i * i;
  R1 k(1, 3);
  I1 m(1, 3);
  k(1) = -0.3, k(2) = 0.4, k(3) = 2.;
  m(1) = 3, m(2) = 1, m(3) = 3;
  std::vector<H<Geom2d_Curve>> c = {
      new Geom2d_Line(gp_Pnt2d(1, 2), gp_Dir2d(1, 7)), new Geom2d_Circle(a, 2.5), new Geom2d_Ellipse(a, 3.1, 1.7),
      new Geom2d_Parabola(a, 0.35), new Geom2d_Hyperbola(a, 1.1, 2.2), new Geom2d_BezierCurve(p),
      new Geom2d_BezierCurve(p, w), new Geom2d_BSplineCurve(p, k, m, 2), new Geom2d_BSplineCurve(p, w, k, m, 2)};
  c.push_back(new Geom2d_TrimmedCurve(c[1], 0.3, 5.1));
  c.push_back(new Geom2d_OffsetCurve(c[2], 0.25));
  return c;
}

std::vector<H<Geom_Surface>> surfaces(const std::vector<H<Geom_Curve>>& c) {
  gp_Ax3 a(gp_Pnt(0.1, -2.3, 1. / 3.), gp_Dir(1, 2, 3), gp_Dir(3, -1, 0.2));
  gp_Ax3 left = a;
  left.YReverse();
  NCollection_Array2<gp_Pnt> p(1, 3, 1, 4);
  NCollection_Array2<double> w(1, 3, 1, 4);
  for (int i = 1; i <= 3; ++i)
    for (int j = 1; j <= 4; ++j) p(i, j) = gp_Pnt(i, j + 0.1 * i, std::sin(i * j)), w(i, j) = 1. + 0.1 * i * j;
  R1 uk(1, 2), vk(1, 3);
  I1 um(1, 2), vm(1, 3);
  uk(1) = 0., uk(2) = 1.5, um(1) = um(2) = 3;
  vk(1) = -1., vk(2) = 0.1, vk(3) = 2., vm(1) = 3, vm(2) = 1, vm(3) = 3;
  std::vector<H<Geom_Surface>> s = {
      new Geom_Plane(a), new Geom_CylindricalSurface(left, 2.5), new Geom_ConicalSurface(a, 0.3, 1.7),
      new Geom_SphericalSurface(left, 4.), new Geom_ToroidalSurface(a, 5., 1.25), new Geom_BezierSurface(p),
      new Geom_BezierSurface(p, w), new Geom_BSplineSurface(p, uk, vk, um, vm, 2, 2),
      new Geom_BSplineSurface(p, w, uk, vk, um, vm, 2, 2), new Geom_SurfaceOfLinearExtrusion(c[2], gp_Dir(1, 0.1, 0.2)),
      new Geom_SurfaceOfRevolution(c[7], gp_Ax1(gp_Pnt(0, 0, 9), gp_Dir(1, 0.1, 0.2)))};
  s.push_back(new Geom_RectangularTrimmedSurface(s[1], 0.1, 2.2, -1., 3.));
  s.push_back(new Geom_OffsetSurface(s[4], 0.125));
  return s;
}

/// Every kind of geometry, and every representation of a vertex and an edge that holds no polygon.
TopoDS_Shape zoo() {
  BRep_Builder b;
  TopoDS_Compound all, part;
  b.MakeCompound(all);
  b.MakeCompound(part);
  gp_Trsf turn, move;
  turn.SetRotation(gp_Ax1(gp_Pnt(1, 0, 0), gp_Dir(0.3, 0.2, 1)), 0.7);
  move.SetTranslation(gp_Vec(1. / 7., 2, 3));
  const TopLoc_Location t(turn), m(move);
  const auto c = curves();
  const auto pc = pcurves();
  const auto s = surfaces(c);
  for (std::size_t i = 0; i < s.size(); ++i) {
    TopoDS_Face f;
    b.MakeFace(f, s[i], i % 2 ? m : TopLoc_Location(), 1e-7 * (i + 1));
    b.NaturalRestriction(f, i % 3 == 0);
    TopoDS_Wire w;
    b.MakeWire(w);
    for (std::size_t j = i; j < std::max(c.size(), pc.size()); j += s.size() - 2) {
      TopoDS_Edge e;
      if (j < c.size())
        b.MakeEdge(e, c[j], j % 2 ? t : TopLoc_Location(), 1e-6);
      else
        b.MakeEdge(e), b.Degenerated(e, true);
      if (j < pc.size()) b.UpdateEdge(e, pc[j], f, 2e-6);
      if (j + 1 < pc.size()) b.UpdateEdge(e, pc[j], pc[j + 1], s[(i + 3) % s.size()], t, 3e-6);
      b.Range(e, 0.25, 0.75);
      b.SameParameter(e, j % 2);
      b.SameRange(e, j % 3);
      b.Continuity(e, s[i], s[(i + 1) % s.size()], t, m, static_cast<GeomAbs_Shape>(i % 7));
      TopoDS_Vertex v, u;
      b.MakeVertex(v, gp_Pnt(i, j, 0.1), 1e-3);
      b.MakeVertex(u, gp_Pnt(j, i, 0.2), 1e-9);
      b.Add(e, v.Oriented(TopAbs_FORWARD));
      b.Add(e, u.Oriented(TopAbs_REVERSED));
      b.UpdateVertex(v, 0.25, e, 1e-3);
      b.UpdateVertex(v, 0.1, 0.2, f, 2e-3);
      if (j < pc.size()) b.UpdateVertex(u, 0.5, e, f, 1e-8);
      b.Add(w, e.Oriented(j % 2 ? TopAbs_INTERNAL : TopAbs_FORWARD));
    }
    b.Add(f, w);
    b.Add(part, f.Oriented(i % 2 ? TopAbs_REVERSED : TopAbs_EXTERNAL));
  }
  part.Closed(true);
  b.Add(all, part);
  b.Add(all, part.Moved(t));
  b.Add(all, part.Moved(t * m.Powered(-2) * t));
  return all.Moved(m * t);
}

std::string hash(const std::string& s) {
  std::uint64_t h = 14695981039346656037ull;
  for (const unsigned char c : s) h = (h ^ c) * 1099511628211ull;
  return std::to_string(h);
}

std::string text_of(const TopoDS_Shape& s, bool mesh) {
  std::ostringstream o;
  BRepTools::Write(s, o, mesh, mesh, TopTools_FormatVersion_VERSION_3);
  return o.str();
}

std::string escaped(const std::string& s) {
  std::string o;
  for (const char c : s) o += c == '\n' ? std::string("\\n") : std::string(1, c);
  return o;
}
TopoDS_Shape shape_of(const std::string& brep) {
  TopoDS_Shape s;
  std::istringstream is(brep);
  BRepTools::Read(s, is, BRep_Builder());
  return s;
}

std::string answers(const std::string& name, const std::string& brep, bool mesh) {
  const TopoDS_Shape s = shape_of(brep);
  std::string c = "{\"name\":" + oracle::str(name) + ",\"mesh\":" + (mesh ? "true" : "false") + ",\"brep\":\"" + escaped(brep) +
                  "\",\"text\":\"" + hash(text_of(s, mesh)) + "\",\"versions\":[";
  for (int v = 1; v <= 4; ++v) {
    std::ostringstream o(std::ios::out | std::ios::binary);
    BinTools::Write(s, o, mesh, mesh, static_cast<BinTools_FormatVersion>(v));
    std::istringstream in(o.str(), std::ios::in | std::ios::binary);
    TopoDS_Shape r;
    BinTools::Read(r, in);
    c += std::string(v > 1 ? "," : "") + "[" + std::to_string(o.str().size()) + ",\"" + hash(o.str()) + "\",\"" +
         hash(text_of(r, mesh)) + "\"]";
  }
  return c + "]}";
}
}  // namespace

int main(int n, char** a) {
  oracle::Out out;
  out.begin("topo_bintools");
  out.case_(answers("zoo", text_of(zoo(), false), false));
  std::vector<std::pair<std::string, std::string>> texts;  // name, .brep
  if (n == 2 && a[1] == std::string("bodies")) {
    oracle::Rng r(20261225);
    for (const cls::Named& b : cls::solids(r, 24)) texts.emplace_back(b.name, b.text);
  } else {
    for (int i = 1; i < n; ++i) {
      std::stringstream f;
      f << std::ifstream(a[i]).rdbuf();
      const std::string name = a[i];
      texts.emplace_back(name.substr(name.rfind('/') + 1), f.str());
    }
  }
  for (const auto& [name, text] : texts) {
    out.case_(answers(name, text, false));
    TopoDS_Shape s = shape_of(text);
    BRepMesh_IncrementalMesh(s, 0.1);
    BRepLib::EnsureNormalConsistency(s, 0.001, true);
    out.case_(answers(name, text_of(s, true), true));
  }
  out.end();
}
