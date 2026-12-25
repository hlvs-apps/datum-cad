// BRepLib::SameParameter on edges whose pcurve is a B-spline with corners, evenly and unevenly parametrised.
//   oracle/bin/brepb2_c0samep [number of edges]
// Cases as in brepb2_samep.cpp, with the op "spe".
#include "brepb_common.hxx"
#include <Geom2d_BSplineCurve.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>

using namespace bb;

static occ::handle<Geom_Surface> surface(Rng &r) {
  gp_Ax3 a(gp_Pnt(r.uniform(-5, 5), r.uniform(-5, 5), r.uniform(-5, 5)), bdir(r));
  switch (r.next() % 6) {
    case 0: return new Geom_Plane(a);
    case 1: return new Geom_CylindricalSurface(a, r.uniform(1, 6));
    case 2: return new Geom_ConicalSurface(a, r.uniform(0.1, 0.8), r.uniform(4, 6));
    case 3: return new Geom_SphericalSurface(a, r.uniform(2, 6));
    case 4: return new Geom_ToroidalSurface(a, r.uniform(5, 8), r.uniform(1, 3));
    default: return ba::bsurf(r);
  }
}

/// A B-spline of degree `deg` with knots of full multiplicity between some of its spans. `smooth`: its tangent does not
/// turn there, only its speed changes.
static occ::handle<Geom2d_BSplineCurve> corners(Rng &r, const gp_Pnt2d &lo, const gp_Pnt2d &hi, bool closed) {
  int deg = 1 + int(r.next() % 3), spans = 2 + int(r.next() % 4);
  bool smooth = r.next() % 2;
  int np = deg * spans + 1;
  NCollection_Array1<gp_Pnt2d> p(1, np);
  double w = (hi.X() - lo.X()) / np, h = hi.Y() - lo.Y();
  for (int i = 1; i <= np; ++i) p(i) = gp_Pnt2d(lo.X() + w * (i - 1 + r.uniform(0, 0.8)), lo.Y() + h * r.uniform(0.1, 0.9));
  if (smooth && deg > 1)
    for (int i = 1; i < spans; ++i) {
      int k = i * deg + 1;
      double t = r.uniform(0.02, 0.98);
      p(k) = gp_Pnt2d(p(k - 1).XY() * (1 - t) + p(k + 1).XY() * t);
    }
  if (closed) p(np) = p(1);
  NCollection_Array1<double> k(1, spans + 1);
  NCollection_Array1<int> m(1, spans + 1);
  for (int i = 1; i <= spans + 1; ++i) { k(i) = i - 1; m(i) = i == 1 || i == spans + 1 ? deg + 1 : deg; }
  occ::handle<Geom2d_BSplineCurve> c = new Geom2d_BSplineCurve(p, k, m, deg);
  return c;
}

int main(int argc, char **argv) {
  int ncase = argc > 1 ? atoi(argv[1]) : 600;
  oracle::Out out;
  out.begin("brepb2_c0samep");
  Rng r(0xc05a3e9);
  static const double tols[] = {1e-7, 1e-5, 1e-4, 1e-3, 1e-2, 0.1};
  for (int ci = 0; ci < ncase; ++ci) {
    try {
      occ::handle<Geom_Surface> s = surface(r);
      double u1, u2, v1, v2;
      s->Bounds(u1, u2, v1, v2);
      if (Precision::IsInfinite(u1)) { u1 = -5; u2 = 5; }
      if (Precision::IsInfinite(v1)) { v1 = -3; v2 = 3; }
      bool closed = r.next() % 6 == 0;
      occ::handle<Geom2d_BSplineCurve> c = corners(r, gp_Pnt2d(u1 + 0.1 * (u2 - u1), v1 + 0.1 * (v2 - v1)), gp_Pnt2d(u2 - 0.1 * (u2 - u1), v2 - 0.1 * (v2 - v1)), closed);
      BRep_Builder B;
      TopoDS_Edge e = BRepLib_MakeEdge(c, s).Edge();
      BRepLib::BuildCurve3d(e, 1e-5);
      // The same pcurve with other knots.
      occ::handle<Geom2d_BSplineCurve> q = occ::down_cast<Geom2d_BSplineCurve>(c->Copy());
      double most = r.next() % 3 == 0 ? 40 : r.next() % 2 ? 4 : 1.001;
      NCollection_Array1<double> k(q->Knots());
      for (int i = k.Lower() + 1; i <= k.Upper(); ++i) k(i) = k(i - 1) + std::exp(r.uniform(-std::log(most), std::log(most)));
      BSplCLib::Reparametrize(c->FirstParameter(), c->LastParameter(), k);
      q->SetKnots(k);
      if (closed && r.next() % 2) q->SetPeriodic();
      B.UpdateEdge(e, q, s, TopLoc_Location(), 1e-7);
      B.Range(e, c->FirstParameter(), c->LastParameter());
      B.SameParameter(e, false);
      std::string in;
      roundTrip(e, in);
      Ops ops;
      for (double t : tols)
        ops.op("spe", {1, t}, [&] {
          std::string x;
          TopoDS_Shape y;
          std::istringstream is(in);
          BRep_Builder b;
          BRepTools::Read(y, is, b);
          BRepLib::SameParameter(TopoDS::Edge(y), t);
          return std::make_pair(0, y);
        });
      out.case_("{\"multiloc\":0,\"k\":0,\"in\":" + jstr(in) + ",\"ops\":[\n" + ops.s + "]}");
    } catch (const Standard_Failure &) { }
  }
  out.end();
}
