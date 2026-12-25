// ProjLib_HCompProjectedCurve as the 2D curve of Approx_CurveOnSurface: a 3D curve on or near a surface (approx2_common's
// edges) is projected and approximated as GeomPlate_BuildPlateSurface::ProjectCurve does it ("pc"), by
// ProjLib_CompProjectedCurve::Perform in 2D and 3D ("p2", "p3") and by GeomProjLib::Project ("gp").
#include "approx2_common.hxx"
#include "projapprox_common.hxx"
#include <Approx_CurveOnSurface.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomProjLib.hxx>
#include <ProjLib_HCompProjectedCurve.hxx>

int main(int argc, char **argv) {
  int n = argc > 1 ? std::atoi(argv[1]) : 160;
  oracle::Rng r(0xc0a9);
  std::printf("{\"cases\":[\n");
  bool first = true;
  for (int c = 0; c < n; ++c) {
    ax2::EdgeCase ec = ax2::edgeCase(r, c % 8, (int)(r.next() % 5));
    double tol = std::pow(10.0, r.uniform(-6, -3));
    if (!ec.ok) continue;
    ax2::Obj o;
    o.raw("in", ba::jstr(ec.brep)).f("tol", tol);
    occ::handle<GeomAdaptor_Surface> hs = new GeomAdaptor_Surface(ec.S);
    occ::handle<GeomAdaptor_Curve> hc = new GeomAdaptor_Curve(ec.c3d, ec.a, ec.b);
    try {
      occ::handle<ProjLib_HCompProjectedCurve> hp = new ProjLib_HCompProjectedCurve(hs, hc, tol / 10, tol / 10);
      o.i("nb", hp->NbCurves());
      if (hp->NbCurves() == 1) {
        double a, b;
        hp->Bounds(1, a, b);
        gp_Pnt2d q;
        bool sp = hp->IsSinglePnt(1, q);
        o.a("b", {a, b}).i("sp", sp);
        if (!sp) {
          int ms = 20 + hp->NbIntervals(GeomAbs_C3);
          o.i("ms", ms);
          Approx_CurveOnSurface ap(hp, hs, a, b, tol);
          ap.Perform(ms, 10, GeomAbs_C1, false, true);
          ax2::putC2d(o, "pc", ap.Curve2d());
          o.a("pe", {ap.MaxError2dU(), ap.MaxError2dV()});
        }
      }
    } catch (const Standard_Failure &) { o.i("x1", 1); }
    try {
      ProjLib_CompProjectedCurve cp(tol, hs, hc, -1.);
      cp.SetProj3d(true);
      cp.Perform();
      o.i("n2", cp.NbCurves());
      if (cp.NbCurves() >= 1 && !cp.ResultIsPoint(1)) {
        ax2::putC2d(o, "p2", cp.GetResult2dC(1));
        ax2::putC3d(o, "p3", occ::down_cast<Geom_BSplineCurve>(cp.GetResult3dC(1)));
      }
    } catch (const Standard_Failure &) { o.i("x2", 1); }
    try {
      occ::handle<Geom_Curve> g = GeomProjLib::Project(new Geom_TrimmedCurve(ec.c3d, ec.a, ec.b), ec.S);
      if (ec.S->IsKind(STANDARD_TYPE(Geom_Plane))) o.i("gpl", 1); else ax2::putC3d(o, "gp", occ::down_cast<Geom_BSplineCurve>(g));
    } catch (const Standard_Failure &) { o.i("x3", 1); }
    std::printf("%s%s", first ? "" : ",\n", o.done().c_str());
    first = false;
  }
  std::printf("\n]}\n");
}
