// GeomPlate_BuildPlateSurface and GeomPlate_MakeApprox: corners of three fillets with the settings of
// ChFi3d_Builder_CnCrn, closed and open contours of Bezier strips and free curves, points, given initial surfaces, all
// orders -1..2, one to four rounds.
// Inputs: "in" the shape text, "con" per side [order, points, tol dist, tol ang], "pt" [x, y, z, order] or
// [side, u, v, order], "prm" [degree, points per curve, rounds, tol2d, tol3d, tol ang, bounds, given surface, approx].
// Answers: "done", "err", "sense", "ord", the surface: "box", "si" 9 points of the initial surface, "ev" value and
// derivatives at 9 places; the 2D curves "c0".. ; "d2" and "d3" the contours; "ap" the B-spline surface and its errors.
#include "geomplate_common.hxx"
#include <chrono>

static std::string one(int c) {
  oracle::Rng r(0x6e0 + 7919 * c);
  {
    int kind = c % 8;
    std::vector<gpl::Side> sides;
    occ::handle<Geom_Surface> extra;
    int ns = 3 + (int)(r.next() % 4);
    bool shuffle = r.next() % 2;
    if (kind <= 1) sides = gpl::corner(r, kind == 0);
    else if (kind == 2) sides = gpl::contour(r, ns, 0.1, 0.05, 0.2, false, 0, r.next() % 2, shuffle);
    else if (kind == 3) sides = gpl::contour(r, ns, 0.2, 0.1, 0.5, false, 2, true, shuffle);
    else if (kind == 4) sides = gpl::contour(r, ns, 0.1, 0.05, 0.3, r.next() % 2, 3, true, false);
    else if (kind == 5) sides = gpl::contour(r, ns, 0.15, 0.05, 0.2, false, 0, true, shuffle);
    else if (kind == 6) sides = gpl::contour(r, ns, 1.2, 0.3, 1.5, false, 4, true, shuffle);
    else sides = gpl::contour(r, 1 + (int)(r.next() % 4), 0.1, 0.05, 0.2, true, 3, true, false);
    if (kind == 4 && r.next() % 2) {
      // A slightly bent B-spline surface under the contour, in the plane of the first side's three points.
      gp_Pnt a, b, m;
      occ::handle<Adaptor3d_Curve> x = gpl::adaptor(sides[0]), y = gpl::adaptor(sides[1]);
      a = x->Value(x->FirstParameter()); b = x->Value(x->LastParameter()); m = y->Value(y->LastParameter());
      if (m.Distance(a) < 1e-6 || m.Distance(b) < 1e-6) m = y->Value(y->FirstParameter());
      gp_Vec u(a, b), w(a, m);
      if (u.Crossed(w).Magnitude() > 1e-3) {
        gp_Vec nn = u.Crossed(w).Normalized(), e1 = u.Normalized(), e2 = nn.Crossed(e1);
        double R = 8 * std::max(u.Magnitude(), w.Magnitude());
        NCollection_Array2<gp_Pnt> po(1, 3, 1, 3);
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) po(i + 1, j + 1) = a.Translated(e1 * (R * (i - 1)) + e2 * (R * (j - 1)) + nn * (0.02 * R * r.uniform(-1, 1)));
        extra = new Geom_BezierSurface(po);
      }
    }
    gpl::Obj o;
    o.i("kind", kind);
    gpl::roundTrip(o, sides, extra);
    bool chfi = kind <= 1 || r.next() % 3 == 0;
    int degree = chfi ? 3 : 2 + (int)(r.next() % 3), npc = chfi ? 10 : (int[]){0, 6, 10, 15}[r.next() % 4], nit = chfi ? 1 : 1 + (int)(r.next() % 3);
    double tol2d = 1e-5, tol3d = chfi ? 1e-4 : std::pow(10., r.uniform(-5, -2)), tang = chfi ? 1e-2 : r.uniform(1e-3, 0.1);
    int nbb = r.next() % 6 == 0 && sides.size() > 3 ? (int)sides.size() - 1 : 0;
    gpl::V con, prm, pts;
    std::string sc = "[", sp = "[";
    try {
      std::unique_ptr<GeomPlate_BuildPlateSurface> b;
      if (extra.IsNull()) b.reset(new GeomPlate_BuildPlateSurface(degree, npc, nit, tol2d, tol3d, tang));
      else b.reset(new GeomPlate_BuildPlateSurface(extra, degree, npc, nit, tol2d, tol3d, tang));
      for (size_t i = 0; i < sides.size(); ++i) {
        int ord = kind <= 1 || kind == 2 ? 1 : kind == 5 ? 2 - (int)(r.next() % 2) : (int)(r.next() % 3);
        if (kind == 7 && r.next() % 4 == 0) ord = -1;
        if (sides[i].s.IsNull()) ord = ord < 1 ? ord : 0;
        int np = 4 + (int)(r.next() % 12);
        double td = chfi ? tol3d : tol3d * r.uniform(0.5, 5), ta = chfi ? tang : tang * r.uniform(0.5, 2);
        sc += (i ? "," : "") + oracle::arr({(double)ord, (double)np, td, ta});
        b->Add(new GeomPlate_CurveConstraint(gpl::adaptor(sides[i]), ord, np, td, ta, 0.1));
      }
      if (nbb) b->SetNbBounds(nbb);
      int npt = kind == 7 ? 4 + (int)(r.next() % 6) : kind == 3 || kind == 4 ? (int)(r.next() % 4) : 0;
      bool fp = true;
      gp_Pnt mid(0, 0, 0);
      { gp_XYZ s(0, 0, 0); for (auto &x : sides) { auto a = gpl::adaptor(x); s += a->Value(a->FirstParameter()).XYZ(); } if (!sides.empty()) mid = gp_Pnt(s / (double)sides.size()); }
      for (int i = 0; i < npt; ++i) {
        int si = sides.empty() ? 0 : (int)(r.next() % sides.size());
        if (!sides.empty() && !sides[si].s.IsNull() && r.next() % 3 == 0) {
          double u = r.uniform(0, 1), v = r.uniform(0.1, 0.4);
          int ord = (int)(r.next() % 3);
          sp += (fp ? "" : ",") + oracle::arr({(double)si, u, v, (double)ord});
          b->Add(new GeomPlate_PointConstraint(u, v, sides[si].s, ord, 1e-4, 1e-2, 0.1));
        } else {
          gp_Pnt p = gpl::jitter(r, mid, 1.0);
          int ord = r.next() % 5 == 0 ? -1 : 0;
          sp += (fp ? "" : ",") + oracle::arr({p.X(), p.Y(), p.Z(), (double)ord, 0.});
          b->Add(new GeomPlate_PointConstraint(p, ord, 1e-4));
        }
        fp = false;
      }
      int apk = (int)(r.next() % 4);
      o.i("c", c).raw("con", sc + "]").raw("pt", sp + "]").a("prm", {(double)degree, (double)npc, (double)nit, tol2d, tol3d, tang, (double)nbb, (double)!extra.IsNull(), (double)apk});
      auto t0 = std::chrono::steady_clock::now();
      b->Perform();
      if (std::getenv("GPL_TIME")) std::fprintf(stderr, "case %d: %.6f s\n", c, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
      o.i("done", b->IsDone()).i("has", !b->Surface().IsNull());
      if (b->IsDone() && !b->Surface().IsNull()) {
        occ::handle<GeomPlate_Surface> s = b->Surface();
        gpl::V se, od, si, ev, d2, d3;
        auto hs = b->Sense(), ho = b->Order();
        for (int x : hs->Array1()) se.push_back(x);
        for (int x : ho->Array1()) od.push_back(x);
        o.a("err", {b->G0Error(), b->G1Error(), b->G2Error()}).a("sense", se).a("ord", od);
        double u0, u1, v0, v1;
        b->SurfInit()->Bounds(u0, u1, v0, v1);
        for (int i = 1; i < 4; ++i) for (int j = 1; j < 4; ++j) gpl::put(si, b->SurfInit()->Value(u0 + (u1 - u0) * i / 4., v0 + (v1 - v0) * j / 4.).XYZ());
        s->Bounds(u0, u1, v0, v1);
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) {
          gp_Pnt p; gp_Vec a, bb, cc, d, e;
          s->D2(u0 + (u1 - u0) * i / 2., v0 + (v1 - v0) * j / 2., p, a, bb, cc, d, e);
          for (const gp_XYZ &x : {p.XYZ(), a.XYZ(), bb.XYZ(), cc.XYZ(), d.XYZ(), e.XYZ()}) gpl::put(ev, x);
        }
        o.a("box", {u0, u1, v0, v1}).a("si", si).a("ev", ev);
        auto cu = b->Curves2d();
        for (int i = cu->Lower(); i <= cu->Upper(); ++i) ax2::putC2d(o, ("c" + std::to_string(i - 1)).c_str(), cu->Value(i));
        NCollection_Sequence<gp_XY> s2;
        NCollection_Sequence<gp_XYZ> s3;
        b->Disc2dContour(4, s2);
        b->Disc3dContour(4, 0, s3);
        for (const gp_XY &x : s2) gpl::put(d2, x);
        for (const gp_XYZ &x : s3) gpl::put(d3, x);
        o.a("d2", d2).a("d3", d3);
        std::unique_ptr<GeomPlate_MakeApprox> m;
        if (apk <= 1) {
          GeomPlate_PlateG0Criterion crit(s2, s3, std::max(1e-3, 10 * b->G0Error()));
          m.reset(new GeomPlate_MakeApprox(s, crit, 1e-3, 9, 8));
        } else m.reset(new GeomPlate_MakeApprox(s, 1e-3, 4, 7, b->G0Error(), apk - 2, apk == 3 ? GeomAbs_C0 : GeomAbs_C1));
        o.a("ae", {m->ApproxError(), m->CriterionError()});
        gpl::putBs(o, "ap", m->Surface());
      }
    } catch (const Standard_Failure &e) {
      if (std::getenv("GPL_TIME")) std::fprintf(stderr, "case %d kind %d: %s %s\n", c, kind, typeid(e).name(), e.what());
      o.i("x", 1);
    }
    return o.done();
  }
}

int main(int argc, char **argv) { gpl::cases(argc > 1 ? std::atoi(argv[1]) : 240, argc > 2 ? std::atoi(argv[2]) : -1, one); }
