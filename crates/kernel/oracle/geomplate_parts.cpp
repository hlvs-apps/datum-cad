// The parts of GeomPlate that the fillings do not reach.
// "k" 0: GeomPlate_BuildAveragePlane from points: "p" points, "o" [bound points, tol, POption, NOption].
// "k" 1: from normals "n" and points "p". Answers of both: "is" [IsPlane, IsLine], "pl" place, x, y and normal of the
// plane, "li" place and direction of the line, "b" MinMaxBox. "x" when OCCT throws.
// "k" 2: HalfSpace with "h" the normals in groups, one call for each, "o" [linear, angular tolerance]: "r" the answers,
// "q" all normals kept after each call.
// "k" 3: GeomPlate_BuildPlateSurface from arrays, or with laws "la" [first, last] for the distance and the angle on each
// curve; "in" the sides, "con" [order, points], "o" [with laws, degree, points per curve, rounds]: "ev" the surface at 9
// places, "err" the largest errors and "ei" those of each curve, made as G0Error(Index) and its sisters
// do, but with a table that is long enough and holds zeros: theirs has a place for each point asked for on a curve,
// which can be fewer or more than there are.
#include "approx2_common.hxx"
#include <functional>
#include <memory>
#define private public
#include <GeomPlate_BuildPlateSurface.hxx>
#undef private
#include "geomplate_common.hxx"
#include <GeomPlate_Aij.hxx>
#include <GeomPlate_BuildAveragePlane.hxx>
#include <Geom_Line.hxx>
#include <Law_Linear.hxx>

using gpl::V;

static gp_Vec dirOn(oracle::Rng &r, double lean) {
  gp_Vec v(r.uniform(-lean, lean), r.uniform(-lean, lean), 1);
  return v.Normalized();
}

static std::string one(int c) {
  oracle::Rng r(0x9a27 + 7919 * c);
  gpl::Obj o;
  int k = c % 4;
  o.i("c", c).i("k", k);
  try {
    if (k <= 1) {
      int n = 2 + (int)(r.next() % 12), shape = (int)(r.next() % 5);
      double size = std::pow(10., r.uniform(-2, 2));
      gp_Trsf t = ba::rigid(r);
      occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, n);
      V vp, vn;
      gp_Pnt last;
      for (int i = 1; i <= n; ++i) {
        double a = 2 * M_PI * i / n, x = size * std::cos(a) * r.uniform(0.7, 1), y = size * std::sin(a) * r.uniform(0.7, 1), z = size * r.uniform(-1, 1);
        gp_Pnt q = shape == 0 ? gp_Pnt(x, y, 0) : shape == 1 ? gp_Pnt(x, y, 0.2 * z) : shape == 2 ? gp_Pnt(x, 0, 0) : shape == 3 ? gp_Pnt(x, y, z) : (i > 1 && r.next() % 2 ? last : gp_Pnt(x, y, 1e-6 * z));
        last = q;
        if (shape != 2) q.Transform(t);
        p->SetValue(i, q);
        gpl::put(vp, q.XYZ());
      }
      o.a("p", vp);
      std::unique_ptr<GeomPlate_BuildAveragePlane> b;
      if (k == 0) {
        int nb = r.next() % 2 ? n : 2 + (int)(r.next() % (n - 1));
        double tol = std::pow(10., r.uniform(-7, -1));
        int po = 1 + (int)(r.next() % 2), no = 1 + (int)(r.next() % 2);
        o.a("o", {(double)nb, tol, (double)po, (double)no});
        b.reset(new GeomPlate_BuildAveragePlane(p, nb, tol, po, no));
      } else {
        NCollection_Sequence<gp_Vec> ns;
        double lean = r.uniform(0.01, 1.5);
        for (int i = 1 + (int)(r.next() % 7); i > 0; --i) { gp_Vec v = r.next() % 8 == 0 && !ns.IsEmpty() ? -ns.Last() : dirOn(r, lean); ns.Append(v); gpl::put(vn, v.XYZ()); }
        o.a("n", vn);
        b.reset(new GeomPlate_BuildAveragePlane(ns, p));
      }
      o.a("is", {(double)b->IsPlane(), (double)b->IsLine()});
      double q[4];
      b->MinMaxBox(q[0], q[1], q[2], q[3]);
      V pl, li;
      if (b->IsPlane()) {
        gp_Ax3 a = b->Plane()->Position();
        gpl::put(pl, a.Location().XYZ()); gpl::put(pl, a.XDirection().XYZ()); gpl::put(pl, a.YDirection().XYZ()); gpl::put(pl, a.Direction().XYZ());
        o.a("b", {q[0], q[1], q[2], q[3]});
      } else {
        gp_Ax1 a = b->Line()->Position();
        gpl::put(li, a.Location().XYZ()); gpl::put(li, a.Direction().XYZ());
      }
      o.a("pl", pl).a("li", li);
    } else if (k == 2) {
      double lt = r.next() % 2 ? 1e-6 : 1e-4, at = r.next() % 2 ? 1e-6 : 1e-3, lean = r.uniform(0.05, 4);
      NCollection_Sequence<gp_Vec> normals;
      NCollection_Sequence<GeomPlate_Aij> bset;
      std::string h = "[", q = "[";
      V res;
      gp_Vec prev(0, 0, 1);
      for (int g = 0, ng = 1 + (int)(r.next() % 5); g < ng; ++g) {
        NCollection_Sequence<gp_Vec> fresh;
        V vh, vq;
        for (int i = 1 + (int)(r.next() % 4); i > 0; --i) {
          gp_Vec v = r.next() % 10 == 0 ? prev : dirOn(r, lean);
          if (r.next() % 25 == 0) v.Reverse();
          prev = v;
          fresh.Append(v);
          gpl::put(vh, v.XYZ());
        }
        res.push_back(GeomPlate_BuildAveragePlane::HalfSpace(fresh, normals, bset, lt, at));
        res.push_back(bset.Length());
        for (const gp_Vec &v : normals) gpl::put(vq, v.XYZ());
        h += (g ? "," : "") + oracle::arr(vh);
        q += (g ? "," : "") + oracle::arr(vq);
      }
      o.raw("h", h + "]").a("o", {lt, at}).a("r", res).raw("q", q + "]");
    } else {
      int ns = 3 + (int)(r.next() % 3);
      std::vector<gpl::Side> sides = gpl::contour(r, ns, 0.1, 0.05, 0.2, false, 3, true, r.next() % 2);
      occ::handle<Geom_Surface> extra;
      gpl::roundTrip(o, sides, extra);
      bool laws = r.next() % 2;
      int degree = 2 + (int)(r.next() % 2), npc = 15 + (int)(r.next() % 6), nit = 1 + (int)(r.next() % 3);
      std::string sc = "[", sl = "[";
      std::unique_ptr<GeomPlate_BuildPlateSurface> b;
      auto tc = new NCollection_HArray1<occ::handle<Adaptor3d_Curve>>(1, ns);
      auto np = new NCollection_HArray1<int>(1, ns), ta = new NCollection_HArray1<int>(1, ns);
      if (laws) b.reset(new GeomPlate_BuildPlateSurface(degree, npc, nit, 1e-5, 1e-4, 0.01));
      for (int i = 0; i < ns; ++i) {
        int ord = sides[i].s.IsNull() ? 0 : (int)(r.next() % 3), n = 4 + (int)(r.next() % 12);
        occ::handle<Adaptor3d_Curve> a = gpl::adaptor(sides[i]);
        double d0 = std::pow(10., r.uniform(-6, -2)), d1 = std::pow(10., r.uniform(-6, -2)), a0 = r.uniform(1e-3, 0.1), a1 = r.uniform(1e-3, 0.1);
        sc += (i ? "," : "") + oracle::arr({(double)ord, (double)n});
        sl += (i ? "," : "") + oracle::arr({d0, d1, a0, a1});
        tc->SetValue(i + 1, a); np->SetValue(i + 1, n); ta->SetValue(i + 1, ord);
        if (!laws) continue;
        occ::handle<GeomPlate_CurveConstraint> cc = new GeomPlate_CurveConstraint(a, ord, n);
        occ::handle<Law_Linear> l0 = new Law_Linear(), l1 = new Law_Linear();
        l0->Set(a->FirstParameter(), d0, a->LastParameter(), d1);
        l1->Set(a->FirstParameter(), a0, a->LastParameter(), a1);
        cc->SetG0Criterion(l0);
        if (!sides[i].s.IsNull()) cc->SetG1Criterion(l1);
        b->Add(cc);
      }
      o.raw("con", sc + "]").raw("la", sl + "]").a("o", {(double)laws, (double)degree, (double)npc, (double)nit});
      if (!laws) b.reset(new GeomPlate_BuildPlateSurface(np, tc, ta, degree, nit, 1e-5, 1e-4, 0.01));
      b->Perform();
      o.i("done", b->IsDone() && !b->Surface().IsNull());
      if (b->IsDone() && !b->Surface().IsNull()) {
        V ev;
        std::string ei = "[";
        double u0, u1, v0, v1;
        occ::handle<GeomPlate_Surface> s = b->Surface();
        s->Bounds(u0, u1, v0, v1);
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) gpl::put(ev, s->Value(u0 + (u1 - u0) * i / 2., v0 + (v1 - v0) * j / 2.).XYZ());
        o.a("ev", ev).a("err", {b->G0Error(), b->G1Error(), b->G2Error()});
        if (laws) {
          for (int i = 1; i <= ns; ++i) {
            occ::handle<NCollection_HArray1<double>> e[3];
            for (auto &x : e) { x = new NCollection_HArray1<double>(1, std::max(4, b->myParCont->Value(i).Length())); x->Init(0.); }
            b->EcartContraintesMil(i, e[0], e[1], e[2]);
            V m(3, 0.);
            for (int j = 0; j < 3; ++j) for (double x : e[j]->Array1()) if (x > m[j]) m[j] = x;
            ei += (i > 1 ? "," : "") + oracle::arr(m);
          }
          o.raw("ei", ei + "]");
        }
      }
    }
  } catch (const Standard_Failure &e) {
    if (std::getenv("GPL_TIME")) std::fprintf(stderr, "case %d kind %d: %s %s\n", c, k, typeid(e).name(), e.what());
    o.i("x", 1);
  }
  return o.done();
}

int main(int argc, char **argv) { gpl::cases(argc > 1 ? std::atoi(argv[1]) : 240, argc > 2 ? std::atoi(argv[2]) : -1, one); }
