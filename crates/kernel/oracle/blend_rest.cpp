// What the other oracles of the blend layer leave out.
//   blend_rest cs <number of the solid> <cases>    BRepBlend_CSWalking with chance radii, steps, tolerances and
//                                                  deflections, both ways, with and without a search for the start
//   blend_rest axe <number of the solid> <cases>   the axis of the turn of BlendFunc_ConstRad
//   blend_rest guide <number of the solid> <cases> walks along a spline near the edge, as the builder of the fillets
//                                                  makes its guide: open, or closed with its origin at any knot
//   blend_rest ball <first> <cases>                corners of balls that do touch: a face with the ball on it and a
//                                                  fillet of its radius, of any size, place and orientation
#define BLEND_OWN_SOLIDS
#include "blend_common.hxx"
#include "blend_line.hxx"
#include "blend_nasty.hxx"
#include <BRepAdaptor_Curve.hxx>
#include <BRepBlend_AppFunc.hxx>
#include <BRepBlend_Walking.hxx>
#include <BlendFunc_CSCircular.hxx>
#include <BlendFunc_CSConstRad.hxx>
#include <ChFiDS_SurfData.hxx>
#include <ChFiKPart_ComputeData.hxx>
#include <ElSLib.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <TopOpeBRepDS_DataStructure.hxx>
#include <math_FunctionSetRoot.hxx>
#define private public
#include <BRepBlend_CSWalking.hxx>
#undef private

namespace blend {
std::vector<std::pair<std::string, TopoDS_Shape>> solids() { return {}; }
}
using namespace blend;
#define main mainKPart
#include "blend_kpart.cpp"
#undef main

static std::string flag(bool b) { return b ? "true" : "false"; }

/// A walk between two faces along a spline through points of the edge, which may lie a little beside it.
static std::string guided(const Beside& b, const std::string& name, oracle::Rng& rng) {
  auto pick = [&](int n) { return (int)(rng.next() % (uint64_t)n); };
  double f, l;
  occ::handle<Geom_Curve> c = BRep_Tool::Curve(b.e, f, l);
  bool closed = c->Value(f).Distance(c->Value(l)) < 1e-6;
  int n = 6 + pick(12);
  double off = pick(3) ? 0 : 1e-3;
  occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, n);
  occ::handle<NCollection_HArray1<double>> t = new NCollection_HArray1<double>(1, closed ? n + 1 : n);
  GeomAdaptor_Curve len(c, f, l);
  for (int i = 1; i <= n; i++) {
    double w = f + (l - f) * (i - 1) / (closed ? n : n - 1);
    p->SetValue(i, c->Value(w).Translated(gp_Vec(rng.uniform(-off, off), rng.uniform(-off, off), rng.uniform(-off, off))));
    t->SetValue(i, i == 1 ? 0 : t->Value(i - 1) + p->Value(i).Distance(p->Value(i - 1)));
  }
  if (closed) t->SetValue(n + 1, t->Value(n) + p->Value(n).Distance(p->Value(1)));
  GeomAPI_Interpolate it(p, t, closed, 1e-9);
  it.Perform();
  if (!it.IsDone()) return "";
  occ::handle<Geom_BSplineCurve> bs = it.Curve();
  std::vector<double> poles, knots;
  for (int i = 1; i <= bs->NbPoles(); i++) add(poles, bs->Pole(i));
  for (int i = 1; i <= bs->NbKnots(); i++) { knots.push_back(bs->Knot(i)); knots.push_back(bs->Multiplicity(i)); }
  Spine sp;
  sp.periodic = closed;
  sp.first = bs->FirstParameter();
  sp.last = bs->LastParameter();
  sp.el = new ChFiDS_ElSpine();
  sp.el->SetCurve(bs);
  double origin = 0;
  if (closed && pick(2)) origin = bs->Knot(2 + pick(bs->NbKnots() - 2)) + (pick(4) == 0 ? 0.01 : 0);
  if (!closed && pick(2)) { double d = 0.05 * (sp.last - sp.first); sp.first -= d; sp.last += d; }
  double period = sp.last - sp.first;
  if (origin != 0) { sp.first = origin; sp.last = origin + period; }
  sp.el->FirstParameter(sp.first);
  sp.el->LastParameter(sp.last);
  if (closed) sp.el->SetPeriodic(true);
  if (origin != 0) sp.el->SetOrigin(origin);
  double L = sp.last - sp.first, r = std::pow(10, rng.uniform(-1.2, 0.4)), pdep = sp.first + rng.uniform(0.02, 0.98) * L;
  double tol = 1e-4, step = L / rng.uniform(2, 20), fleche = r * rng.uniform(0.005, 0.05), tolguide = sp.el->Resolution(tol);
  int what = pick(3);
  bool back = pick(2);
  gp_Pnt q;
  gp_Vec d;
  sp.el->D1(pdep, q, d);
  math_Vector sol(1, 4);
  if (!beside(b.F1, b.s1, q, d, r, sol(1), sol(2)) || !beside(b.F2, b.s2, q, d, r, sol(3), sol(4))) return "";
  std::string s = headOf(b, "guide", name, sp) + ",\"poles\":" + arr(poles) + ",\"knots\":" + arr(knots) + ",\"degree\":" + std::to_string(bs->Degree()) + ",\"origin\":" + num(origin) +
                  ",\"what\":" + std::to_string(what) + ",\"r\":" + num(r) + ",\"pdep\":" + num(pdep) + ",\"num\":" + arr({step, fleche, tolguide}) + ",\"back\":" + flag(back) +
                  ",\"start\":" + arr({sol(1), sol(2), sol(3), sol(4)});
  try {
    std::unique_ptr<Blend_Function> fn;
    std::unique_ptr<Blend_FuncInv> fi;
    if (what == 0) {
      auto a = std::make_unique<BlendFunc_ConstRad>(b.s1, b.s2, sp.el);
      auto i = std::make_unique<BlendFunc_ConstRadInv>(b.s1, b.s2, sp.el);
      a->Set(r, b.choix); a->Set(BlendFunc_Rational); i->Set(r, b.choix);
      fn = std::move(a); fi = std::move(i);
    } else if (what == 1) {
      occ::handle<Law_S> law = new Law_S();
      law->Set(sp.first, r, sp.last, 1.3 * r);
      auto a = std::make_unique<BlendFunc_EvolRad>(b.s1, b.s2, sp.el, law);
      auto i = std::make_unique<BlendFunc_EvolRadInv>(b.s1, b.s2, sp.el, law);
      a->Set(b.choix); a->Set(BlendFunc_Rational); i->Set(b.choix);
      fn = std::move(a); fi = std::move(i);
    } else {
      auto a = std::make_unique<BlendFunc_Chamfer>(b.s1, b.s2, sp.el);
      auto i = std::make_unique<BlendFunc_ChamfInv>(b.s1, b.s2, sp.el);
      a->Set(r, 0.7 * r, b.choix); i->Set(r, 0.7 * r, b.choix);
      fn = std::move(a); fi = std::move(i);
    }
    occ::handle<BRepTopAdaptor_TopolTool> d1 = new BRepTopAdaptor_TopolTool(b.s1), d2 = new BRepTopAdaptor_TopolTool(b.s2);
    BRepBlend_Walking walk(b.s1, b.s2, d1, d2, sp.el);
    walk.Check2d(false);
    walk.Perform(*fn, *fi, pdep, back ? sp.first : sp.last, step, tol, tolguide, sol, fleche, true);
    s += ",\"done\":" + flag(walk.IsDone());
    if (walk.IsDone()) {
      walk.Complete(*fn, *fi, back ? sp.last : sp.first);
      occ::handle<BRepBlend_Line> line = walk.Line();
      s += "," + lineOf(line);
      // This puts sections into the line.
      s += approx(new BRepBlend_AppFunc(line, *fn, TOL3D, TOL2D), line);
    }
  } catch (Standard_Failure const&) { s += ",\"raised\":true"; }
  return s + "}";
}

static int onSolid(const std::string& what, int seed, int want) {
  oracle::Out out;
  out.begin("blend_rest");
  std::string name;
  TopoDS_Shape built = nasty::solid(seed, name);
  if (built.IsNull()) { out.end(); return 0; }
  Written written = asWritten(built);
  TopTools_IndexedMapOfShape faces, edges;
  TopExp::MapShapes(written.shape, TopAbs_FACE, faces);
  TopExp::MapShapes(written.shape, TopAbs_EDGE, edges);
  TopTools_IndexedDataMapOfShapeListOfShape ef;
  TopExp::MapShapesAndAncestors(written.shape, TopAbs_EDGE, TopAbs_FACE, ef);
  out.case_("{\"kind\":\"solid\",\"name\":" + str(name) + ",\"brep\":" + brep(written) + ",\"domains\":[]}");
  std::vector<Beside> all = besides(faces, edges, ef);
  oracle::Rng rng(7001ull * seed + 11);
  auto pick = [&](int n) { return (int)(rng.next() % (uint64_t)n); };
  for (int c = 0; c < want && !all.empty(); c++) {
    Beside b = all[pick((int)all.size())];
    if (pick(2)) {
      std::swap(b.f1, b.f2); std::swap(b.F1, b.F2); std::swap(b.s1, b.s2);
      b.choix = ChFi3d::ConcaveSide(*b.s1, *b.s2, b.e, b.or1, b.or2);
    }
    if (pick(6) == 0) b.choix = 1 + pick(8);
    if (what == "guide") {
      std::string one = guided(b, name, rng);
      if (!one.empty()) out.case_(one);
      continue;
    }
    Spine sp = spineOf(b.e, false);
    double len = sp.last - sp.first, r = std::pow(10, rng.uniform(-1.3, 0.6));
    if (what == "axe") {
      BlendFunc_ConstRad f(b.s1, b.s2, sp.el);
      std::vector<double> at, v;
      for (int i = 0; i < 4; i++) {
        double w = i == 0 ? sp.first : i == 1 ? sp.last : rng.uniform(sp.first, sp.last);
        at.push_back(w);
        gp_Ax1 a = f.AxeRot(w);
        add(v, a.Location());
        add(v, gp_Vec(a.Direction()));
      }
      out.case_(headOf(b, "axe", name, sp) + ",\"at\":" + arr(at) + ",\"axes\":" + arr(v) + "}");
      continue;
    }
    // The solver of the walk starts from chance numbers near the edge, or from a section that is known.
    bool circular = pick(2), appro = pick(2), back = pick(3) == 0, complete = pick(4) != 0;
    double pdep = sp.first + rng.uniform(0.02, 0.98) * len, step = len / rng.uniform(1.2, 30), tol = std::pow(10, rng.uniform(-6, -3));
    double fleche = r * std::pow(10, rng.uniform(-3.5, -0.7)), tolguide = tol * std::pow(10, rng.uniform(-1, 0.5));
    gp_Pnt p;
    gp_Vec t;
    sp.el->D1(pdep, p, t);
    math_Vector start(1, circular ? 2 : 3), sol(1, circular ? 2 : 3);
    if (!beside(b.F1, b.s1, p, t, r, start(1), start(2))) continue;
    if (!circular) start(3) = pdep;
    sol = start;
    std::string s = headOf(b, "cs_free", name, sp) + ",\"circular\":" + flag(circular) + ",\"r\":" + num(r) + ",\"appro\":" + flag(appro) + ",\"back\":" + flag(back) +
                    ",\"complete\":" + flag(complete) + ",\"pdep\":" + num(pdep) + ",\"num\":" + arr({step, tol, fleche, tolguide});
    std::unique_ptr<Blend_CSFunction> f;
    occ::handle<BRepAdaptor_Curve> k = new BRepAdaptor_Curve(b.e);
    try {
      if (circular) {
        occ::handle<Law_Linear> law = new Law_Linear();
        law->Set(sp.first, sp.first, sp.last, sp.last);
        auto q = std::make_unique<BlendFunc_CSCircular>(b.s1, k, sp.el, law);
        q->Set(r, b.choix);
        f = std::move(q);
      } else {
        auto q = std::make_unique<BlendFunc_CSConstRad>(b.s1, k, sp.el);
        q->Set(r, b.choix);
        f = std::move(q);
      }
      int n = start.Length();
      if (!appro) {
        f->Set(pdep);
        math_Vector to(1, n), inf(1, n), sup(1, n);
        f->GetTolerance(to, tol);
        f->GetBounds(inf, sup);
        math_FunctionSetRoot rs(*f, to, 30);
        rs.Perform(*f, start, inf, sup);
        if (!rs.IsDone()) continue;
        rs.Root(sol);
      }
      std::vector<double> z;
      for (int i = 1; i <= n; i++) z.push_back(sol(i));
      s += ",\"start\":" + arr(z);
      BRepBlend_CSWalking walk(k, b.s1, new BRepTopAdaptor_TopolTool(b.s1));
      walk.Perform(*f, pdep, back ? sp.first : sp.last, step, tol, tolguide, sol, fleche, appro);
      s += ",\"done\":" + flag(walk.done);
      if (walk.done) {
        if (complete) walk.Complete(*f, back ? sp.last : sp.first);
        s += "," + lineOf(walk.line);
      }
    } catch (Standard_Failure const&) { s += ",\"raised\":true"; }
    out.case_(s + "}");
  }
  out.end();
  return 0;
}

/// A ball of radius r with its centre at c. The first face touches it at one point: a plane, a cylinder, a cone or a ball
/// from inside or outside. The second one is a fillet of the same radius, which touches it along a circle: a cylinder
/// or a torus, or another ball.
static int balls(int first, int want) {
  oracle::Out out;
  out.begin("blend_ball");
  for (int c = first; c < first + want; c++) {
    oracle::Rng rng(90001ull * c + 13);
    auto pick = [&](int n) { return (int)(rng.next() % (uint64_t)n); };
    auto dir = [&] {
      for (;;) {
        gp_Vec v(rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-1, 1));
        if (pick(4) == 0) v = gp_Vec(pick(3) - 1, pick(3) - 1, pick(3) - 1);
        if (v.Magnitude() > 0.1) return gp_Dir(v);
      }
    };
    double size = std::pow(10, rng.uniform(-2, 2)), r = size * rng.uniform(0.1, 1);
    gp_Pnt C(size * rng.uniform(-9, 9), size * rng.uniform(-9, 9), size * rng.uniform(-9, 9));
    if (pick(5) == 0) C = gp_Pnt(0, 0, 0);
    std::vector<double> in{r};
    // The axes made again from the printed numbers, as the test makes them.
    auto keep = [&](gp_Ax3& a) {
      add(in, a.Location());
      add(in, gp_Vec(a.Direction()));
      add(in, gp_Vec(a.XDirection()));
      in.push_back(a.Direct());
      gp_Ax3 b(a.Location(), gp_Dir(a.Direction().X(), a.Direction().Y(), a.Direction().Z()), gp_Dir(a.XDirection().X(), a.XDirection().Y(), a.XDirection().Z()));
      if (!a.Direct()) b.YReverse();
      a = b;
    };
    // The first face: the contact lies at C - r n, where n is its normal towards the ball.
    gp_Dir n = dir(), side = dir();
    while (std::abs(n.Dot(side)) > 0.95) side = dir();
    int k1 = pick(3), k2 = pick(3), bits = pick(16);
    gp_Pnt touch = C.Translated(gp_Vec(n) * -r);
    occ::handle<Geom_Surface> g1, g2;
    double R = size * rng.uniform(1.2, 6), u, v;
    if (k1 == 0) {
      gp_Ax3 a(touch.Translated(gp_Vec(n.Crossed(side)) * (size * rng.uniform(-2, 2))), n, side);
      if (pick(3) == 0) a.YReverse();
      keep(a);
      g1 = new Geom_Plane(a);
      ElSLib::Parameters(gp_Pln(a), touch, u, v);
      R = 0;
    } else {
      // Outside of a cylinder or a ball of radius R.
      gp_Dir z = k1 == 1 ? n.Crossed(side) : dir();
      while (z.IsParallel(n, 0.1)) z = dir();
      gp_Ax3 a(touch.Translated(gp_Vec(n) * -R), z, side.IsParallel(z, 0.05) ? n : side);
      if (pick(3) == 0) a.YReverse();
      keep(a);
      if (k1 == 1) { gp_Cylinder q(a, R); g1 = new Geom_CylindricalSurface(q); ElSLib::Parameters(q, touch, u, v); }
      else { gp_Sphere q(a, R); g1 = new Geom_SphericalSurface(q); ElSLib::Parameters(q, touch, u, v); }
    }
    gp_Pnt2d P(u, v);
    // The second face: the ball sits inside of it.
    gp_Dir axis = dir(), x = dir();
    while (axis.IsParallel(n, 0.1)) axis = dir();
    while (x.IsParallel(axis, 0.1)) x = dir();
    double R2 = r * rng.uniform(1.1, 6), u1 = rng.uniform(0, 6.28), u2 = u1 + rng.uniform(0.05, 2.8) * (pick(2) ? 1 : -1), along = rng.uniform(-3, 3);
    gp_Pnt2d q1, q2;
    if (k2 == 0) {
      gp_Ax3 a(C.Translated(gp_Vec(axis) * (along * size)), axis, x);
      if (pick(3) == 0) a.YReverse();
      keep(a);
      g2 = new Geom_CylindricalSurface(a, r);
      q1 = gp_Pnt2d(u1, -along * size * (gp_Vec(axis).Dot(gp_Vec(a.Direction()))));
      q2 = gp_Pnt2d(u2, q1.Y());
    } else if (k2 == 1) {
      // The centre lies on the circle of the torus at the angle `along`.
      gp_Ax3 a(gp_Pnt(0, 0, 0), axis, x);
      gp_Vec to = gp_Vec(a.XDirection()) * (R2 * std::cos(along)) + gp_Vec(a.YDirection()) * (R2 * std::sin(along));
      a.SetLocation(C.Translated(-to));
      keep(a);
      g2 = new Geom_ToroidalSurface(a, R2, r);
      if (along < 0) along += 2 * M_PI;
      q1 = gp_Pnt2d(along, u1);
      q2 = gp_Pnt2d(along, u2);
    } else {
      gp_Ax3 a(C, axis, x);
      keep(a);
      g2 = new Geom_SphericalSurface(a, r);
      q1 = gp_Pnt2d(u1, rng.uniform(-1.5, 1.5));
      q2 = gp_Pnt2d(u2, rng.uniform(-1.5, 1.5));
    }
    // The orientation that points from the face to the ball, or in some cases the wrong one.
    gp_Pnt at;
    gp_Vec du, dv;
    g1->D1(u, v, at, du, dv);
    TopAbs_Orientation or1 = du.Crossed(dv).Dot(gp_Vec(n)) > 0 ? TopAbs_FORWARD : TopAbs_REVERSED;
    if (pick(12) == 0) or1 = TopAbs::Reverse(or1);
    auto ori = [&](int b) { return bits >> b & 1 ? TopAbs_REVERSED : TopAbs_FORWARD; };
    std::vector<double> uv{P.X(), P.Y(), q1.X(), q1.Y(), q2.X(), q2.Y()};
    std::string s = "{\"kind\":\"ball\",\"solid\":\"\",\"what\":[" + std::to_string(k1) + "," + std::to_string(k2) + "],\"in\":" + arr(in) + ",\"radii\":" + arr({R, R2}) +
                    ",\"uv\":" + arr(uv) + ",\"turned\":" + arr({(double)ori(0), (double)ori(1), (double)or1, (double)ori(3)}) + ",\"centre\":" + arr({C.X(), C.Y(), C.Z()}) + ",\"out\":";
    try {
      TopOpeBRepDS_DataStructure ds;
      occ::handle<ChFiDS_SurfData> d = new ChFiDS_SurfData();
      occ::handle<GeomAdaptor_Surface> s1 = new GeomAdaptor_Surface(g1), s2 = new GeomAdaptor_Surface(g2);
      bool ok = ChFiKPart_ComputeData::ComputeCorner(ds, d, s1, s2, ori(0), ori(1), or1, ori(3), r, P, q1, q2);
      out.case_(s + dump(ds, d, ok) + "}");
    } catch (std::exception const&) { out.case_(s + "\"raised\"}"); }
  }
  out.end();
  return 0;
}

int main(int argc, char** argv) {
  if (argc < 4) return 2;
  std::string what = argv[1];
  std::cout.rdbuf(nullptr);
  int a = std::atoi(argv[2]), b = std::atoi(argv[3]);
  return what == "ball" ? balls(a, b) : onSolid(what, a, b);
}
