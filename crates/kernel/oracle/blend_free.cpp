// Walks with chance numbers on the solids of blend_nasty.hxx: any size of the body, radius, law, form of the section,
// tolerance, step and deflection, and at the sections every query of the blend function: value and matrix, points,
// tangents, section with derivatives, tolerances, intervals, sizes.
//   blend_free <number of the solid> <number of cases>
#define BLEND_OWN_SOLIDS
#include "blend_common.hxx"
#include "blend_line.hxx"
#include "blend_nasty.hxx"
#include <BRepBlend_AppFunc.hxx>
#include <BRepBlend_AppFuncRst.hxx>
#include <BRepBlend_AppFuncRstRst.hxx>
#include <BRepBlend_RstRstLineBuilder.hxx>
#include <BRepBlend_SurfRstLineBuilder.hxx>
#include <BRepBlend_Walking.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BlendFunc_CSCircular.hxx>
#include <BlendFunc_CSConstRad.hxx>
#include <Law_Composite.hxx>
#include <Law_Constant.hxx>
#include <Law_Interpol.hxx>
#include <math_FunctionSetRoot.hxx>
#include <math_Matrix.hxx>
#include <tuple>

using namespace blend;

struct How {
  double tol3d, tol2d, step, fleche, pdep;
  bool appro, check2d;
  int shape, cont, degmax, segmax;
  std::string json() const {
    return "[" + num(tol3d) + "," + num(tol2d) + "," + num(step) + "," + num(fleche) + "," + num(pdep) + "," + std::to_string(appro) + "," + std::to_string(check2d) + "," +
           std::to_string(shape) + "," + std::to_string(cont) + "," + std::to_string(degmax) + "," + std::to_string(segmax) + "]";
  }
};

static std::string approxFree(const occ::handle<Approx_SweepFunction>& f, const occ::handle<BRepBlend_Line>& l, const How& h) {
  if (l->NbPoints() < 2) return "";
  double a = l->Point(1).Parameter(), b = l->Point(l->NbPoints()).Parameter();
  try {
    BRepBlend_AppSurface s(f, a, b, h.tol3d, h.tol2d, 0.1, (GeomAbs_Shape)h.cont, h.degmax, h.segmax);
    if (!s.IsDone()) return ",\"app\":{\"done\":false}";
    int ud, vd, nu, nv, ku, kv;
    s.SurfShape(ud, vd, nu, nv, ku, kv);
    std::vector<double> p, w, k, c;
    for (int i = 1; i <= nu; i++)
      for (int j = 1; j <= nv; j++) { add(p, s.SurfPoles()(i, j)); w.push_back(s.SurfWeights()(i, j)); }
    for (int i = 1; i <= ku; i++) { k.push_back(s.SurfUKnots()(i)); k.push_back(s.SurfUMults()(i)); }
    for (int i = 1; i <= kv; i++) { k.push_back(s.SurfVKnots()(i)); k.push_back(s.SurfVMults()(i)); }
    for (int i = 1; i <= s.NbCurves2d(); i++) {
      const NCollection_Array1<gp_Pnt2d>& q = s.Curve2dPoles(i);
      for (int j = q.Lower(); j <= q.Upper(); j++) { c.push_back(q(j).X()); c.push_back(q(j).Y()); }
    }
    double t3, t2;
    s.TolReached(t3, t2);
    return ",\"app\":{\"done\":true,\"shape\":[" + std::to_string(ud) + "," + std::to_string(vd) + "," + std::to_string(nu) + "," + std::to_string(nv) +
           "],\"poles\":" + arr(p) + ",\"weights\":" + arr(w) + ",\"knots\":" + arr(k) + ",\"curves\":" + arr(c) + ",\"tol\":" + arr({t3, t2}) + "}";
  } catch (Standard_Failure const&) { return ",\"app\":{\"done\":false}"; }
}

/// NaN for a query that raises.
template <class F> static void tried(std::vector<double>& v, F f) {
  size_t n = v.size();
  try { f(); } catch (Standard_Failure const&) { v.resize(n); v.push_back(std::nan("")); }
}

/// Everything that a blend function tells at a parameter of the guide.
static std::string queries(Blend_AppFunction& f, double w, const math_Vector& x, const std::function<Blend_Point()>& point, double tol, int npol2d) {
  std::vector<double> v, d;
  int n = f.NbVariables(), m = f.NbEquations();
  tried(v, [&] {
    f.Set(w);
    math_Vector F(1, m);
    math_Matrix D(1, m, 1, n);
    v.push_back(f.Value(x, F));
    for (int i = 1; i <= m; i++) v.push_back(F(i));
    v.push_back(f.Derivatives(x, D));
    for (int i = 1; i <= m; i++) for (int j = 1; j <= n; j++) v.push_back(D(i, j));
    v.push_back(f.Values(x, F, D));
    for (int i = 1; i <= m; i++) { v.push_back(F(i)); for (int j = 1; j <= n; j++) v.push_back(D(i, j)); }
  });
  tried(v, [&] { v.push_back(f.IsSolution(x, tol)); add(v, f.Pnt1()); add(v, f.Pnt2()); v.push_back(f.IsRational()); });
  tried(v, [&] { double s = f.GetMinimalDistance(); v.push_back(s); });
  tried(v, [&] { double s = f.GetSectionSize(); v.push_back(s); });
  int np = 0, nk = 0, deg = 0, n2 = 0;
  tried(v, [&] { f.GetShape(np, nk, deg, n2); for (int k : {np, nk, deg, n2}) v.push_back(k); });
  if (np < 1 || nk < 1) return arr(v);
  tried(v, [&] { NCollection_Array1<double> k(1, nk); NCollection_Array1<int> u(1, nk); f.Knots(k); f.Mults(u); for (int i = 1; i <= nk; i++) { v.push_back(k(i)); v.push_back(u(i)); } });
  tried(v, [&] { NCollection_Array1<double> k(1, np); f.GetMinimalWeight(k); for (int i = 1; i <= np; i++) v.push_back(k(i)); });
  tried(v, [&] { math_Vector a(1, np, 0.0), b(1, np, 0.0); f.GetTolerance(1e-4, 1e-3, 0.01, a, b); for (int i = 1; i <= np; i++) { v.push_back(a(i)); v.push_back(b(i)); } });
  tried(v, [&] { math_Vector a(1, n); f.GetTolerance(a, 1e-3); for (int i = 1; i <= n; i++) v.push_back(a(i)); });
  tried(v, [&] { math_Vector a(1, n), b(1, n); f.GetBounds(a, b); for (int i = 1; i <= n; i++) { v.push_back(a(i)); v.push_back(b(i)); } });
  for (GeomAbs_Shape s : {GeomAbs_C0, GeomAbs_C1, GeomAbs_C2})
    tried(v, [&] { int k = f.NbIntervals(s); NCollection_Array1<double> t(1, k + 1); f.Intervals(t, s); v.push_back(k); for (int i = 1; i <= k + 1; i++) v.push_back(t(i)); });
  for (int i = 1; i <= n2; i++) tried(v, [&] { double a = 0, b = 0; f.Resolution(i, 1e-3, a, b); v.push_back(a); v.push_back(b); });
  Blend_Point P = point();
  NCollection_Array1<gp_Pnt> p(1, np);
  NCollection_Array1<gp_Vec> dp(1, np), d2p(1, np);
  NCollection_Array1<gp_Pnt2d> q(1, npol2d);
  NCollection_Array1<gp_Vec2d> dq(1, npol2d), d2q(1, npol2d);
  NCollection_Array1<double> g(1, np), dg(1, np), d2g(1, np);
  auto put = [&](int order) {
    for (int i = 1; i <= np; i++) { add(v, p(i)); v.push_back(g(i)); if (order > 0) { add(v, dp(i)); v.push_back(dg(i)); } if (order > 1) { add(v, d2p(i)); v.push_back(d2g(i)); } }
    for (int i = 1; i <= n2; i++) { v.push_back(q(i).X()); v.push_back(q(i).Y()); if (order > 0) add(v, dq(i)); if (order > 1) add(v, d2q(i)); }
  };
  tried(v, [&] { f.Section(P, p, q, g); put(0); });
  tried(v, [&] { bool ok = f.Section(P, p, dp, q, dq, g, dg); v.push_back(ok); if (ok) put(1); });
  tried(v, [&] { bool ok = f.Section(P, p, dp, d2p, q, dq, d2q, g, dg, d2g); v.push_back(ok); if (ok) put(2); });
  return arr(v);
}

/// Everything that an inverse function tells at one point.
template <class F> static void inverse(std::vector<double>& v, F& f, const math_Vector& x, double tol) {
  int n = f.NbVariables(), m = f.NbEquations();
  tried(v, [&] {
    math_Vector F1(1, m);
    math_Matrix D(1, m, 1, n);
    v.push_back(f.Value(x, F1));
    for (int i = 1; i <= m; i++) v.push_back(F1(i));
  });
  tried(v, [&] {
    math_Matrix D(1, m, 1, n);
    v.push_back(f.Derivatives(x, D));
    for (int i = 1; i <= m; i++) for (int j = 1; j <= n; j++) v.push_back(D(i, j));
  });
  tried(v, [&] {
    math_Vector F1(1, m);
    math_Matrix D(1, m, 1, n);
    v.push_back(f.Values(x, F1, D));
    for (int i = 1; i <= m; i++) { v.push_back(F1(i)); for (int j = 1; j <= n; j++) v.push_back(D(i, j)); }
  });
  tried(v, [&] { math_Vector a(1, n), b(1, n), c(1, n); f.GetTolerance(a, tol); f.GetBounds(b, c); for (int i = 1; i <= n; i++) { v.push_back(a(i)); v.push_back(b(i)); v.push_back(c(i)); } });
  tried(v, [&] { v.push_back(f.IsSolution(x, tol)); });
}

/// Only BlendFunc_ConstRad sets its kind of conversion for a linear section.
static BlendFunc_SectionShape evolForm(BlendFunc_SectionShape s) { return s == BlendFunc_Linear ? BlendFunc_Polynomial : s; }

static math_Vector vec(std::initializer_list<double> l) {
  math_Vector v(1, (int)l.size());
  int i = 1;
  for (double x : l) v(i++) = x;
  return v;
}

static std::vector<double> list(const math_Vector& v) {
  std::vector<double> r;
  for (int i = v.Lower(); i <= v.Upper(); i++) r.push_back(v(i));
  return r;
}

static bool solveFree(Blend_AppFunction& f, double pdep, const math_Vector& start, math_Vector& sol, double tol3d) {
  int n = f.NbVariables();
  math_Vector tol(1, n), inf(1, n), sup(1, n);
  f.Set(pdep);
  f.GetTolerance(tol, tol3d);
  f.GetBounds(inf, sup);
  math_FunctionSetRoot rs(f, tol, 30);
  rs.Perform(f, start, inf, sup);
  if (!rs.IsDone()) return false;
  rs.Root(sol);
  return f.IsSolution(sol, tol3d);
}

int main(int argc, char** argv) {
  int seed = std::atoi(argv[1]), want = std::atoi(argv[2]);
  std::cout.rdbuf(nullptr);
  oracle::Out out;
  out.begin("blend_free");
  std::string name;
  TopoDS_Shape built = nasty::solid(seed, name);
  oracle::Rng rng(1000003ull * seed + 5);
  if (built.IsNull()) { out.end(); return 0; }
  const double sizes[] = {1, 1, 0.01, 0.1, 20, 1000};
  double size = sizes[rng.next() % 6];
  if (size != 1) {
    gp_Trsf t;
    t.SetScale(gp_Pnt(0, 0, 0), size);
    built = BRepBuilderAPI_Transform(built, t, true).Shape();
  }
  Written written = asWritten(built);
  TopTools_IndexedMapOfShape faces, edges;
  TopExp::MapShapes(written.shape, TopAbs_FACE, faces);
  TopExp::MapShapes(written.shape, TopAbs_EDGE, edges);
  out.case_("{\"kind\":\"solid\",\"name\":" + str(name) + ",\"size\":" + num(size) + ",\"brep\":" + brep(written) + ",\"domains\":[]}");
  TopTools_IndexedDataMapOfShapeListOfShape ef;
  TopExp::MapShapesAndAncestors(written.shape, TopAbs_EDGE, TopAbs_FACE, ef);
  std::vector<Beside> all = besides(faces, edges, ef);
  if (all.empty()) { out.end(); return 0; }
  auto pick = [&](int n) { return (int)(rng.next() % (uint64_t)n); };
  for (int c = 0; c < want; c++) {
    Beside b = all[pick((int)all.size())];
    if (pick(2)) {
      std::swap(b.f1, b.f2); std::swap(b.F1, b.F2); std::swap(b.s1, b.s2);
      b.choix = ChFi3d::ConcaveSide(*b.s1, *b.s2, b.e, b.or1, b.or2);
    }
    if (pick(5) == 0) b.choix = 1 + pick(8);  // another side of the faces
    Spine sp = spineOf(b.e, pick(2));
    double len = sp.last - sp.first;
    How h;
    h.pdep = sp.first + rng.uniform(0.05, 0.95) * len;
    gp_Pnt p;
    gp_Vec t;
    sp.el->D1(h.pdep, p, t);
    int kind = pick(4);  // 0 and 1: two surfaces, 2: a restriction, 3: two restrictions
    occ::handle<BRepTopAdaptor_TopolTool> d1 = new BRepTopAdaptor_TopolTool(b.s1), d2 = new BRepTopAdaptor_TopolTool(b.s2);
    int k1 = 0, k2 = 0;
    TopoDS_Edge e1, e2;
    occ::handle<Adaptor2d_Curve2d> pc1, pc2;
    double at1 = 0, at2 = 0, r = size * std::pow(10, rng.uniform(-1.7, 0.7));
    if (kind >= 2) {
      auto on2 = arcsOf(ef, b.F2, b.e), on1 = arcsOf(ef, b.F1, b.e);
      if (on2.empty() || on1.empty()) continue;
      std::tie(k2, e2) = on2[pick((int)on2.size())];
      std::tie(k1, e1) = on1[pick((int)on1.size())];
      if (e1.IsSame(e2)) continue;
      pc1 = arcOf(d1, k1);
      pc2 = arcOf(d2, k2);
      at1 = nearest(b.s1, pc1, p);
      at2 = nearest(b.s2, pc2, p);
      gp_Pnt2d a = pc1->Value(at1), c2 = pc2->Value(at2);
      gp_Pnt q1 = b.s1->Value(a.X(), a.Y()), q2 = b.s2->Value(c2.X(), c2.Y());
      // A ball that can reach the edges.
      r = kind == 3 ? 0.5 * q1.Distance(q2) * rng.uniform(1.02, 2.5) : p.Distance(q2) * rng.uniform(0.5, 1.6);
      if (r < 1e-3 * size) continue;
    }
    double r2 = r * rng.uniform(0.5, 1.6);
    h.tol3d = std::pow(10, rng.uniform(-6, -3)) * (pick(2) ? size : 1);
    h.tol2d = h.tol3d * (pick(2) ? 0.1 : 0.01);
    h.step = len / rng.uniform(3, 25);
    h.fleche = r * rng.uniform(0.003, 0.1);
    h.appro = pick(2);
    h.check2d = pick(2);
    h.shape = pick(4);
    const GeomAbs_Shape cs[] = {GeomAbs_C0, GeomAbs_C1, GeomAbs_C2, GeomAbs_C2};
    h.cont = (int)cs[pick(4)];
    h.degmax = 5 + pick(6);
    h.segmax = 1 + pick(40);
    int law = pick(5);
    occ::handle<Law_Function> lw;
    std::vector<double> lawv{sp.first, r, sp.last, r2};
    if (law < 2) { occ::handle<Law_Linear> l = new Law_Linear(); l->Set(sp.first, r, sp.last, r2); lw = l; }
    else if (law == 2) { occ::handle<Law_S> l = new Law_S(); l->Set(sp.first, r, sp.last, r2); lw = l; }
    else if (law == 4) {
      // Constant, then a change, then constant: as the radii of a fillet along several edges.
      double m1 = sp.first + 0.3 * len, m2 = sp.first + 0.6 * len;
      lawv = {sp.first, r, m1, m2, r2, sp.last};
      occ::handle<Law_Composite> l = new Law_Composite(sp.first, sp.last, 1e-9);
      occ::handle<Law_Constant> a = new Law_Constant(), z = new Law_Constant();
      a->Set(r, sp.first, m1);
      z->Set(r2, m2, sp.last);
      occ::handle<Law_S> k = new Law_S();
      k->Set(m1, r, m2, r2);
      l->ChangeLaws().Append(a);
      l->ChangeLaws().Append(k);
      l->ChangeLaws().Append(z);
      lw = l;
    }
    else {
      NCollection_Array1<gp_Pnt2d> q(1, 4);
      lawv.clear();
      for (int i = 0; i < 4; i++) {
        double at = sp.first + len * (i == 0 ? 0 : i == 3 ? 1 : i / 3. + rng.uniform(-0.1, 0.1)), v = r * rng.uniform(0.7, 1.4);
        q(i + 1) = gp_Pnt2d(at, v);
        lawv.push_back(at);
        lawv.push_back(v);
      }
      occ::handle<Law_Interpol> l = new Law_Interpol();
      l->Set(q, false);
      lw = l;
    }
    double tolguide = sp.el->Resolution(h.tol3d);
    // The ends of the edge as vertices of the spine, with tangents that are a little off.
    std::vector<double> verts;
    if (pick(2)) {
      double ef1, el1;
      BRep_Tool::Range(b.e, ef1, el1);
      double off = pick(2) ? 0 : pick(2) ? 5e-4 : 3e-3;
      for (double w : {ef1, el1}) {
        gp_Pnt q;
        gp_Vec d;
        sp.el->D1(w, q, d);
        d.Normalize();
        d += gp_Vec(rng.uniform(-off, off), rng.uniform(-off, off), rng.uniform(-off, off));
        q.Translate(gp_Vec(rng.uniform(-off, off), rng.uniform(-off, off), rng.uniform(-off, off)) * (0.1 * size));
        for (double x : {q.X(), q.Y(), q.Z(), d.X(), d.Y(), d.Z()}) verts.push_back(x);
        sp.el->AddVertexWithTangent(gp_Ax1(q, gp_Dir(d)));
      }
      verts.push_back(ef1);
      verts.push_back(el1);
      double a = sp.el->FirstParameter(), z = sp.el->LastParameter();
      sp.el->FirstParameter(ef1);
      sp.el->LastParameter(el1);
      sp.el->SaveFirstParameter();
      sp.el->SaveLastParameter();
      sp.el->FirstParameter(a);
      sp.el->LastParameter(z);
    }
    std::string extra = ",\"verts\":" + arr(verts);
    // Backwards, in two parts, and with sections that are known before.
    bool back = pick(3) == 0;
    int parts = pick(4), known = pick(4) == 0;
    double to = back ? sp.first : sp.last, other = back ? sp.last : sp.first;
    extra += std::string(",\"back\":") + (back ? "true" : "false") + ",\"parts\":" + std::to_string(parts);
    // The point of the edge itself, where the two contacts are the same point, and one beside it.
    if (c % 3 == 0) {
      // Any two faces of the body in half of the cases.
      const Beside& beside0 = b;
      Beside b = beside0;
      if (pick(2)) {
        b.f1 = 1 + pick(faces.Extent());
        b.f2 = 1 + pick(faces.Extent());
        b.F1 = TopoDS::Face(faces(b.f1).Oriented(TopAbs_FORWARD));
        b.F2 = TopoDS::Face(faces(b.f2).Oriented(TopAbs_FORWARD));
        b.s1 = new BRepAdaptor_Surface(b.F1);
        b.s2 = new BRepAdaptor_Surface(b.F2);
      }
      occ::handle<BRepTopAdaptor_TopolTool> d1 = new BRepTopAdaptor_TopolTool(b.s1), d2 = new BRepTopAdaptor_TopolTool(b.s2);
      double x0[4], x1[4];
      GeomAPI_ProjectPointOnSurf on1(p, BRep_Tool::Surface(b.F1)), on2(p, BRep_Tool::Surface(b.F2));
      if (on1.NbPoints() && on2.NbPoints()) {
        on1.LowerDistanceParameters(x0[0], x0[1]);
        on2.LowerDistanceParameters(x0[2], x0[3]);
        // At a pole or a tip, where the surface has no normal of its own.
        for (int on = 0; on < 2; on++)
          for (TopExp_Explorer ex(on ? b.F2 : b.F1, TopAbs_EDGE); ex.More(); ex.Next()) {
            TopoDS_Edge de = TopoDS::Edge(ex.Current());
            if (!BRep_Tool::Degenerated(de) || pick(2)) continue;
            BRepAdaptor_Curve2d pc(de, on ? b.F2 : b.F1);
            gp_Pnt2d q = pc.Value(0.3 * pc.FirstParameter() + 0.7 * pc.LastParameter());
            x0[2 * on] = q.X();
            x0[2 * on + 1] = q.Y();
          }
        double y1 = 0, y2 = 0;
        occ::handle<Adaptor2d_Curve2d> c1, c2;
        int a1 = 0, a2 = 0;
        TopoDS_Edge ex1, ex2;
        auto on2arcs = arcsOf(ef, b.F2, b.e), on1arcs = arcsOf(ef, b.F1, b.e);
        bool arcs = !on1arcs.empty() && !on2arcs.empty();
        if (arcs) {
          std::tie(a1, ex1) = on1arcs[pick((int)on1arcs.size())];
          std::tie(a2, ex2) = on2arcs[pick((int)on2arcs.size())];
          c1 = arcOf(d1, a1);
          c2 = arcOf(d2, a2);
          y1 = nearest(b.s1, c1, p);
          y2 = nearest(b.s2, c2, p);
        }
        for (int k = 0; k < 2; k++) {
          for (int i = 0; i < 4; i++) x1[i] = k == 0 ? x0[i] : x0[i] + (i % 2 ? 0.07 : 0.11) * rng.uniform(-1, 1) * (1 + std::abs(x0[i])) * 0.1;
          math_Vector X = vec({x1[0], x1[1], x1[2], x1[3]});
          double w = h.pdep;
          std::string t = headOf(b, "probe", name, sp) + extra + ",\"r\":" + num(r) + ",\"r2\":" + num(r2) + ",\"law\":" + std::to_string(law) + ",\"lawv\":" + arr(lawv) + ",\"how\":" + h.json() +
                          ",\"evol\":true,\"w\":" + num(w) + ",\"x\":" + arr({x1[0], x1[1], x1[2], x1[3]}) + ",\"y\":" + arr({y1, y2});
          auto four = [&](Blend_AppFunction& g) { return queries(g, w, X, [&] { return Blend_Point(g.Pnt1(), g.Pnt2(), w, x1[0], x1[1], x1[2], x1[3]); }, h.tol3d, 2); };
          auto form = (BlendFunc_SectionShape)h.shape;
          { BlendFunc_ConstRad f(b.s1, b.s2, sp.el); f.Set(r, b.choix); f.Set(form); t += ",\"const_rad\":" + four(f); }
          { BlendFunc_EvolRad f(b.s1, b.s2, sp.el, lw); f.Set(b.choix); f.Set(evolForm(form)); t += ",\"evol_rad\":" + four(f); }
          { BlendFunc_Chamfer f(b.s1, b.s2, sp.el); f.Set(r, r2, b.choix); t += ",\"chamfer\":" + four(f); }
          { BlendFunc_ChAsym f(b.s1, b.s2, sp.el); f.Set(r, 0.7, b.choix); t += ",\"ch_asym\":" + four(f); }
          { BlendFunc_ConstThroat f(b.s1, b.s2, sp.el); f.Set(r, r, b.choix); t += ",\"const_throat\":" + four(f); }
          { BlendFunc_ConstThroatWithPenetration f(b.s1, b.s2, sp.el); f.Set(r, r2, b.choix); t += ",\"const_throat_pen\":" + four(f); }
          { BlendFunc_Ruled f(b.s1, b.s2, sp.el); t += ",\"ruled\":" + four(f); }
          occ::handle<BRepAdaptor_Curve> ec = new BRepAdaptor_Curve(b.e);
          { BlendFunc_CSConstRad f(b.s1, ec, sp.el); f.Set(r, b.choix); math_Vector z = vec({x1[0], x1[1], w});
            t += ",\"cs_const_rad\":" + queries(f, w, z, [&] { return Blend_Point(f.Pnt1(), f.Pnt2(), w, x1[0], x1[1], w); }, h.tol3d, 2); }
          { occ::handle<Law_Linear> along = new Law_Linear(); along->Set(sp.first, sp.first, sp.last, sp.last);
            BlendFunc_CSCircular f(b.s1, ec, sp.el, along); f.Set(r, b.choix); math_Vector z = vec({x1[0], x1[1]});
            t += ",\"cs_circular\":" + queries(f, w, z, [&] { return Blend_Point(f.Pnt1(), f.Pnt2(), w, x1[0], x1[1], w); }, h.tol3d, 2); }
          // The inverse functions: a contact on an edge of the first or second face.
          if (arcs) {
            for (int on = 0; on < 2; on++) {
              std::vector<double> v;
              occ::handle<Adaptor2d_Curve2d> arc = on ? c1 : c2;
              math_Vector z = on ? vec({y1, w, x1[2], x1[3]}) : vec({y2, w, x1[0], x1[1]});
              auto go = [&](Blend_FuncInv& f) { f.Set(on == 1, arc); inverse(v, f, z, h.tol3d); };
              { BlendFunc_ConstRadInv f(b.s1, b.s2, sp.el); f.Set(r, b.choix); go(f); }
              { BlendFunc_EvolRadInv f(b.s1, b.s2, sp.el, lw); f.Set(b.choix); go(f); }
              { BlendFunc_ChamfInv f(b.s1, b.s2, sp.el); f.Set(r, r2, b.choix); go(f); }
              { BlendFunc_ChAsymInv f(b.s1, b.s2, sp.el); f.Set(r, 0.7, b.choix); go(f); }
              { BlendFunc_ConstThroatInv f(b.s1, b.s2, sp.el); f.Set(r, r, b.choix); go(f); }
              { BlendFunc_ConstThroatWithPenetrationInv f(b.s1, b.s2, sp.el); f.Set(r, r2, b.choix); go(f); }
              { BlendFunc_RuledInv f(b.s1, b.s2, sp.el); go(f); }
              t += std::string(",\"inv") + (on ? "1" : "2") + "\":" + arr(v);
            }
            occ::handle<Adaptor3d_CurveOnSurface> hc1 = new Adaptor3d_CurveOnSurface(), hc2 = new Adaptor3d_CurveOnSurface();
            hc1->Load(c1, b.s1);
            hc2->Load(c2, b.s2);
            int side = 1 + pick(4);
            std::vector<double> v;
            { BRepBlend_SurfCurvConstRadInv f(b.s1, hc2, sp.el); f.Set(c1); f.Set(r, side); inverse(v, f, vec({w, y2, y1}), h.tol3d); }
            { BRepBlend_SurfCurvEvolRadInv f(b.s1, hc2, sp.el, lw); f.Set(c1); f.Set(side); inverse(v, f, vec({w, y2, y1}), h.tol3d); }
            { BRepBlend_SurfPointConstRadInv f(b.s1, sp.el); f.Set(r, side); f.Set(p); inverse(v, f, vec({w, x1[0], x1[1]}), h.tol3d); }
            { BRepBlend_SurfPointEvolRadInv f(b.s1, sp.el, lw); f.Set(side); f.Set(p); inverse(v, f, vec({w, x1[0], x1[1]}), h.tol3d); }
            { BRepBlend_CurvPointRadInv f(sp.el, hc2); f.Set(side); f.Set(p); inverse(v, f, vec({w, y2}), h.tol3d); }
            t += ",\"arcs\":[" + std::to_string(a1) + "," + std::to_string(a2) + "],\"side\":" + std::to_string(side) + ",\"others\":" + arr(v);
            // A contact on an edge, by the functions of a surface and an edge and of two edges.
            { BRepBlend_SurfRstConstRad f(b.s1, b.s2, c2, sp.el); f.Set(r, side); f.Set(evolForm(form)); math_Vector z = vec({x1[0], x1[1], y2});
              t += ",\"surf_rst_const\":" + queries(f, w, z, [&] { return Blend_Point(f.Pnt1(), f.Pnt2(), w, x1[0], x1[1], y2); }, h.tol3d, 2); }
            { BRepBlend_SurfRstEvolRad f(b.s1, b.s2, c2, sp.el, lw); f.Set(side); f.Set(evolForm(form)); math_Vector z = vec({x1[0], x1[1], y2});
              t += ",\"surf_rst_evol\":" + queries(f, w, z, [&] { return Blend_Point(f.Pnt1(), f.Pnt2(), w, x1[0], x1[1], y2); }, h.tol3d, 2); }
            auto two = [&](Blend_AppFunction& f) { return queries(f, w, vec({y1, y2}), [&] { Blend_Point P; P.SetValue(f.Pnt1(), f.Pnt2(), w, y1, y2); return P; }, h.tol3d, 2); };
            { BRepBlend_RstRstConstRad f(b.s1, c1, b.s2, c2, sp.el); f.Set(r, b.choix); f.Set(evolForm(form)); t += ",\"rst_rst_const\":" + two(f); }
            { BRepBlend_RstRstEvolRad f(b.s1, c1, b.s2, c2, sp.el, lw); f.Set(b.choix); f.Set(evolForm(form)); t += ",\"rst_rst_evol\":" + two(f); }
          }
          out.case_(t + "}");
        }
      }
    }
    std::string s;
    std::string q;
    auto dumpAt = [&](Blend_AppFunction& f, const occ::handle<BRepBlend_Line>& l, int nv, auto unknowns, auto make) {
      q = ",\"at\":[";
      std::string sep;
      int np = l->NbPoints();
      for (int i : {1, (np + 1) / 2, np}) {
        Blend_Point P = l->Point(i);
        math_Vector x(1, nv);
        unknowns(P, x);
        double w = P.Parameter();
        // On the section, and a little beside it.
        for (double off : {0.0, 1e-3}) {
          math_Vector y = x;
          for (int k = 1; k <= nv; k++) y(k) += off * k;
          q += sep + "{\"w\":" + num(w) + ",\"x\":" + arr(list(y)) + ",\"q\":" + queries(f, w, y, [&] { return make(f, w, y); }, h.tol3d, 2) + "}";
          sep = ",";
        }
      }
      q += "]";
    };
    if (kind < 2) {
      int what = pick(6);
      const char* names[] = {"const_rad", "evol_rad", "chamfer", "ch_asym", "const_throat", "const_throat_pen"};
      double angle = rng.uniform(0.2, 1.2);
      s = headOf(b, "free", name, sp) + ",\"fn\":" + str(names[what]) + ",\"r\":" + num(r) + ",\"r2\":" + num(r2) + ",\"angle\":" + num(angle) + ",\"law\":" + std::to_string(law) +
          ",\"lawv\":" + arr(lawv) + ",\"how\":" + h.json() + extra;
      std::unique_ptr<Blend_Function> f;
      std::unique_ptr<Blend_FuncInv> fi;
      auto form = (BlendFunc_SectionShape)h.shape;
      if (what == 0) {
        auto a = std::make_unique<BlendFunc_ConstRad>(b.s1, b.s2, sp.el); auto i = std::make_unique<BlendFunc_ConstRadInv>(b.s1, b.s2, sp.el);
        a->Set(r, b.choix); a->Set(form); i->Set(r, b.choix); f = std::move(a); fi = std::move(i);
      } else if (what == 1) {
        auto a = std::make_unique<BlendFunc_EvolRad>(b.s1, b.s2, sp.el, lw); auto i = std::make_unique<BlendFunc_EvolRadInv>(b.s1, b.s2, sp.el, lw);
        a->Set(b.choix); a->Set(evolForm(form)); i->Set(b.choix); f = std::move(a); fi = std::move(i);
      } else if (what == 2) {
        auto a = std::make_unique<BlendFunc_Chamfer>(b.s1, b.s2, sp.el); auto i = std::make_unique<BlendFunc_ChamfInv>(b.s1, b.s2, sp.el);
        a->Set(r, r2, b.choix); i->Set(r, r2, b.choix); f = std::move(a); fi = std::move(i);
      } else if (what == 3) {
        auto a = std::make_unique<BlendFunc_ChAsym>(b.s1, b.s2, sp.el); auto i = std::make_unique<BlendFunc_ChAsymInv>(b.s1, b.s2, sp.el);
        a->Set(r, angle, b.choix); i->Set(r, angle, b.choix); f = std::move(a); fi = std::move(i);
      } else if (what == 4) {
        auto a = std::make_unique<BlendFunc_ConstThroat>(b.s1, b.s2, sp.el); auto i = std::make_unique<BlendFunc_ConstThroatInv>(b.s1, b.s2, sp.el);
        a->Set(r, r, b.choix); i->Set(r, r, b.choix); f = std::move(a); fi = std::move(i);
      } else {
        auto a = std::make_unique<BlendFunc_ConstThroatWithPenetration>(b.s1, b.s2, sp.el); auto i = std::make_unique<BlendFunc_ConstThroatWithPenetrationInv>(b.s1, b.s2, sp.el);
        a->Set(r, r2, b.choix); i->Set(r, r2, b.choix); f = std::move(a); fi = std::move(i);
      }
      math_Vector start(1, 4), sol(1, 4);
      if (!beside(b.F1, b.s1, p, t, r, start(1), start(2)) || !beside(b.F2, b.s2, p, t, r, start(3), start(4))) continue;
      sol = start;
      s += ",\"start\":" + arr(list(start));
      try {
        BRepBlend_Walking w(b.s1, b.s2, d1, d2, sp.el);
        w.Check2d(h.check2d);
        if (known) {
          std::vector<double> ks;
          for (double q : {0.15, 0.8, 0.5}) {
            double u = sp.first + q * len;
            math_Vector at(1, 4);
            if (!solveFree(*f, u, start, at, h.tol3d)) continue;
            w.AddSingularPoint(Blend_Point(f->PointOnS1(), f->PointOnS2(), u, at(1), at(2), at(3), at(4)));
            ks.push_back(u);
          }
          s += ",\"known\":" + arr(ks);
        }
        TopAbs_State p1, p2;
        bool ok = w.PerformFirstSection(*f, h.pdep, sol, h.tol3d, tolguide, p1, p2);
        s += ",\"first\":[" + std::to_string(ok) + "," + std::to_string((int)p1) + "," + std::to_string((int)p2) + "],\"sol\":" + arr(list(sol));
        double from = h.pdep;
        if (!ok && (p1 == TopAbs_OUT || p2 == TopAbs_OUT)) {
          math_Vector in(1, 4);
          in = sol;
          ok = w.PerformFirstSection(*f, *fi, h.pdep, to, sol, h.tol3d, tolguide, p1 == TopAbs_OUT, p2 == TopAbs_OUT, from, in);
          s += std::string(",\"moved\":") + (ok ? "true" : "false");
          if (ok) { s += ",\"at0\":" + num(from) + ",\"in\":" + arr(list(in)); sol = in; }
        }
        if (ok) {
          w.Perform(*f, *fi, from, parts ? from + 0.4 * (to - from) : to, h.step, h.tol3d, tolguide, sol, h.fleche, h.appro);
          s += std::string(",\"done\":") + (w.IsDone() ? "true" : "false");
          if (w.IsDone()) {
            if (parts) {
              bool more = parts == 1 ? w.Continu(*f, *fi, to) : w.Continu(*f, *fi, to, parts == 2);
              s += std::string(",\"more\":") + (more ? "true" : "false") + ",\"n1\":" + std::to_string(w.Line()->NbPoints());
            }
            w.Complete(*f, *fi, other);
            occ::handle<BRepBlend_Line> l = w.Line();
            s += "," + lineOf(l);
            dumpAt(*f, l, 4, [](const Blend_Point& P, math_Vector& x) { P.ParametersOnS1(x(1), x(2)); P.ParametersOnS2(x(3), x(4)); },
                   [](Blend_AppFunction& g, double u, const math_Vector& x) { return Blend_Point(g.Pnt1(), g.Pnt2(), u, x(1), x(2), x(3), x(4)); });
            s += approxFree(new BRepBlend_AppFunc(l, *f, h.tol3d, h.tol2d), l, h) + q;
          }
        }
      } catch (Standard_Failure const&) { s += ",\"raised\":true"; }
      out.case_(s + "}");
      continue;
    }
    bool evol = law > 0;
    TopoDS_Face Fr = otherFace(ef, e2, b.F2);
    occ::handle<BRepAdaptor_Surface> sr = new BRepAdaptor_Surface(Fr);
    occ::handle<BRepAdaptor_Curve2d> pcr = new BRepAdaptor_Curve2d(e2, Fr);
    std::string rest = std::string(",\"evol\":") + (evol ? "true" : "false") + ",\"r\":" + num(r) + ",\"r2\":" + num(r2) + ",\"law\":" + std::to_string(law) + ",\"lawv\":" + arr(lawv) + ",\"how\":" + h.json() + extra;
    if (kind == 2) {
      math_Vector start(1, 3), sol(1, 3);
      if (!beside(b.F1, b.s1, p, t, r, start(1), start(2))) continue;
      start(3) = at2;
      OnRestriction g(b, b.s2, pc2, sr, pcr, sp, lw, evol, r);
      if (evol) static_cast<BRepBlend_SurfRstEvolRad&>(*g.f).Set(evolForm((BlendFunc_SectionShape)h.shape));
      else static_cast<BRepBlend_SurfRstConstRad&>(*g.f).Set(evolForm((BlendFunc_SectionShape)h.shape));
      s = headOf(b, "free_sr", name, sp) + rest + ",\"arc\":" + std::to_string(k2) + ",\"ref\":[" + std::to_string(faces.FindIndex(Fr)) + "," + std::to_string(edges.FindIndex(e2)) +
          "],\"petit\":" + std::to_string(g.petit) + ",\"start\":" + arr(list(start));
      try {
        bool ok = solveFree(*g.f, h.pdep, start, sol, h.tol3d);
        s += std::string(",\"ok\":") + (ok ? "true" : "false");
        if (ok) {
          s += ",\"sol\":" + arr(list(sol));
          BRepBlend_SurfRstLineBuilder w(b.s1, d1, b.s2, pc2, d2);
          w.Perform(*g.f, *g.fi, *g.fp, *g.fc, h.pdep, to, h.step, h.tol3d, h.tol2d, tolguide, sol, h.fleche, h.appro);
          s += std::string(",\"done\":") + (w.IsDone() ? "true" : "false");
          if (w.IsDone()) {
            w.Complete(*g.f, *g.fi, *g.fp, *g.fc, other);
            occ::handle<BRepBlend_Line> l = w.Line();
            s += "," + lineOf(l) + ",\"lost\":[" + std::to_string(w.DecrochStart()) + "," + std::to_string(w.DecrochEnd()) + "]";
            dumpAt(*g.f, l, 3, [](const Blend_Point& P, math_Vector& x) { P.ParametersOnS(x(1), x(2)); x(3) = P.ParameterOnC(); },
                   [](Blend_AppFunction& k, double u, const math_Vector& x) { return Blend_Point(k.Pnt1(), k.Pnt2(), u, x(1), x(2), x(3)); });
            s += approxFree(new BRepBlend_AppFuncRst(l, *g.f, h.tol3d, h.tol2d), l, h) + q;
          }
        }
      } catch (Standard_Failure const&) { s += ",\"raised\":true"; }
      out.case_(s + "}");
      continue;
    }
    TopoDS_Face Fr1 = otherFace(ef, e1, b.F1);
    occ::handle<BRepAdaptor_Surface> sr1 = new BRepAdaptor_Surface(Fr1);
    occ::handle<BRepAdaptor_Curve2d> pcr1 = new BRepAdaptor_Curve2d(e1, Fr1);
    math_Vector start(1, 2), sol(1, 2);
    start(1) = at1;
    start(2) = at2;
    OnRestrictions g(b, b.s1, b.s2, pc1, pc2, sr1, pcr1, sr, pcr, sp, lw, evol, r);
    if (evol) static_cast<BRepBlend_RstRstEvolRad&>(*g.f).Set(evolForm((BlendFunc_SectionShape)h.shape));
    else static_cast<BRepBlend_RstRstConstRad&>(*g.f).Set(evolForm((BlendFunc_SectionShape)h.shape));
    s = headOf(b, "free_rr", name, sp) + rest + ",\"arcs\":[" + std::to_string(k1) + "," + std::to_string(k2) + "],\"refs\":[" + std::to_string(faces.FindIndex(Fr1)) + "," +
        std::to_string(edges.FindIndex(e1)) + "," + std::to_string(faces.FindIndex(Fr)) + "," + std::to_string(edges.FindIndex(e2)) + "],\"ch\":[" + std::to_string(g.ch1) + "," +
        std::to_string(g.ch2) + "],\"start\":" + arr(list(start));
    try {
      bool ok = solveFree(*g.f, h.pdep, start, sol, h.tol3d);
      s += std::string(",\"ok\":") + (ok ? "true" : "false");
      if (ok) {
        s += ",\"sol\":" + arr(list(sol));
        BRepBlend_RstRstLineBuilder w(b.s1, pc1, d1, b.s2, pc2, d2);
        w.Perform(*g.f, *g.v1, *g.x1, *g.v2, *g.x2, h.pdep, to, h.step, h.tol3d, tolguide, sol, h.fleche, h.appro);
        s += std::string(",\"done\":") + (w.IsDone() ? "true" : "false");
        if (w.IsDone()) {
          w.Complete(*g.f, *g.v1, *g.x1, *g.v2, *g.x2, other);
          occ::handle<BRepBlend_Line> l = w.Line();
          s += "," + lineOf(l) + ",\"lost\":[" + std::to_string(w.Decroch1Start()) + "," + std::to_string(w.Decroch1End()) + "," + std::to_string(w.Decroch2Start()) + "," + std::to_string(w.Decroch2End()) + "]";
          dumpAt(*g.f, l, 2, [](const Blend_Point& P, math_Vector& x) { x(1) = P.ParameterOnC1(); x(2) = P.ParameterOnC2(); },
                 [](Blend_AppFunction& k, double u, const math_Vector& x) { Blend_Point P; P.SetValue(k.Pnt1(), k.Pnt2(), u, x(1), x(2)); return P; });
          s += approxFree(new BRepBlend_AppFuncRstRst(l, *g.f, h.tol3d, h.tol2d), l, h) + q;
        }
      }
    } catch (Standard_Failure const&) { s += ",\"raised\":true"; }
    out.case_(s + "}");
  }
  out.end();
  return 0;
}
