// The ways a fillet uses the walkers beside a plain walk: a start that lies outside a face, going on past an end, known
// singular sections, the vertices of the spine, checks switched off, contacts that go back from an edge to its face,
// welds with penetration and ruled sections, and BRepBlend_AppSurf. Prints blend_ways_all.json, with the argument
// `sections` the sections as circles, lines and points of blend_sections_all.json, with `small` a few cases of both for
// goldens/blend_ways.json. With `smooth_all` it prints BRepBlend_AppSurf::PerformSmoothing on plain walks, with `smooth` two
// of them.
#include "blend_line.hxx"
#include <BRepAdaptor_Curve.hxx>
#include <BRepBlend_AppFunc.hxx>
#include <BRepBlend_AppFuncRst.hxx>
#include <BRepBlend_AppFuncRstRst.hxx>
#include <BRepBlend_AppSurf.hxx>
#include <BRepBlend_RstRstLineBuilder.hxx>
#include <BRepBlend_SurfRstLineBuilder.hxx>
#include <BRepBlend_Walking.hxx>
#include <BlendFunc_CSCircular.hxx>
#include <BlendFunc_CSConstRad.hxx>
#include <math_FunctionSetRoot.hxx>
// The library has no IsDone and no Line of this class.
#define private public
#include <BRepBlend_CSWalking.hxx>
#undef private

using namespace blend;

static std::string flag(bool b) { return b ? "true" : "false"; }

static bool smooth = false;

/// The surface through the sections as they are. In place of the greatest number of points, -1 stands for smoothing.
static std::string throughLine(const occ::handle<BRepBlend_Line>& l, Blend_AppFunction& f, bool spline, bool known, int nbMax) {
  if (l->NbPoints() < 2) return "";
  if (smooth) nbMax = -1;
  std::string s = ",\"through\":{\"how\":[" + std::to_string(spline) + "," + std::to_string(known) + "," + std::to_string(nbMax) + "]";
  try {
    BRepBlend_AppSurf a(2, 8, TOL3D, TOL2D, 5, known);
    if (smooth) a.PerformSmoothing(l, f);
    else if (nbMax) a.Perform(l, f, nbMax);
    else a.Perform(l, f, spline);
    if (!a.IsDone()) return s + ",\"done\":false}";
    int ud, vd, nu, nv, ku, kv;
    a.SurfShape(ud, vd, nu, nv, ku, kv);
    std::vector<double> p, w, k, c;
    for (int i = 1; i <= nu; i++)
      for (int j = 1; j <= nv; j++) { add(p, a.SurfPoles()(i, j)); w.push_back(a.SurfWeights()(i, j)); }
    for (int i = 1; i <= ku; i++) { k.push_back(a.SurfUKnots()(i)); k.push_back(a.SurfUMults()(i)); }
    for (int i = 1; i <= kv; i++) { k.push_back(a.SurfVKnots()(i)); k.push_back(a.SurfVMults()(i)); }
    for (int i = 1; i <= a.NbCurves2d(); i++) {
      const NCollection_Array1<gp_Pnt2d>& q = a.Curve2dPoles(i);
      for (int j = q.Lower(); j <= q.Upper(); j++) { c.push_back(q(j).X()); c.push_back(q(j).Y()); }
    }
    double t3, t2;
    a.TolReached(t3, t2);
    return s + ",\"done\":true,\"shape\":[" + std::to_string(ud) + "," + std::to_string(vd) + "," + std::to_string(nu) + "," + std::to_string(nv) +
           "],\"poles\":" + arr(p) + ",\"weights\":" + arr(w) + ",\"knots\":" + arr(k) + ",\"curves\":" + arr(c) + ",\"tol\":" + arr({t3, t2}) + "}";
  } catch (Standard_Failure const&) { return s + ",\"done\":false}"; }
}

/// The root of a function from a start.
template <class F> static bool solve(F& f, double w, const math_Vector& start, math_Vector& sol) {
  int n = start.Length();
  f.Set(w);
  math_Vector tol(1, n), inf(1, n), sup(1, n);
  f.GetTolerance(tol, TOL3D);
  f.GetBounds(inf, sup);
  math_FunctionSetRoot rs(f, tol, 30);
  rs.Perform(f, start, inf, sup);
  if (!rs.IsDone()) return false;
  rs.Root(sol);
  return f.IsSolution(sol, TOL3D);
}

static std::vector<double> list(const math_Vector& v) {
  std::vector<double> r;
  for (int i = v.Lower(); i <= v.Upper(); i++) r.push_back(v(i));
  return r;
}

static void add(std::vector<double>& v, const gp_Circ& c) {
  add(v, c.Location());
  for (const gp_Dir& d : {c.Axis().Direction(), c.XAxis().Direction(), c.YAxis().Direction()}) add(v, gp_Vec(d));
  v.push_back(c.Radius());
}
static void add(std::vector<double>& v, const gp_Lin& l) {
  add(v, l.Location());
  add(v, gp_Vec(l.Direction()));
}

/// The section as a curve at three parameters of the guide, whether it is a solution or not. NaN stands for an exception.
template <class C, class F> static std::string curves(const char* name, const std::vector<double>& at, F section) {
  std::vector<double> v;
  for (double w : at) {
    try {
      double a = 0, b = 0;
      C c;
      section(w, a, b, c);
      v.push_back(a);
      v.push_back(b);
      add(v, c);
    } catch (Standard_Failure const&) { v.push_back(std::nan("")); }
  }
  return std::string(",\"") + name + "\":" + arr(v);
}

/// Seven points and tangents of the section.
template <class F> static std::string points(const char* name, const std::vector<double>& at, F section) {
  std::vector<double> v;
  for (double w : at) {
    try {
      NCollection_Array1<gp_Pnt> p(1, 7);
      NCollection_Array1<gp_Vec> t(1, 7);
      bool ok = section(w, p, t);
      v.push_back(ok);
      for (int i = 1; i <= 7; i++) add(v, p(i));
      if (ok) for (int i = 1; i <= 7; i++) add(v, t(i));
    } catch (Standard_Failure const&) { v.push_back(std::nan("")); }
  }
  return std::string(",\"") + name + "\":" + arr(v);
}

/// The sections beside an edge as circles, lines and points, by all functions that give them.
static std::string sections(const Beside& b, const Spine& sp, const TopTools_IndexedDataMapOfShapeListOfShape& ef) {
  double len = sp.last - sp.first;
  std::vector<double> at{sp.first + 0.2 * len, sp.first + 0.45 * len, sp.first + 0.8 * len};
  gp_Pnt p;
  gp_Vec t;
  sp.el->D1(at[1], p, t);
  double x[4];
  if (!beside(b.F1, b.s1, p, t, 0.7, x[0], x[1]) || !beside(b.F2, b.s2, p, t, 0.8, x[2], x[3])) return "";
  std::string s = ",\"at\":" + arr(at) + ",\"x\":" + arr({x[0], x[1], x[2], x[3]});
  occ::handle<Law_Linear> law = new Law_Linear();
  law->Set(sp.first, 0.9, sp.last, 1.1);
  BlendFunc_ConstRad cr(b.s1, b.s2, sp.el);
  cr.Set(1.0, b.choix);
  s += curves<gp_Circ>("const_rad", at, [&](double w, double& i, double& j, gp_Circ& c) { cr.Section(w, x[0], x[1], x[2], x[3], i, j, c); });
  BlendFunc_EvolRad er(b.s1, b.s2, sp.el, law);
  er.Set(b.choix);
  s += curves<gp_Circ>("evol_rad", at, [&](double w, double& i, double& j, gp_Circ& c) { er.Section(w, x[0], x[1], x[2], x[3], i, j, c); });
  BlendFunc_Chamfer ch(b.s1, b.s2, sp.el);
  ch.Set(0.7, 0.8, b.choix);
  s += curves<gp_Lin>("chamfer", at, [&](double w, double& i, double& j, gp_Lin& c) { ch.Section(w, x[0], x[1], x[2], x[3], i, j, c); });
  BlendFunc_ChAsym ca(b.s1, b.s2, sp.el);
  ca.Set(0.7, 0.8, b.choix);
  s += curves<gp_Lin>("ch_asym", at, [&](double w, double& i, double& j, gp_Lin& c) { ca.Section(w, x[0], x[1], x[2], x[3], i, j, c); });
  BlendFunc_Ruled ru(b.s1, b.s2, sp.el);
  s += points("ruled", at, [&](double w, NCollection_Array1<gp_Pnt>& q, NCollection_Array1<gp_Vec>& d) { return ru.GetSection(w, x[0], x[1], x[2], x[3], q, d); });
  occ::handle<BRepAdaptor_Curve> c = new BRepAdaptor_Curve(b.e);
  BlendFunc_CSConstRad cc(b.s1, c, sp.el);
  cc.Set(1.0, b.choix);
  s += curves<gp_Circ>("cs_const_rad", at, [&](double w, double& i, double& j, gp_Circ& k) { cc.Section(w, x[0], x[1], w, i, j, k); });
  s += points("cs_const_rad_points", at, [&](double w, NCollection_Array1<gp_Pnt>& q, NCollection_Array1<gp_Vec>& d) { return cc.GetSection(w, x[0], x[1], w, q, d); });
  occ::handle<Law_Linear> along = new Law_Linear();
  along->Set(sp.first, sp.first, sp.last, sp.last);
  BlendFunc_CSCircular ci(b.s1, c, sp.el, along);
  ci.Set(1.0, b.choix);
  s += curves<gp_Circ>("cs_circular", at, [&](double w, double& i, double& j, gp_Circ& k) { ci.Section(w, x[0], x[1], w, i, j, k); });
  s += points("cs_circular_points", at, [&](double w, NCollection_Array1<gp_Pnt>& q, NCollection_Array1<gp_Vec>& d) { return ci.GetSection(w, x[0], x[1], w, q, d); });
  auto on1 = arcsOf(ef, b.F1, b.e), on2 = arcsOf(ef, b.F2, b.e);
  if (on1.empty() || on2.empty()) return s;
  occ::handle<BRepTopAdaptor_TopolTool> d1 = new BRepTopAdaptor_TopolTool(b.s1), d2 = new BRepTopAdaptor_TopolTool(b.s2);
  occ::handle<Adaptor2d_Curve2d> pc1 = arcOf(d1, on1[0].first), pc2 = arcOf(d2, on2[0].first);
  double y1 = 0.6 * pc1->FirstParameter() + 0.4 * pc1->LastParameter(), y2 = 0.6 * pc2->FirstParameter() + 0.4 * pc2->LastParameter();
  s += ",\"arcs\":[" + std::to_string(on1[0].first) + "," + std::to_string(on2[0].first) + "],\"y\":" + arr({y1, y2});
  int petit = b.or1 == TopAbs_REVERSED ? 3 : 1;
  if (b.choix % 2 == 0) petit++;
  s += ",\"petit\":" + std::to_string(petit);
  // These two take the plane of the section from the last Set(Param).
  BRepBlend_SurfRstConstRad sc(b.s1, b.s2, pc2, sp.el);
  sc.Set(1.0, petit);
  s += curves<gp_Circ>("surf_rst_const_rad", at, [&](double w, double& i, double& j, gp_Circ& k) { sc.Set(w); sc.Section(w, x[0], x[1], y2, i, j, k); });
  BRepBlend_SurfRstEvolRad se(b.s1, b.s2, pc2, sp.el, law);
  se.Set(petit);
  s += curves<gp_Circ>("surf_rst_evol_rad", at, [&](double w, double& i, double& j, gp_Circ& k) { se.Set(w); se.Section(w, x[0], x[1], y2, i, j, k); });
  // Two points of the arcs are far from each other: a radius that reaches both.
  BRepBlend_RstRstConstRad rc(b.s1, pc1, b.s2, pc2, sp.el);
  rc.Set(20.0, b.choix);
  s += curves<gp_Circ>("rst_rst_const_rad", at, [&](double w, double& i, double& j, gp_Circ& k) { rc.Section(w, y1, y2, i, j, k); });
  occ::handle<Law_Linear> wide = new Law_Linear();
  wide->Set(sp.first, 20.0, sp.last, 22.0);
  BRepBlend_RstRstEvolRad re(b.s1, pc1, b.s2, pc2, sp.el, wide);
  re.Set(b.choix);
  s += curves<gp_Circ>("rst_rst_evol_rad", at, [&](double w, double& i, double& j, gp_Circ& k) { re.Section(w, y1, y2, i, j, k); });
  return s;
}

int main(int argc, char** argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  bool alone = argc > 1 && std::string(argv[1]) == "sections";
  bool two = argc > 1 && std::string(argv[1]) == "smooth";
  smooth = two || (argc > 1 && std::string(argv[1]) == "smooth_all");
  std::cout.rdbuf(nullptr);  // OCCT writes to it.
  oracle::Out out;
  out.begin("blend_ways");
  int ncase = 0;
  auto want = [&](int every) { ncase++; return ncase % (small ? every : thin()) == 0; };
  for (auto& [name, built] : solids()) {
    if (small && name != "wedge" && name != "boss" && name != "tilted") continue;
    if (two && name != "tilted") continue;
    Written written = asWritten(built);
    const TopoDS_Shape& solid = written.shape;
    TopTools_IndexedMapOfShape faces, edges;
    TopExp::MapShapes(solid, TopAbs_FACE, faces);
    TopExp::MapShapes(solid, TopAbs_EDGE, edges);
    out.case_("{\"kind\":\"solid\",\"name\":" + str(name) + ",\"brep\":" + brep(written) + ",\"domains\":[]}");
    TopTools_IndexedDataMapOfShapeListOfShape ef;
    TopExp::MapShapesAndAncestors(solid, TopAbs_EDGE, TopAbs_FACE, ef);
    std::vector<Beside> all = besides(faces, edges, ef);
    if (small || alone) for (const Beside& b : all) {
      if (!want(11)) continue;
      Spine sp = spineOf(b.e, false);
      std::string s = sections(b, sp, ef);
      if (!s.empty()) out.case_(headOf(b, "section", name, sp) + s + "}");
    }
    if (alone) continue;
    // Between two surfaces.
    const char* ways[] = {"plain", "outside", "go_on", "go_on_first", "go_on_second", "singular", "vertices", "unchecked", "natural", "other_domains"};
    for (const Beside& b : all) {
      for (int way = 0; way < (smooth ? 1 : 10); way++) {
        for (int what : {0, 4, 6, 7, 8, 12, 13, 10}) {
          if (!smooth && (way == 0) != (what == 12 || what == 13)) continue;
          if (two && (BRepAdaptor_Curve(b.e).GetType() == GeomAbs_Line || (what != 0 && what != 6))) continue;
          for (int longer = 0; longer < 2; longer++) {
            if (!want(113)) continue;
            Spine sp = spineOf(b.e, longer != 0);
            if (longer && (sp.periodic || isSpline(b.e))) continue;
            double len = sp.last - sp.first, pdep = sp.first + (way == 1 ? 0.001 : 0.45) * len, r = what == 10 ? 2.9 : 0.6;
            gp_Pnt p;
            gp_Vec t;
            sp.el->D1(sp.first + 0.45 * len, p, t);
            math_Vector sol(1, 4), start(1, 4);
            if (!beside(b.F1, b.s1, p, t, r, sol(1), sol(2)) || !beside(b.F2, b.s2, p, t, r, sol(3), sol(4))) continue;
            start = sol;
            if (way == 6) {
              // The vertices of the edge and the ends of the spine before it was made longer.
              sp.el->FirstParameter(sp.first + 0.05 * len);
              sp.el->LastParameter(sp.last - 0.05 * len);
              sp.el->SaveFirstParameter();
              sp.el->SaveLastParameter();
              sp.el->FirstParameter(sp.first);
              sp.el->LastParameter(sp.last);
              for (double w : {sp.first + 0.0654 * len, sp.last - 0.0654 * len}) {
                gp_Pnt q;
                gp_Vec d;
                sp.el->D1(w, q, d);
                sp.el->AddVertexWithTangent(gp_Ax1(q, gp_Dir(d)));
              }
            }
            Between w(b, sp, what, r);
            std::string s = headOf(b, "way", name, sp) + ",\"way\":" + str(ways[way]) + ",\"fn\":" + str(w.name) + ",\"r\":" + num(r) + ",\"pdep\":" + num(pdep) +
                            ",\"start\":" + arr(list(start));
            occ::handle<Adaptor3d_TopolTool> d1 = new BRepTopAdaptor_TopolTool(b.s1), d2 = new BRepTopAdaptor_TopolTool(b.s2);
            if (way == 8) {
              d1 = new Adaptor3d_TopolTool(b.s1);
              d2 = new Adaptor3d_TopolTool(b.s2);
            }
            double tolguide = sp.el->Resolution(TOL3D);
            try {
              BRepBlend_Walking walk(b.s1, b.s2, d1, d2, sp.el);
              walk.Check2d(false);
              if (way == 9) walk.SetDomainsToRecadre(new Adaptor3d_TopolTool(b.s1), new Adaptor3d_TopolTool(b.s2));
              if (way == 5) {
                // Sections that are known before the walk, without tangents.
                std::vector<double> known;
                for (double q : {0.2, 0.61}) {
                  double u = sp.first + q * len;
                  math_Vector at(1, 4);
                  if (!solve(*w.f, u, start, at)) continue;
                  walk.AddSingularPoint(Blend_Point(w.f->PointOnS1(), w.f->PointOnS2(), u, at(1), at(2), at(3), at(4)));
                  known.push_back(u);
                }
                s += ",\"known\":" + arr(known);
              }
              TopAbs_State p1 = TopAbs_UNKNOWN, p2 = TopAbs_UNKNOWN;
              double from = pdep;
              bool ok = walk.PerformFirstSection(*w.f, pdep, sol, TOL3D, tolguide, p1, p2);
              s += ",\"first\":[" + std::to_string(ok) + "," + std::to_string((int)p1) + "," + std::to_string((int)p2) + "],\"sol\":" + arr(list(sol));
              if (what == 13) ok = p1 != TopAbs_UNKNOWN;
              if (p1 != TopAbs_UNKNOWN && way == 1) {
                if (p1 != TopAbs_OUT && p2 != TopAbs_OUT) continue;
                math_Vector in(1, 4);
                in = sol;
                double psol = 0;
                ok = walk.PerformFirstSection(*w.f, *w.fi, pdep, sp.last, sol, TOL3D, tolguide, p1 == TopAbs_OUT, p2 == TopAbs_OUT, psol, in);
                s += ",\"moved\":" + flag(ok);
                if (ok) {
                  s += ",\"at\":" + num(psol) + ",\"in\":" + arr(list(in));
                  sol = in;
                  from = psol;
                }
              }
              if (ok) {
                walk.Perform(*w.f, *w.fi, from, way >= 2 && way <= 4 ? from + 0.3 * len : sp.last, len / 8., TOL3D, tolguide, sol, 0.02 * r, true);
                s += ",\"done\":" + flag(walk.IsDone());
                if (walk.IsDone()) {
                  occ::handle<BRepBlend_Line> l = walk.Line();
                  if (way >= 2 && way <= 4) {
                    s += ",\"n0\":" + std::to_string(l->NbPoints());
                    bool a1 = l->EndPointOnFirst().NbPointOnRst() > 0, a2 = l->EndPointOnSecond().NbPointOnRst() > 0;
                    walk.ClassificationOnS1(!a1);
                    walk.ClassificationOnS2(!a2);
                    walk.Check2d(true);
                    bool more = way == 2 ? walk.Continu(*w.f, *w.fi, sp.last) : walk.Continu(*w.f, *w.fi, sp.last, way == 3);
                    walk.ClassificationOnS1(true);
                    walk.ClassificationOnS2(true);
                    walk.Check2d(false);
                    s += ",\"more\":" + flag(more);
                  }
                  if (way == 7) {
                    walk.Check(false);
                    walk.Perform(*w.f, *w.fi, from, sp.last, len / 3., TOL3D, tolguide, sol, 0.02 * r, true);
                  }
                  walk.Complete(*w.f, *w.fi, sp.first);
                  s += "," + lineOf(l = walk.Line()) + ",\"twist\":[" + std::to_string(walk.TwistOnS1()) + "," + std::to_string(walk.TwistOnS2()) + "]";
                  if (!smooth && (way < 3 || way == 5 || way == 7)) s += approx(new BRepBlend_AppFunc(l, *w.f, TOL3D, TOL2D), l);
                  if (way == 0 || way == 7 || way == 8) s += throughLine(l, *w.f, way == 7, longer != 0, way == 8 ? 5 : 0);
                }
              }
            } catch (Standard_Failure const&) { s += ",\"raised\":true"; }
            out.case_(s + "}");
          }
        }
      }
      if (smooth) continue;
      // From the edge of a face to the other face, by the functions of a curve and a surface.
      for (int circular = 0; circular < 2; circular++) {
        if (!want(7)) continue;
        Spine sp = spineOf(b.e, false);
        double len = sp.last - sp.first, pdep = sp.first + 0.45 * len;
        gp_Pnt p;
        gp_Vec t;
        sp.el->D1(pdep, p, t);
        math_Vector start(1, circular ? 2 : 3), sol(1, circular ? 2 : 3);
        if (!beside(b.F1, b.s1, p, t, 0.6, start(1), start(2))) continue;
        if (!circular) start(3) = pdep;
        sol = start;
        std::string s = headOf(b, "cs", name, sp) + ",\"circular\":" + flag(circular) + ",\"start\":" + arr(list(start));
        std::unique_ptr<Blend_CSFunction> f;
        occ::handle<BRepAdaptor_Curve> c = new BRepAdaptor_Curve(b.e);
        try {
          if (circular) {
            occ::handle<Law_Linear> law = new Law_Linear();
            law->Set(sp.first, sp.first, sp.last, sp.last);
            auto q = std::make_unique<BlendFunc_CSCircular>(b.s1, c, sp.el, law);
            q->Set(0.6, b.choix);
            f = std::move(q);
          } else {
            auto q = std::make_unique<BlendFunc_CSConstRad>(b.s1, c, sp.el);
            q->Set(0.6, b.choix);
            f = std::move(q);
          }
          bool ok = solve(*f, pdep, start, sol);
          s += ",\"ok\":" + flag(ok) + ",\"sol\":" + arr(list(sol));
          if (ok) {
            BRepBlend_CSWalking walk(c, b.s1, new BRepTopAdaptor_TopolTool(b.s1));
            walk.Perform(*f, pdep, sp.last, len / 8., TOL3D, sp.el->Resolution(TOL3D), sol, 0.02, false);
            s += ",\"done\":" + flag(walk.done);
            if (walk.done) {
              walk.Complete(*f, sp.first);
              s += "," + lineOf(walk.line);
            }
          }
        } catch (Standard_Failure const&) { s += ",\"raised\":true"; }
        out.case_(s + "}");
      }
    }
    if (smooth) continue;
    // A contact on an edge of the neighbour face, with the face it came from as the reference: it may go back there.
    std::vector<Beside> both = all;
    for (Beside b : all) {
      std::swap(b.f1, b.f2);
      std::swap(b.F1, b.F2);
      std::swap(b.s1, b.s2);
      b.choix = ChFi3d::ConcaveSide(*b.s1, *b.s2, b.e, b.or1, b.or2);
      both.push_back(b);
    }
    auto arcOn = [&](const TopoDS_Edge& e, const TopoDS_Face& F) {
      int k = 1;
      for (TopExp_Explorer ex(F.Oriented(TopAbs_FORWARD), TopAbs_EDGE); ex.More(); ex.Next(), k++)
        if (ex.Current().IsSame(e)) return k;
      return 0;
    };
    for (const Beside& b : both) {
      Spine sp = spineOf(b.e, false);
      double len = sp.last - sp.first, tolguide = sp.el->Resolution(TOL3D);
      for (double at : {0.1, 0.45, 0.9})
        for (double r : {1.1, 1.8, 3.0, 4.5})
          for (int evol = 0; evol < 2; evol++) {
            double pdep = sp.first + at * len;
            gp_Pnt p;
            gp_Vec t;
            sp.el->D1(pdep, p, t);
            occ::handle<Law_Linear> law = new Law_Linear();
            law->Set(sp.first, r, sp.last, 1.1 * r);
            for (auto& [k2, e2] : arcsOf(ef, b.F2, b.e)) {
              TopoDS_Face N2 = TopoDS::Face(otherFace(ef, e2, b.F2).Oriented(TopAbs_FORWARD));
              occ::handle<BRepAdaptor_Surface> n2 = new BRepAdaptor_Surface(N2);
              occ::handle<BRepAdaptor_Curve2d> pcr = new BRepAdaptor_Curve2d(e2, b.F2);
              int j2 = arcOn(e2, N2);
              std::string rest = ",\"evol\":" + flag(evol != 0) + ",\"r\":" + num(r) + ",\"pdep\":" + num(pdep);
              std::vector<int> outside;
              if (want(101)) {
                occ::handle<BRepTopAdaptor_TopolTool> d1 = new BRepTopAdaptor_TopolTool(b.s1), d2 = new BRepTopAdaptor_TopolTool(n2);
                occ::handle<Adaptor2d_Curve2d> pc2 = arcOf(d2, j2);
                math_Vector start(1, 3), sol(1, 3);
                bool begun = beside(b.F1, b.s1, p, t, r, start(1), start(2));
                start(3) = nearest(n2, pc2, p);
                sol = start;
                try {
                  OnRestriction q(b, n2, pc2, b.s2, pcr, sp, law, evol != 0, r);
                  std::string s = headOf(b, "back", name, sp) + rest + ",\"faces2\":" + std::to_string(faces.FindIndex(N2)) + ",\"arc\":" + std::to_string(j2) + ",\"ref\":[" +
                                  std::to_string(b.f2) + "," + std::to_string(edges.FindIndex(e2)) + "],\"petit\":" + std::to_string(q.petit) + ",\"start\":" + arr(list(start));
                  if (begun && solve(*q.f, pdep, start, sol)) try {
                    s += ",\"sol\":" + arr(list(sol));
                    BRepBlend_SurfRstLineBuilder walk(b.s1, d1, n2, pc2, d2);
                    walk.Perform(*q.f, *q.fi, *q.fp, *q.fc, pdep, sp.last, len / 8., TOL3D, TOL2D, tolguide, sol, 0.02 * r, true);
                    s += ",\"done\":" + flag(walk.IsDone());
                    if (walk.IsDone()) {
                      walk.Complete(*q.f, *q.fi, *q.fp, *q.fc, sp.first);
                      occ::handle<BRepBlend_Line> l = walk.Line();
                      s += "," + lineOf(l) + ",\"lost\":[" + std::to_string(walk.DecrochStart()) + "," + std::to_string(walk.DecrochEnd()) + "]";
                      s += approx(new BRepBlend_AppFuncRst(l, *q.f, TOL3D, TOL2D), l);
                    }
                    // The start moved to the end of the contact.
                    math_Vector in(1, 3);
                    in = sol;
                    double psol = 0;
                    BRepBlend_SurfRstLineBuilder again(b.s1, d1, n2, pc2, d2);
                    bool ok = again.PerformFirstSection(*q.f, *q.fi, *q.fp, *q.fc, pdep, sp.last, sol, TOL3D, TOL2D, tolguide, true, true, true, psol, in);
                    s += ",\"moved\":" + flag(ok);
                    if (ok) s += ",\"at\":" + num(psol) + ",\"in\":" + arr(list(in));
                    out.case_(s + "}");
                  } catch (Standard_Failure const&) { out.case_(s + ",\"raised\":true}"); }
                } catch (Standard_Failure const&) {}
              }
              for (auto& [k1, e1] : arcsOf(ef, b.F1, b.e)) {
                if (e1.IsSame(e2) || !want(101)) continue;
                TopoDS_Face N1 = TopoDS::Face(otherFace(ef, e1, b.F1).Oriented(TopAbs_FORWARD));
                occ::handle<BRepAdaptor_Surface> n1 = new BRepAdaptor_Surface(N1);
                occ::handle<BRepAdaptor_Curve2d> pcr1 = new BRepAdaptor_Curve2d(e1, b.F1);
                int j1 = arcOn(e1, N1);
                occ::handle<BRepTopAdaptor_TopolTool> d1 = new BRepTopAdaptor_TopolTool(n1), d2 = new BRepTopAdaptor_TopolTool(n2);
                occ::handle<Adaptor2d_Curve2d> pc1 = arcOf(d1, j1), pc2 = arcOf(d2, j2);
                math_Vector start(1, 2), sol(1, 2);
                start(1) = nearest(n1, pc1, p);
                start(2) = nearest(n2, pc2, p);
                try {
                  OnRestrictions g(b, n1, n2, pc1, pc2, b.s1, pcr1, b.s2, pcr, sp, law, evol != 0, r);
                  std::string s = headOf(b, "backs", name, sp) + rest + ",\"faces2\":[" + std::to_string(faces.FindIndex(N1)) + "," + std::to_string(faces.FindIndex(N2)) +
                                  "],\"arcs\":[" + std::to_string(j1) + "," + std::to_string(j2) + "],\"refs\":[" + std::to_string(b.f1) + "," + std::to_string(edges.FindIndex(e1)) +
                                  "," + std::to_string(b.f2) + "," + std::to_string(edges.FindIndex(e2)) + "],\"ch\":[" + std::to_string(g.ch1) + "," + std::to_string(g.ch2) +
                                  "],\"start\":" + arr(list(start));
                  if (solve(*g.f, pdep, start, sol)) try {
                    s += ",\"sol\":" + arr(list(sol));
                    BRepBlend_RstRstLineBuilder walk(n1, pc1, d1, n2, pc2, d2);
                    walk.Perform(*g.f, *g.v1, *g.x1, *g.v2, *g.x2, pdep, sp.last, len / 8., TOL3D, tolguide, sol, 0.02 * r, true);
                    s += ",\"done\":" + flag(walk.IsDone());
                    if (walk.IsDone()) {
                      walk.Complete(*g.f, *g.v1, *g.x1, *g.v2, *g.x2, sp.first);
                      occ::handle<BRepBlend_Line> l = walk.Line();
                      s += "," + lineOf(l) + ",\"lost\":[" + std::to_string(walk.Decroch1Start()) + "," + std::to_string(walk.Decroch1End()) + "," +
                           std::to_string(walk.Decroch2Start()) + "," + std::to_string(walk.Decroch2End()) + "]";
                      s += approx(new BRepBlend_AppFuncRstRst(l, *g.f, TOL3D, TOL2D), l);
                    }
                    math_Vector in(1, 2);
                    in = sol;
                    double psol = 0;
                    BRepBlend_RstRstLineBuilder again(n1, pc1, d1, n2, pc2, d2);
                    bool ok = again.PerformFirstSection(*g.f, *g.v1, *g.x1, *g.v2, *g.x2, pdep, sp.last, sol, TOL3D, tolguide, true, true, true, true, psol, in);
                    s += ",\"moved\":" + flag(ok);
                    if (ok) s += ",\"at\":" + num(psol) + ",\"in\":" + arr(list(in));
                    out.case_(s + "}");
                  } catch (Standard_Failure const&) { out.case_(s + ",\"raised\":true}"); }
                } catch (Standard_Failure const&) {}
              }
            }
          }
    }
  }
  out.end();
  return 0;
}
