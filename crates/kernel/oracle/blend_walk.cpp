// The walkers of BRepBlend and the approximation of their lines, called directly on the faces beside the edges of a few
// solids: sections, ends and transitions, and the surface through the sections. With the argument `small` it prints
// only a few cases, for goldens/blend_walk.json; the whole set is blend_walk_all.json.
#include "blend_common.hxx"
#include <Adaptor3d_CurveOnSurface.hxx>
#include <BRepBlend_AppFunc.hxx>
#include <BRepBlend_AppFuncRst.hxx>
#include <BRepBlend_AppFuncRstRst.hxx>
#include <BRepBlend_AppSurface.hxx>
#include <BRepBlend_CurvPointRadInv.hxx>
#include <BRepBlend_Line.hxx>
#include <BRepBlend_PointOnRst.hxx>
#include <BRepBlend_RstRstConstRad.hxx>
#include <BRepBlend_RstRstEvolRad.hxx>
#include <BRepBlend_RstRstLineBuilder.hxx>
#include <BRepBlend_SurfCurvConstRadInv.hxx>
#include <BRepBlend_SurfCurvEvolRadInv.hxx>
#include <BRepBlend_SurfPointConstRadInv.hxx>
#include <BRepBlend_SurfPointEvolRadInv.hxx>
#include <BRepBlend_SurfRstConstRad.hxx>
#include <BRepBlend_SurfRstEvolRad.hxx>
#include <BRepBlend_SurfRstLineBuilder.hxx>
#include <BRepBlend_Walking.hxx>
#include <BlendFunc_ChAsym.hxx>
#include <BlendFunc_ChAsymInv.hxx>
#include <BlendFunc_ChamfInv.hxx>
#include <BlendFunc_Chamfer.hxx>
#include <BlendFunc_ConstRad.hxx>
#include <BlendFunc_ConstRadInv.hxx>
#include <BlendFunc_ConstThroat.hxx>
#include <BlendFunc_ConstThroatInv.hxx>
#include <BlendFunc_EvolRad.hxx>
#include <BlendFunc_EvolRadInv.hxx>
#include <IntSurf_Transition.hxx>
#include <Law_Linear.hxx>
#include <Law_S.hxx>
#include <Standard_Failure.hxx>
#include <math_FunctionSetRoot.hxx>

using namespace blend;

static const double TOL3D = 1.e-4, TOL2D = 1.e-5;

static std::string transition(const IntSurf_Transition& t) { return std::to_string((int)t.TransitionType()); }

static std::string extremity(const BRepBlend_Extremity& e) {
  std::vector<double> v;
  add(v, e.Value());
  double a, b;
  e.Parameters(a, b);
  v.push_back(a);
  v.push_back(b);
  v.push_back(e.ParameterOnGuide());
  v.push_back(e.Tolerance());
  if (e.HasTangent()) add(v, e.Tangent());
  std::string s = "{\"v\":" + arr(v) + ",\"vtx\":" + (e.IsVertex() ? "true" : "false") + ",\"rst\":[";
  for (int i = 1; i <= e.NbPointOnRst(); i++) {
    const BRepBlend_PointOnRst& p = e.PointOnRst(i);
    if (i > 1) s += ",";
    s += "[" + num(p.ParameterOnArc()) + "," + transition(p.TransitionOnLine()) + "," + transition(p.TransitionOnArc()) + "]";
  }
  return s + "]}";
}

static std::string lineOf(const occ::handle<BRepBlend_Line>& l) {
  std::vector<double> v;
  for (int i = 1; i <= l->NbPoints(); i++) {
    const Blend_Point& p = l->Point(i);
    v.push_back(p.Parameter());
    add(v, p.PointOnS1());
    add(v, p.PointOnS2());
    if (!p.IsTangencyPoint()) {
      add(v, p.TangentOnS1());
      add(v, p.TangentOnS2());
    }
  }
  std::string t = "[-1,-1]";
  try { t = "[" + std::to_string((int)l->TransitionOnS1()) + "," + std::to_string((int)l->TransitionOnS2()) + "]"; } catch (Standard_Failure const&) {}
  return "\"n\":" + std::to_string(l->NbPoints()) + ",\"line\":" + arr(v) + ",\"tra\":" + t + ",\"ends\":[" +
         extremity(l->StartPointOnFirst()) + "," + extremity(l->StartPointOnSecond()) + "," + extremity(l->EndPointOnFirst()) + "," +
         extremity(l->EndPointOnSecond()) + "]";
}

static std::string approx(const occ::handle<Approx_SweepFunction>& f, const occ::handle<BRepBlend_Line>& l) {
  if (l->NbPoints() < 2) return "";
  double a = l->Point(1).Parameter(), b = l->Point(l->NbPoints()).Parameter();
  try {
    BRepBlend_AppSurface s(f, a, b, TOL3D, TOL2D, 0.1, GeomAbs_C2, 8, 30);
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
           "],\"poles\":" + arr(p) + ",\"weights\":" + arr(w) + ",\"knots\":" + arr(k) + ",\"curves\":" + arr(c) + ",\"tol\":" + arr({t3, t2}) +
           ",\"n\":" + std::to_string(l->NbPoints()) + "}";
  } catch (Standard_Failure const&) { return ",\"app\":{\"done\":false}"; }
}

/// The sample of a restriction that is next to the point: the start of the search for a contact on it.
static double nearest(const occ::handle<BRepAdaptor_Surface>& s, const occ::handle<Adaptor2d_Curve2d>& c, const gp_Pnt& p) {
  double best = 1e100, w = 0;
  for (int i = 1; i < 20; i++) {
    double t = c->FirstParameter() + (c->LastParameter() - c->FirstParameter()) * i / 20.;
    gp_Pnt2d q = c->Value(t);
    double d = s->Value(q.X(), q.Y()).Distance(p);
    if (d < best) { best = d; w = t; }
  }
  return w;
}

/// The arcs of every face and their vertices: ends, points and tangents, parameter and resolution of the vertices.
static std::string domains(const TopTools_IndexedMapOfShape& faces) {
  std::string s = "[";
  for (int i = 1; i <= faces.Extent(); i++) {
    occ::handle<BRepAdaptor_Surface> hs = new BRepAdaptor_Surface(TopoDS::Face(faces(i).Oriented(TopAbs_FORWARD)));
    occ::handle<BRepTopAdaptor_TopolTool> d = new BRepTopAdaptor_TopolTool(hs);
    std::vector<double> v;
    for (d->Init(); d->More(); d->Next()) {
      occ::handle<Adaptor2d_Curve2d> c = d->Value();
      double a = c->FirstParameter(), b = c->LastParameter();
      v.push_back(a);
      v.push_back(b);
      for (double w : {a, 0.3 * a + 0.7 * b, b}) {
        gp_Pnt2d p;
        gp_Vec2d t;
        c->D1(w, p, t);
        for (double x : {p.X(), p.Y(), t.X(), t.Y()}) v.push_back(x);
      }
      d->Initialize(c);
      for (d->InitVertexIterator(); d->MoreVertex(); d->NextVertex()) {
        v.push_back(d->Vertex()->Parameter(c));
        v.push_back(d->Vertex()->Resolution(c));
      }
    }
    if (i > 1) s += ",";
    s += arr(v);
  }
  return s + "]";
}

struct Beside {
  TopoDS_Edge e;
  int ie, f1, f2;
  TopoDS_Face F1, F2;
  occ::handle<BRepAdaptor_Surface> s1, s2;
  int choix;
  TopAbs_Orientation or1, or2;
};

int main(int argc, char** argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  oracle::Out out;
  out.begin("blend_walk");

  int ncase = 0;
  auto want = [&](int every) { return !small || ncase % every == 0; };
  for (auto& [name, built] : solids()) {
    Written written = asWritten(built);
    const TopoDS_Shape& solid = written.shape;
    if (small && name != "box" && name != "plate" && name != "ridge" && name != "boss" && name != "cone") continue;
    TopTools_IndexedMapOfShape faces, edges;
    TopExp::MapShapes(solid, TopAbs_FACE, faces);
    TopExp::MapShapes(solid, TopAbs_EDGE, edges);
    out.case_("{\"kind\":\"solid\",\"name\":" + str(name) + ",\"brep\":" + brep(written) + ",\"domains\":" + domains(faces) + "}");
    TopTools_IndexedDataMapOfShapeListOfShape ef;
    TopExp::MapShapesAndAncestors(solid, TopAbs_EDGE, TopAbs_FACE, ef);
    std::vector<Beside> all;
    for (int i = 1; i <= edges.Extent(); i++) {
      TopoDS_Edge e = TopoDS::Edge(edges(i));
      if (BRep_Tool::Degenerated(e)) continue;
      const auto& l = ef.FindFromKey(e);
      if (l.Extent() != 2 || l.First().IsSame(l.Last())) continue;
      Beside b;
      b.e = e;
      b.ie = i;
      b.F1 = TopoDS::Face(l.First().Oriented(TopAbs_FORWARD));
      b.F2 = TopoDS::Face(l.Last().Oriented(TopAbs_FORWARD));
      b.f1 = faces.FindIndex(b.F1);
      b.f2 = faces.FindIndex(b.F2);
      b.s1 = new BRepAdaptor_Surface(b.F1);
      b.s2 = new BRepAdaptor_Surface(b.F2);
      b.choix = ChFi3d::ConcaveSide(*b.s1, *b.s2, e, b.or1, b.or2);
      all.push_back(b);
    }
    auto head = [&](const Beside& b, const std::string& kind, const Spine& sp) {
      return "{\"kind\":" + str(kind) + ",\"solid\":" + str(name) + ",\"edge\":" + std::to_string(b.ie) + ",\"faces\":[" + std::to_string(b.f1) + "," +
             std::to_string(b.f2) + "],\"choix\":" + std::to_string(b.choix) + ",\"range\":" + arr({sp.first, sp.last}) +
             ",\"periodic\":" + (sp.periodic ? "true" : "false");
    };
    // Between two surfaces.
    for (const Beside& b : all) {
      for (int longer = 0; longer < 2; longer++) {
        Spine sp = spineOf(b.e, longer != 0);
        if (longer && (sp.periodic || isSpline(b.e))) continue;
        double pdep = sp.first + 0.45 * (sp.last - sp.first);
        gp_Pnt p;
        gp_Vec t;
        sp.el->D1(pdep, p, t);
        for (int what = 0; what < 12; what++) {
          double r = what == 1 ? 1.3 : what == 9 ? 2.1 : what == 10 ? 2.9 : what == 11 ? 0.05 : 0.6;
          ncase++;
          if (!want(23)) continue;
          math_Vector sol(1, 4), start(1, 4);
          if (!beside(b.F1, b.s1, p, t, r, sol(1), sol(2)) || !beside(b.F2, b.s2, p, t, r, sol(3), sol(4))) continue;
          start = sol;
          std::unique_ptr<Blend_Function> f;
          std::unique_ptr<Blend_FuncInv> fi;
          const char* names[] = {"const_rad", "const_rad", "const_rad_quasi", "const_rad_poly", "evol_rad", "evol_rad_s", "chamfer", "ch_asym", "const_throat", "const_rad", "const_rad", "const_rad"};
          if (what <= 3 || what >= 9) {
            auto q = std::make_unique<BlendFunc_ConstRad>(b.s1, b.s2, sp.el);
            auto qi = std::make_unique<BlendFunc_ConstRadInv>(b.s1, b.s2, sp.el);
            q->Set(r, b.choix);
            q->Set(what == 2 ? BlendFunc_QuasiAngular : what == 3 ? BlendFunc_Polynomial : BlendFunc_Rational);
            qi->Set(r, b.choix);
            f = std::move(q);
            fi = std::move(qi);
          } else if (what <= 5) {
            occ::handle<Law_Function> law;
            if (what == 4) {
              occ::handle<Law_Linear> ll = new Law_Linear();
              ll->Set(sp.first, 0.5, sp.last, 0.9);
              law = ll;
            } else {
              occ::handle<Law_S> ls = new Law_S();
              ls->Set(sp.first, 0.5, sp.last, 0.9);
              law = ls;
            }
            auto q = std::make_unique<BlendFunc_EvolRad>(b.s1, b.s2, sp.el, law);
            auto qi = std::make_unique<BlendFunc_EvolRadInv>(b.s1, b.s2, sp.el, law);
            q->Set(b.choix);
            q->Set(BlendFunc_Rational);
            qi->Set(b.choix);
            f = std::move(q);
            fi = std::move(qi);
          } else if (what == 6) {
            auto q = std::make_unique<BlendFunc_Chamfer>(b.s1, b.s2, sp.el);
            auto qi = std::make_unique<BlendFunc_ChamfInv>(b.s1, b.s2, sp.el);
            q->Set(0.6, 0.8, b.choix);
            qi->Set(0.6, 0.8, b.choix);
            f = std::move(q);
            fi = std::move(qi);
          } else if (what == 7) {
            auto q = std::make_unique<BlendFunc_ChAsym>(b.s1, b.s2, sp.el);
            auto qi = std::make_unique<BlendFunc_ChAsymInv>(b.s1, b.s2, sp.el);
            q->Set(0.6, 0.7, b.choix);
            qi->Set(0.6, 0.7, b.choix);
            f = std::move(q);
            fi = std::move(qi);
          } else {
            auto q = std::make_unique<BlendFunc_ConstThroat>(b.s1, b.s2, sp.el);
            auto qi = std::make_unique<BlendFunc_ConstThroatInv>(b.s1, b.s2, sp.el);
            q->Set(0.5, 0.5, b.choix);
            qi->Set(0.5, 0.5, b.choix);
            f = std::move(q);
            fi = std::move(qi);
          }
          std::string s = head(b, "ss", sp) + ",\"fn\":" + str(names[what]) + ",\"r\":" + num(r) + ",\"start\":" + arr({start(1), start(2), start(3), start(4)});
          occ::handle<BRepTopAdaptor_TopolTool> d1 = new BRepTopAdaptor_TopolTool(b.s1), d2 = new BRepTopAdaptor_TopolTool(b.s2);
          BRepBlend_Walking w(b.s1, b.s2, d1, d2, sp.el);
          double tolguide = sp.el->Resolution(TOL3D);
          try {
            TopAbs_State p1, p2;
            bool ok = w.PerformFirstSection(*f, pdep, sol, TOL3D, tolguide, p1, p2);
            s += ",\"first\":[" + std::to_string(ok) + "," + std::to_string((int)p1) + "," + std::to_string((int)p2) + "],\"sol\":" + arr({sol(1), sol(2), sol(3), sol(4)});
            if (ok) {
              BRepBlend_Walking w2(b.s1, b.s2, d1, d2, sp.el);
              w2.Perform(*f, *fi, pdep, sp.last, (sp.last - sp.first) / (what == 9 ? 20. : 8.), TOL3D, tolguide, sol, 0.02 * r, false);
              s += std::string(",\"done\":") + (w2.IsDone() ? "true" : "false");
              if (w2.IsDone()) {
                w2.Complete(*f, *fi, sp.first);
                s += "," + lineOf(w2.Line());
                occ::handle<BRepBlend_Line> l = w2.Line();
                s += approx(new BRepBlend_AppFunc(l, *f, TOL3D, TOL2D), l);
              }
            }
          } catch (Standard_Failure const&) { s += ",\"raised\":true"; }
          out.case_(s + "}");
        }
      }
    }
    // Between a surface and a restriction, and between two restrictions.
    if (name == "loft" || name == "cross" || name == "ring") continue;
    auto arcs = [&](const TopoDS_Face& F, const TopoDS_Edge& not_e) {
      std::vector<std::pair<int, TopoDS_Edge>> r;
      TopoDS_Face Ff = TopoDS::Face(F.Oriented(TopAbs_FORWARD));
      int k = 0;
      for (TopExp_Explorer ex(Ff, TopAbs_EDGE); ex.More(); ex.Next()) {
        k++;
        TopoDS_Edge e = TopoDS::Edge(ex.Current());
        if (BRep_Tool::Degenerated(e) || e.IsSame(not_e) || BRep_Tool::IsClosed(e, Ff)) continue;
        const auto& l = ef.FindFromKey(e);
        if (l.Extent() != 2 || l.First().IsSame(l.Last())) continue;
        r.push_back({k, e});
      }
      return r;
    };
    auto other = [&](const TopoDS_Edge& e, const TopoDS_Face& F) {
      const auto& l = ef.FindFromKey(e);
      return TopoDS::Face(l.First().IsSame(F) ? l.Last() : l.First());
    };
    auto arcOf = [&](const occ::handle<BRepTopAdaptor_TopolTool>& d, int k) {
      d->Init();
      for (int i = 1; i < k; i++) d->Next();
      return d->Value();
    };
    // Both orders of the two faces.
    std::vector<Beside> both = all;
    for (Beside b : all) {
      std::swap(b.f1, b.f2);
      std::swap(b.F1, b.F2);
      std::swap(b.s1, b.s2);
      b.choix = ChFi3d::ConcaveSide(*b.s1, *b.s2, b.e, b.or1, b.or2);
      both.push_back(b);
    }
    for (const Beside& b : both) {
      Spine sp = spineOf(b.e, false);
      double pdep = sp.first + 0.45 * (sp.last - sp.first), tolguide = sp.el->Resolution(TOL3D);
      gp_Pnt p;
      gp_Vec t;
      sp.el->D1(pdep, p, t);
      for (double r : {1.8, 3.0}) {
        for (int evol = 0; evol < 2; evol++) {
          occ::handle<Law_Linear> law = new Law_Linear();
          law->Set(sp.first, r, sp.last, 1.1 * r);
          for (auto& [k2, e2] : arcs(b.F2, b.e)) {
            ncase++;
            if (!want(9)) continue;
            occ::handle<BRepTopAdaptor_TopolTool> d1 = new BRepTopAdaptor_TopolTool(b.s1), d2 = new BRepTopAdaptor_TopolTool(b.s2);
            occ::handle<Adaptor2d_Curve2d> pc2 = arcOf(d2, k2);
            TopoDS_Face Fr = other(e2, b.F2);
            occ::handle<BRepAdaptor_Surface> sr = new BRepAdaptor_Surface(Fr);
            occ::handle<BRepAdaptor_Curve2d> pcr = new BRepAdaptor_Curve2d(e2, Fr);
            math_Vector sol(1, 3), start(1, 3);
            bool begun = beside(b.F1, b.s1, p, t, r, sol(1), sol(2));
            sol(3) = nearest(b.s2, pc2, p);
            start = sol;
            occ::handle<Adaptor3d_CurveOnSurface> hc = new Adaptor3d_CurveOnSurface();
            hc->Load(pc2, b.s2);
            int petit = b.or1 == TopAbs_REVERSED ? 3 : 1;
            if (b.choix % 2 == 0) petit++;
            std::unique_ptr<Blend_SurfRstFunction> f;
            std::unique_ptr<Blend_FuncInv> fi;
            std::unique_ptr<Blend_SurfCurvFuncInv> fc;
            std::unique_ptr<Blend_SurfPointFuncInv> fp;
            if (!evol) {
              auto q = std::make_unique<BRepBlend_SurfRstConstRad>(b.s1, b.s2, pc2, sp.el);
              auto qi = std::make_unique<BlendFunc_ConstRadInv>(b.s1, sr, sp.el);
              auto qc = std::make_unique<BRepBlend_SurfCurvConstRadInv>(b.s1, hc, sp.el);
              auto qp = std::make_unique<BRepBlend_SurfPointConstRadInv>(b.s1, sp.el);
              q->Set(sr, pcr); qi->Set(false, pcr); qi->Set(r, b.choix); qc->Set(r, petit); qp->Set(r, petit); q->Set(r, petit); q->Set(BlendFunc_Rational);
              f = std::move(q); fi = std::move(qi); fc = std::move(qc); fp = std::move(qp);
            } else {
              auto q = std::make_unique<BRepBlend_SurfRstEvolRad>(b.s1, b.s2, pc2, sp.el, law);
              auto qi = std::make_unique<BlendFunc_EvolRadInv>(b.s1, sr, sp.el, law);
              auto qc = std::make_unique<BRepBlend_SurfCurvEvolRadInv>(b.s1, hc, sp.el, law);
              auto qp = std::make_unique<BRepBlend_SurfPointEvolRadInv>(b.s1, sp.el, law);
              q->Set(sr, pcr); qi->Set(false, pcr); qi->Set(b.choix); qc->Set(petit); qp->Set(petit); q->Set(petit); q->Set(BlendFunc_Rational);
              f = std::move(q); fi = std::move(qi); fc = std::move(qc); fp = std::move(qp);
            }
            std::string s = head(b, "sr", sp) + ",\"evol\":" + (evol ? "true" : "false") + ",\"r\":" + num(r) + ",\"arc\":" + std::to_string(k2) +
                            ",\"ref\":[" + std::to_string(faces.FindIndex(Fr)) + "," + std::to_string(edges.FindIndex(e2)) + "],\"petit\":" + std::to_string(petit) +
                            ",\"start\":" + arr({start(1), start(2), start(3)});
            if (begun) try {
              f->Set(pdep);
              math_Vector tol(1, 3), inf(1, 3), sup(1, 3);
              f->GetTolerance(tol, TOL3D);
              f->GetBounds(inf, sup);
              math_FunctionSetRoot rs(*f, tol, 30);
              rs.Perform(*f, start, inf, sup);
              if (rs.IsDone()) rs.Root(sol);
              bool ok = rs.IsDone() && f->IsSolution(sol, TOL3D);
              s += ",\"sol\":" + arr({sol(1), sol(2), sol(3)}) + ",\"ok\":" + (ok ? "true" : "false");
              if (ok) {
              BRepBlend_SurfRstLineBuilder w(b.s1, d1, b.s2, pc2, d2);
              w.Perform(*f, *fi, *fp, *fc, pdep, sp.last, (sp.last - sp.first) / 8., TOL3D, TOL2D, tolguide, sol, 0.02 * r, true);
              s += std::string(",\"done\":") + (w.IsDone() ? "true" : "false");
              if (w.IsDone()) {
                w.Complete(*f, *fi, *fp, *fc, sp.first);
                s += "," + lineOf(w.Line()) + ",\"lost\":[" + std::to_string(w.DecrochStart()) + "," + std::to_string(w.DecrochEnd()) + "]";
                occ::handle<BRepBlend_Line> l = w.Line();
                s += approx(new BRepBlend_AppFuncRst(l, *f, TOL3D, TOL2D), l);
              }
              out.case_(s + "}");
              }
            } catch (Standard_Failure const&) { out.case_(s + ",\"raised\":true}"); }
            // Both contacts on restrictions.
            for (auto& [k1, e1] : arcs(b.F1, b.e)) {
              if (e1.IsSame(e2)) continue;
              occ::handle<BRepTopAdaptor_TopolTool> g1 = new BRepTopAdaptor_TopolTool(b.s1), g2 = new BRepTopAdaptor_TopolTool(b.s2);
              occ::handle<Adaptor2d_Curve2d> pc1 = arcOf(g1, k1), qc2 = arcOf(g2, k2);
              TopoDS_Face Fr1 = other(e1, b.F1);
              occ::handle<BRepAdaptor_Surface> sr1 = new BRepAdaptor_Surface(Fr1);
              occ::handle<BRepAdaptor_Curve2d> pcr1 = new BRepAdaptor_Curve2d(e1, Fr1);
              occ::handle<Adaptor3d_CurveOnSurface> hc1 = new Adaptor3d_CurveOnSurface(), hc2 = new Adaptor3d_CurveOnSurface();
              hc1->Load(pc1, b.s1);
              hc2->Load(qc2, b.s2);
              int ch1 = b.or1 == TopAbs_REVERSED ? 3 : 1, ch2 = b.or2 == TopAbs_REVERSED ? 3 : 2;
              std::unique_ptr<Blend_RstRstFunction> q;
              std::unique_ptr<Blend_SurfCurvFuncInv> v1, v2;
              std::unique_ptr<Blend_CurvPointFuncInv> x1, x2;
              auto px1 = std::make_unique<BRepBlend_CurvPointRadInv>(sp.el, hc2);
              auto px2 = std::make_unique<BRepBlend_CurvPointRadInv>(sp.el, hc1);
              px1->Set(b.choix);
              px2->Set(b.choix);
              x1 = std::move(px1);
              x2 = std::move(px2);
              if (!evol) {
                auto h = std::make_unique<BRepBlend_RstRstConstRad>(b.s1, pc1, b.s2, qc2, sp.el);
                h->Set(sr1, pcr1, sr, pcr); h->Set(r, b.choix); h->Set(BlendFunc_Rational);
                auto a = std::make_unique<BRepBlend_SurfCurvConstRadInv>(sr1, hc2, sp.el), c = std::make_unique<BRepBlend_SurfCurvConstRadInv>(sr, hc1, sp.el);
                a->Set(pcr1); c->Set(pcr); a->Set(r, ch1); c->Set(r, ch2);
                q = std::move(h); v1 = std::move(a); v2 = std::move(c);
              } else {
                auto h = std::make_unique<BRepBlend_RstRstEvolRad>(b.s1, pc1, b.s2, qc2, sp.el, law);
                h->Set(sr1, pcr1, sr, pcr); h->Set(b.choix); h->Set(BlendFunc_Rational);
                auto a = std::make_unique<BRepBlend_SurfCurvEvolRadInv>(sr1, hc2, sp.el, law), c = std::make_unique<BRepBlend_SurfCurvEvolRadInv>(sr, hc1, sp.el, law);
                a->Set(pcr1); c->Set(pcr); a->Set(ch1); c->Set(ch2);
                q = std::move(h); v1 = std::move(a); v2 = std::move(c);
              }
              math_Vector z(1, 2), z0(1, 2);
              z0(1) = nearest(b.s1, pc1, p);
              z0(2) = nearest(b.s2, qc2, p);
              std::string s = head(b, "rr", sp) + ",\"evol\":" + (evol ? "true" : "false") + ",\"r\":" + num(r) + ",\"arcs\":[" + std::to_string(k1) + "," + std::to_string(k2) +
                              "],\"refs\":[" + std::to_string(faces.FindIndex(Fr1)) + "," + std::to_string(edges.FindIndex(e1)) + "," + std::to_string(faces.FindIndex(Fr)) + "," +
                              std::to_string(edges.FindIndex(e2)) + "],\"ch\":[" + std::to_string(ch1) + "," + std::to_string(ch2) + "],\"start\":" + arr({z0(1), z0(2)});
              try {
                q->Set(pdep);
                math_Vector tol(1, 2), inf(1, 2), sup(1, 2);
                q->GetTolerance(tol, TOL3D);
                q->GetBounds(inf, sup);
                math_FunctionSetRoot rs(*q, tol, 30);
                rs.Perform(*q, z0, inf, sup);
                if (rs.IsDone()) rs.Root(z);
                bool ok = rs.IsDone() && q->IsSolution(z, TOL3D);
                s += ",\"sol\":" + arr({z(1), z(2)}) + ",\"ok\":" + (ok ? "true" : "false");
                if (!ok) continue;
                BRepBlend_RstRstLineBuilder w(b.s1, pc1, g1, b.s2, qc2, g2);
                w.Perform(*q, *v1, *x1, *v2, *x2, pdep, sp.last, (sp.last - sp.first) / 8., TOL3D, tolguide, z, 0.02 * r, true);
                s += std::string(",\"done\":") + (w.IsDone() ? "true" : "false");
                if (w.IsDone()) {
                  w.Complete(*q, *v1, *x1, *v2, *x2, sp.first);
                  s += "," + lineOf(w.Line()) + ",\"lost\":[" + std::to_string(w.Decroch1Start()) + "," + std::to_string(w.Decroch1End()) + "," +
                       std::to_string(w.Decroch2Start()) + "," + std::to_string(w.Decroch2End()) + "]";
                  occ::handle<BRepBlend_Line> l = w.Line();
                  s += approx(new BRepBlend_AppFuncRstRst(l, *q, TOL3D, TOL2D), l);
                }
              } catch (Standard_Failure const&) { s += ",\"raised\":true"; }
              out.case_(s + "}");
            }
          }
        }
      }
    }
  }
  out.end();
}
