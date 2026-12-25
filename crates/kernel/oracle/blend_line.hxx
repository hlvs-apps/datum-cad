// What the walks on a solid have in common: the edges between two faces, the numbers of a line and of its surface.
#pragma once
#include "blend_common.hxx"
#include <Adaptor3d_CurveOnSurface.hxx>
#include <BRepBlend_AppSurface.hxx>
#include <BRepBlend_CurvPointRadInv.hxx>
#include <BRepBlend_Line.hxx>
#include <BRepBlend_PointOnRst.hxx>
#include <BRepBlend_RstRstConstRad.hxx>
#include <BRepBlend_RstRstEvolRad.hxx>
#include <BRepBlend_SurfCurvConstRadInv.hxx>
#include <BRepBlend_SurfCurvEvolRadInv.hxx>
#include <BRepBlend_SurfPointConstRadInv.hxx>
#include <BRepBlend_SurfPointEvolRadInv.hxx>
#include <BRepBlend_SurfRstConstRad.hxx>
#include <BRepBlend_SurfRstEvolRad.hxx>
#include <BlendFunc_ChAsym.hxx>
#include <BlendFunc_ChAsymInv.hxx>
#include <BlendFunc_ChamfInv.hxx>
#include <BlendFunc_Chamfer.hxx>
#include <BlendFunc_ConstRad.hxx>
#include <BlendFunc_ConstRadInv.hxx>
#include <BlendFunc_ConstThroat.hxx>
#include <BlendFunc_ConstThroatInv.hxx>
#include <BlendFunc_ConstThroatWithPenetration.hxx>
#include <BlendFunc_ConstThroatWithPenetrationInv.hxx>
#include <BlendFunc_EvolRad.hxx>
#include <BlendFunc_EvolRadInv.hxx>
#include <BlendFunc_Ruled.hxx>
#include <BlendFunc_RuledInv.hxx>
#include <IntSurf_Transition.hxx>
#include <Law_Linear.hxx>
#include <Law_S.hxx>
#include <Standard_Failure.hxx>

namespace blend {
inline const double TOL3D = 1.e-4, TOL2D = 1.e-5;

inline std::string transition(const IntSurf_Transition& t) { return std::to_string((int)t.TransitionType()); }

inline std::string extremity(const BRepBlend_Extremity& e) {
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

inline std::string lineOf(const occ::handle<BRepBlend_Line>& l) {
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

inline std::string approx(const occ::handle<Approx_SweepFunction>& f, const occ::handle<BRepBlend_Line>& l) {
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
inline double nearest(const occ::handle<BRepAdaptor_Surface>& s, const occ::handle<Adaptor2d_Curve2d>& c, const gp_Pnt& p) {
  double best = 1e100, w = 0;
  for (int i = 1; i < 20; i++) {
    double t = c->FirstParameter() + (c->LastParameter() - c->FirstParameter()) * i / 20.;
    gp_Pnt2d q = c->Value(t);
    double d = s->Value(q.X(), q.Y()).Distance(p);
    if (d < best) { best = d; w = t; }
  }
  return w;
}

/// An edge, its two faces turned forward and the side of the ball.
struct Beside {
  TopoDS_Edge e;
  int ie, f1, f2;
  TopoDS_Face F1, F2;
  occ::handle<BRepAdaptor_Surface> s1, s2;
  int choix;
  TopAbs_Orientation or1, or2;
};

/// The edges between two different faces.
inline std::vector<Beside> besides(const TopTools_IndexedMapOfShape& faces, const TopTools_IndexedMapOfShape& edges, const TopTools_IndexedDataMapOfShapeListOfShape& ef) {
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
  return all;
}

/// The start of a case.
inline std::string headOf(const Beside& b, const std::string& kind, const std::string& name, const Spine& sp) {
  return "{\"kind\":" + str(kind) + ",\"solid\":" + str(name) + ",\"edge\":" + std::to_string(b.ie) + ",\"faces\":[" + std::to_string(b.f1) + "," +
         std::to_string(b.f2) + "],\"choix\":" + std::to_string(b.choix) + ",\"range\":" + arr({sp.first, sp.last}) +
         ",\"periodic\":" + (sp.periodic ? "true" : "false");
}

/// The arcs of a face but one, with their numbers: only those with another face behind them, and no seams.
inline std::vector<std::pair<int, TopoDS_Edge>> arcsOf(const TopTools_IndexedDataMapOfShapeListOfShape& ef, const TopoDS_Face& F, const TopoDS_Edge& not_e) {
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
}

/// The face on the other side of an edge.
inline TopoDS_Face otherFace(const TopTools_IndexedDataMapOfShapeListOfShape& ef, const TopoDS_Edge& e, const TopoDS_Face& F) {
  const auto& l = ef.FindFromKey(e);
  return TopoDS::Face(l.First().IsSame(F) ? l.Last() : l.First());
}

/// The arc of a domain with this number.
inline occ::handle<Adaptor2d_Curve2d> arcOf(const occ::handle<BRepTopAdaptor_TopolTool>& d, int k) {
  d->Init();
  for (int i = 1; i < k; i++) d->Next();
  return d->Value();
}

/// A blend between two surfaces and its inverse.
struct Between {
  std::string name;
  std::unique_ptr<Blend_Function> f;
  std::unique_ptr<Blend_FuncInv> fi;
  template <class F, class I> void take(std::unique_ptr<F>& q, std::unique_ptr<I>& i) { f = std::move(q); fi = std::move(i); }
  Between(const Beside& b, const Spine& sp, int what, double r) {
    const char* names[] = {"const_rad", "const_rad", "const_rad_quasi", "const_rad_poly", "evol_rad", "evol_rad_s", "chamfer", "ch_asym", "const_throat", "const_rad", "const_rad", "const_rad", "const_throat_pen", "ruled"};
    name = names[what];
    if (what <= 3 || (what >= 9 && what <= 11)) {
      auto q = std::make_unique<BlendFunc_ConstRad>(b.s1, b.s2, sp.el);
      auto qi = std::make_unique<BlendFunc_ConstRadInv>(b.s1, b.s2, sp.el);
      q->Set(r, b.choix);
      q->Set(what == 2 ? BlendFunc_QuasiAngular : what == 3 ? BlendFunc_Polynomial : BlendFunc_Rational);
      qi->Set(r, b.choix);
      take(q, qi);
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
      take(q, qi);
    } else if (what == 6) {
      auto q = std::make_unique<BlendFunc_Chamfer>(b.s1, b.s2, sp.el);
      auto qi = std::make_unique<BlendFunc_ChamfInv>(b.s1, b.s2, sp.el);
      q->Set(0.6, 0.8, b.choix);
      qi->Set(0.6, 0.8, b.choix);
      take(q, qi);
    } else if (what == 7) {
      auto q = std::make_unique<BlendFunc_ChAsym>(b.s1, b.s2, sp.el);
      auto qi = std::make_unique<BlendFunc_ChAsymInv>(b.s1, b.s2, sp.el);
      q->Set(0.6, 0.7, b.choix);
      qi->Set(0.6, 0.7, b.choix);
      take(q, qi);
    } else if (what == 8) {
      auto q = std::make_unique<BlendFunc_ConstThroat>(b.s1, b.s2, sp.el);
      auto qi = std::make_unique<BlendFunc_ConstThroatInv>(b.s1, b.s2, sp.el);
      q->Set(0.5, 0.5, b.choix);
      qi->Set(0.5, 0.5, b.choix);
      take(q, qi);
    } else if (what == 12) {
      auto q = std::make_unique<BlendFunc_ConstThroatWithPenetration>(b.s1, b.s2, sp.el);
      auto qi = std::make_unique<BlendFunc_ConstThroatWithPenetrationInv>(b.s1, b.s2, sp.el);
      q->Set(0.5, 0.5, b.choix);
      qi->Set(0.5, 0.5, b.choix);
      take(q, qi);
    } else {
      auto q = std::make_unique<BlendFunc_Ruled>(b.s1, b.s2, sp.el);
      auto qi = std::make_unique<BlendFunc_RuledInv>(b.s1, b.s2, sp.el);
      take(q, qi);
    }
  }
};

/// A blend from the first surface to an arc of `s2`, and what leads out of it. `sr` and `pcr` are the reference
/// surface and the arc on it.
struct OnRestriction {
  int petit;
  std::unique_ptr<Blend_SurfRstFunction> f;
  std::unique_ptr<Blend_FuncInv> fi;
  std::unique_ptr<Blend_SurfCurvFuncInv> fc;
  std::unique_ptr<Blend_SurfPointFuncInv> fp;
  OnRestriction(const Beside& b, const occ::handle<BRepAdaptor_Surface>& s2, const occ::handle<Adaptor2d_Curve2d>& pc2, const occ::handle<BRepAdaptor_Surface>& sr,
                const occ::handle<BRepAdaptor_Curve2d>& pcr, const Spine& sp, const occ::handle<Law_Function>& law, bool evol, double r) {
    occ::handle<Adaptor3d_CurveOnSurface> hc = new Adaptor3d_CurveOnSurface();
    hc->Load(pc2, s2);
    petit = b.or1 == TopAbs_REVERSED ? 3 : 1;
    if (b.choix % 2 == 0) petit++;
    if (!evol) {
      auto q = std::make_unique<BRepBlend_SurfRstConstRad>(b.s1, s2, pc2, sp.el);
      auto qi = std::make_unique<BlendFunc_ConstRadInv>(b.s1, sr, sp.el);
      auto qc = std::make_unique<BRepBlend_SurfCurvConstRadInv>(b.s1, hc, sp.el);
      auto qp = std::make_unique<BRepBlend_SurfPointConstRadInv>(b.s1, sp.el);
      q->Set(sr, pcr); qi->Set(false, pcr); qi->Set(r, b.choix); qc->Set(r, petit); qp->Set(r, petit); q->Set(r, petit); q->Set(BlendFunc_Rational);
      f = std::move(q); fi = std::move(qi); fc = std::move(qc); fp = std::move(qp);
    } else {
      auto q = std::make_unique<BRepBlend_SurfRstEvolRad>(b.s1, s2, pc2, sp.el, law);
      auto qi = std::make_unique<BlendFunc_EvolRadInv>(b.s1, sr, sp.el, law);
      auto qc = std::make_unique<BRepBlend_SurfCurvEvolRadInv>(b.s1, hc, sp.el, law);
      auto qp = std::make_unique<BRepBlend_SurfPointEvolRadInv>(b.s1, sp.el, law);
      q->Set(sr, pcr); qi->Set(false, pcr); qi->Set(b.choix); qc->Set(petit); qp->Set(petit); q->Set(petit); q->Set(BlendFunc_Rational);
      f = std::move(q); fi = std::move(qi); fc = std::move(qc); fp = std::move(qp);
    }
  }
};

/// A blend between an arc of `s1` and one of `s2`, and what leads out of it.
struct OnRestrictions {
  int ch1, ch2;
  std::unique_ptr<Blend_RstRstFunction> f;
  std::unique_ptr<Blend_SurfCurvFuncInv> v1, v2;
  std::unique_ptr<Blend_CurvPointFuncInv> x1, x2;
  OnRestrictions(const Beside& b, const occ::handle<BRepAdaptor_Surface>& s1, const occ::handle<BRepAdaptor_Surface>& s2, const occ::handle<Adaptor2d_Curve2d>& pc1,
                 const occ::handle<Adaptor2d_Curve2d>& pc2, const occ::handle<BRepAdaptor_Surface>& sr1, const occ::handle<BRepAdaptor_Curve2d>& pcr1,
                 const occ::handle<BRepAdaptor_Surface>& sr2, const occ::handle<BRepAdaptor_Curve2d>& pcr2, const Spine& sp, const occ::handle<Law_Function>& law,
                 bool evol, double r) {
    occ::handle<Adaptor3d_CurveOnSurface> hc1 = new Adaptor3d_CurveOnSurface(), hc2 = new Adaptor3d_CurveOnSurface();
    hc1->Load(pc1, s1);
    hc2->Load(pc2, s2);
    ch1 = b.or1 == TopAbs_REVERSED ? 3 : 1;
    ch2 = b.or2 == TopAbs_REVERSED ? 3 : 2;
    auto px1 = std::make_unique<BRepBlend_CurvPointRadInv>(sp.el, hc2);
    auto px2 = std::make_unique<BRepBlend_CurvPointRadInv>(sp.el, hc1);
    px1->Set(b.choix);
    px2->Set(b.choix);
    x1 = std::move(px1);
    x2 = std::move(px2);
    if (!evol) {
      auto h = std::make_unique<BRepBlend_RstRstConstRad>(s1, pc1, s2, pc2, sp.el);
      h->Set(sr1, pcr1, sr2, pcr2); h->Set(r, b.choix); h->Set(BlendFunc_Rational);
      auto a = std::make_unique<BRepBlend_SurfCurvConstRadInv>(sr1, hc2, sp.el), c = std::make_unique<BRepBlend_SurfCurvConstRadInv>(sr2, hc1, sp.el);
      a->Set(pcr1); c->Set(pcr2); a->Set(r, ch1); c->Set(r, ch2);
      f = std::move(h); v1 = std::move(a); v2 = std::move(c);
    } else {
      auto h = std::make_unique<BRepBlend_RstRstEvolRad>(s1, pc1, s2, pc2, sp.el, law);
      h->Set(sr1, pcr1, sr2, pcr2); h->Set(b.choix); h->Set(BlendFunc_Rational);
      auto a = std::make_unique<BRepBlend_SurfCurvEvolRadInv>(sr1, hc2, sp.el, law), c = std::make_unique<BRepBlend_SurfCurvEvolRadInv>(sr2, hc1, sp.el, law);
      a->Set(pcr1); c->Set(pcr2); a->Set(ch1); c->Set(ch2);
      f = std::move(h); v1 = std::move(a); v2 = std::move(c);
    }
  }
};
}  // namespace blend
