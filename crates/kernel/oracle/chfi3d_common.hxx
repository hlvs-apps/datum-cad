// What the oracles of ChFi3d.cxx and ChFi3d_Builder_0.cxx share. The bodies are those of the 3D offset, and some that
// fillets meet: smooth contours, tapered and rounded bodies, faces with a pole.
#pragma once
#include "offset3d_common.hxx"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <ChFi3d.hxx>
#include <ChFi3d_Builder_0.hxx>
#include <ChFiDS_ElSpine.hxx>
#include <ChFiDS_FilSpine.hxx>
#include <ChFiDS_Map.hxx>
#include <ChFiDS_Spine.hxx>
#include <ChFiDS_Stripe.hxx>
#include <ChFiDS_SurfData.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <TopOpeBRepDS_DataStructure.hxx>

// In the library, but in no header.
int ChFi3d_NbSharpEdges(const TopoDS_Vertex &, const ChFiDS_Map &, const ChFiDS_Map &);

namespace cf {
using namespace o3;
using Curve3 = occ::handle<Geom_Curve>;
using Curve2 = occ::handle<Geom2d_Curve>;
using Surf = occ::handle<Geom_Surface>;

/// A list of values, written as a JSON array.
struct L {
  std::string s;
  L &raw(const std::string &x) {
    if (!s.empty()) s += ",";
    s += x;
    return *this;
  }
  L &n(double x) { return raw(oracle::num(x)); }
  L &i(int x) { return raw(std::to_string(x)); }
  L &p(const gp_Pnt &x) { return n(x.X()).n(x.Y()).n(x.Z()); }
  L &v(const gp_Vec &x) { return n(x.X()).n(x.Y()).n(x.Z()); }
  L &q(const gp_Pnt2d &x) { return n(x.X()).n(x.Y()); }
  L &w(const gp_Vec2d &x) { return n(x.X()).n(x.Y()); }
  std::string str() const { return "[" + s + "]"; }
  /// What `f` writes, or ["throw"].
  template <class F> L &t(F &&f) {
    L in;
    try {
      f(in);
    } catch (const Standard_Failure &) {
      return raw("[\"throw\"]");
    }
    return raw(in.str());
  }
};

/// A curve: its range and seven points with their derivatives, and the poles and knots of a spline.
inline void curve(L &l, const Curve3 &c) {
  if (c.IsNull()) { l.raw("null"); return; }
  L o;
  double a = std::max(c->FirstParameter(), -20.), b = std::min(c->LastParameter(), 20.);
  o.n(c->FirstParameter()).n(c->LastParameter()).i(c->IsPeriodic());
  for (int k = 0; k <= 6; ++k) {
    gp_Pnt p;
    gp_Vec d;
    c->D1(a + (b - a) * k / 6., p, d);
    o.p(p).v(d);
  }
  if (auto s = occ::down_cast<Geom_BSplineCurve>(c)) {
    o.i(s->Degree()).i(s->NbKnots()).i(s->IsRational());
    for (int k = 1; k <= s->NbKnots(); ++k) o.n(s->Knot(k)).i(s->Multiplicity(k));
    for (int k = 1; k <= s->NbPoles(); ++k) o.p(s->Pole(k)).n(s->Weight(k));
  }
  l.raw(o.str());
}
inline void curve(L &l, const Curve2 &c) {
  if (c.IsNull()) { l.raw("null"); return; }
  L o;
  double a = std::max(c->FirstParameter(), -20.), b = std::min(c->LastParameter(), 20.);
  o.n(c->FirstParameter()).n(c->LastParameter()).i(c->IsPeriodic());
  for (int k = 0; k <= 6; ++k) {
    gp_Pnt2d p;
    gp_Vec2d d;
    c->D1(a + (b - a) * k / 6., p, d);
    o.q(p).w(d);
  }
  if (auto s = occ::down_cast<Geom2d_BSplineCurve>(c)) {
    o.i(s->Degree()).i(s->NbKnots()).i(s->IsRational());
    for (int k = 1; k <= s->NbKnots(); ++k) o.n(s->Knot(k)).i(s->Multiplicity(k));
    for (int k = 1; k <= s->NbPoles(); ++k) o.q(s->Pole(k)).n(s->Weight(k));
  }
  l.raw(o.str());
}

inline std::vector<std::pair<const char *, std::function<TopoDS_Shape()>>> moreMakers() {
  auto taper = [] {
    return loft({square(0, 35), square(30, 42)}, true, true);
  };
  return {
      {"taper", taper},
      {"taper_round", [taper] { return fillet(taper(), 6, {1, 3, 5, 7}); }},
      {"box_round", [] { return fillet(box(0, 0, 0, 40, 30, 20), 5, {1, 3, 5, 7}); }},
      {"cylinder_cut", [] { return cut(cyl(0, 0, 0, 10, 20), box(3, -20, 8, 20, 40, 30)); }},
      {"cone_boss", [] { return BRepAlgoAPI_Fuse(box(-15, -15, -5, 30, 30, 5), BRepPrimAPI_MakeCone(8, 4, 12).Shape()).Shape(); }},
      {"sphere_cut", [] { return cut(BRepPrimAPI_MakeSphere(10).Shape(), box(-20, -20, 4, 40, 40, 20)); }},
      {"skew_cut", [] { return cut(cyl(0, 0, 0, 6, 25), moved(box(-20, -20, 0, 40, 40, 30), 0, 0, 16, 0.4)); }},
      {"moved_round", [] { return moved(fillet(box(0, 0, 0, 40, 30, 20), 5, {1, 3}), 5, -7, 11, 1.1); }},
  };
}

/// All bodies, or the first few of them that serve as the small golden.
inline std::vector<Body> allBodies(bool small) {
  std::vector<Body> r;
  auto add = [&](const std::vector<std::pair<const char *, std::function<TopoDS_Shape()>>> &ms) {
    for (auto &m : ms) {
      static const std::vector<std::string> few = {"box", "l_prism", "cylinder", "cone_apex", "half_sphere", "box_hole", "box_open", "box_round"};
      if (small && std::find(few.begin(), few.end(), m.first) == few.end()) continue;
      Body b;
      b.name = m.first;
      b.s = roundTrip(m.second(), b.text);
      r.push_back(b);
    }
  };
  add(makers());
  add(moreMakers());
  return r;
}
inline TopoDS_Edge oriented(const TopoDS_Edge &e, bool from, const TopoDS_Vertex &v) {
  // The edge so that it starts (or ends) in the vertex.
  TopoDS_Vertex a, b;
  TopExp::Vertices(e, a, b);
  bool fwd = from ? a.IsSame(v) : b.IsSame(v);
  return TopoDS::Edge(e.Oriented(fwd ? TopAbs_FORWARD : TopAbs_REVERSED));
}
inline gp_Vec tangent(const TopoDS_Edge &e, bool atEnd) {
  BRepAdaptor_Curve c(e);
  bool rev = e.Orientation() == TopAbs_REVERSED;
  gp_Pnt p;
  gp_Vec d;
  c.D1(atEnd != rev ? c.LastParameter() : c.FirstParameter(), p, d);
  if (d.Magnitude() > 1e-12) d.Normalize();
  return rev ? d.Reversed() : d;
}

struct Contour {
  std::vector<TopoDS_Edge> es;
  bool closed = false;
};

/// The edges that go on smoothly from the end of an edge.
inline Contour chain(const TopoDS_Edge &start, const ChFiDS_Map &VE) {
  Contour c;
  c.es.push_back(start);
  TopoDS_Vertex first = TopExp::FirstVertex(start, true);
  for (int guard = 0; guard < 50; ++guard) {
    TopoDS_Vertex v = TopExp::LastVertex(c.es.back(), true);
    gp_Vec t = tangent(c.es.back(), true);
    if (v.IsSame(first)) {
      c.closed = t.Dot(tangent(c.es.front(), false)) > 1 - 1e-6;
      return c;
    }
    bool found = false;
    for (List::Iterator it(VE(v)); it.More() && !found; it.Next()) {
      TopoDS_Edge e = TopoDS::Edge(it.Value());
      if (BRep_Tool::Degenerated(e)) continue;
      bool used = false;
      for (auto &x : c.es) used = used || x.IsSame(e);
      if (used) continue;
      e = oriented(e, true, v);
      if (t.Dot(tangent(e, false)) > 1 - 1e-6) { c.es.push_back(e); found = true; }
    }
    if (!found) return c;
  }
  return c;
}
}  // namespace cf
