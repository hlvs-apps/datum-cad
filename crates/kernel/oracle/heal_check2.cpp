// heal_check2 <folder> [first seed] [seeds] [family ...]: more random bodies for the healing: faces on all kinds of surfaces
// whose wires cross seams, go round poles and pass them, with the area that an integral over the parameters gives; designs from mirrored
// and turned halves, whose surfaces have other axes; and other breakages, also two at once. Beside each file <name>.vol or
// <name>.area holds the right answer where it is known; with MEASURED also the volume that OCCT measures of a design before it
// is broken. BREAKS=<name>,<name> chooses the breakages.
#define main heal_check_main
#include "heal_check.cpp"
#undef main
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepGProp.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <GProp_GProps.hxx>
#include <GeomFill_BSplineCurves.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_Parabola.hxx>
#include <gp_GTrsf.hxx>

using HS = occ::handle<Geom_Surface>;
static double volume(const S &s) { GProp_GProps g; BRepGProp::VolumeProperties(s, g, 1e-10); return std::abs(g.Mass()); }

// ---- faces on surfaces, with their area ----

struct On { HS s; double u0, v0, du, dv; bool pu, pv; double pole_lo = NONE, pole_hi = NONE; const char *name; };
/// A surface with a window in which loops are drawn.
static On surface(Rng &r) {
  gp_Ax3 a(gp_Pnt(r.uniform(-5, 5), r.uniform(-5, 5), r.uniform(-5, 5)), any_dir(r), any_dir(r));
  if (chance(r, 0.3)) a.YReverse();
  double R = r.uniform(3, 9);
  const double P = 2 * M_PI, H = M_PI / 2;
  switch (pick(r, 13)) {
    case 0: return {new Geom_CylindricalSurface(a, R), 0, 0, 1, 8, true, false, NONE, NONE, "cylinder"};
    case 1: return {new Geom_SphericalSurface(a, R), 0, 0, 1, 0.9, true, false, -H, H, "sphere"};
    case 2: return {new Geom_ToroidalSurface(a, R, R * r.uniform(0.15, 0.8)), 0, 0, 1, 1.2, true, true, NONE, NONE, "torus"};
    case 3: { double q = r.uniform(0.2, 1.1); if (chance(r, 0.5)) q = -q; double tip = -R / std::sin(q); return {new Geom_ConicalSurface(a, q, R), 0, 0, 1, std::min(4., std::abs(tip) * 0.7), true, false, tip < 0 ? tip : NONE, tip > 0 ? tip : NONE, "cone"}; }
    case 4: {  // a turned spline
      NCollection_Array1<gp_Pnt> p(1, 6);
      for (int i = 0; i < 6; ++i) p(i + 1) = gp_Pnt(r.uniform(3, 6), 0, 2 * i);
      HS s = new Geom_SurfaceOfRevolution(GeomAPI_PointsToBSpline(p).Curve(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)));
      double v1, v2, x;
      s->Bounds(x, x, v1, v2);
      return {s, 0, (v1 + v2) / 2, 1, (v2 - v1) * 0.4, true, false, NONE, NONE, "turned"};
    }
    case 5: case 6: {  // a closed spline, lifted; also as a spline surface
      auto e = TopoDS::Edge(all(loop(r, 0, 0, 0, 6, 7, true), TopAbs_EDGE)[0]);
      double f, l;
      occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, f, l);
      if (chance(r, 0.5)) { occ::down_cast<Geom_BSplineCurve>(c)->SetPeriodic(); }
      HS s = new Geom_SurfaceOfLinearExtrusion(c, gp_Dir(r.uniform(-0.2, 0.2), 0, 1));
      const bool nurbs = chance(r, 0.4);
      if (nurbs) s = GeomConvert::SurfaceToBSplineSurface(new Geom_RectangularTrimmedSurface(s, -20, 20, false));
      return {s, f, 0, (l - f) / P, 6, s->IsUPeriodic(), false, NONE, NONE, nurbs ? "closedspline" : "lifted"};
    }
    case 7: {  // a ball, a ring or a tube as splines
      HS s = chance(r, 0.5) ? HS(new Geom_ToroidalSurface(a, R, R * 0.4)) : HS(new Geom_CylindricalSurface(a, R));
      const bool torus = s->IsVPeriodic();
      if (!torus) s = new Geom_RectangularTrimmedSurface(s, -15, 15, false);
      s = GeomConvert::SurfaceToBSplineSurface(s);
      if (torus && chance(r, 0.5)) { auto b = occ::down_cast<Geom_BSplineSurface>(s); if (b->IsUPeriodic()) b->SetUNotPeriodic(); }
      return {s, 0, 0, 1, torus ? 1.2 : 6, s->IsUPeriodic(), s->IsVPeriodic(), NONE, NONE, "nurbs"};
    }
    case 8: {  // the offset of a round surface
      HS b = chance(r, 0.5) ? HS(new Geom_CylindricalSurface(a, R)) : HS(new Geom_ToroidalSurface(a, R, R * 0.4));
      return {new Geom_OffsetSurface(b, r.uniform(-0.8, 2)), 0, 0, 1, b->IsVPeriodic() ? 1.2 : 6, true, b->IsVPeriodic(), NONE, NONE, "offset"};
    }
    case 9: {  // a hill
      NCollection_Array2<gp_Pnt> p(1, 5, 1, 5);
      for (int i = 1; i <= 5; ++i) for (int j = 1; j <= 5; ++j) p(i, j) = gp_Pnt(4 * i, 4 * j, r.uniform(0, 3));
      return {GeomAPI_PointsToBSplineSurface(p, 3, 5, GeomAbs_C2, 1e-6).Surface(), 0.5, 0.5, 0.06, 0.35, false, false, NONE, NONE, "hill"};
    }
    case 10: {  // a turned arc that is not whole, with its axis outside
      HS s = new Geom_SurfaceOfRevolution(new Geom_TrimmedCurve(new Geom_Circle(gp_Ax2(gp_Pnt(R + 4, 0, 0), gp_Dir(0, 1, 0)), 3), 0.5, 5.5), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)));
      return {s, 0, 3, 1, 2, true, false, NONE, NONE, "turnedarc"};
    }
    case 11: return {new Geom_RectangularTrimmedSurface(new Geom_CylindricalSurface(a, R), r.uniform(-3, 3), r.uniform(3.5, 9), true), 3.2, 0, 0.05, 8, false, false, NONE, NONE, "trimmed"};
    default: return {new Geom_Plane(a), 0, 0, 2, 9, false, false, NONE, NONE, "plane"};
  }
}
/// The area left of a closed line through the parameter plane: minus the integral of G(u, v) du, G the integral over v.
static double area_left(const On &o, const std::vector<gp_Pnt2d> &p) {
  static const double X[] = {0.1488743389816312, 0.4333953941292472, 0.6794095682990244, 0.8650633666889845, 0.9739065285171717}, W[] = {0.2955242247147529, 0.2692667193099963, 0.2190863625159820, 0.1494513491505806, 0.0666713443086881};
  auto gauss = [](double a, double b, int n, const std::function<double(double)> &f) {
    double t = 0;
    for (int i = 0; i < n; ++i) {
      double x = a + (b - a) * i / n, h = (b - a) / n / 2, m = x + h;
      for (int k = 0; k < 5; ++k) t += W[k] * h * (f(m - h * X[k]) + f(m + h * X[k]));
    }
    return t;
  };
  double sum = 0, vr = o.v0;
  for (size_t i = 0; i < p.size(); ++i) {
    gp_Pnt2d a = p[i], b = p[(i + 1) % p.size()];
    if (std::abs(b.X() - a.X()) < 1e-14) continue;
    sum -= gauss(0, 1, 12, [&](double t) {
      double u = a.X() + (b.X() - a.X()) * t, v = a.Y() + (b.Y() - a.Y()) * t;
      return (b.X() - a.X()) * gauss(vr, v, 12, [&](double w) { gp_Pnt q; gp_Vec x, y; o.s->D1(u, w, q, x, y); return x.Crossed(y).Magnitude(); });
    });
  }
  return sum;
}
static TopoDS_Wire on_surface(const On &o, const std::vector<gp_Pnt2d> &p, bool closed) {
  TopoDS_Wire w;
  B.MakeWire(w);
  std::vector<TopoDS_Vertex> vs;
  const size_t n = p.size();
  for (const auto &q : p) { TopoDS_Vertex v; B.MakeVertex(v, o.s->Value(q.X(), q.Y()), 1e-6); vs.push_back(v); }
  if (!closed) vs.back() = vs[0];
  for (size_t i = 0; i + (closed ? 0 : 1) < n; ++i) {
    size_t j = (i + 1) % n;
    if (p[i].Distance(p[j]) < 1e-9) continue;
    BRepBuilderAPI_MakeEdge m(new Geom2d_Line(p[i], gp_Dir2d(gp_Vec2d(p[i], p[j]))), o.s, vs[i], vs[j], 0, p[i].Distance(p[j]));
    TopoDS_Edge e = m.Edge();
    BRepLib::BuildCurve3d(e, 1e-6);
    B.Add(w, e);
  }
  w.Closed(true);
  return w;
}
struct Patch { S s; double area; std::string name; };
/// A star round a point of the window, perhaps with a star as a hole.
static Patch patch(Rng &r) {
  On o = surface(r);
  double cu = o.u0 + o.du * r.uniform(-6, 6), cv = o.v0 + o.dv * r.uniform(-0.3, 0.3);
  if (o.pv) cv = r.uniform(-7, 7);
  if (!o.pu) cu = o.u0 + o.du * r.uniform(-0.5, 0.5);
  double hu = o.du * r.uniform(0.4, 2.6), hv = o.dv * r.uniform(0.15, 0.6);
  auto star = [&](double k, int n) {
    std::vector<gp_Pnt2d> p;
    double off = r.uniform(0, 6);
    for (int i = 0; i < n; ++i) { double t = off + 2 * M_PI * i / n, q = k * r.uniform(0.7, 1); p.push_back(gp_Pnt2d(cu + hu * q * std::cos(t), cv + hv * q * std::sin(t))); }
    return p;
  };
  auto out = star(1, 3 + pick(r, 6));
  if (chance(r, 0.35)) out = {{cu - hu, cv - hv}, {cu + hu, cv - hv}, {cu + hu, cv + hv}, {cu - hu, cv + hv}};
  double a = area_left(o, out);
  TopoDS_Face f;
  B.MakeFace(f, o.s, 1e-6);
  B.Add(f, on_surface(o, out, true));
  if (chance(r, 0.35)) { auto in = star(0.3, 3 + pick(r, 4)); std::reverse(in.begin(), in.end()); a += area_left(o, in); B.Add(f, on_surface(o, in, true)); }
  if (chance(r, 0.3)) f.Reverse();
  return {f, a, std::string("patch-") + o.name};
}
/// Everything between two lines that go all the way round, or from one line to the pole. No seam. The area is on the left.
static Patch ring(Rng &r) {
  On o = surface(r);
  while (!o.pu) o = surface(r);
  const double P = 2 * M_PI * o.du;
  auto round = [&](double v, double h, bool back) {
    std::vector<gp_Pnt2d> p;
    int n = chance(r, 0.4) ? 1 : 2 + pick(r, 4);
    double u = o.u0 + P * r.uniform(-1, 1), t = r.uniform(0, 6);
    if (chance(r, 0.4)) u = o.u0;
    for (int i = 0; i <= n; ++i) p.push_back(gp_Pnt2d(u + P * i / n, v + (n == 1 ? 0 : h * std::sin(t + 2 * M_PI * i / n))));
    p.back().SetY(p[0].Y());
    if (back) std::reverse(p.begin(), p.end());
    return p;
  };
  const bool cap = !(std::isnan(o.pole_lo) && std::isnan(o.pole_hi)) && chance(r, 0.6);
  double lo = o.v0 - o.dv * r.uniform(0.1, 0.7), hi = o.v0 + o.dv * r.uniform(0.1, 0.7), h = o.dv * 0.08, a = 0;
  TopoDS_Face f;
  B.MakeFace(f, o.s, 1e-6);
  // the area under a line that is not closed is taken against the line v0
  auto part = [&](std::vector<gp_Pnt2d> p) { p.push_back(gp_Pnt2d(p.back().X(), o.v0)); p.push_back(gp_Pnt2d(p[0].X(), o.v0)); return area_left(o, p); };
  if (cap) {
    const bool top = std::isnan(o.pole_lo) || (!std::isnan(o.pole_hi) && chance(r, 0.5));
    auto p = round(top ? lo : hi, h, !top);
    a = part(p) + part(top ? std::vector<gp_Pnt2d>{{o.u0 + P, o.pole_hi}, {o.u0, o.pole_hi}} : std::vector<gp_Pnt2d>{{o.u0, o.pole_lo}, {o.u0 + P, o.pole_lo}});
    B.Add(f, on_surface(o, p, false));
  } else {
    auto p = round(lo, h, false), q = round(hi, h, true);
    a = part(p) + part(q);
    if (chance(r, 0.5)) std::swap(p, q);
    B.Add(f, on_surface(o, p, false)); B.Add(f, on_surface(o, q, false));
  }
  if (chance(r, 0.3)) f.Reverse();
  return {f, a, std::string(cap ? "cap-" : "ring-") + o.name};
}

/// Faces with a pole of their surface on the border: wedges, two wedges that meet at the pole, strips from pole to pole, and
/// all that is not in them. Meridians that go over the pole as one circle. With and without pcurves and edges at the pole.
static Patch pole(Rng &r) {
  gp_Ax3 ax(gp_Pnt(r.uniform(-5, 5), r.uniform(-5, 5), r.uniform(-5, 5)), any_dir(r), any_dir(r));
  if (chance(r, 0.3)) ax.YReverse();
  const double R = r.uniform(3, 9), H = M_PI / 2;
  HS s;
  double lo = NONE, hi = NONE, v0 = 0, dv = 0.9;
  std::string name;
  const int k = pick(r, 5);
  if (k < 2) { s = new Geom_SphericalSurface(ax, R); lo = -H; hi = H; name = "ball"; }
  else if (k == 2) { double q = r.uniform(0.25, 1.1); if (chance(r, 0.5)) q = -q; s = new Geom_ConicalSurface(ax, q, R); double tip = -R / std::sin(q); (tip < 0 ? lo : hi) = tip; dv = std::abs(tip) * 0.8; name = "cone"; }
  else if (k == 3) {  // a turned arc that ends on the axis, a cap
    double e = r.uniform(0.6, 1.4);
    s = new Geom_SurfaceOfRevolution(new Geom_TrimmedCurve(new Geom_Circle(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0)), R), -e, H), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)));
    hi = H; v0 = 0.2; dv = 0.5; name = "turnedcap";
  }
  else {  // a turned spline from axis to axis
    NCollection_Array1<gp_Pnt> p(1, 5);
    p(1) = gp_Pnt(0, 0, 0); p(5) = gp_Pnt(0, 0, 12);
    for (int i = 2; i < 5; ++i) p(i) = gp_Pnt(r.uniform(3, 6), 0, 3 * (i - 1));
    occ::handle<Geom_Curve> c = GeomAPI_PointsToBSpline(p).Curve();
    s = new Geom_SurfaceOfRevolution(c, gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)));
    lo = c->FirstParameter(); hi = c->LastParameter(); v0 = (lo + hi) / 2; dv = (hi - lo) * 0.35; name = "turnedspline";
  }
  const bool both = !std::isnan(lo) && !std::isnan(hi), top = std::isnan(lo) || (both && chance(r, 0.5));
  const double P = top ? hi : lo;
  On o{s, 0, v0, 1, dv, true, false, lo, hi, ""};
  const int kind = pick(r, both ? 5 : 4);  // 0, 1 wedge; 2 half of the cap as one circle; 3 two wedges; 4 from pole to pole
  // Each wedge as a closed line in the parameter plane, against the clock.
  std::vector<std::vector<gp_Pnt2d>> wedges;
  auto wedge = [&](double a, double b, double v, double w) {
    double m = r.uniform(a + (b - a) * 0.3, a + (b - a) * 0.7);
    std::vector<gp_Pnt2d> l;
    if (kind == 4) l = {{a, lo}, {b, lo}, {b, hi}, {a, hi}};
    else if (chance(r, 0.5)) l = {{a, v}, {b, v}, {b, P}, {a, P}};
    else l = {{a, v}, {m, v}, {m, w}, {b, w}, {b, P}, {a, P}};
    if (!top && kind != 4) std::reverse(l.begin(), l.end());
    wedges.push_back(l);
  };
  double a = r.uniform(-7, 7), at = v0 + dv * r.uniform(-0.7, 0.7), at2 = v0 + dv * r.uniform(-0.7, 0.7);
  if (kind == 3) { double w1 = r.uniform(0.3, 2.5), g = r.uniform(0.3, 1.5); wedge(a, a + w1, at, at2); wedge(a + w1 + g, a + w1 + g + r.uniform(0.3, 1.8), at2, at); }
  else wedge(a, a + (kind == 2 ? M_PI : r.uniform(0.3, 6)), kind == 2 ? at : at, kind == 2 ? at : at2);
  double area = 0;
  for (const auto &l : wedges) area += area_left(o, l);
  const bool rest = chance(r, 0.4) && both, bare = chance(r, 0.5), no_deg = bare || chance(r, 0.5);
  if (rest) { std::vector<gp_Pnt2d> all4 = {{0, lo}, {2 * M_PI, lo}, {2 * M_PI, hi}, {0, hi}}; area = area_left(o, all4) - area; }
  // The edges: vertices at one place are one, those at the pole too.
  std::vector<std::pair<gp_Pnt, TopoDS_Vertex>> known;
  auto vertex = [&](const gp_Pnt &p) { for (auto &x : known) if (x.first.Distance(p) < 1e-6) return x.second; TopoDS_Vertex v; B.MakeVertex(v, p, 1e-6); known.push_back({p, v}); return v; };
  TopoDS_Face f;
  B.MakeFace(f, s, 1e-6);
  auto pt = [&](const gp_Pnt2d &p) { return s->Value(p.X(), p.Y()); };
  std::vector<std::vector<S>> wires;
  for (const auto &l : wedges) {
    std::vector<S> w;
    const size_t n = l.size();
    size_t from = 0;
    while (std::abs(l[from].Y() - P) > 1e-12 || std::abs(l[(from + 1) % n].Y() - P) < 1e-12) ++from;  // begins where it leaves the pole
    if (kind == 4) from = 1;
    bool over = kind == 2 && k < 2;
    for (size_t i = 0; i < n; ++i) {
      gp_Pnt2d p = l[(from + i) % n], q = l[(from + i + 1) % n];
      const bool deg = pt(p).Distance(pt(q)) < 1e-7 && std::abs(p.Y() - q.Y()) < 1e-12;
      if (deg && no_deg) continue;
      TopoDS_Edge e;
      TopoDS_Vertex v = vertex(pt(p)), u = vertex(pt(q));
      const bool line_v = std::abs(p.X() - q.X()) < 1e-12;
      const bool fwd = line_v ? p.Y() < q.Y() : p.X() < q.X();
      if (deg) { B.MakeEdge(e); B.Degenerated(e, true); }
      else {
        occ::handle<Geom_Curve> c = line_v ? s->UIso(p.X()) : s->VIso(p.Y());
        if (auto t = occ::down_cast<Geom_TrimmedCurve>(c)) c = t->BasisCurve();
        B.MakeEdge(e, c, 1e-6);
      }
      const double x = line_v ? p.Y() : p.X(), y = line_v ? q.Y() : q.X();
      B.Add(e, (fwd ? v : u).Oriented(TopAbs_FORWARD)); B.Add(e, (fwd ? u : v).Oriented(TopAbs_REVERSED));
      if (!bare) B.UpdateEdge(e, line_v ? new Geom2d_Line(gp_Pnt2d(p.X(), 0), gp_Dir2d(0, 1)) : new Geom2d_Line(gp_Pnt2d(0, p.Y()), gp_Dir2d(1, 0)), f, 1e-6);
      B.Range(e, std::min(x, y), std::max(x, y));
      w.push_back(fwd ? e : TopoDS_Edge(TopoDS::Edge(e.Reversed())));
    }
    if (over && bare) {
      // the two meridians as one circle over the pole
      TopoDS_Edge m = TopoDS::Edge(w.front());
      double x, y;
      occ::handle<Geom_Curve> c = BRep_Tool::Curve(m, x, y);
      TopoDS_Edge last = TopoDS::Edge(w.back());
      TopoDS_Vertex end = TopExp::LastVertex(m, true), begin = TopExp::FirstVertex(last, true);
      TopoDS_Edge e;
      B.MakeEdge(e, c, 1e-6);
      // on the circle of the first meridian the second one goes on behind the pole
      double t1 = top ? at : at, t2 = top ? M_PI - at : -M_PI - at;
      B.Add(e, (top ? end : begin).Oriented(TopAbs_FORWARD)); B.Add(e, (top ? begin : end).Oriented(TopAbs_REVERSED));
      B.Range(e, std::min(t1, t2), std::max(t1, t2));
      w.front() = top ? S(e.Reversed()) : S(e);
      w.pop_back();
    }
    wires.push_back(w);
  }
  if (wires.size() == 2 && chance(r, 0.5)) { wires[0].insert(wires[0].end(), wires[1].begin(), wires[1].end()); wires.pop_back(); }
  else if (wires.size() == 2 && !rest) { wires.pop_back(); area = area_left(o, wedges[0]); }
  for (auto &l : wires) {
    if (rest) { std::reverse(l.begin(), l.end()); for (auto &e : l) e.Reverse(); }
    if (chance(r, 0.4)) std::rotate(l.begin(), l.begin() + r.next() % l.size(), l.end());
    TopoDS_Wire w;
    B.MakeWire(w);
    for (const auto &e : l) B.Add(w, e);
    w.Closed(true);
    B.Add(f, w);
  }
  if (chance(r, 0.3)) f.Reverse();
  static const char *const KIND[] = {"wedge", "wedge", "half", "pair", "strip"};
  return {f, area, "pole-" + name + "-" + KIND[kind] + (rest ? "-rest" : "") + (bare ? "-bare" : no_deg ? "-nodeg" : "")};
}

/// Outlines whose edges lie on each other for a while: a hole at the rim, two holes side by side, a wire that comes back on
/// its own way. No area is known, for it is not said what they mean.
static Patch overlap(Rng &r) {
  On o = surface(r);
  while (o.pole_lo == o.pole_lo || o.pole_hi == o.pole_hi) o = surface(r);
  const double su = o.du * (chance(r, 0.7) ? 1 : -1), sv = o.dv * 0.5, cu = o.u0, cv = o.v0;
  const double off = chance(r, 0.4) ? 0 : std::pow(10., r.uniform(-8, -2)) * (chance(r, 0.5) ? 1 : -1), tilt = chance(r, 0.6) ? 0 : std::pow(10., r.uniform(-8, -2));
  auto at = [&](double x, double y) { return gp_Pnt2d(cu + su * x / 5, cv + sv * y / 5); };
  auto line = [&](std::vector<std::pair<double, double>> p) { std::vector<gp_Pnt2d> q; for (auto &x : p) q.push_back(at(x.first, x.second)); if (su < 0) std::reverse(q.begin(), q.end()); std::rotate(q.begin(), q.begin() + r.next() % q.size(), q.end()); return q; };
  TopoDS_Face f;
  B.MakeFace(f, o.s, 1e-6);
  const int k = pick(r, 6);
  const double a = r.uniform(-4, 0), b = r.uniform(0.5, 4), h = r.uniform(1, 3);
  std::vector<std::vector<gp_Pnt2d>> w;
  if (k == 0) { w.push_back(line({{-5, -5}, {5, -5}, {5, 5}, {-5, 5}})); w.push_back(line({{a, -5 + off}, {a, -5 + h}, {b, -5 + h}, {b, -5 + off + tilt}})); }
  if (k == 1) { w.push_back(line({{-5, -5}, {5, -5}, {5, 5}, {-5, 5}})); w.push_back(line({{0, a}, {-2, a}, {-2, b}, {0, b}})); double c = r.uniform(-4, 1), d = c + r.uniform(1, 3); w.push_back(line({{0 + off, c}, {0 + off + tilt, d}, {3, d}, {3, c}})); }
  if (k == 2) w.push_back(line({{-5, -5}, {5, -5}, {b, -5 + off}, {b, 0}, {5, 0}, {5, 5}, {-5, 5}}));
  if (k == 3) w.push_back(line({{-5, -5}, {5, -5}, {5, 5}, {1, 5}, {1, a}, {1 + off, 3}, {0, 3.5}, {0, 5}, {-5, 5}}));
  if (k == 4) w.push_back(line({{-5, -5}, {5, -5}, {5, 5}, {2, 5}, {2, -5 + off}, {a, -5 + off + tilt}, {a, 5}, {-5, 5}}));
  if (k == 5) { w.push_back(line({{-5, -5}, {5, -5}, {5, 5}, {-5, 5}})); w.push_back(line({{-5 + off, a}, {-5 + off, b}, {5 + tilt, b}, {5 + tilt, a}})); }
  const bool wide = chance(r, 0.3);
  for (const auto &l : w) {
    TopoDS_Wire x = on_surface(o, l, true);
    if (wide) for (const auto &v : all(x, TopAbs_VERTEX)) B.UpdateVertex(TopoDS::Vertex(v), std::pow(10., r.uniform(-5, -1.5)));
    B.Add(f, x);
  }
  if (chance(r, 0.3)) f.Reverse();
  return {f, NONE, std::string("overlap-") + o.name + "-" + std::to_string(k)};
}
/// Caps and rings of a ball that is a spline surface, without seam and without the edge at the pole.
static Patch spline_ball(Rng &r) {
  gp_Ax3 a(gp_Pnt(r.uniform(-5, 5), r.uniform(-5, 5), 0), any_dir(r), any_dir(r));
  HS s = GeomConvert::SurfaceToBSplineSurface(new Geom_SphericalSurface(a, r.uniform(3, 8)));
  if (chance(r, 0.4)) { auto b = occ::down_cast<Geom_BSplineSurface>(s); if (b->IsUPeriodic()) b->SetUNotPeriodic(); }
  const bool swap = chance(r, 0.4);
  if (swap) { s = occ::down_cast<Geom_Surface>(s->Copy()); occ::down_cast<Geom_BSplineSurface>(s)->ExchangeUV(); }
  double u1, u2, v1, v2;
  s->Bounds(u1, u2, v1, v2);
  if (swap) { std::swap(u1, v1); std::swap(u2, v2); }
  const double v = v1 + (v2 - v1) * r.uniform(0.2, 0.8), w = v1 + (v2 - v1) * r.uniform(0.1, 0.9);
  const int n = chance(r, 0.5) ? 1 : 3;
  auto round = [&](double y, bool back) {
    std::vector<gp_Pnt2d> p;
    for (int i = 0; i <= n; ++i) { double x = u1 + (u2 - u1) * i / n; p.push_back(swap ? gp_Pnt2d(y, x) : gp_Pnt2d(x, y)); }
    if (back != swap) std::reverse(p.begin(), p.end());
    return p;
  };
  On o{s, 0, 0, 1, 1, false, false, NONE, NONE, ""};
  TopoDS_Face f;
  B.MakeFace(f, s, 1e-6);
  const bool both = chance(r, 0.3) && std::abs(v - w) > (v2 - v1) * 0.05, up = chance(r, 0.5);
  auto between = [&](double x, double y) { return std::abs(area_left(o, swap ? std::vector<gp_Pnt2d>{{x, u1}, {y, u1}, {y, u2}, {x, u2}} : std::vector<gp_Pnt2d>{{u1, x}, {u2, x}, {u2, y}, {u1, y}})); };
  double area;
  if (both) { B.Add(f, on_surface(o, round(std::min(v, w), false), false)); B.Add(f, on_surface(o, round(std::max(v, w), true), false)); area = between(v, w); }
  else { B.Add(f, on_surface(o, round(v, !up), false)); area = up ? between(v, v2) : between(v1, v); }
  return {f, area, std::string("splineball-") + (both ? "ring" : "cap") + (swap ? "-turned" : "")};
}

// ---- designs ----

static S mirrored(const S &s, const gp_Dir &d) { gp_Trsf t; t.SetMirror(gp_Ax2(gp_Pnt(0, 0, 0), d)); return BRepBuilderAPI_Transform(s, t, true).Shape(); }
static S rotated(const S &s, double a) { gp_Trsf t; t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), a); return BRepBuilderAPI_Transform(s, t, true).Shape(); }
static S raised(const S &s, double z) { gp_Trsf t; t.SetTranslation(gp_Vec(0, 0, z)); return BRepBuilderAPI_Transform(s, t, true).Shape(); }
/// A plate with rounded corners.
static S slab(double a, double b, double q, double z, double h) {
  S x = box(-a / 2, -b / 2, z, a, b, h);
  BRepFilletAPI_MakeFillet n(x);
  for (const auto &e : all(x, TopAbs_EDGE)) { TopoDS_Vertex v, w; TopExp::Vertices(TopoDS::Edge(e), v, w); if (std::abs(BRep_Tool::Pnt(v).Z() - BRep_Tool::Pnt(w).Z()) > h / 2) n.Add(q, TopoDS::Edge(e)); }
  return n.Shape();
}
static std::vector<std::pair<std::string, Family>> families2() {
  std::vector<std::pair<std::string, Family>> f;
  // Half a plate with bores, bosses, balls and cones on the plane of symmetry, joined with its mirror image.
  f.push_back({"halves", [](Rng &r) {
    double w = r.uniform(12, 20), d = r.uniform(20, 40), h = r.uniform(4, 9), v = 2 * w * d * h, y = -d / 2 + 4;
    S s = box(-w, -d / 2, 0, 2 * w, d, h);
    for (int i = 0; y + 3 < d / 2; ++i) {
      double q = r.uniform(1, 2.6);
      int k = pick(r, 6);
      gp_Ax2 a(gp_Pnt(0, y, h), gp_Dir(0, 0, 1), gp_Dir(std::cos(r.uniform(0, 6)), std::sin(r.uniform(0, 6)), 0));
      if (k == 0) { s = cut(s, cyl(0, y, -1, q, h + 2, r.uniform(0, 6))); v -= M_PI * q * q * h; }
      if (k == 1) { s = fuse(s, BRepPrimAPI_MakeCylinder(a, q, 3).Shape()); v += M_PI * q * q * 3; }
      if (k == 2) { s = fuse(s, BRepPrimAPI_MakeSphere(a, q).Shape()); v += 2 * M_PI * q * q * q / 3; }
      if (k == 3) { s = fuse(s, BRepPrimAPI_MakeCone(a, q, q / 2, 2).Shape()); v += M_PI * 2 / 3 * (q * q + q * q / 2 + q * q / 4); }
      if (k == 4) { s = cut(s, BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, y, h), gp_Dir(0, 0, -1)), q, 0, 2).Shape()); v -= M_PI * q * q * 2 / 3; }
      if (k == 5) { s = cut(s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-100, y, h), gp_Dir(1, 0, 0)), q, 200).Shape()); v -= M_PI * q * q * w; }
      y += 2 * q + r.uniform(2.7, 4);
    }
    gp_Dir n(1, 0, 0);
    S one = common(s, box(0, -100, -100, 100, 200, 200));
    return Design{fuse(one, mirrored(one, n)), v};
  }});
  // A sector of a turned profile, copied round the axis.
  f.push_back({"pattern", [](Rng &r) {
    int n = 2 + pick(r, 4), k = 4 + pick(r, 3);
    std::vector<gp_Pnt> p;
    double z = 0, v = 0;
    std::vector<double> rad;
    for (int i = 0; i < k; ++i) { rad.push_back(r.uniform(3, 8)); p.push_back(gp_Pnt(rad[i], 0, z)); z += r.uniform(1, 3); }
    double in = chance(r, 0.5) ? 0 : 1.5;
    const bool smooth = chance(r, 0.4);
    BRepBuilderAPI_MakeWire w;
    if (smooth) { NCollection_Array1<gp_Pnt> a(1, k); for (int i = 0; i < k; ++i) a(i + 1) = p[i]; w.Add(BRepBuilderAPI_MakeEdge(GeomAPI_PointsToBSpline(a).Curve())); v = NONE; }
    else for (int i = 0; i + 1 < k; ++i) { w.Add(BRepBuilderAPI_MakeEdge(p[i], p[i + 1])); v += M_PI * (p[i + 1].Z() - p[i].Z()) / 3 * (rad[i] * rad[i] + rad[i] * rad[i + 1] + rad[i + 1] * rad[i + 1]) - M_PI * in * in * (p[i + 1].Z() - p[i].Z()); }
    gp_Pnt hi(in, 0, p.back().Z()), lo(in, 0, 0);
    w.Add(BRepBuilderAPI_MakeEdge(p.back(), hi)); w.Add(BRepBuilderAPI_MakeEdge(hi, lo)); w.Add(BRepBuilderAPI_MakeEdge(lo, p[0]));
    S one = BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w.Wire(), true).Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 2 * M_PI / n).Shape(), s = one;
    for (int i = 1; i < n; ++i) s = fuse(s, rotated(one, 2 * M_PI * i / n));
    return Design{s, v};
  }});
  // One outline lifted twice, up and down, or in two steps.
  f.push_back({"stacked", [](Rng &r) {
    BRepBuilderAPI_MakeFace m(loop(r, 0, 0, 0, 8, 5 + pick(r, 5), chance(r, 0.6)), true);
    if (chance(r, 0.4)) m.Add(TopoDS::Wire(loop(r, 0, 0, 0, 3, 5, chance(r, 0.5)).Reversed()));
    double a = r.uniform(1, 5), b = r.uniform(1, 5);
    S lo = BRepPrimAPI_MakePrism(m.Face(), gp_Vec(0, 0, -a)).Shape(), hi = BRepPrimAPI_MakePrism(m.Face(), gp_Vec(0, 0, b)).Shape(), whole = BRepPrimAPI_MakePrism(m.Face(), gp_Vec(0, 0, a + b)).Shape();
    if (chance(r, 0.4)) hi = raised(BRepPrimAPI_MakePrism(BRepBuilderAPI_Transform(m.Face(), gp_Trsf(), true).Shape(), gp_Vec(0, 0, b)).Shape(), 0);
    return Design{fuse(lo, hi), volume(whole)};
  }});
  // A plate with bores, bosses and countersinks in a row, joined with itself turned over or mirrored in its lower side.
  f.push_back({"doubles", [](Rng &r) {
    double w = r.uniform(30, 50), d = r.uniform(12, 20), h = r.uniform(3, 7), v = 2 * w * d * h, x = -w / 2 + 4;
    S s = box(-w / 2, -d / 2, 0, w, d, h);
    for (int i = 0; x + 3 < w / 2; ++i) {
      double q = r.uniform(1, 2.6), t = r.uniform(0, 6);
      int k = pick(r, 5);
      if (k == 0 || k == 3) { s = cut(s, cyl(x, 0, -1, q, h + 2, t)); v -= 2 * M_PI * q * q * h; }
      if (k == 1) { s = fuse(s, cyl(x, 0, h, q, 2, t)); v += 4 * M_PI * q * q; }
      if (k == 2) { double c = std::min(4., d / 2) + 0.8; s = fuse(s, cyl(x, d / 2, 0, c / 3, h, t)); s = fuse(s, cyl(x, -d / 2, 0, c / 3, h, t)); v += 2 * M_PI * c * c / 9 * h; }
      if (k == 4) { s = cut(s, BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x, 0, 0), gp_Dir(0, 0, 1), gp_Dir(std::cos(t), std::sin(t), 0)), q, q * 0.4, h).Shape()); v -= 2 * M_PI * h / 3 * q * q * (1 + 0.4 + 0.16); }
      x += 2 * q + r.uniform(2.7, 4);
    }
    gp_Trsf t;
    if (chance(r, 0.5)) t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), M_PI); else t.SetMirror(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)));
    return Design{fuse(s, BRepBuilderAPI_Transform(s, t, true).Shape()), v};
  }});
  // A nut or the head of a screw: six flats cut by cones, with a bore and a round shaft.
  f.push_back({"nut", [](Rng &r) {
    double q = r.uniform(5, 9), h = r.uniform(3, 6);
    std::vector<gp_Pnt> p;
    for (int i = 0; i < 6; ++i) p.push_back(gp_Pnt(q * std::cos(i * M_PI / 3), q * std::sin(i * M_PI / 3), 0));
    S s = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(polygon(p), true).Face(), gp_Vec(0, 0, h)).Shape();
    s = common(s, BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, h - 12), gp_Dir(0, 0, 1), gp_Dir(std::cos(r.uniform(0, 6)), 0.3, 0)), q * 0.92 + 12 * 1.8, q * 0.92, 12).Shape());
    if (chance(r, 0.6)) s = cut(s, cyl(0, 0, -1, q * 0.45, h + 2, r.uniform(0, 6))); else s = fuse(s, cyl(0, 0, -12, q * 0.45, 13, r.uniform(0, 6)));
    if (chance(r, 0.5)) { S one = common(s, half(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0))); s = fuse(one, mirrored(one, gp_Dir(1, 0, 0))); }
    return Design{s, NONE};
  }});
  // Pipes: straight pieces and bends that touch smoothly.
  f.push_back({"bends", [](Rng &r) {
    double q = r.uniform(1, 2.5), R = r.uniform(4, 8), a = r.uniform(3, 9), wall = chance(r, 0.5) ? q * 0.7 : 0;
    double bend = chance(r, 0.4) ? M_PI : chance(r, 0.5) ? M_PI / 2 : r.uniform(0.5, 5);
    auto part = [&](double c) {
      S t = BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), R, c, bend).Shape();
      S x = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(R, 0, 0), gp_Dir(0, -1, 0)), c, a).Shape();
      S y = rotated(BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(R, 0, 0), gp_Dir(0, 1, 0), gp_Dir(0, 0, 1)), c, a).Shape(), bend);
      return fuse(fuse(t, x), y);
    };
    double v = M_PI * (q * q - wall * wall) * (2 * a + R * bend);
    S s = part(q);
    if (bend > 2.6 && bend != M_PI) v = NONE;
    if (wall > 0) s = cut(s, part(wall));
    if (chance(r, 0.4)) s = pieces(s, r, 1, gp_Pnt(R, 0, 0), 1, chance(r, 0.7));
    return Design{s, v};
  }});
  // Bodies with points of their own: balls that touch their axis, tips, lenses.
  f.push_back({"tips", [](Rng &r) {
    int k = pick(r, 6);
    double a = r.uniform(3, 7), b = r.uniform(2, 6);
    gp_Ax2 t(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(std::cos(r.uniform(0, 6)), 0.4, 0));
    S s;
    double v = NONE;
    if (k == 0) { s = fuse(BRepPrimAPI_MakeCone(t, a, 0, b).Shape(), BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, -1)), a, 0, b).Shape()); v = 2 * M_PI * a * a * b / 3; }
    if (k == 1) { double d = a * 0.6, h = a - d; s = common(BRepPrimAPI_MakeSphere(gp_Ax2(gp_Pnt(0, 0, -d), gp_Dir(0, 0, 1)), a).Shape(), BRepPrimAPI_MakeSphere(gp_Ax2(gp_Pnt(0, 0, d), gp_Dir(0, 0, 1)), a).Shape()); v = 2 * M_PI * h * h * (3 * a - h) / 3; }
    if (k == 2) { s = BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(polygon({{0, 0, 0}, {a, 0, 1}, {a * 0.6, 0, b}, {0, 0, b + 2}}), true).Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), chance(r, 0.5) ? 2 * M_PI : r.uniform(0.6, 5.6)).Shape(); }
    if (k == 3) { s = BRepPrimAPI_MakeSphere(t, a, -0.8, 1.1, r.uniform(1, 6)).Shape(); }
    if (k == 4) { gp_GTrsf g; g.SetValue(1, 1, 1.4); g.SetValue(3, 3, 0.7); s = BRepBuilderAPI_GTransform(BRepPrimAPI_MakeSphere(t, a).Shape(), g, true).Shape(); v = 4 * M_PI * a * a * a / 3 * 1.4 * 0.7; }
    if (k == 5) { s = BRepPrimAPI_MakeTorus(t, a, a * 0.999).Shape(); v = 2 * M_PI * M_PI * a * a * a * 0.999 * 0.999; }
    if (chance(r, 0.6)) s = pieces(s, r, 1, gp_Pnt(0, 0, 0.3), 1, chance(r, 0.7));
    return Design{s, v};
  }});
  // Round slots and pads from boxes and cylinders that touch.
  f.push_back({"slots", [](Rng &r) {
    double h = r.uniform(3, 8), v = 0;
    S s;
    int n = 1 + pick(r, 3);
    for (int i = 0; i < n; ++i) {
      double q = r.uniform(1, 3), l = r.uniform(2, 9), y = i * 9;
      S one = fuse(fuse(box(0, y - q, 0, l, 2 * q, h), cyl(0, y, 0, q, h, r.uniform(0, 6))), cyl(l, y, 0, q, h, r.uniform(0, 6)));
      double w = (2 * q * l + M_PI * q * q) * h;
      if (chance(r, 0.5)) { one = cut(one, cyl(0, y, -1, q * 0.5, h + 2, r.uniform(0, 6))); w -= M_PI * q * q / 4 * h; }
      s = i ? fuse(s, one) : one;
      v += w;
    }
    double t = r.uniform(1, 3);
    s = fuse(s, box(-4, -4, -t, 18, 9. * n, t));
    v += 18 * 9. * n * t;
    return Design{s, v};
  }});
  // Cells that share their walls: a solid of solids, or a shell with edges of three faces.
  f.push_back({"cells", [](Rng &r) {
    BRepAlgoAPI_Splitter m;
    NCollection_List<TopoDS_Shape> a, t;
    a.Append(chance(r, 0.5) ? slab(20, 14, 3, 0, 8) : cyl(0, 0, 0, 7, 8));
    for (int i = 0; i < 1 + pick(r, 2); ++i) t.Append(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(r.uniform(-2, 2), r.uniform(-2, 2), 4), chance(r, 0.6) ? gp_Dir(1, 0, 0) : any_dir(r)), -40, 40, -40, 40).Face());
    if (chance(r, 0.5)) t.Append(cyl(1, 1, -1, 3, 12));
    m.SetArguments(a); m.SetTools(t); m.Build();
    if (chance(r, 0.4)) { TopoDS_CompSolid c; B.MakeCompSolid(c); for (const auto &x : all(m.Shape(), TopAbs_SOLID)) B.Add(c, x); return Design{c, NONE}; }
    if (chance(r, 0.5)) { TopoDS_Shell c; B.MakeShell(c); for (const auto &x : all(m.Shape(), TopAbs_FACE)) B.Add(c, x); return Design{c, NONE}; }
    return Design{m.Shape(), NONE};
  }});
  // Tapered cups with rounded corners, hollow.
  f.push_back({"cup", [](Rng &r) {
    double a = r.uniform(14, 24), b = r.uniform(12, 20), q = r.uniform(1, 4), h = r.uniform(5, 12);
    auto base = [&](double k, double z) {
      S x = slab(a * k, b * k, q * k, z, 1);
      for (const auto &g : all(x, TopAbs_FACE)) { GProp_GProps p; BRepGProp::SurfaceProperties(g, p); if (std::abs(p.CentreOfMass().Z() - z) < 1e-6) return TopoDS::Wire(all(g, TopAbs_WIRE)[0]); }
      return TopoDS_Wire();
    };
    auto body = [&](double k, double z) { BRepOffsetAPI_ThruSections t(true, chance(r, 0.5)); t.AddWire(base(k, z)); t.AddWire(base(k * 1.3, z + h)); t.Build(); return t.Shape(); };
    S s = body(1, 0);
    if (chance(r, 0.6)) s = cut(s, body(0.85, 1.5));
    if (chance(r, 0.5)) s = pieces(s, r, 1, gp_Pnt(0, 0, h / 2), 3, chance(r, 0.6));
    return Design{s, NONE};
  }});
  // Balls, cones and turned splines, cut by planes through their axis or beside it.
  f.push_back({"polecuts", [](Rng &r) {
    int k = pick(r, 4);
    double a = r.uniform(4, 8);
    S s;
    if (k < 2) { gp_Ax2 x(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(std::cos(r.uniform(0, 6)), std::sin(r.uniform(0, 6)), 0)); s = BRepPrimAPI_MakeSphere(x, a).Shape(); }
    if (k == 2) s = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, -a), gp_Dir(0, 0, 1), gp_Dir(std::cos(r.uniform(0, 6)), 0.5, 0)), chance(r, 0.5) ? a : 0, 0, 2 * a).Shape().IsNull() ? S() : BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, -a), gp_Dir(0, 0, 1)), a, 0, 2 * a).Shape();
    if (k == 3) {
      NCollection_Array1<gp_Pnt> p(1, 5);
      p(1) = gp_Pnt(0, 0, -a); p(5) = gp_Pnt(0, 0, a);
      for (int i = 2; i < 5; ++i) p(i) = gp_Pnt(r.uniform(3, 6), 0, -a + a / 2 * (i - 1));
      BRepBuilderAPI_MakeWire w(BRepBuilderAPI_MakeEdge(GeomAPI_PointsToBSpline(p).Curve()));
      w.Add(BRepBuilderAPI_MakeEdge(p(5), p(1)));
      s = BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w.Wire(), true).Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))).Shape();
    }
    for (int i = 0, n = 1 + pick(r, 3); i < n; ++i) {
      double u = r.uniform(0, 2 * M_PI), w = r.uniform(0.3, 3), z = r.uniform(-a * 0.7, a * 0.7);
      auto p = [&](double t) { return gp_Pnt(30 * std::cos(t), 30 * std::sin(t), 0); };
      int c = pick(r, 6);
      if (c == 0) s = chance(r, 0.5) ? cut(s, half(gp_Pnt(0, 0, 0), gp_Dir(std::cos(u), std::sin(u), 0))) : cut(s, half(gp_Pnt(0, 0, z), gp_Dir(0, 0, chance(r, 0.5) ? 1 : -1)));
      if (c == 1 || c == 2) {  // a wedge with its edge on the axis, all the way or from some height on
        S q = raised(BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(polygon({{0, 0, 0}, p(u), p(u + w / 2), p(u + w)}), true).Face(), gp_Vec(0, 0, 60)).Shape(), c == 1 ? -30 : z);
        s = chance(r, 0.6) ? cut(s, q) : common(s, q);
      }
      if (c == 3) s = cut(s, half(gp_Pnt(0.3 * a * std::cos(u), 0.3 * a * std::sin(u), 0), gp_Dir(std::cos(u), std::sin(u), r.uniform(-1, 1))));
      if (c == 4) s = cut(s, half(gp_Pnt(0, 0, z), any_dir(r)));
      if (c == 5) s = cut(s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-40, 0, z), gp_Dir(1, 0, 0)), a * 0.2, 80).Shape());
    }
    return Design{s, volume(s)};
  }});
  // Cones, one on the other, that are pieces of the same one.
  f.push_back({"cones", [](Rng &r) {
    double a = r.uniform(4, 9), t = r.uniform(-0.5, 0.45), h1 = r.uniform(1, 4), h2 = r.uniform(1, 4), b = a + t * h1, c = b + t * h2;
    if (std::abs(t) < 0.05) return Design{S(), NONE};
    gp_Ax2 up(gp_Pnt(0, 0, h1), gp_Dir(0, 0, 1), gp_Dir(std::cos(r.uniform(0, 6)), 0.4, 0)), down(gp_Pnt(0, 0, h1 + h2), gp_Dir(0, 0, -1), gp_Dir(std::cos(r.uniform(0, 6)), 0.4, 0));
    S lo = BRepPrimAPI_MakeCone(a, b, h1).Shape(), hi = chance(r, 0.5) ? BRepPrimAPI_MakeCone(up, b, c, h2).Shape() : BRepPrimAPI_MakeCone(down, c, b, h2).Shape();
    S s = fuse(lo, hi);
    return Design{chance(r, 0.4) ? pieces(s, r, 1, gp_Pnt(0, 0, h1), 1, chance(r, 0.6)) : s, M_PI * (h1 + h2) / 3 * (a * a + a * c + c * c)};
  }});
  // Cylinders over ellipses, parabolas and hyperbolas, and turned ones.
  f.push_back({"conics", [](Rng &r) {
    int k = pick(r, 4);
    double a = r.uniform(4, 8), b = a * r.uniform(0.4, 0.95), h = r.uniform(3, 9);
    gp_Ax2 x(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
    S s;
    double v = NONE;
    auto close = [&](const occ::handle<Geom_Curve> &c, double t) { BRepBuilderAPI_MakeEdge e(c, -t, t); return BRepBuilderAPI_MakeWire(e.Edge(), BRepBuilderAPI_MakeEdge(c->Value(t), c->Value(-t)).Edge()).Wire(); };
    if (k == 0) { s = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(new Geom_Ellipse(x, a, b)).Edge()).Wire(), true).Face(), gp_Vec(0, 0, h)).Shape(); v = M_PI * a * b * h; }
    if (k == 1) s = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(close(new Geom_Parabola(x, 1.5), a), true).Face(), gp_Vec(0, 0.5, h)).Shape();
    if (k == 2) s = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(close(new Geom_Hyperbola(x, 3, 2), 1.2), true).Face(), gp_Vec(0.3, 0, h)).Shape();
    if (k == 3) { s = BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(new Geom_Ellipse(gp_Ax2(gp_Pnt(a + 3, 0, 0), gp_Dir(0, 1, 0)), a, b)).Edge()).Wire(), true).Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))).Shape(); v = 2 * M_PI * M_PI * (a + 3) * a * b; }
    return Design{pieces(s, r, 1 + pick(r, 2), gp_Pnt(0.2, 0.1, k == 3 ? 0 : h / 2), 1.5, chance(r, 0.6)), v};
  }});
  // Rounded and chamfered blocks with bores in a row, as printed parts have them.
  f.push_back({"block", [](Rng &r) {
    double a = r.uniform(20, 40), b = r.uniform(14, 24), h = r.uniform(5, 10), q = r.uniform(0.5, 2);
    S s = box(0, 0, 0, a, b, h);
    if (chance(r, 0.6)) { BRepFilletAPI_MakeFillet m(s); for (const auto &e : all(s, TopAbs_EDGE)) if (chance(r, 0.6)) m.Add(q, TopoDS::Edge(e)); m.Build(); if (m.IsDone()) s = m.Shape(); }
    else { BRepFilletAPI_MakeChamfer m(s); for (const auto &e : all(s, TopAbs_EDGE)) if (chance(r, 0.5)) m.Add(q, TopoDS::Edge(e)); m.Build(); if (m.IsDone()) s = m.Shape(); }
    for (int i = 0; i < 3; ++i) { double c = r.uniform(0.8, 2); s = cut(s, cyl(4 + i * (a - 8) / 2, b / 2, -1, c, h + 2, r.uniform(0, 6))); if (chance(r, 0.5)) s = cut(s, BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(4 + i * (a - 8) / 2, b / 2, h - 1), gp_Dir(0, 0, 1)), c, c + 1.2, 1.2).Shape()); }
    if (chance(r, 0.6)) s = pieces(s, r, 1 + pick(r, 2), gp_Pnt(a / 2, b / 2, h / 2), 2, chance(r, 0.8));
    return Design{s, NONE};
  }});
  return f;
}

// ---- more breakages ----

static bool curved(const TopoDS_Face &f) { return occ::down_cast<Geom_Plane>(BRep_Tool::Surface(f)).IsNull(); }
static std::vector<Break> breaks2();
static std::vector<Break> breaks2() {
  return {
      {"sound", [](const S &s, Rng &) { return s; }},
      // No pcurves on curved faces.
      {"nopc", [](const S &s0, Rng &r) {
         S s = copy(s0);
         const bool some = chance(r, 0.4);
         for (const auto &f : all(s, TopAbs_FACE)) {
           TopoDS_Face g = TopoDS::Face(f.Oriented(TopAbs_FORWARD));
           if (!curved(g)) continue;
           for (const auto &x : all(g, TopAbs_EDGE)) {
             TopoDS_Edge e = TopoDS::Edge(x);
             if (BRep_Tool::Degenerated(e) || (some && chance(r, 0.5))) continue;
             occ::handle<Geom2d_Curve> n;
             if (BRep_Tool::IsClosed(e, g)) B.UpdateEdge(e, n, n, g, 0); else B.UpdateEdge(e, n, g, 0);
           }
         }
         return s;
       }},
      // As a STEP file brings them: no pcurves on curved faces and no edges at the poles.
      {"steplike", [](const S &s0, Rng &) {
         S s = copy(s0);
         for (const auto &f : all(s, TopAbs_FACE)) {
           TopoDS_Face g = TopoDS::Face(f.Oriented(TopAbs_FORWARD));
           if (!curved(g)) continue;
           for (const auto &x : all(g, TopAbs_EDGE)) {
             TopoDS_Edge e = TopoDS::Edge(x);
             if (BRep_Tool::Degenerated(e)) continue;
             occ::handle<Geom2d_Curve> n;
             if (BRep_Tool::IsClosed(e, g)) B.UpdateEdge(e, n, n, g, 0); else B.UpdateEdge(e, n, g, 0);
           }
         }
         return rewire(s, [](const TopoDS_Face &, Wires w) {
           for (auto &l : w) l.erase(std::remove_if(l.begin(), l.end(), [](const S &e) { return BRep_Tool::Degenerated(TopoDS::Edge(e)); }), l.end());
           return w;
         });
       }},
      // The same, and the wires of some curved faces run the wrong way round, as files of careless writers have them.
      {"steplike_turned", [](const S &s, Rng &r) {
         for (const Break &b : breaks2()) {
           if (std::string(b.name) != "steplike") continue;
           return rewire(b.f(s, r), [&](const TopoDS_Face &f, Wires w) {
             if (curved(f) && chance(r, 0.5)) for (auto &l : w) { std::reverse(l.begin(), l.end()); for (auto &e : l) e.Reverse(); }
             return w;
           });
         }
         return s;
       }},
      // Edges that lost their curve in space.
      {"no3d", [](const S &s0, Rng &r) {
         S s = copy(s0);
         for (const auto &f : all(s, TopAbs_FACE)) {
           TopoDS_Face g = TopoDS::Face(f.Oriented(TopAbs_FORWARD));
           if (!curved(g)) continue;
           for (const auto &x : all(g, TopAbs_EDGE)) if (chance(r, 0.5)) B.UpdateEdge(TopoDS::Edge(x), occ::handle<Geom_Curve>(), 1e-7);
         }
         return s;
       }},
      // Pcurves a period away.
      {"shifted", [](const S &s0, Rng &r) {
         S s = copy(s0);
         for (const auto &f : all(s, TopAbs_FACE)) {
           TopoDS_Face g = TopoDS::Face(f.Oriented(TopAbs_FORWARD));
           HS q = BRep_Tool::Surface(g);
           if (!q->IsUPeriodic() && !q->IsVPeriodic()) continue;
           for (const auto &x : all(g, TopAbs_EDGE)) {
             TopoDS_Edge e = TopoDS::Edge(x.Oriented(TopAbs_FORWARD));
             if (chance(r, 0.6)) continue;
             double a, b;
             occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(e, g, a, b), d = BRep_Tool::CurveOnSurface(TopoDS::Edge(e.Reversed()), g, a, b);
             if (c.IsNull()) continue;
             gp_Vec2d t(q->IsUPeriodic() ? (pick(r, 3) - 1) * q->UPeriod() : 0, q->IsVPeriodic() ? (pick(r, 3) - 1) * q->VPeriod() : 0);
             if (BRep_Tool::IsClosed(e, g)) B.UpdateEdge(e, occ::down_cast<Geom2d_Curve>(c->Translated(t)), occ::down_cast<Geom2d_Curve>(d->Translated(t)), g, 0);
             else B.UpdateEdge(e, occ::down_cast<Geom2d_Curve>(c->Translated(t)), g, 0);
             B.Range(e, g, a, b);
           }
         }
         return s;
       }},
      // Edges the wrong way round in their wires.
      {"flipped", [](const S &s, Rng &r) {
         return rewire(copy(s), [&](const TopoDS_Face &, Wires w) { for (auto &l : w) for (auto &e : l) if (chance(r, 0.3)) e.Reverse(); return w; });
       }},
      // Every edge of every face in a place of its own, with vertices of its own: gaps from nothing to a hundredth.
      {"gaps", [](const S &s, Rng &r) {
         double h = std::pow(10., r.uniform(-6, -2));
         return rewire(copy(s), [&](const TopoDS_Face &f, Wires w) {
           for (auto &l : w) for (auto &x : l) {
             TopoDS_Edge e = TopoDS::Edge(x.Oriented(TopAbs_FORWARD));
             double a, b;
             occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, b);
             if (c.IsNull() || BRep_Tool::IsClosed(e, f) || !chance(r, 0.6)) continue;
             c = occ::down_cast<Geom_Curve>(c->Translated(gp_Vec(r.uniform(-h, h), r.uniform(-h, h), r.uniform(-h, h))));
             TopoDS_Edge n = TopoDS::Edge(e.EmptyCopied());
             TopoDS_Vertex p, q;
             B.UpdateEdge(n, c, 1e-7); B.Range(n, a, b);
             B.MakeVertex(p, c->Value(a), 1e-7); B.MakeVertex(q, c->Value(b), 1e-7);
             B.Add(n, p.Oriented(TopAbs_FORWARD)); B.Add(n, q.Oriented(TopAbs_REVERSED));
             x = n.Oriented(x.Orientation());
           }
           return w;
         });
       }},
      // An edge is missing.
      {"lost", [](const S &s, Rng &r) {
         return rewire(copy(s), [&](const TopoDS_Face &, Wires w) { for (auto &l : w) if (l.size() > 1 && chance(r, 0.4)) l.erase(l.begin() + r.next() % l.size()); return w; });
       }},
      // Seams taken out, the rest in as many wires as it makes.
      {"noseam", [](const S &s, Rng &) {
         return rewire(copy(s), [&](const TopoDS_Face &f, Wires w) {
           Wires o;
           for (auto &l : w) {
             std::vector<S> k;
             for (auto &e : l) if (!BRep_Tool::IsClosed(TopoDS::Edge(e), f) && !BRep_Tool::Degenerated(TopoDS::Edge(e))) k.push_back(e);
             if (k.size() == l.size()) { o.push_back(l); continue; }
             while (!k.empty()) {
               std::vector<S> c{k.back()};
               k.pop_back();
               for (bool more = true; more;) {
                 more = false;
                 for (size_t i = 0; i < k.size() && !more; ++i)
                   if (TopExp::FirstVertex(TopoDS::Edge(k[i]), true).IsSame(TopExp::LastVertex(TopoDS::Edge(c.back()), true))) { c.push_back(k[i]); k.erase(k.begin() + i); more = true; }
               }
               o.push_back(c);
             }
           }
           return o;
         });
       }},
      // Short edges at the corners of planar faces: the corner is moved to a second place.
      {"tiny_edges", [](const S &s, Rng &r) {
         return rewire(copy(s), [&](const TopoDS_Face &, Wires w) {
           for (auto &l : w) {
             if (l.size() < 3 || !chance(r, 0.5)) continue;
             size_t i = r.next() % l.size();
             TopoDS_Edge e = TopoDS::Edge(l[i].Oriented(TopAbs_FORWARD));
             double a, b;
             occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, b);
             if (c.IsNull() || BRep_Tool::Degenerated(e)) continue;
             double t = a + (b - a) * std::pow(10., r.uniform(-7, -3));
             TopoDS_Vertex v1, v2, m;
             TopExp::Vertices(e, v1, v2);
             if (v1.IsNull() || v2.IsNull()) continue;
             B.MakeVertex(m, c->Value(t), 1e-7);
             TopoDS_Edge e1 = TopoDS::Edge(e.EmptyCopied()), e2 = TopoDS::Edge(e.EmptyCopied());
             B.Add(e1, v1.Oriented(TopAbs_FORWARD)); B.Add(e1, m.Oriented(TopAbs_REVERSED)); B.Range(e1, a, t);
             B.Add(e2, m.Oriented(TopAbs_FORWARD)); B.Add(e2, v2.Oriented(TopAbs_REVERSED)); B.Range(e2, t, b);
             S o = l[i];
             if (o.Orientation() == TopAbs_REVERSED) { l[i] = e2.Reversed(); l.insert(l.begin() + i + 1, e1.Reversed()); }
             else { l[i] = e1; l.insert(l.begin() + i + 1, e2); }
           }
           return w;
         });
       }},
      // Edges that end before their vertices or behind them.
      {"short", [](const S &s0, Rng &r) {
         S s = copy(s0);
         double h = std::pow(10., r.uniform(-6, -2));
         for (const auto &x : all(s, TopAbs_EDGE)) {
           TopoDS_Edge e = TopoDS::Edge(x);
           if (!chance(r, 0.4) || BRep_Tool::Degenerated(e)) continue;
           double a, b;
           BRep_Tool::Range(e, a, b);
           if (std::abs(a) > 1e50 || std::abs(b) > 1e50) continue;
           double d = (b - a) * h;
           B.Range(e, a + r.uniform(-d, d), b + r.uniform(-d, d));
         }
         return s;
       }},
      // The holes of a face tied to its outline by an edge that the wire runs there and back.
      {"bridge", [](const S &s, Rng &r) {
         const bool bare = chance(r, 0.5);
         return rewire(copy(s), [&](const TopoDS_Face &f, Wires w) {
           while (w.size() > 1 && !w[0].empty() && !w.back().empty()) {
             auto hole = w.back();
             auto &out = w[0];
             // from the begin of an edge of the outline to the nearest begin of an edge of the hole, in the parameters
             auto begin = [&](const S &x) { TopoDS_Edge e = TopoDS::Edge(x); double a, b; auto c = BRep_Tool::CurveOnSurface(e, f, a, b); return c.IsNull() ? gp_Pnt2d(0, 0) : c->Value(e.Orientation() == TopAbs_REVERSED ? b : a); };
             size_t i = r.next() % out.size(), k = 0;
             gp_Pnt2d p = begin(out[i]), q = begin(hole[0]);
             for (size_t j = 0; j < hole.size(); ++j) { gp_Pnt2d z = begin(hole[j]); if (z.Distance(p) < q.Distance(p)) { q = z; k = j; } }
             if (p.Distance(q) < 1e-9) break;
             TopoDS_Vertex v = TopExp::FirstVertex(TopoDS::Edge(out[i]), true), u = TopExp::FirstVertex(TopoDS::Edge(hole[k]), true);
             TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(p, gp_Dir2d(gp_Vec2d(p, q))), BRep_Tool::Surface(f), v, u, 0, p.Distance(q)).Edge();
             BRepLib::BuildCurve3d(e);
             if (bare && curved(f)) B.UpdateEdge(e, occ::handle<Geom2d_Curve>(), f, 0);
             std::rotate(hole.begin(), hole.begin() + k, hole.end());
             std::vector<S> in{e};
             in.insert(in.end(), hole.begin(), hole.end());
             in.push_back(e.Reversed());
             out.insert(out.begin() + i, in.begin(), in.end());
             w.pop_back();
           }
           return w;
         });
       }},
      // The surface runs the other way.
      {"turnedover", [](const S &s0, Rng &r) {
         S s = copy(s0);
         BRepTools_ReShape rs;
         for (const auto &x : all(s, TopAbs_FACE)) {
           TopoDS_Face f = TopoDS::Face(x.Oriented(TopAbs_FORWARD));
           if (!chance(r, 0.5)) continue;
           HS q = BRep_Tool::Surface(f);
           if (!q->IsKind(STANDARD_TYPE(Geom_ElementarySurface)) && !q->IsKind(STANDARD_TYPE(Geom_BSplineSurface))) continue;
           const bool u = chance(r, 0.5);
           HS n = u ? q->UReversed() : q->VReversed();
           if (u ? std::abs(q->UReversedParameter(1)) > 1e50 : std::abs(q->VReversedParameter(1)) > 1e50) continue;
           double k = u ? q->UReversedParameter(0) : q->VReversedParameter(0);
           gp_Trsf2d m, t;
           m.SetMirror(u ? gp_Ax2d(gp_Pnt2d(k / 2, 0), gp_Dir2d(0, 1)) : gp_Ax2d(gp_Pnt2d(0, k / 2), gp_Dir2d(1, 0)));
           TopoDS_Face g;
           B.MakeFace(g, n, BRep_Tool::Tolerance(f));
           bool ok = true;
           for (const auto &y : all(f, TopAbs_EDGE)) {
             TopoDS_Edge e = TopoDS::Edge(y.Oriented(TopAbs_FORWARD));
             double a, b;
             occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(e, f, a, b), d = BRep_Tool::CurveOnSurface(TopoDS::Edge(e.Reversed()), f, a, b);
             if (c.IsNull()) { ok = false; break; }
             c = occ::down_cast<Geom2d_Curve>(c->Transformed(m)); d = occ::down_cast<Geom2d_Curve>(d->Transformed(m));
             if (BRep_Tool::IsClosed(e, f)) B.UpdateEdge(e, c, d, g, 0); else B.UpdateEdge(e, c, g, 0);
             B.Range(e, g, a, b);
           }
           if (!ok) continue;
           for (TopoDS_Iterator w(f, false); w.More(); w.Next()) B.Add(g, w.Value());
           rs.Replace(f, g.Reversed());
         }
         return rs.Apply(s);
       }},
      // A location on each face.
      {"located", [](const S &s, Rng &r) {
         TopoDS_Compound c;
         B.MakeCompound(c);
         TopoDS_Shell h;
         B.MakeShell(h);
         gp_Trsf t = turned(r, 40);
         S k = BRepBuilderAPI_Transform(s, t.Inverted(), true).Shape();
         for (const auto &f : all(k, TopAbs_FACE)) B.Add(h, f.Moved(TopLoc_Location(t)));
         B.Add(c, h);
         return S(c);
       }},
  };
}

int main(int argc, char **argv) {
  std::vector<std::string> wanted;
  if (const char *w = std::getenv("BREAKS")) { std::istringstream l(w); for (std::string o; std::getline(l, o, ',');) wanted.push_back(o); }
  std::string dir = argv[1];
  uint64_t from = argc > 2 ? std::atoi(argv[2]) : 1, n = argc > 3 ? std::atoi(argv[3]) : 20;
  std::set<std::string> only(argv + std::min(argc, 4), argv + argc);
  auto fs = families2();
  auto ms = moves();
  auto bs = breaks2(), old = breaks();
  // the single faces come first, several of each seed
  for (size_t i = 0; i < fs.size() + 13; ++i)
    for (uint64_t k = from; k < from + n; ++k) {
      const bool faces = i < 13;
      const std::string family = faces ? (i < 3 ? "patch" : i < 6 ? "ring" : i < 9 ? "pole" : i < 12 ? "overlap" : "splineball") : fs[i - 13].first;
      if (!only.empty() && !only.count(family)) continue;
      pid_t p = fork();
      if (p == 0) {
        alarm(90);
        Rng r(k * 7000003 + i * 104729 + 17);
        for (int j = 0; j < 5; ++j) r.next();
        try {
          S s;
          double v = NONE, area = NONE;
          std::string name = family;
          if (faces) { Patch q = i < 3 ? patch(r) : i < 6 ? ring(r) : i < 9 ? pole(r) : i < 12 ? overlap(r) : spline_ball(r); s = q.s; area = q.area; name = q.name + "-" + std::to_string(i % 3); }
          else { Design d = fs[i - 13].second(r); s = d.s; v = d.v; if (std::isnan(v) && std::getenv("MEASURED") && !s.IsNull() && !all(s, TopAbs_SOLID).empty()) v = volume(s); }
          if (s.IsNull()) _exit(1);
          std::string plain = heal::text(s);
          const Move &m = ms[(k + i) % ms.size()];
          S moved = heal::read(heal::text(m.f(heal::read(plain), r)));
          std::string base = name + std::to_string(k) + "_" + m.name;
          std::vector<std::pair<std::string, S>> out;
          auto broken = [&](const Break &b, const S &x) { return b.f(heal::read(heal::text(x)), r); };
          if (!wanted.empty()) { for (const auto &l : {bs, old}) for (const auto &b : l) if (std::find(wanted.begin(), wanted.end(), b.name) != wanted.end()) out.push_back({b.name, broken(b, moved)}); }
          else {
            out.push_back({"sound", moved});
            const Break &a = bs[1 + (k + i) % (bs.size() - 1)], &b = bs[1 + (k * 5 + i * 3 + 4) % (bs.size() - 1)], &c = old[1 + (k * 3 + i) % (old.size() - 1)];
            S one = broken(a, moved);
            out.push_back({a.name, one});
            if (chance(r, 0.5)) out.push_back({std::string(a.name) + "+" + b.name, broken(b, one)});
            else out.push_back({std::string(a.name) + "+" + c.name, broken(c, one)});
          }
          for (const auto &x : out) {
            const std::string file = dir + "/" + base + "_" + x.first;
            heal::save(file + ".brep", heal::text(x.second));
            if (std::isnan(m.scale)) continue;
            if (!std::isnan(v)) heal::save(file + ".vol", oracle::num(v * m.scale * m.scale * m.scale) + "\n");
            if (!std::isnan(area)) heal::save(file + ".area", oracle::num(area * m.scale * m.scale) + "\n");
          }
        } catch (const Standard_Failure &e) { std::fprintf(stderr, "%s%d: %s\n", family.c_str(), int(k), e.what()); }
        _exit(0);
      }
      int st;
      waitpid(p, &st, 0);
      if (WIFSIGNALED(st)) std::fprintf(stderr, "%s%d: signal %d\n", family.c_str(), int(k), WTERMSIG(st));
    }
}
