// Pairs for booleans as designs have them: bores and bosses on plates, tangent and coincident faces, threads, letters,
// round housings, hollow bodies, moved, mirrored, very small and very large ones, and results of booleans.
#pragma once
#include "gchk_bodies.hxx"

namespace gchk {
struct Case {
  std::string family;
  Body a;
  std::vector<Body> tools;
  bool any = false;  ///< the bodies need not be solids
  double fuzzy = 0;
  int glue = 0;      ///< 0 off, 1 shift, 2 full
};
inline Body prim(int k) {
  switch (k) {
    case 0: return box(-3, -2, 0, 6, 4, 5);
    case 1: return cyl(0, 0, 0, 2, 5);
    case 2: return cone(0, 0, 0, 3, 1, 5);
    case 3: return cone(0, 0, 0, 2, 0, 4);
    case 4: return sphere(0, 0, 2, 2);
    case 5: return torus(0, 0, 2, 3, 1);
    case 6: return cyl(1, 0, 0, 1, 5);
    case 7: return sphere(0, 0, 0, 2);
    case 8: return cyl(0, 0, 1, 3, 2);
    default: return cone(0, 0, 0, 1, 3, 5);
  }
}
/// A plate with bores, stepped bores, bosses and ribs, all on whole or half millimetres.
inline Body plate(int parts, bool one) {
  const double a = whole(16, 40), b = whole(12, 30), c = whole(3, 8);
  Body p = yes(0.5) ? box(0, 0, 0, a, b, c) : up({slab(0, 0, a, b, whole(1, 4))}, 0, c);
  for (int i = 0; i < parts; ++i) {
    const double x = whole(2, int(a) - 2), y = whole(2, int(b) - 2), r = whole(1, 6) / 2.;
    switch (whole(0, 6)) {
      case 0: p = join('x', p, cyl(x, y, -1, r, c + 2)); break;
      case 1: p = join('x', p, cyl(x, y, c - 2, r, 2)); break;
      case 2: p = join('x', join('x', p, cyl(x, y, 0, r, c)), cyl(x, y, c - 1, r + 1, 1)); break;
      case 3: p = join('x', join('x', p, cyl(x, y, 0, r, c)), cone(x, y, c - 1, r, r + 1, 1)); break;
      case 4: p = join('f', p, cyl(x, y, c, r + 1, whole(2, 8))); break;
      case 5: p = join('f', p, box(1, y - 1, c, a - 2, 1.5, whole(1, 6))); break;
      default: p = join('x', p, up({slab(x - 2, y - 1.5, 5, 3, 1)}, -1, c + 2)); break;
    }
  }
  return one ? unified(p) : p;
}
inline Body tool_on_plate() {
  const double x = whole(0, 30), y = whole(0, 20), r = whole(1, 8) / 2.;
  switch (whole(0, 9)) {
    case 0: return cyl(x, y, whole(-2, 4), r, whole(2, 12));
    case 1: return box(x, y, whole(-2, 4), whole(2, 12), whole(2, 12), whole(2, 10));
    case 2: return cone(x, y, whole(-1, 4), r, r + whole(1, 3), whole(1, 6));
    case 3: return sphere(x, y, whole(0, 6), r + 1);
    case 4: return moved(cyl(0, 0, -5, r, 60), shift(-5, y, whole(0, 6)) * turn(1, M_PI / 2), false);
    case 5: return torus(x, y, whole(0, 6), r + 2, r / 2);
    case 6: return rounded(x, y, whole(-2, 4), 8, 7, 6, whole(1, 4) / 2.);
    case 7: return plate(1, false);
    case 8: return up({slab(x, y, 10, 8, 2)}, whole(-2, 4), whole(2, 9));
    default: return moved(box(-3, -3, -3, 6, 6, 6), shift(x, y, 3) * turn(whole(0, 2), M_PI / 4), true);
  }
}
inline gp_Trsf anyhow() {
  gp_Trsf t = shift(real(-50, 50), real(-50, 50), real(-50, 50));
  gp_Trsf r;
  r.SetRotation(gp_Ax1(gp::Origin(), gp_Dir(real(-1, 1), real(-1, 1), real(-1, 1))), real(0, 3));
  return t * r;
}
/// A part of a body, or something that is no solid: a face, a shell, a wire, an edge, a vertex, a mixture of them.
inline TopoDS_Shape piece() {
  const TopoDS_Shape s = prim(whole(0, 9)).s;
  const auto one = [&](TopAbs_ShapeEnum t) {
    std::vector<TopoDS_Shape> v;
    for (TopExp_Explorer e(s, t); e.More(); e.Next()) v.push_back(e.Current());
    return v[whole(0, int(v.size()) - 1)];
  };
  switch (whole(0, 9)) {
    case 0: return one(TopAbs_FACE);
    case 1: return one(TopAbs_SHELL);
    case 2: return one(TopAbs_WIRE);
    case 3: return BRepBuilderAPI_MakeEdge(gp_Pnt(whole(-5, 0), whole(-3, 3), whole(0, 4)), gp_Pnt(whole(1, 5), whole(-3, 3), whole(0, 4))).Shape();
    case 4: return one(TopAbs_VERTEX);
    case 5: return BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0, 0, whole(0, 4)), gp_Dir(whole(0, 1), whole(0, 1), 1)), -8, 8, -8, 8).Shape();
    case 6: return BRepBuilderAPI_MakeFace(blob(0, 0, 4, yes(0.5)).w).Shape();
    case 7: return BRepBuilderAPI_MakeEdge(gp_Circ(at(whole(-2, 2), 0, whole(0, 4)), whole(1, 4))).Shape();
    case 8: {
      TopoDS_Compound c;
      BRep_Builder().MakeCompound(c);
      for (int i = whole(1, 3); i > 0; --i) BRep_Builder().Add(c, moved(prim(whole(0, 9)), shift(whole(-6, 6), whole(-6, 6), whole(-3, 3)), false).s);
      return c;
    }
    default: {
      TopoDS_Compound c;
      BRep_Builder().MakeCompound(c);
      BRep_Builder().Add(c, one(TopAbs_FACE)), BRep_Builder().Add(c, BRepBuilderAPI_MakeEdge(gp_Pnt(-9, 0, 1), gp_Pnt(9, 0, 1)).Shape());
      return c;
    }
  }
}
/// The part of a round body between the half planes y = 0 and the one `a` round from it.
inline F wedge(const F& f, double a) {
  return [=](const gp_Pnt& p) {
    const double q = -p.Y(), r = std::cos(a) * p.Y() - std::sin(a) * p.X();
    return std::max(f(p), a <= M_PI ? std::max(q, r) : std::min(q, r)); };
}
/// A primitive that does not go all the way round.
inline Body part() {
  const double a = yes(0.5) ? whole(1, 7) * M_PI / 4 : real(0.3, 6);
  const gp_Ax2 x = at(0, 0, 0);
  switch (whole(0, 4)) {
    case 0: return {BRepPrimAPI_MakeCylinder(x, 3, 5, a).Shape(), wedge(cyl(0, 0, 0, 3, 5).f, a)};
    case 1: return {BRepPrimAPI_MakeCone(x, 3, 1, 5, a).Shape(), wedge(cone(0, 0, 0, 3, 1, 5).f, a)};
    case 2: return {BRepPrimAPI_MakeTorus(x, 3, 1, a).Shape(), wedge(torus(0, 0, 0, 3, 1).f, a)};
    case 3: return {BRepPrimAPI_MakeSphere(x, 3, a).Shape(), wedge(sphere(0, 0, 0, 3).f, a)};
    default: {
      const double q = yes(0.4) ? -M_PI / 2 : real(-1.4, 0), r = yes(0.4) ? M_PI / 2 : real(0.1, 1.4), z0 = 3 * sin(q), z1 = 3 * sin(r);
      const F f = sphere(0, 0, 0, 3).f;
      return {BRepPrimAPI_MakeSphere(x, 3, q, r, a).Shape(), wedge([=](const gp_Pnt& p) { return std::max({f(p), z0 - p.Z(), p.Z() - z1}); }, a)};
    }
  }
}
inline double hair(double low, double high) { return std::pow(10, real(low, high)) * (whole(0, 1) ? 1 : -1); }
inline Body splined(const Body& b) { return {BRepBuilderAPI_NurbsConvert(b.s, true).Shape(), b.f}; }
/// A design as datum's users write them: housings, plates, bosses with bores, ribs, slots, one after the other.
inline Body design() {
  const double a = whole(30, 60), b = whole(20, 40), h = whole(4, 12), r = whole(1, 4);
  Body p = yes(0.5) ? up({slab(0, 0, a, b, r)}, 0, h) : rounded(0, 0, 0, a, b, h, std::min(r, h / 2 - 0.5));
  if (yes(0.5)) p = join('x', p, up({slab(2, 2, a - 4, b - 4, yes(0.5) ? 1 : r)}, 2, h));
  for (int i = whole(3, 8); i > 0; --i) {
    const double x = whole(4, int(a) - 4), y = whole(4, int(b) - 4), q = whole(2, 8) / 2., z = whole(0, int(h));
    switch (whole(0, 8)) {
      case 0: p = join('x', join('f', p, cyl(x, y, 0, q + 1.5, h + whole(0, 5))), cyl(x, y, -1, q, h + 9)); break;
      case 1: p = join('f', p, box(1, y, 1, a - 2, 1.5, h - 1)); break;
      case 2: p = join('x', p, up({slab(x - 5, y - q, 10, 2 * q, q)}, z, h + 5)); break;
      case 3: p = join('x', p, moved(cyl(0, 0, -5, q / 2, a + 10), shift(0, y, h / 2) * turn(1, M_PI / 2), yes(0.5))); break;
      case 4: p = join('x', p, sphere(x, y, h, q)); break;
      case 5: p = join('x', p, cone(x, y, h - q, 0, q, q)); break;
      case 6: p = join('f', p, moved(rounded(-3, -2, -1, 6, 4, 4, 1), shift(x, y, h) * turn(2, whole(0, 5) * M_PI / 12), true)); break;
      case 7: p = join('x', p, up({blob(x, y, q, yes(0.5))}, z, h + 5)); break;
      default: p = join('x', p, torus(x, y, h, q + 1, q / 3)); break;
    }
  }
  return p;
}
constexpr int FAMILIES = 40;
/// 100 and more: the case `family - 100`, all of it moved to a crooked place.
inline Case make(int family, uint64_t seed) {
  if (family >= 100) {
    Case c = make(family - 100, seed);
    if (c.a.s.IsNull()) return c;
    const gp_Trsf t = anyhow();
    const bool copy = yes(0.5);
    c.a = moved(c.a, t, copy);
    for (Body& b : c.tools) b = moved(b, t, copy);
    return c;
  }
  rng = oracle::Rng(seed * 1000003 + family);
  for (int i = 0; i < 5; ++i) rng.next();
  Case c;
  switch (family) {
    case 0: {  // Primitives about one axis, tangent or in each other's faces, turned together to crooked numbers.
      c.family = "tangent";
      const gp_Trsf t = yes(0.5) ? anyhow() : gp_Trsf();
      const double z = whole(-4, 5), x = yes(0.6) ? 0 : whole(-4, 5), y = yes(0.8) ? 0 : whole(-2, 2);
      const gp_Trsf q = yes(0.7) ? gp_Trsf() : turn(whole(0, 2), whole(1, 3) * M_PI / 2);
      const bool copy = yes(0.5);
      c.a = moved(prim(whole(0, 9)), t, copy);
      c.tools = {moved(prim(whole(0, 9)), t * shift(x, y, z) * q, copy)};
      break;
    }
    case 1:
      c.family = "plate";
      c.a = plate(whole(1, 6), yes(0.5)), c.tools = {tool_on_plate()};
      break;
    case 2: {  // Round housings, hollow or not.
      c.family = "housing";
      const double r = whole(1, 4) / 2.;
      c.a = rounded(0, 0, 0, 20, 14, 10, r);
      if (yes(0.5)) c.a = join('x', c.a, yes(0.5) ? rounded(2, 2, 2, 16, 10, 6, 1) : up({slab(2, 2, 16, 10, 2)}, 2, 9));
      switch (whole(0, 5)) {
        case 0: c.tools = {cyl(whole(0, 20), whole(0, 14), -1, r, 12)}; break;
        case 1: c.tools = {moved(cyl(0, 0, -5, r, 30), shift(0, whole(1, 13), whole(1, 9)) * turn(1, M_PI / 2), false)}; break;
        case 2: c.tools = {rounded(whole(0, 20), whole(0, 14), whole(0, 10), 9, 8, 7, r)}; break;
        case 3: c.tools = {box(whole(-5, 19), whole(-5, 13), whole(-3, 9), 8, 8, 8)}; break;
        case 4: c.tools = {rounded(whole(0, 1), 0, 10 * whole(0, 1), 20, 14, 10, r)}; break;
        default: c.tools = {moved(c.a, shift(whole(0, 6), whole(0, 4), whole(0, 3)), yes(0.5))}; break;
      }
      break;
    }
    case 3: {  // Spline outlines pulled up, on each other's planes.
      c.family = "spline";
      const double h = whole(3, 9);
      std::vector<Outline> o = {blob(0, 0, 8, yes(0.5))};
      if (yes(0.4)) o.push_back(blob(0, 0, 2.5, yes(0.5)));
      c.a = up(o, 0, h);
      const double z = whole(-3, 5);
      switch (whole(0, 4)) {
        case 0: c.tools = {up({blob(whole(-6, 6), whole(-6, 6), 5, yes(0.5))}, z, h)}; break;
        case 1: c.tools = {cyl(whole(-6, 6), whole(-6, 6), z, whole(1, 5), h)}; break;
        case 2: c.tools = {box(whole(-9, 6), whole(-9, 6), z, 7, 9, h)}; break;
        case 3: c.tools = {moved(cyl(0, 0, -20, 2, 40), shift(0, whole(-6, 6), whole(1, 4)) * turn(1, M_PI / 2), true)}; break;
        default: c.tools = {moved(c.a, shift(0, 0, h) * turn(2, whole(0, 4) * 0.3), yes(0.5))}; break;
      }
      break;
    }
    case 4: {  // Outlines turned about an axis, all round or in part.
      c.family = "turned";
      const double angle = yes(0.5) ? 2 * M_PI : whole(1, 6) * M_PI / 3.5;
      const Outline o = whole(0, 2) ? blob(10, 0, 4, yes(0.5)) : slab(6, -3, 8, 6, 2);
      c.a = turned(o, angle);
      switch (whole(0, 4)) {
        case 0: c.tools = {cyl(whole(5, 14), 0, -9, whole(1, 4), 18)}; break;
        case 1: c.tools = {box(0, -20, whole(-3, 0), 30, 40, 3)}; break;
        case 2: c.tools = {cyl(0, 0, -9, whole(7, 13), 18)}; break;
        case 3: c.tools = {torus(0, 0, 0, whole(8, 12), whole(1, 3))}; break;
        default: c.tools = {turned(slab(8, whole(-2, 2), 4, 3, 1), 2 * M_PI)}; break;
      }
      break;
    }
    case 5: {  // Threads on a rod and in a bore.
      c.family = "thread";
      const double r = whole(3, 8), pitch = whole(2, 6) / 2., turns = whole(2, 5) + (yes(0.5) ? 0.3 : 0);
      const bool inside = yes(0.4);
      const TopoDS_Shape t = thread(r, pitch, turns, 0.55 * pitch, inside);
      Body rod = inside ? join('x', cyl(0, 0, -pitch, r + 3, (turns + 2) * pitch), cyl(0, 0, -pitch, r, (turns + 2) * pitch)) : cyl(0, 0, -pitch, r, (turns + 2) * pitch);
      c.a = rod;
      switch (whole(0, 2)) {
        case 0: c.tools = {{t, F()}}; break;
        case 1: c.a = {t, F()}, c.tools = {box(-20, -20, whole(0, 3), 40, 40, 3)}; break;
        default: c.a = {t, F()}, c.tools = {cyl(0, 0, 0, r + (inside ? -0.3 : 0.3) * pitch, 2 * pitch)}; break;
      }
      break;
    }
    case 6: {  // Letters on a plate, sunk or raised.
      c.family = "letters";
      c.a = whole(0, 1) ? box(-2, -8, 0, 44, 16, 3) : up({slab(-2, -8, 44, 16, 3)}, 0, 3);
      if (yes(0.3)) c.a = moved(c.a, gp_Trsf(), true);
      std::vector<Body> letters;
      const double z = whole(1, 3);
      for (int i = 0; i < whole(2, 6); ++i) {
        std::vector<Outline> o = {glyph(2 + 7 * i, whole(-1, 1), 3)};
        if (yes(0.4)) o.push_back(blob(2 + 7 * i, 0, 0.6, true));
        letters.push_back(up(o, z, whole(1, 3)));
      }
      c.tools = letters;
      break;
    }
    case 7: {  // Lofts, pipes, hollowed bodies: no formula.
      c.family = "loft";
      const double h = whole(5, 10);
      BRepOffsetAPI_ThruSections t(true, yes(0.4));
      gp_Trsf m = shift(0, 0, h);
      const int kind = whole(0, 2);
      t.AddWire(kind == 0 ? blob(0, 0, 6, true).w : kind == 1 ? slab(-5, -5, 10, 10, 2).w : BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(at(0, 0, 0), 5)).Edge()).Wire());
      t.AddWire(TopoDS::Wire(BRepBuilderAPI_Transform(kind == 1 ? slab(-3, -3, 6, 6, 1).w : blob(0, 0, 4, true).w, m).Shape()));
      if (yes(0.5)) t.AddWire(TopoDS::Wire(BRepBuilderAPI_Transform(kind == 1 ? slab(-4, -4, 8, 8, 1).w : blob(0, 0, 5, true).w, shift(0, 0, 2 * h)).Shape()));
      c.a = {t.Shape(), F()};
      switch (whole(0, 4)) {
        case 0: c.tools = {cyl(whole(-4, 4), whole(-4, 4), -1, whole(1, 3), 30)}; break;
        case 1: c.tools = {box(-10, -10, whole(-2, 4), 20, whole(5, 20), whole(2, 6))}; break;
        case 2: c.tools = {moved(cyl(0, 0, -20, whole(1, 2), 40), shift(0, whole(-2, 2), whole(2, 4)) * turn(1, M_PI / 2), true)}; break;
        case 3: c.tools = {sphere(whole(-5, 5), 0, whole(0, 9), whole(2, 4))}; break;
        default: c.tools = {moved(c.a, shift(whole(1, 4), 0, 0) * turn(2, 0.5), true)}; break;
      }
      break;
    }
    case 8: {  // Many tools at once: a pattern of bores that may touch each other.
      c.family = "pattern";
      c.a = whole(0, 1) ? box(0, 0, 0, 40, 30, 5) : plate(3, true);
      const double d = whole(3, 8), r = whole(1, 4), x0 = whole(0, 5), y0 = whole(0, 5);
      const int n = whole(2, 5), m = whole(1, 3), kind = whole(0, 2);
      for (int i = 0; i < n; ++i)
        for (int j = 0; j < m; ++j)
          c.tools.push_back(kind == 0 ? cyl(x0 + i * d, y0 + j * d, -1, r, 8) : kind == 1 ? cyl(x0 + i * d, y0 + j * d, 2, r, 3) : box(x0 + i * d, y0 + j * d, 1, r, r, 4));
      break;
    }
    case 9: {  // Results of booleans against results of booleans.
      c.family = "nested";
      const auto grown = [&]() {
        Body b = moved(prim(whole(0, 9)), shift(whole(-2, 2), whole(-2, 2), whole(-2, 2)), yes(0.5));
        for (int i = whole(1, 3); i > 0; --i)
          b = join("cffxx"[whole(0, 4)], b, moved(prim(whole(0, 9)), shift(whole(-3, 3), whole(-3, 3), whole(-3, 3)) * turn(whole(0, 2), whole(0, 4) * M_PI / 4), yes(0.5)));
        return b;
      };
      c.a = grown(), c.tools = {grown()};
      break;
    }
    case 10: {  // Mirrored, made larger or smaller, turned inside out and back.
      c.family = "mirrored";
      gp_Trsf t;
      if (yes(0.6)) t.SetMirror(gp_Ax2(gp_Pnt(whole(-3, 3), 0, whole(-3, 3)), gp_Dir(whole(0, 1), whole(0, 1), 1)));
      gp_Trsf k;
      k.SetScale(gp::Origin(), yes(0.5) ? real(0.3, 3) : 1);
      c.a = moved(yes(0.4) ? rounded(-3, -3, -3, 7, 6, 5, 1) : yes(0.5) ? prim(whole(0, 9)) : up({blob(0, 0, 4, true)}, 0, 5), k * t, true);
      c.tools = {moved(prim(whole(0, 9)), shift(whole(-3, 3), whole(-3, 3), whole(-3, 3)) * t, true)};
      break;
    }
    case 11: {  // Very small and very large.
      c.family = "size";
      gp_Trsf k;
      const double s[] = {0.003, 0.01, 0.05, 100, 1000};
      k.SetScale(gp::Origin(), s[whole(0, 4)]);
      const gp_Trsf t = yes(0.5) ? gp_Trsf() : turn(whole(0, 2), real(0, 3));
      c.a = moved(yes(0.3) ? plate(2, false) : prim(whole(0, 9)), k * t, true);
      c.tools = {moved(prim(whole(0, 9)), k * t * shift(whole(-3, 3), whole(-3, 3), whole(-3, 3)) * turn(whole(0, 2), whole(0, 3) * M_PI / 4), true)};
      break;
    }
    case 12: {  // Hollow bodies, tools in and across the hollow.
      c.family = "hollow";
      c.a = join('x', yes(0.5) ? sphere(0, 0, 0, 10) : rounded(-10, -8, -8, 20, 16, 16, 2), yes(0.5) ? sphere(whole(-2, 2), 0, 0, 5) : box(-4, -4, -4, 8, 8, 8));
      const Body b[] = {sphere(0, 0, 0, whole(3, 7)), box(-4, -4, -4, 8, 8, whole(6, 20)), cyl(0, 0, -20, whole(1, 5), 40), box(whole(-12, 0), -3, -3, 6, 6, 6), box(-3, -3, -3, 5, 5, 5)};
      c.tools = {b[whole(0, 4)]};
      break;
    }
    case 14:  // Faces, shells, wires, edges, vertices and mixtures, with solids and with each other.
      c.family = "pieces", c.any = true;
      c.a = yes(0.5) ? moved(prim(whole(0, 9)), gp_Trsf(), true) : Body{piece(), F()}, c.tools = {{moved({piece(), F()}, shift(whole(-2, 2), whole(-2, 2), whole(-1, 1)), yes(0.5)).s, F()}};
      c.a.f = F();
      break;
    case 15: {  // A tolerance of the user's, over gaps and overlaps of about its size.
      c.family = "fuzzy";
      const double e[] = {1e-5, 1e-4, 1e-3, 1e-2};
      c.fuzzy = e[whole(0, 3)];
      const double d = c.fuzzy * real(-1.5, 1.5);
      c.a = yes(0.4) ? plate(3, true) : box(0, 0, 0, 10, 10, 10);
      const int k = whole(0, 4);
      if (k == 0) c.tools = {box(10 + d, 2, 2, 5, 5, 5)};
      if (k == 1) c.tools = {cyl(3 + d, 5, -1, 3, 12)};
      if (k == 2) c.tools = {box(d, d / 2, 0, 10, 10, 10)};
      if (k == 3) c.tools = {box(0, 0, -5 + d, 10, 10, 5), cyl(5, 5, d, 2, 20)};
      if (k == 4) c.tools = {rounded(-3 + d, 2, 2, 5, 5, 5, 1)};
      c.a.f = F(), c.tools[0].f = F();
      break;
    }
    case 16: {  // Parts that only touch, glued.
      c.family = "glue", c.glue = whole(1, 2);
      c.a = box(0, 0, 0, 10, 8, 4);
      if (c.glue == 2) c.tools = {box(10, 0, 0, whole(1, 6), 8, 4)};
      else if (yes(0.5)) c.tools = {box(whole(0, 5), whole(0, 5), 4, 4, 3, 3), cyl(7, 4, -3, 2, 3)};
      else c.tools = {cyl(5, 4, 4, whole(1, 4), 5), box(10, whole(0, 4), 0, 5, 4, 4)};
      break;
    }
    case 17: {  // Several bodies in one, the same body twice, bodies turned inside out.
      c.family = "odd", c.any = true;
      const Body p = prim(whole(0, 9)), q = prim(whole(0, 9));
      switch (whole(0, 4)) {
        case 0: c.a = p, c.tools = {p}; break;
        case 1: c.a = p, c.tools = {moved(p, shift(0, 0, 0), true)}; break;
        case 2: c.a = {p.s.Reversed(), F()}, c.tools = {moved(q, shift(1, 1, 1), true)}; break;
        case 3: c.a = p, c.tools = {q, moved(q, shift(whole(0, 2), 0, 0), false), q}; break;
        default: {
          TopoDS_Compound k;
          BRep_Builder().MakeCompound(k);
          BRep_Builder().Add(k, p.s), BRep_Builder().Add(k, moved(q, shift(whole(0, 12), 0, 0), false).s);
          c.a = {k, F()}, c.tools = {moved(prim(whole(0, 9)), shift(2, 0, 1), true)};
        }
      }
      c.a.f = F();
      break;
    }
    case 18: {  // The same body once more, or one that touches it, a hair away or turned by a hair.
      c.family = "hair";
      const double e = std::pow(10, real(-7.5, -2)), d = yes(0.5) ? e : -e;
      const Body p = prim(whole(0, 9));
      gp_Trsf t;
      switch (whole(0, 3)) {
        case 0: t = shift(d, 0, 0); break;
        case 1: t = shift(d, d / 3, 0); break;
        case 2: t = turn(whole(0, 1), d / 5); break;
        default: t = turn(2, d) * shift(0, 0, whole(0, 1) ? 0 : 2); break;
      }
      const double k = real(3, 9);
      c.a = yes(0.5) ? p : yes(0.5) ? join('x', box(-8, -8, -1, 16, 16, 7), p) : up({blob(0, 0, k, yes(0.5))}, 0, 5);
      c.tools = {moved(c.a.f && yes(0.3) ? c.a : p, t, yes(0.5))};
      break;
    }
    case 19: {  // Round edges and bores that share a radius, a few hairs apart: slabs, drums, housings.
      c.family = "round";
      const double e[] = {0, 0, 1e-6, 1e-5, 1e-4, 1e-3}, d = e[whole(0, 5)] * (whole(0, 1) ? 1 : -1), r = whole(2, 5);
      const Body s = yes(0.6) ? up({slab(0, 0, 20, 14, r)}, 0, 6) : rounded(0, 0, 0, 20, 14, 10, r);
      c.a = yes(0.3) ? join('x', s, cyl(20 - r, 14 - r, -1, r / 2, 12)) : s;
      switch (whole(0, 5)) {
        case 0: c.tools = {cyl(r + d, r, whole(-1, 1), r, 12)}; break;
        case 1: c.tools = {cyl(20 - r, 14 - r + d, whole(-3, 3), r, whole(3, 9))}; break;
        case 2: c.tools = {sphere(r, r + d, r, r)}; break;
        case 3: c.tools = {moved(cyl(0, 0, -3, r, 26), shift(0, r + d, r) * turn(1, M_PI / 2), true)}; break;
        case 4: c.tools = {up({slab(0, d, 20, 14, r)}, whole(-1, 2), 6)}; break;
        default: c.tools = {torus(20 - r, r, 6, r + 2, 2 + d)}; break;
      }
      break;
    }
    case 20: {  // Hollowed free bodies: their inner faces are offset surfaces.
      c.family = "shelled";
      const int kind = whole(0, 2);
      TopoDS_Shape s;
      if (kind == 0) s = up({blob(0, 0, 8, yes(0.5))}, 0, 8).s;
      if (kind == 1) {
        BRepOffsetAPI_ThruSections t(true, false);
        t.AddWire(blob(0, 0, 8, true).w), t.AddWire(TopoDS::Wire(BRepBuilderAPI_Transform(blob(0, 0, 6, true).w, shift(0, 0, 9)).Shape()));
        s = t.Shape();
      }
      if (kind == 2) s = turned(blob(12, 0, 4, true), 2.5).s;
      NCollection_List<TopoDS_Shape> open;
      for (TopExp_Explorer e(s, TopAbs_FACE); e.More() && open.IsEmpty(); e.Next())
        if (occ::down_cast<Geom_Plane>(BRep_Tool::Surface(TopoDS::Face(e.Current())))) open.Append(e.Current());
      BRepOffsetAPI_MakeThickSolid t;
      t.MakeThickSolidByJoin(s, open, yes(0.7) ? -0.6 : 0.6, 1e-3);
      if (!t.IsDone()) return Case();
      c.a = {t.Shape(), F()};
      switch (whole(0, 3)) {
        case 0: c.tools = {cyl(whole(-8, 8), whole(-6, 6), -3, whole(1, 4), 20)}; break;
        case 1: c.tools = {box(whole(-9, 9), whole(-9, 3), whole(-3, 3), 9, 9, 5)}; break;
        case 2: c.tools = {moved(cyl(0, 0, -20, whole(1, 2), 40), shift(0, whole(-3, 6), whole(2, 5)) * turn(1, M_PI / 2), true)}; break;
        default: c.tools = {sphere(whole(-8, 12), whole(-4, 4), whole(0, 6), whole(2, 4))}; break;
      }
      break;
    }
    case 21: {  // Tubes along a bend, ribbed or plain, with each other and with plates.
      c.family = "tube";
      const auto tube = [&](double r) {
        NCollection_Array1<gp_Pnt> p(1, 4);
        p(1) = gp_Pnt(0, 0, 0), p(2) = gp_Pnt(0, 0, real(4, 8)), p(3) = gp_Pnt(real(3, 8), real(-3, 3), 10), p(4) = gp_Pnt(12, real(-4, 4), 11);
        BRepOffsetAPI_MakePipeShell m(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(p)).Edge()).Wire());
        m.SetMode(whole(0, 1) == 1);
        m.Add(whole(0, 1) ? BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(at(0, 0, 0), r)).Edge()).Wire() : slab(-r, -r, 2 * r, 2 * r, r / 2).w);
        m.Build();
        m.MakeSolid();
        return Body{m.Shape(), F()};
      };
      c.a = tube(1.5);
      const int k = whole(0, 3);
      if (k == 0) c.tools = {tube(1)};
      if (k == 1) c.tools = {box(-4, -4, whole(-1, 6), 18, 8, 2)};
      if (k == 2) c.tools = {moved(tube(1), shift(whole(1, 6), 0, whole(-3, 3)) * turn(2, 1), true)};
      if (k == 3) c.tools = {cyl(whole(0, 9), 0, -2, 1, 20)};
      break;
    }
    case 22: {  // Some edges have no curve in space, only those on their faces.
      c.family = "bare", c.any = true;
      c.a = {BRepBuilderAPI_NurbsConvert(prim(whole(0, 9)).s, true).Shape(), F()};
      if (yes(0.5)) c.a = {BRepBuilderAPI_Transform(prim(whole(1, 9)).s, gp_Trsf(), true).Shape(), F()};
      int i = 0;
      for (TopExp_Explorer e(c.a.s, TopAbs_EDGE); e.More(); e.Next(), ++i) {
        const TopoDS_Edge& x = TopoDS::Edge(e.Current());
        TopLoc_Location l;
        double a, b;
        if (whole(0, 1) && !BRep_Tool::Degenerated(x) && !BRep_Tool::Curve(x, l, a, b).IsNull()) BRep_Builder().UpdateEdge(x, occ::handle<Geom_Curve>(), l, BRep_Tool::Tolerance(x));
      }
      c.tools = {moved(prim(whole(0, 9)), shift(whole(-2, 2), whole(-1, 1), whole(-2, 2)), true)};
      break;
    }
    case 23: {  // A drum, a bored block or a housing and a drum that leans a little against its axis.
      c.family = "leaning";
      const double r = whole(2, 5), lean = std::pow(10, real(-4, -1.7));
      c.a = yes(0.5) ? cyl(0, 0, 0, r, 8) : yes(0.5) ? join('x', box(-8, -8, 0, 16, 16, 8), cyl(0, 0, -1, r, 10)) : up({slab(-r, -r, 14, 2 * r, r)}, 0, 8);
      const double q = yes(0.5) ? r : r + real(-0.02, 0.02);
      c.tools = {moved(cyl(0, 0, whole(-3, 2), q, whole(4, 12)), shift(yes(0.5) ? 0 : real(-0.02, 0.02), 0, 0) * turn(whole(0, 1), lean), true)};
      break;
    }
    case 24: {  // Rods of any thickness and length that lean a little, in crooked places too.
      c.family = "rods";
      const double r = real(1, 6), k[] = {8, 40, 400}, h = k[whole(0, 2)], lean = std::pow(10, real(-6.5, -1.5));
      const double q = yes(0.3) ? r : yes(0.5) ? r + hair(-6, -1) : real(0.5, 6);
      const double x = yes(0.3) ? 0 : yes(0.5) ? std::abs(r - q) + hair(-6, -1) : real(0, r + q);
      const gp_Trsf t = yes(0.4) ? anyhow() : gp_Trsf();
      const bool block = yes(0.4);
      c.a = moved(block ? join('x', box(-8, -8, 0, 16, 16, h), cyl(0, 0, -1, r, h + 2)) : cyl(0, 0, 0, r, h), t, yes(0.5));
      c.tools = {moved(cyl(0, 0, whole(-3, 3) * h / 10, q, h), t * turn(2, real(0, 6.3)) * shift(x, 0, 0) * turn(whole(0, 1), lean) * turn(2, real(0, 6.3)), yes(0.5))};
      break;
    }
    case 25: {  // Rings in any place, thick and thin, with everything round.
      c.family = "rings";
      const double r = whole(3, 8), q = yes(0.5) ? real(0.2, 0.95) * r : whole(1, int(r) - 1), e = yes(0.5) ? real(0, 0.5) : hair(-6, -1);
      const gp_Trsf t = yes(0.3) ? anyhow() : gp_Trsf(), m = turn(2, real(0, 6.3)) * shift(yes(0.5) ? 0 : hair(-5, 0.5), 0, yes(0.5) ? 0 : hair(-5, 0.5)) * turn(whole(0, 1), e) * turn(2, real(0, 6.3));
      const Body o[] = {torus(0, 0, 0, r, q), torus(0, 0, 0, r, real(0.2, 0.9) * r), torus(0, 0, q, r + hair(-4, 0), q * 0.9), cyl(0, 0, -q, r + real(-1, 1) * q, 2 * q), sphere(0, 0, 0, r + real(-1, 1) * q), cone(0, 0, -q, r + q, r - q, 2 * q), cyl(r, 0, -9, q * real(0.3, 1.1), 18), box(0, -20, -20, 40, 40, 20 + real(0, 1) * q)};
      c.a = moved(torus(0, 0, 0, r, q), t, yes(0.5)), c.tools = {moved(o[whole(0, 7)], t * m, yes(0.5))};
      break;
    }
    case 26: {  // A drum that lies in the top of a plate, nearly along it, or that only grazes it.
      c.family = "graze";
      const double r = whole(1, 4), h = whole(5, 10), z = whole(0, 1) ? h + hair(-6, -1) : h - r + (yes(0.5) ? 0 : hair(-6, -1));
      const double lean = yes(0.3) ? 0 : hair(-7, -1);
      const Body p = whole(0, 1) ? box(0, 0, 0, 30, 20, h) : up({slab(0, 0, 30, 20, whole(1, 5))}, 0, h);
      c.a = yes(0.3) ? join('x', p, cyl(15, 10, -1, whole(1, 5), 20)) : p;
      c.tools = {moved(yes(0.7) ? cyl(0, 0, -20, r, 40) : cone(0, 0, -20, r, r - 0.5, 40), shift(15, whole(0, 20), z) * turn(1, M_PI / 2 + lean) * turn(2, real(0, 6.3)), yes(0.5))};
      break;
    }
    case 27: {  // Cones a hair apart, and cut near their tip or along their side.
      c.family = "cones";
      const double r = whole(1, 5), h = whole(2, 9), side = std::atan2(r, h);
      c.a = cone(0, 0, 0, r, yes(0.5) ? 0 : r / 2, yes(0.5) ? h : h / 2.);
      switch (whole(0, 3)) {
        case 0: c.tools = {moved(c.a, shift(yes(0.5) ? hair(-7, -1) : 0, 0, yes(0.5) ? hair(-7, -1) : 0) * turn(whole(0, 2), yes(0.5) ? hair(-7, -1) : 0), yes(0.5))}; break;
        case 1: c.tools = {moved(box(0, -20, -20, 40, 40, 40), shift(yes(0.5) ? 0 : hair(-7, -0.5), 0, yes(0.5) ? h : h / 2) * turn(1, (yes(0.5) ? side : -side) * whole(0, 1) + (yes(0.5) ? hair(-7, -1) : 0)), true)}; break;
        case 2: c.tools = {cone(yes(0.5) ? 0 : hair(-6, 0), 0, whole(-1, 1), r + hair(-6, 0), 0, h)}; break;
        default: c.tools = {moved(cyl(0, 0, -20, whole(1, 3) / 2., 40), shift(0, yes(0.5) ? 0 : hair(-6, 0), h / 2) * turn(1, yes(0.5) ? M_PI / 2 : real(0, 1.5)), true)}; break;
      }
      break;
    }
    case 28: {  // The same bodies, one or both of them made of splines.
      c.family = "splined";
      const Body p = prim(whole(0, 9)), q = moved(prim(whole(0, 9)), shift(whole(-3, 3), whole(-3, 3), whole(-3, 3)) * turn(whole(0, 2), whole(0, 4) * M_PI / 4 + (yes(0.7) ? 0 : hair(-6, -1))), true);
      const int k = whole(0, 2);
      c.a = k == 1 ? p : splined(p), c.tools = {k == 0 ? q : splined(q)};
      break;
    }
    case 29: {  // Thin walls that a bore leaves, cut across.
      c.family = "slivers";
      const double w = std::pow(10, real(-5, -1)), r = whole(2, 5);
      c.a = join('x', box(0, 0, 0, 20, 16, 6), cyl(r + w, 8, -1, r, 9));
      if (yes(0.5)) c.a = join('x', c.a, cyl(3 * r + 2 * w, 8, yes(0.5) ? -1 : 3, r, 9));
      const Body o[] = {box(-1, whole(4, 8), whole(1, 4), 30, 5, 9), cyl(r + w, 8, 2, r + (yes(0.5) ? w : w / 2), 3), moved(cyl(0, 0, -30, whole(1, 3), 60), shift(0, 8, 3) * turn(1, M_PI / 2), true), sphere(0, 8, 3, whole(1, 4)), cyl(whole(0, 1), whole(6, 9), -1, whole(1, 3), 9)};
      c.tools = {o[whole(0, 4)]};
      break;
    }
    case 30: {  // Bodies that do not go all the way round.
      c.family = "parts";
      const gp_Trsf t = yes(0.3) ? anyhow() : gp_Trsf();
      c.a = moved(part(), t, yes(0.5)), c.tools = {moved(yes(0.5) ? part() : prim(whole(0, 9)), t * shift(yes(0.6) ? 0 : whole(-3, 3), yes(0.6) ? 0 : whole(-3, 3), yes(0.6) ? 0 : whole(-3, 3)) * turn(yes(0.7) ? 2 : whole(0, 1), whole(0, 7) * M_PI / 4), yes(0.5))};
      break;
    }
    case 31: {  // Designs, with one tool more.
      c.family = "design";
      c.a = design();
      if (yes(0.3)) c.a = unified(c.a);
      c.tools = {yes(0.8) ? tool_on_plate() : moved(design(), shift(whole(0, 20), whole(0, 10), whole(-3, 3)) * turn(2, whole(0, 3) * M_PI / 2), true)};
      break;
    }
    case 32: {  // Far from the origin, turned, mirrored, moved again and again.
      c.family = "far";
      gp_Trsf m;
      if (yes(0.4)) m.SetMirror(gp_Ax2(gp_Pnt(3, 0, 0), gp_Dir(1, whole(0, 1), 0)));
      const double k = std::pow(10, real(2, 4.5));
      const gp_Trsf t = shift(k, -k / 3, k / 7) * (yes(0.5) ? gp_Trsf() : turn(whole(0, 2), real(0, 3)));
      const auto away = [&](const Body& b) { return moved(moved(b, m, true), t, yes(0.5)); };
      c.a = away(yes(0.5) ? plate(3, false) : prim(whole(0, 9))), c.tools = {away(yes(0.5) ? tool_on_plate() : moved(prim(whole(0, 9)), shift(whole(-3, 3), whole(-3, 3), whole(-3, 3)) * turn(whole(0, 2), whole(0, 3) * M_PI / 4), false))};
      break;
    }
    case 33: {  // Rounded and bevelled after booleans.
      c.family = "dressed";
      c.a = plate(whole(1, 4), true);
      c.a.f = F();
      BRepFilletAPI_MakeFillet f(c.a.s);
      BRepFilletAPI_MakeChamfer g(c.a.s);
      const bool round = yes(0.6);
      const double r = whole(1, 3) / 4., p = real(0.2, 1);
      NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> edges;
      TopExp::MapShapes(c.a.s, TopAbs_EDGE, edges);
      for (int i = 1; i <= edges.Extent(); ++i)
        if (yes(p)) round ? f.Add(r, TopoDS::Edge(edges(i))) : g.Add(r, TopoDS::Edge(edges(i)));
      try {
        c.a.s = round ? f.Shape() : g.Shape();
      } catch (const Standard_Failure&) { return Case(); }
      c.tools = {tool_on_plate()};
      break;
    }
    case 34: {  // Halves of a body put together again, or moved along each other.
      c.family = "halves";
      const Body p = yes(0.4) ? plate(3, yes(0.5)) : yes(0.5) ? prim(whole(0, 9)) : rounded(-4, -3, 0, 9, 7, 6, 1);
      const double z = yes(0.5) ? whole(1, 3) : real(0.5, 3.5);
      const gp_Trsf q = yes(0.7) ? gp_Trsf() : turn(whole(0, 2), whole(1, 3) * M_PI / 4);
      const Body k = moved(box(-60, -60, z, 120, 120, 90), q, true);
      c.a = join('x', p, k), c.tools = {join('c', p, k)};
      if (yes(0.4)) c.tools[0] = moved(c.tools[0], yes(0.5) ? shift(whole(-2, 2), 0, 0) : shift(0, 0, hair(-7, -2)), yes(0.5));
      break;
    }
    case 35: {  // A row of round tools that touch each other or cross by a hair, each on its own seam.
      c.family = "row";
      const double r = whole(1, 3), d = yes(0.5) ? 0 : hair(-6, -2);
      c.a = whole(0, 1) ? box(-5, -5, 0, 30, 10, 4) : cyl(0, 0, 0, 5, 4);
      for (int i = whole(2, 4); i > 0; --i) c.tools.push_back(moved(whole(0, 2) ? cyl(0, 0, whole(-1, 2), r, 5) : whole(0, 1) ? sphere(0, 0, 4, r) : cone(0, 0, -1, r, r - 0.5, 6), shift((2 * r + d) * (i - 1), 0, 0) * turn(2, real(0, 6.3)), yes(0.5)));
      break;
    }
    case 36: {  // A large plate and a hundred tools: bores, slots, bosses, letters, balls, each in a place of its own or not.
      c.family = "many";
      const int n = whole(6, 12), m = whole(5, 9), kind = whole(0, 5);
      const double d = whole(8, 11), h = whole(4, 8);
      c.a = yes(0.5) ? box(0, 0, 0, n * d, m * d, h) : up({slab(0, 0, n * d, m * d, 4)}, 0, h);
      for (int i = 0; i < n; ++i)
        for (int j = 0; j < m; ++j) {
          const double x = (i + 0.5) * d, y = (j + 0.5) * d, r = whole(1, 3);
          switch (kind < 5 ? kind : whole(0, 4)) {
            case 0: c.tools.push_back(cyl(x, y, whole(0, 1) ? -1 : 2, r, h + 5)); break;
            case 1: c.tools.push_back(up({slab(x - 3, y - 1.5, 6, 3, 1.5)}, -1, h + 2)); break;
            case 2: c.tools.push_back(cone(x, y, h - 2, r, r + 1, 2)); break;
            case 3: c.tools.push_back(up({glyph(x, y, 3)}, h - 1, 2)); break;
            default: c.tools.push_back(sphere(x, y, h, r)); break;
          }
        }
      break;
    }
    case 37: {  // Free surfaces through the same body: a lofted grip, its hollow copy, tubes through it.
      c.family = "free";
      const auto loft = [&](double k, double z, double h) {
        BRepOffsetAPI_ThruSections t(true, yes(0.3));
        for (int i = 0; i < 4; ++i) t.AddWire(TopoDS::Wire(BRepBuilderAPI_Transform(blob(0, 0, k * real(0.8, 1.2), true).w, shift(0, 0, z + h * i / 3)).Shape()));
        return Body{t.Shape(), F()};
      };
      c.a = loft(8, 0, 20);
      const Body o[] = {loft(5, whole(-2, 3), 18), up({blob(whole(-6, 6), 0, 4, true)}, whole(-2, 9), 15), moved(up({blob(0, 0, 3, true)}, -20, 40), shift(0, 0, whole(4, 14)) * turn(whole(0, 1), M_PI / 2), true), torus(0, 0, whole(3, 15), 8, 2), sphere(whole(-8, 8), 0, whole(0, 20), 5)};
      c.tools = {o[whole(0, 4)]};
      break;
    }
    case 38: {  // Gears, stars and combs: many small walls, pushed into each other or into a drum.
      c.family = "teeth";
      const auto star = [&](int n, double r, double q, double turned, double z, double h) {
        BRepBuilderAPI_MakePolygon p;
        Outline o;
        for (int i = 0; i < 2 * n; ++i) {
          const double a = turned + M_PI * i / n, k = i % 2 ? r : q;
          p.Add(gp_Pnt(k * cos(a), k * sin(a), 0)), o.p->push_back(gp_XY(k * cos(a), k * sin(a)));
        }
        p.Close();
        o.w = p.Wire();
        return up({o}, z, h);
      };
      const int n = whole(5, 24);
      const double r = real(6, 9);
      c.a = star(n, r, 5, 0, 0, 5);
      const Body o[] = {star(n, r, 5, yes(0.5) ? 0 : hair(-6, -1), yes(0.5) ? 0 : 2, 5), star(whole(5, 24), 7, 4, 0.1, -1, 8), cyl(0, 0, -1, yes(0.4) ? r : real(4, 9), 7), cyl(0, 0, 1, real(1, 5), 9), moved(cyl(0, 0, -20, 1.5, 40), shift(0, 0, 2.5) * turn(1, M_PI / 2) * turn(2, real(0, 6)), true)};
      c.tools = {o[whole(0, 4)]};
      break;
    }
    case 39: {  // Two rings about one centre or nearly, across each other.
      c.family = "centred";
      const double r = whole(3, 8), q = yes(0.5) ? real(0.2, 0.9) * r : whole(1, int(r) - 1), a = yes(0.5) ? whole(1, 6) * M_PI / 12 : real(0.02, 1.57);
      const double k = yes(0.6) ? q : q * real(0.8, 1.1);
      c.a = torus(0, 0, 0, r, q);
      c.tools = {moved(torus(0, 0, 0, r, std::min(k, 0.95 * r)), shift(yes(0.4) ? 0 : hair(-6, -1), yes(0.7) ? 0 : hair(-6, -1), yes(0.7) ? 0 : hair(-6, -1)) * turn(2, yes(0.4) ? 0 : real(0, 6.3)) * turn(whole(0, 1), a) * turn(2, yes(0.4) ? 0 : real(0, 6.3)), yes(0.5))};
      break;
    }
    default: {  // Two free outlines across each other, nearly tangent bores, small steps.
      c.family = "near";
      const double e[] = {1e-6, 1e-5, 1e-4, 1e-3, 1e-2}, d = e[whole(0, 4)] * (whole(0, 1) ? 1 : -1);
      const int k = whole(0, 5);
      if (k == 0) c.a = box(0, 0, 0, 10, 10, 10), c.tools = {box(10 + d, 2, 2, 5, 5, 5)};
      if (k == 1) c.a = box(0, 0, 0, 10, 10, 10), c.tools = {cyl(3 + d, 5, -1, 3, 12)};
      if (k == 2) c.a = cyl(0, 0, 0, 5, 10), c.tools = {cyl(d, 0, 2, 5, 10)};
      if (k == 3) c.a = cyl(0, 0, 0, 5, 10), c.tools = {cyl(8 + d, 0, 2, 3, 5)};
      if (k == 4) c.a = sphere(0, 0, 0, 5), c.tools = {cyl(0, 0, -6, 5 + d, 12)};
      if (k == 5) c.a = up({slab(0, 0, 20, 10, 5)}, 0, 4), c.tools = {cyl(5 + d, 5, -1, 5, 6)};
      break;
    }
  }
  return c;
}
}  // namespace gchk
