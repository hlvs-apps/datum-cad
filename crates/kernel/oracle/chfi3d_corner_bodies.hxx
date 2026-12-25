// The bodies of chfi3d_corner.cpp: made so that fillets end at corners of many kinds.
#pragma once
#include "chfi3d_common.hxx"

#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <Geom_BezierCurve.hxx>
#include <sys/resource.h>

namespace cf {
using Makers = std::vector<std::pair<std::string, std::function<TopoDS_Shape()>>>;

/// Some fillets and booleans never end.
static void limitTime() {
  rlimit r{6, 6};
  setrlimit(RLIMIT_CPU, &r);
}

/// The bodies, without those that the C++ cannot make.
static std::vector<Body> made(const Makers &ms) {
  std::vector<Body> r;
  for (auto &m : ms) {
    Body b;
    b.name = m.first;
    b.text = o3::apart([&] {
      limitTime();
      std::string text;
      try {
        roundTrip(m.second(), text);
      } catch (const Standard_Failure &) {
      }
      return text;
    });
    if (b.text == "\"crash\"") continue;
    std::istringstream is(b.text);
    BRep_Builder B;
    BRepTools::Read(b.s, is, B);
    r.push_back(b);
  }
  return r;
}

static TopoDS_Shape pyramid(double w, double h, int n, double x = 0, double y = 0) {
  BRepBuilderAPI_MakePolygon p;
  for (int i = 0; i < n; ++i) p.Add(gp_Pnt(w * std::cos(2 * M_PI * i / n), w * std::sin(2 * M_PI * i / n), 0));
  p.Close();
  BRepOffsetAPI_ThruSections t(true, true);
  t.AddWire(p.Wire());
  t.AddVertex(BRepBuilderAPI_MakeVertex(gp_Pnt(x, y, h)));
  t.Build();
  return t.Shape();
}
static TopoDS_Shape fused(const TopoDS_Shape &a, const TopoDS_Shape &b) { return BRepAlgoAPI_Fuse(a, b).Shape(); }

static std::vector<Body> cornerBodies() {
  Makers ms;
  auto add = [&](const std::string &n, std::function<TopoDS_Shape()> f) { ms.push_back({n, f}); };
  gp_Dir X(1, 0, 0), Y(0, 1, 0);
  add("step", [] { return fused(box(0, 0, 0, 20, 20, 10), box(0, 0, 10, 10, 20, 8)); });
  add("boss", [] { return fused(box(0, 0, 0, 20, 20, 10), box(5, 6, 10, 8, 9, 7)); });
  add("boss_edge", [] { return fused(box(0, 0, 0, 20, 20, 10), box(0, 6, 10, 8, 9, 7)); });
  add("boss_corner", [] { return fused(box(0, 0, 0, 20, 20, 10), box(0, 0, 10, 8, 9, 7)); });
  add("pocket", [] { return cut(box(0, 0, 0, 20, 20, 14), box(5, 6, 5, 8, 9, 20)); });
  add("pocket_edge", [] { return cut(box(0, 0, 0, 20, 20, 14), box(-5, 6, 5, 13, 9, 20)); });
  add("corner_out", [] { return cut(box(0, 0, 0, 20, 20, 20), box(10, 11, 12, 20, 20, 20)); });
  add("pyramid3", [] { return pyramid(12, 14, 3); });
  add("pyramid4", [] { return pyramid(12, 14, 4); });
  add("pyramid5", [] { return pyramid(12, 14, 5, 1, 2); });
  add("slant", [] { return cut(box(0, 0, 0, 20, 20, 20), moved(box(-20, -20, 0, 60, 60, 30), 0, 0, 14, 0.3)); });
  add("skew_prism", [] { return prism({{0, 0, 0}, {18, 2, 0}, {22, 14, 0}, {9, 19, 0}, {-3, 12, 0}}, gp_Vec(3, -2, 13)); });
  for (double off : {0., 0.3, 0.9, -0.4})
    add("seam_" + std::to_string(off), [off] { return cut(cyl(0, 0, 0, 10, 20), box(-20, -20, 12, 40, 20 + off, 20)); });
  add("seam_boss", [] { return fused(cyl(0, 0, 0, 10, 20), box(6, -0.3, 5, 12, 5, 6)); });
  add("seam_wall", [] { return cut(cyl(0, 0, 0, 10, 20), box(4, -20, 6, 20, 19.6, 5)); });
  add("small_chamfer", [] { return chamfer(box(0, 0, 0, 20, 16, 12), 0.6, {1, 3}); });
  add("small_chamfers", [] { return chamfer(box(0, 0, 0, 20, 16, 12), 0.5, {1, 3, 5, 7}); });
  add("small_fillet", [] { return fillet(box(0, 0, 0, 20, 16, 12), 0.6, {1, 3}); });
  add("small_fillets", [] { return fillet(box(0, 0, 0, 20, 16, 12), 1.2, {1, 3, 5, 7}); });
  add("rounded_step", [] { return fillet(fused(box(0, 0, 0, 20, 20, 10), box(0, 0, 10, 10, 20, 8)), 0.8, {4}); });
  add("cone_foot", [] { return fused(box(-14, -14, -6, 28, 28, 6), pyramid(9, 11, 4)); });
  add("cylinder_foot", [] { return fused(box(-12, -12, -6, 24, 24, 6), cut(cyl(0, 0, 0, 7, 12), box(-20, -20, -1, 40, 17, 30))); });
  add("half_cylinder", [] { return cut(cyl(0, 0, 0, 9, 14), box(-20, -20, -1, 40, 20, 30)); });
  add("quarter", [] { return cut(cut(cyl(0, 0, 0, 9, 14), box(-20, -20, -1, 40, 20, 30)), box(-20, -20, -1, 20, 40, 30)); });
  add("ball_cut", [] { return cut(BRepPrimAPI_MakeSphere(10).Shape(), box(1, 2, 3, 20, 20, 20)); });
  add("cylinder_side", [=] { return cut(box(0, 0, 0, 20, 20, 20), cyl(-1, 20, 20, 9, 30, X)); });
  add("cylinder_both", [=] { return cut(cut(box(0, 0, 0, 20, 20, 20), cyl(-1, 20, 20, 9, 30, X)), cyl(20, -1, 20, 7, 30, Y)); });
  add("groove", [=] { return cut(box(0, 0, 0, 20, 20, 12), cyl(-1, 10, 12, 4, 30, X)); });
  add("nurbs_step", [] { return nurbs(fused(box(0, 0, 0, 20, 20, 10), box(0, 0, 10, 10, 20, 8))); });
  add("nurbs_wedge", [] { return nurbs(prism({{0, 0, 0}, {20, 0, 0}, {3, 12, 0}}, gp_Vec(1, 2, 15))); });
  add("curved_loft", [] { return loft({square(0, 8), square(7, 10, 0.2), square(14, 7)}, true, false); });
  for (int k = 0; k < 24; ++k)
    add("grid_" + std::to_string(k), [k] {
      // Boxes on a grid, put together and cut out of each other: corners of all kinds.
      oracle::Rng g(900 + k);
      auto u = [&](int n) { return double(g.next() % n); };
      TopoDS_Shape s = box(0, 0, 0, 18, 18, 18);
      for (int i = 0; i < 2 + k % 3; ++i) {
        double x = 3 * u(6) - 3, y = 3 * u(6) - 3, z = 3 * u(6), dx = 6 + 3 * u(4), dy = 6 + 3 * u(4), dz = 6 + 3 * u(4);
        TopoDS_Shape t = box(x, y, z, dx, dy, dz);
        if (k % 4 == 3) t = moved(t, 0, 0, 0, 0.1 * (1 + u(3)));
        s = u(2) == 0 && i ? fused(s, t) : cut(s, t);
      }
      return s;
    });
  return made(ms);
}

/// A body from random steps: boxes, wedges and cylinders on a grid of halves put to it and cut out of it, and small
/// chamfers and fillets. Its faces are often narrower than a fillet, and edges of fillets often meet its vertices.
static TopoDS_Shape randomBody(int k) {
  oracle::Rng g(7000 + k);
  auto n = [&](int a, int b) { return a + int(g.next() % (b - a + 1)); };
  auto half = [&](int a, int b) { return 0.5 * n(2 * a, 2 * b); };
  TopoDS_Shape s;
  switch (k % 6) {
    case 0: s = box(0, 0, 0, 14, 12, 10); break;
    case 1: s = prism({{0, 0, 0}, {14, 0, 0}, {14 + half(-3, 3), 9, 0}, {half(-2, 4), 12, 0}}, gp_Vec(half(-2, 2), 0, 11)); break;
    case 2: s = cyl(0, 0, 0, 8, 12); break;
    case 3: s = prism({{0, 0, 0}, {15, 0, 0}, {5, 11, 0}}, gp_Vec(0, 0, 10)); break;
    case 4: s = pyramid(11, 13, n(3, 5), half(-1, 1), 0); break;
    default: s = nurbs(box(0, 0, 0, 13, 13, 9));
  }
  for (int i = 0, steps = n(1, 3); i < steps; ++i) {
    int kind = n(0, 5);
    double x = half(-3, 12), y = half(-3, 10), z = half(-1, 10);
    if (kind == 0) s = fused(s, box(x, y, z, half(1, 8), half(1, 8), half(1, 8)));
    else if (kind == 1) s = cut(s, box(x, y, z, half(1, 9), half(1, 9), half(1, 9)));
    else if (kind == 2) s = cut(s, cyl(x, y, z, half(1, 5), 12, n(0, 1) ? gp_Dir(0, 0, 1) : gp_Dir(1, 0, 0)));
    else if (kind == 3) s = cut(s, moved(box(-20, -20, 0, 60, 60, 30), 0, 0, half(6, 10), 0.1 * n(-3, 3)));
    else {
      IMap es;
      TopExp::MapShapes(s, TopAbs_EDGE, es);
      TopoDS_Shape t;
      double r = 0.2 * n(1, 8);
      try {
        std::vector<int> at;
        for (int c = 0, nb = n(1, 3); c < nb; ++c) at.push_back(n(1, es.Extent()));
        t = kind == 4 ? chamfer(s, r, at) : fillet(s, r, at);
      } catch (const Standard_Failure &) {
      }
      if (!t.IsNull()) s = t;
    }
  }
  if (k % 11 == 7) s = nurbs(s);
  if (k % 5 == 4) s = withoutFaces(s, {n(1, 4)});
  return s;
}
/// A closed line with one corner, moved along a vector: its edges start and end at the same vertex.
static TopoDS_Shape drop(double a, double b, gp_Vec v, double x = 0, double y = 0) {
  NCollection_Array1<gp_Pnt> p(1, 4);
  p(1) = p(4) = gp_Pnt(x, y, 0);
  p(2) = gp_Pnt(x + a, y + b, 0);
  p(3) = gp_Pnt(x - a, y + b, 0);
  occ::handle<Geom_BezierCurve> c = new Geom_BezierCurve(p);
  return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c).Edge()).Wire()).Shape(), v).Shape();
}

/// A round body from random steps: pieces of spheres, cones, rings and cylinders with their poles and seams, and drops,
/// cut and put together like those of `randomBody`.
static TopoDS_Shape roundBody(int k) {
  oracle::Rng g(9000 + k);
  auto n = [&](int a, int b) { return a + int(g.next() % (b - a + 1)); };
  auto half = [&](int a, int b) { return 0.5 * n(2 * a, 2 * b); };
  auto turn = [&] { return n(0, 2) ? 0.4 * n(2, 14) : 2 * M_PI; };
  TopoDS_Shape s;
  switch (k % 8) {
    case 0: s = BRepPrimAPI_MakeSphere(gp::XOY(), 8, turn()).Shape(); break;
    case 1: s = BRepPrimAPI_MakeCone(gp::XOY(), 8, 0, 11, turn()).Shape(); break;
    case 2: s = BRepPrimAPI_MakeCone(gp::XOY(), 8, half(2, 6), 11, turn()).Shape(); break;
    case 3: s = BRepPrimAPI_MakeTorus(gp::XOY(), 9, 4, turn()).Shape(); break;
    case 4: s = BRepPrimAPI_MakeCylinder(gp::XOY(), 8, 11, turn()).Shape(); break;
    case 5: s = drop(half(8, 14), half(14, 20), gp_Vec(half(-2, 2), 0, 9)); break;
    case 6: s = cut(box(-10, -6, 0, 20, 22, 9), drop(half(8, 14), half(12, 18), gp_Vec(0, 0, 20))); break;
    default: s = BRepPrimAPI_MakeSphere(gp::XOY(), 9, -0.2 * n(0, 7), 0.2 * n(1, 7), turn()).Shape();
  }
  for (int i = 0, steps = n(0, 2); i < steps; ++i) {
    int kind = n(0, 5);
    double x = half(-9, 7), y = half(-9, 7), z = half(-7, 8);
    if (kind == 0) s = fused(s, box(x, y, z, half(1, 8), half(1, 8), half(1, 8)));
    else if (kind == 1) s = cut(s, box(x, y, z, half(1, 16), half(1, 16), half(1, 16)));
    else if (kind == 2) s = cut(s, cyl(x, y, z, half(1, 5), 14, n(0, 1) ? gp_Dir(0, 0, 1) : gp_Dir(1, 0, 0)));
    else if (kind == 3) s = cut(s, box(-20, -20, n(0, 1) ? half(1, 6) : -half(41, 46), 40, 40, 40));
    else if (kind == 4) s = cut(s, box(-20, 0, -20, 40, 20, 40));
    else {
      IMap es;
      TopExp::MapShapes(s, TopAbs_EDGE, es);
      try {
        TopoDS_Shape t = n(0, 1) ? chamfer(s, 0.2 * n(1, 7), {n(1, es.Extent())}) : fillet(s, 0.2 * n(1, 7), {n(1, es.Extent())});
        if (!t.IsNull()) s = t;
      } catch (const Standard_Failure &) {
      }
    }
  }
  if (k % 13 == 7) s = nurbs(s);
  return s;
}
static std::vector<Body> roundBodies(int nb) {
  Makers ms;
  for (int k = 0; k < nb; ++k) ms.push_back({"round_" + std::to_string(k), [k] { return roundBody(k); }});
  return made(ms);
}
static std::vector<Body> randomBodies(int nb) {
  Makers ms;
  for (int k = 0; k < nb; ++k) ms.push_back({"random_" + std::to_string(k), [k] { return randomBody(k); }});
  return made(ms);
}
}  // namespace cf
