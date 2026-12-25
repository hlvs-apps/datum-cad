// BRepOffset_MakeOffset with the join by intersection and all faces intersected with each other, on bodies of plane
// faces: that is where BRepOffset_MakeOffset_1.cxx cuts the enlarged faces and rebuilds the invalid ones. The offsets
// are large enough that faces, edges and holes vanish. Written like offset3d_make. With an argument only the bodies that
// have it in their name.
#define main offset3d_make_main
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#include "offset3d_make.cpp"
#pragma GCC diagnostic pop
#undef main

#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepLib.hxx>

using oracle::Rng;

/// A polygon round the origin with corners at random distances, so that some of them point inwards.
static std::vector<gp_Pnt> star(Rng &r, int n, double lo, double hi) {
  std::vector<gp_Pnt> p;
  for (int i = 0; i < n; ++i) {
    double a = 2 * M_PI * (i + r.uniform(-0.3, 0.3)) / n, d = r.uniform(lo, hi);
    p.push_back(gp_Pnt(d * std::cos(a), d * std::sin(a), 0));
  }
  return p;
}
static TopoDS_Shape rotated(const TopoDS_Shape &s, const gp_Dir &d, double a) {
  gp_Trsf t;
  t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), d), a);
  return BRepBuilderAPI_Transform(s, t, true).Shape();
}
/// A pyramid, or its lower part, over a polygon.
static TopoDS_Shape pyramid(const std::vector<gp_Pnt> &p, const gp_Pnt &top, double part) {
  BRepBuilderAPI_Sewing sew(1e-6);
  sew.Add(polygon(p));
  int n = int(p.size());
  std::vector<gp_Pnt> q;
  for (auto &x : p) q.push_back(x.Translated(gp_Vec(x, top) * part));
  for (int i = 0; i < n; ++i) {
    if (part == 1) sew.Add(polygon({p[i], p[(i + 1) % n], top}));
    else sew.Add(polygon({p[i], p[(i + 1) % n], q[(i + 1) % n], q[i]}));
  }
  if (part != 1) sew.Add(polygon(q));
  sew.Perform();
  TopoDS_Solid s = BRepBuilderAPI_MakeSolid(TopoDS::Shell(TopExp_Explorer(sew.SewedShape(), TopAbs_SHELL).Current())).Solid();
  BRepLib::OrientClosedSolid(s);
  return s;
}
static TopoDS_Shape randomBox(Rng &r) {
  return box(std::floor(r.uniform(-8, 4)), std::floor(r.uniform(-8, 4)), std::floor(r.uniform(-8, 4)), std::ceil(r.uniform(2, 12)), std::ceil(r.uniform(2, 12)), std::ceil(r.uniform(2, 12)));
}
/// A box cut by planes of random directions.
static TopoDS_Shape gem(Rng &r, int n) {
  TopoDS_Shape s = box(-10, -10, -10, 20, 20, 20);
  for (int i = 0; i < n; ++i) {
    gp_Dir d(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(-1, 1));
    double k = r.uniform(5, 11);
    gp_Trsf t;
    t.SetTransformation(gp_Ax3(gp_Pnt(d.X() * k, d.Y() * k, d.Z() * k), d), gp_Ax3());
    s = cut(s, BRepBuilderAPI_Transform(box(-50, -50, 0, 100, 100, 100), t, true).Shape());
  }
  return s;
}

static std::vector<std::pair<std::string, std::function<TopoDS_Shape()>>> planar() {
  std::vector<std::pair<std::string, std::function<TopoDS_Shape()>>> v;
  for (auto &m : makers())
    for (const char *n : {"box", "box_moved", "box_reversed", "l_prism", "u_prism", "wedge", "box_chamfer", "box_nurbs", "tangent_plates", "box_open", "l_open", "single_face"})
      if (std::string(m.first) == n) v.push_back({m.first, m.second});
  v.push_back({"frame", [] { return cut(box(0, 0, 0, 20, 20, 10), box(6, 6, -1, 8, 8, 12)); }});
  v.push_back({"thin_frame", [] { return cut(box(0, 0, 0, 20, 20, 10), box(1.5, 6, -1, 17, 8, 12)); }});
  v.push_back({"pocket", [] { return cut(box(0, 0, 0, 20, 20, 10), box(6, 6, 4, 8, 8, 12)); }});
  v.push_back({"tee", [] { return fuse(box(0, 0, 0, 30, 5, 10), box(12, 0, 0, 5, 20, 10)); }});
  v.push_back({"plus", [] { return fuse(fuse(box(-10, -2, -2, 20, 4, 4), box(-2, -10, -2, 4, 20, 4)), box(-2, -2, -10, 4, 4, 20)); }});
  v.push_back({"steps", [] { return fuse(fuse(box(0, 0, 0, 30, 10, 3), box(10, 0, 0, 20, 10, 6)), box(20, 0, 0, 10, 10, 9)); }});
  v.push_back({"comb", [] {
    return prism({{0, 0, 0}, {40, 0, 0}, {40, 12, 0}, {36, 12, 0}, {36, 4, 0}, {30, 4, 0}, {30, 12, 0}, {29, 12, 0}, {29, 4, 0}, {20, 4, 0}, {20, 12, 0}, {15, 12, 0}, {15, 4, 0}, {13, 4, 0}, {13, 12, 0}, {0, 12, 0}}, gp_Vec(0, 0, 6));
  }});
  v.push_back({"corner_cut", [] { return cut(box(0, 0, 0, 20, 20, 20), box(12, 12, 12, 10, 10, 10)); }});
  v.push_back({"corner_out", [] { return fuse(box(0, 0, 0, 20, 20, 5), box(0, 0, 0, 8, 8, 15)); }});
  v.push_back({"room", [] { return cut(cut(box(0, 0, 0, 30, 20, 10), box(2, 2, 2, 12, 16, 12)), box(16, 2, 2, 12, 16, 12)); }});
  v.push_back({"ridge", [] { return prism({{0, 0, 0}, {20, 0, 0}, {20, 6, 0}, {11, 6, 0}, {10, 9, 0}, {9, 6, 0}, {0, 6, 0}}, gp_Vec(0, 0, 12)); }});
  v.push_back({"groove", [] { return prism({{0, 0, 0}, {20, 0, 0}, {20, 10, 0}, {12, 10, 0}, {10, 3, 0}, {8, 10, 0}, {0, 10, 0}}, gp_Vec(0, 0, 12)); }});
  v.push_back({"bevel_notch", [] { return cut(box(0, 0, 0, 20, 20, 10), rotated(box(-5, -5, -20, 10, 10, 40), gp_Dir(1, 1, 0), 0.6)); }});
  for (int n : {3, 4, 5, 6}) {
    v.push_back({"pyramid_" + std::to_string(n), [n] { Rng r(70 + n); return pyramid(star(r, n, 9, 11), gp_Pnt(1, 0.5, 9), 1); }});
    v.push_back({"pyramid_star_" + std::to_string(n), [n] { Rng r(80 + n); return pyramid(star(r, n + 1, 4, 12), gp_Pnt(0, 0, 8), 1); }});
    v.push_back({"frustum_" + std::to_string(n), [n] { Rng r(90 + n); return pyramid(star(r, n, 9, 11), gp_Pnt(0, 0, 20), 0.4); }});
  }
  for (int i = 0; i < 24; ++i)
    v.push_back({"star_" + std::to_string(i), [i] {
      Rng r(1000 + i);
      auto p = star(r, 4 + i % 7, 4, 14);
      return prism(p, gp_Vec(r.uniform(-3, 3), r.uniform(-3, 3), r.uniform(5, 15)));
    }});
  for (int i = 0; i < 30; ++i)
    v.push_back({"boxes_" + std::to_string(i), [i] {
      Rng r(2000 + i);
      TopoDS_Shape s = randomBox(r);
      for (int k = 0; k < 1 + i % 3; ++k) {
        TopoDS_Shape b = randomBox(r);
        s = i % 5 < 3 ? BRepAlgoAPI_Fuse(s, b).Shape() : cut(s, b);
        if (i % 2) { ShapeUpgrade_UnifySameDomain u(s); u.Build(); s = u.Shape(); }
      }
      return s;
    }});
  for (int i = 0; i < 16; ++i)
    v.push_back({"gem_" + std::to_string(i), [i] { Rng r(3000 + i); return gem(r, 1 + i % 5); }});
  for (int i = 0; i < 16; ++i)
    v.push_back({"turned_" + std::to_string(i), [i] {
      Rng r(4000 + i);
      TopoDS_Shape b = rotated(box(-4, -4, -4, 8, 8, r.uniform(4, 14)), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), 1), r.uniform(0.2, 1.3));
      TopoDS_Shape a = box(-6, -6, -6, 12, 12, 7);
      return i % 2 ? cut(a, b) : fuse(a, b);
    }});
  return v;
}

int main(int argc, char **argv) {
  oracle::Out out;
  out.begin("offset3d_splits");
  for (auto &m : planar()) {
    if (argc > 1 && !std::strstr(m.first.c_str(), argv[1])) continue;
    std::string in;
    TopoDS_Shape s;
    try {
      s = roundTrip(m.second(), in);
    } catch (const Standard_Failure &) {
      continue;
    }
    int nf = count(s, TopAbs_FACE);
    if (nf == 0) continue;
    std::vector<Run> rs;
    for (double o : {0.25, 1.0, 3.0, -0.25, -1.0, -3.0}) {
      rs.push_back({o, 2, 1, 0, 0, {}, {}});
      rs.push_back({o, 2, 1, 0, 0, {nf}, {}});
    }
    for (double o : {1.0, -1.0}) {
      rs.push_back({o, 2, 1, 0, 1, {}, {}});
      if (nf > 2) rs.push_back({o, 2, 1, 0, 0, {1, 2}, {}});
      if (nf > 2) rs.push_back({o, 2, 1, 0, 0, {}, {{1, 2 * o}}});
    }
    std::string runs;
    for (auto &r : rs) runs += (runs.empty() ? "" : ",\n") + run(fromText(in), r);
    out.case_("{\"name\":" + oracle::str(m.first) + ",\"in\":" + jstr(in) + ",\"runs\":[" + runs + "]}");
  }
  out.end();
}
