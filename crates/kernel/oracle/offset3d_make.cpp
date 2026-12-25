// BRepOffset_MakeOffset on the bodies of offset3d_common.hxx. A run: offset "o", join "j" (0 arc, 1 tangent, 2
// intersection), "i": all faces with each other, "t": thickening, "r": edges inside faces are removed, "c": the closing
// faces, "f": [face, offset] of a face with an offset of its own. "e": the error, "x" for an exception. When it is done:
// "s": the text of the result, "m": what does not depend on the order of the faces (numbers of solids, shells, faces,
// edges, vertices, closed shells; whether it is valid; volume, area; for each face type, area, centre, sorted), "g",
// "h": for each subshape of the body the shapes by Generated and Modified, as places in the result, sorted, "d":
// IsDeleted; "x" for an exception. "other": the same for
// runs with other addresses in memory, when something comes out different. With an argument only the bodies that have it
// in their name.
#include "offset3d_common.hxx"

#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepOffset_MakeOffset.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Line.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <GProp_GProps.hxx>
#include <algorithm>
#include <cstring>

using namespace o3;
using oracle::num;

struct Run {
  double o;
  int j, i, t, r;
  std::vector<int> c;
  std::vector<std::pair<int, double>> f;
};

static int count(const TopoDS_Shape &s, TopAbs_ShapeEnum t) {
  IMap m;
  TopExp::MapShapes(s, t, m);
  return m.Extent();
}

static std::string measure(const TopoDS_Shape &s) {
  std::string o = "[";
  for (auto t : {TopAbs_SOLID, TopAbs_SHELL, TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX}) o += std::to_string(count(s, t)) + ",";
  int closed = 0;
  for (TopExp_Explorer x(s, TopAbs_SHELL); x.More(); x.Next()) closed += x.Current().Closed();
  o += std::to_string(closed) + "," + std::to_string(int(BRepCheck_Analyzer(s).IsValid()));
  GProp_GProps v, a;
  BRepGProp::VolumeProperties(s, v);
  BRepGProp::SurfaceProperties(s, a);
  o += "," + num(v.Mass()) + "," + num(a.Mass());
  std::vector<std::vector<double>> fs;
  for (TopExp_Explorer x(s, TopAbs_FACE); x.More(); x.Next()) {
    GProp_GProps p;
    BRepGProp::SurfaceProperties(x.Current(), p);
    gp_Pnt c = p.CentreOfMass();
    fs.push_back({double(BRepAdaptor_Surface(TopoDS::Face(x.Current()), false).GetType()), p.Mass(), c.X(), c.Y(), c.Z()});
  }
  std::sort(fs.begin(), fs.end());
  for (auto &f : fs) o += "," + oracle::arr(f);
  return o + "]";
}

static std::string history(const Index &from, const Index &to, std::function<const List &(const TopoDS_Shape &)> f) {
  std::string o = "[";
  for (int i = 1; i <= from.m.Extent(); ++i) {
    std::vector<int> v;
    for (List::Iterator it(f(from.m(i))); it.More(); it.Next()) v.push_back(to.of(it.Value()));
    std::sort(v.begin(), v.end());
    o += (i > 1 ? "," : "") + iarr(v);
  }
  return o + "]";
}

/// Maps of OCCT are walked in the order of the addresses of the shapes: other blocks taken before give other addresses.
static void otherAddresses(int variant) {
  oracle::Rng g(variant);
  std::vector<void *> p;
  for (int i = 0; i < 3000 * variant; ++i) p.push_back(std::malloc(16 + g.next() % 700));
  for (size_t i = 0; i < p.size(); ++i)
    if (g.next() % 3) std::free(p[i]);
}

static std::string run(const std::string &t, const Run &r, int variant) {
  std::string o = "\"o\":" + num(r.o) + ",\"j\":" + std::to_string(r.j) + ",\"i\":" + std::to_string(r.i) + ",\"t\":" + std::to_string(r.t) + ",\"r\":" + std::to_string(r.r) + ",\"c\":" + iarr(r.c) + ",\"f\":[";
  for (auto &f : r.f) o += (&f == &r.f[0] ? "[" : ",[") + std::to_string(f.first) + "," + num(f.second) + "]";
  o += "]";
  std::string body = apart([&]() -> std::string {
    alarm(20);
    otherAddresses(variant);
    TopoDS_Shape s = fromText(t);
    try {
      IMap fs;
      TopExp::MapShapes(s, TopAbs_FACE, fs);
      BRepOffset_MakeOffset m;
      m.Initialize(s, r.o, 1e-3, BRepOffset_Skin, r.i, false, GeomAbs_JoinType(r.j), r.t, r.r);
      for (int c : r.c) m.AddFace(TopoDS::Face(fs(c)));
      for (auto &f : r.f) m.SetOffsetOnFace(TopoDS::Face(fs(f.first)), f.second);
      if (r.c.empty()) m.MakeOffsetShape(); else m.MakeThickSolid();
      std::string o = "\"e\":" + std::to_string(int(m.Error())) + ",\"n\":" + std::to_string(int(m.IsDone()));
      if (!m.IsDone()) return o;
      auto add = [&](const char *key, std::function<std::string()> f) {
        o += std::string(",\"") + key + "\":";
        try {
          o += f();
        } catch (const Standard_Failure &) {
          o += "\"x\"";
        }
      };
      Index from(s), to(m.Shape());
      add("s", [&] { return jstr(text(m.Shape())); });
      add("m", [&] { return measure(m.Shape()); });
      add("g", [&] { return history(from, to, [&](const TopoDS_Shape &x) -> const List & { return m.Generated(x); }); });
      add("h", [&] { return history(from, to, [&](const TopoDS_Shape &x) -> const List & { return m.Modified(x); }); });
      add("d", [&] {
        std::vector<int> d;
        for (int i = 1; i <= from.m.Extent(); ++i) d.push_back(m.IsDeleted(from.m(i)));
        return iarr(d);
      });
      return o;
    } catch (const Standard_Failure &) {
      return "\"e\":\"x\"";
    }
  });
  return "{" + o + "," + (body == "\"crash\"" ? "\"e\":\"crash\"" : body) + "}";
}

/// A B-spline surface with 1 x 1 or 2 x 1 spans of degree 1 or 2.
static TopoDS_Face patch(const std::vector<gp_Pnt> &p, int nu, int nv, int du, int dv, const std::vector<int> &mu) {
  NCollection_Array2<gp_Pnt> a(1, nu, 1, nv);
  for (int i = 0; i < nu; ++i)
    for (int j = 0; j < nv; ++j) a(i + 1, j + 1) = p[i * nv + j];
  NCollection_Array1<double> ku(1, int(mu.size())), kv(1, 2);
  NCollection_Array1<int> m(1, int(mu.size())), n(1, 2);
  for (size_t i = 0; i < mu.size(); ++i) ku(int(i) + 1) = double(i), m(int(i) + 1) = mu[i];
  kv(1) = 0, kv(2) = 1, n(1) = n(2) = dv + 1;
  return BRepBuilderAPI_MakeFace(new Geom_BSplineSurface(a, ku, kv, m, n, du, dv), 1e-7).Face();
}
static TopoDS_Shape sewn(const std::vector<TopoDS_Shape> &l) {
  BRepBuilderAPI_Sewing s(1e-6);
  for (auto &x : l) s.Add(x);
  s.Perform();
  return s.SewedShape();
}
static TopoDS_Shape together(const std::vector<TopoDS_Shape> &l) {
  List m;
  for (auto &x : l) m.Append(x);
  return compound(m);
}
/// A surface of revolution that is flat: a seam, and with `r0` = 0 an edge without length.
static TopoDS_Face flat(double r0) {
  occ::handle<Geom_Curve> c = new Geom_TrimmedCurve(new Geom_Line(gp_Pnt(0, 0, 2), gp_Dir(1, 0, 0)), r0, 8);
  return BRepBuilderAPI_MakeFace(new Geom_SurfaceOfRevolution(c, gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))), 1e-7).Face();
}
/// An open box with a chamfer of `d`, whose short edges have the tolerance `tol`.
static TopoDS_Shape shortEdges(double d, double tol) {
  TopoDS_Shape s = withoutFaces(prism({{0, 0, 0}, {10, 0, 0}, {10, 10 - d, 0}, {10 - d, 10, 0}, {0, 10, 0}}, gp_Vec(0, 0, 6)), {6, 7});
  for (TopExp_Explorer x(s, TopAbs_EDGE); x.More(); x.Next()) {
    GProp_GProps p;
    BRepGProp::LinearProperties(x.Current(), p);
    if (p.Mass() < 1) BRep_Builder().UpdateEdge(TopoDS::Edge(x.Current()), tol);
  }
  return s;
}
/// Bodies for what the others do not reach: errors, voids, flat faces, short edges.
static std::vector<Body> special() {
  auto hollow = [](double a) { return cut(box(0, 0, 0, 20, 20, 20), box(10 - a, 10 - a, 10 - a, 2 * a, 2 * a, 2 * a)); };
  std::vector<std::pair<const char *, TopoDS_Shape>> l = {
      {"x_void", hollow(5)},
      {"x_void_small", hollow(0.8)},
      {"x_void_sphere", cut(box(0, 0, 0, 20, 20, 20), BRepPrimAPI_MakeSphere(gp_Pnt(10, 10, 10), 0.8).Shape())},
      {"x_two_voids", cut(hollow(1.5), box(2, 2, 2, 1.5, 1.5, 1.5))},
      {"x_apart", together({box(0, 0, 0, 5, 5, 5), box(9, 0, 0, 5, 5, 5)})},
      {"x_c0", patch({{0, 0, 0}, {0, 10, 0}, {5, 0, 3}, {5, 10, 3}, {10, 0, 0}, {10, 10, 0}}, 3, 2, 1, 1, {2, 1, 2})},
      {"x_no_normal", patch({{0, 0, 0}, {5, 0, 0}, {10, 0, 0}, {10, 10, 2}}, 2, 2, 1, 1, {2, 2})},
      {"x_mixed", sewn({patch({{0, 0, 0}, {0, -10, 1}, {10, 0, 0}, {10, -10, 0.5}}, 2, 2, 1, 1, {2, 2}), patch({{0, 0, 0}, {0, 10, -4}, {10, 0, 0}, {10, 10, 4}}, 2, 2, 1, 1, {2, 2})})},
      {"x_flat_ring", flat(3)},
      {"x_flat_disk", flat(0)},
      {"x_flat_cup", sewn({flat(0), BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(), 8), 0, 2 * M_PI, 2, 9).Face()})},
      {"x_short_edges", shortEdges(2e-3, 1e-3)},
      {"x_short_edges_2", shortEdges(2e-2, 1e-2)},
      {"x_cone_in_box", cut(box(-10, -10, 0, 20, 20, 12), BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, 13), gp_Dir(0, 0, -1)), 6, 0, 9).Shape())},
      {"x_cone_on_box", fuse(box(-10, -10, 0, 20, 20, 5), BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, 5), gp_Dir(0, 0, 1)), 6, 0, 9).Shape())},
      {"x_half_cone", BRepPrimAPI_MakeCone(6, 0, 9, M_PI).Shape()},
      {"x_quarter_cone", BRepPrimAPI_MakeCone(6, 0, 9, M_PI / 2).Shape()},
      {"x_pyramid", loft({square(0, 6), square(9, 0.001)}, true, true)},
  };
  std::vector<Body> r;
  for (auto &m : l) {
    Body b;
    b.name = m.first;
    b.s = roundTrip(m.second, b.text);
    r.push_back(b);
  }
  return r;
}

/// All runs of a body. "other": what OCCT gives with other addresses.
static std::string caseOf(const std::string &name, const std::string &t, const std::vector<Run> &rs) {
  std::string runs;
  for (auto &r : rs) {
    std::string first = run(t, r, 0), others;
    for (int variant = 1; variant < 4; ++variant) {
      std::string v = run(t, r, variant);
      if (v != first && others.find(v) == std::string::npos) others += (others.empty() ? "" : ",") + v;
    }
    first.pop_back();
    runs += (runs.empty() ? "" : ",\n") + first + ",\"other\":[" + others + "]}";
  }
  return "{\"name\":" + oracle::str(name) + ",\"in\":" + jstr(t) + ",\"runs\":[" + runs + "]}";
}

int main(int argc, char **argv) {
  oracle::Out out;
  out.begin("offset3d_make");
  std::vector<Body> all = bodies();
  for (auto &b : openBodies()) all.push_back(b);
  for (auto &b : special()) all.push_back(b);
  for (auto &b : all) {
    if (argc > 1 && !std::strstr(b.name.c_str(), argv[1])) continue;
    int nf = count(b.s, TopAbs_FACE);
    bool open = count(b.s, TopAbs_SOLID) == 0;
    std::vector<Run> rs;
    if (b.name[0] == 'x') {
      rs.push_back({0.0, 0, 0, 0, 0, {}, {}});
      rs.push_back({0.0, 0, 0, 0, 0, {}, {{1, 1.0}}});
    }
    for (double o : {1.0, -1.0}) {
      for (int j : {0, 2}) {
        rs.push_back({o, j, 0, 0, 0, {}, {}});
        rs.push_back({o, j, 0, 0, 0, {nf}, {}});
        rs.push_back({o, j, 0, 0, 0, {1}, {}});
        if (open) rs.push_back({o, j, 0, 1, 0, {}, {}});
      }
      rs.push_back({o, 2, 1, 0, 0, {}, {}});
      rs.push_back({o, 2, 1, 0, 0, {nf}, {}});
      rs.push_back({o, 0, 1, 0, 0, {}, {}});
      rs.push_back({o, 2, 0, 0, 1, {}, {}});
      rs.push_back({o, 1, 0, 0, 0, {}, {}});
      if (nf > 2) rs.push_back({o, 2, 0, 0, 0, {nf}, {{1, 2 * o}}});
      if (nf > 2) rs.push_back({o, 0, 0, 0, 0, {}, {{2, 2 * o}}});
    }
    out.case_(caseOf(b.name, b.text, rs));
  }
  out.end();
}
