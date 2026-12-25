// BRepOffset_MakeSimpleOffset on the bodies of offset3d_common.hxx: the parallel shell ("solid":0) and, for bodies with
// a free border, the solid between both ("solid":1). "err": the status, or "x" for an exception; "safe": GetSafeOffset
// for a tolerance of 0.1; "shape": the text of the result; "gen", "mod": for each subshape of the body its place in the
// result, by Generated and Modified. "nd": PerformBySimple and MakeThickSolidBySimple of BRepOffsetAPI have a result.
// With the argument "sheets" on random sheets: B-spline faces through a net of poles as datum makes them, parts of them,
// two that are sewn, faces with a spline or a hole for a border, and bodies whose edges are all rounded, without a face.
#include "offset3d_common.hxx"

#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffset_MakeSimpleOffset.hxx>

using namespace o3;
using oracle::num;

static std::string run(const TopoDS_Shape &s, double off, bool solid) {
  BRepOffset_MakeSimpleOffset m(s, off);
  m.SetBuildSolidFlag(solid);
  std::string o = "\"off\":" + num(off) + ",\"solid\":" + std::to_string(int(solid));
  try {
    o += ",\"safe\":" + num(m.GetSafeOffset(0.1));
    m.Perform();
  } catch (const Standard_Failure &) {
    return o + ",\"err\":\"x\"";
  }
  o += ",\"err\":" + std::to_string(int(m.GetError()));
  if (!m.IsDone()) return o;
  o += ",\"shape\":" + jstr(text(m.GetResultShape()));
  Index from(s), to(m.GetResultShape());
  std::vector<int> gen, mod;
  for (int i = 1; i <= from.m.Extent(); ++i) {
    gen.push_back(to.of(m.Generated(from.m(i))));
    mod.push_back(to.of(m.Modified(from.m(i))));
  }
  o += ",\"gen\":" + iarr(gen) + ",\"mod\":" + iarr(mod);
  BRepOffsetAPI_MakeThickSolid t;
  BRepOffsetAPI_MakeOffsetShape p;
  if (solid) t.MakeThickSolidBySimple(s, off); else p.PerformBySimple(s, off);
  return o + ",\"nd\":" + std::to_string(int(solid ? t.IsDone() : p.IsDone()));
}

/// A face on a B-spline surface of degree 3, or less for fewer poles; the pole of column `u` and row `v` by `f`.
static TopoDS_Shape net(int nu, int nv, const std::function<gp_Pnt(int, int)> &f, int part) {
  NCollection_Array2<gp_Pnt> p(1, nu, 1, nv);
  for (int u = 1; u <= nu; ++u)
    for (int v = 1; v <= nv; ++v) p(u, v) = f(u - 1, v - 1);
  int d[2] = {std::min(3, nu - 1), std::min(3, nv - 1)}, n[2] = {nu, nv};
  NCollection_Array1<double> k[2] = {NCollection_Array1<double>(1, nu - d[0] + 1), NCollection_Array1<double>(1, nv - d[1] + 1)};
  NCollection_Array1<int> m[2] = {NCollection_Array1<int>(1, nu - d[0] + 1), NCollection_Array1<int>(1, nv - d[1] + 1)};
  for (int w = 0; w < 2; ++w)
    for (int i = 1, last = n[w] - d[w] + 1; i <= last; ++i) {
      k[w](i) = double(i - 1) / (last - 1);
      m[w](i) = i == 1 || i == last ? d[w] + 1 : 1;
    }
  occ::handle<Geom_Surface> s = new Geom_BSplineSurface(p, k[0], k[1], m[0], m[1], d[0], d[1]);
  if (part) return BRepBuilderAPI_MakeFace(s, 0.2, 0.7, 0.1, 0.65, 1e-7).Face();
  return BRepBuilderAPI_MakeFace(s, 1e-7).Face();
}
static TopoDS_Shape sheet(oracle::Rng &r, int kind) {
  int nu = 2 + int(r.next() % 7), nv = 2 + int(r.next() % 7);
  double w = r.uniform(5, 40), l = r.uniform(5, 40), h = r.uniform(0.5, 8);
  std::vector<double> z(200);
  for (double &x : z) x = r.uniform(-h, h);
  auto wave = [&](int u, int v) { return gp_Pnt(w * u / (nu - 1), l * v / (nv - 1), z[u * 16 + v]); };
  switch (kind) {
  case 0: return net(nu, nv, wave, 0);
  case 1: return net(nu, nv, wave, 1);
  case 2: {  // bent round an axis, a part of it twisted
    double a = r.uniform(0.5, 5), q = r.uniform(8, 20), t = r.uniform(0, 0.1);
    return net(nu + 3, nv, [&](int u, int v) { double x = a * u / (nu + 2) + t * v; return gp_Pnt(q * std::cos(x), q * std::sin(x), l * v / (nv - 1)); }, 0);
  }
  case 3: {  // two nets with one row in common
    TopoDS_Shape a = net(nu, nv, wave, 0), b = net(nu, nv, [&](int u, int v) { gp_Pnt p = wave(u, v); return v == 0 ? p : gp_Pnt(p.X(), -p.Y(), z[190 - u * 16 - v > 0 ? 190 - u * 16 - v : 0]); }, 0);
    BRepBuilderAPI_Sewing s(1e-6);
    s.Add(a);
    s.Add(b);
    s.Perform();
    return s.SewedShape();
  }
  case 4: {  // plane, with holes
    TopoDS_Shape s = cut(cyl(0, 0, 0, w, 5), cyl(w / 4, 0, -1, w / 3, 10));
    if (r.next() % 2) s = cut(s, box(-w / 2, -w / 4, -1, w / 4, w / 3, 10));
    s = moved(s, 1, 2, 3, r.next() % 2 ? 0.4 : 0);
    IMap m;
    TopExp::MapShapes(s, TopAbs_FACE, m);
    return m(1 + int(r.next() % m.Extent()));
  }
  case 5: {
    TopoDS_Shape s = filletAll(r.next() % 2 ? box(0, 0, 0, w, l, 12) : cyl(0, 0, 0, w, 12), r.uniform(0.5, 2.4));
    return withoutFaces(s, {1 + int(r.next() % 3)});
  }
  default: {  // a piece of a sphere, ring, cone or cylinder that a tool has cut out
    TopoDS_Shape s = kind == 6 ? BRepPrimAPI_MakeSphere(w).Shape() : kind == 7 ? BRepPrimAPI_MakeTorus(w + 5, 4).Shape() : r.next() % 2 ? BRepPrimAPI_MakeCone(w, w / 2, l).Shape() : cyl(0, 0, 0, w, l);
    s = BRepAlgoAPI_Common(s, moved(box(0, -w / 2, 1, w * 3, w * 0.8, l), 0, 0, 0, r.uniform(-0.3, 0.3))).Shape();
    IMap m;
    TopExp::MapShapes(s, TopAbs_FACE, m);
    return m.Extent() ? m(1 + int(r.next() % m.Extent())) : TopoDS_Shape();
  }
  }
}

int main(int argc, char **argv) {
  oracle::Out out;
  bool sheets = argc > 1 && std::string(argv[1]) == "sheets";
  out.begin(sheets ? "offset3d_sheets" : "offset3d_simple");
  std::vector<Body> all;
  if (sheets) {
    for (int i = 0; i < 270; ++i) {
      oracle::Rng r(500 + i);
      Body b;
      b.name = "s" + std::to_string(i);
      try {
        TopoDS_Shape s = sheet(r, i % 9);
        if (s.IsNull() || !BRepCheck_Analyzer(s).IsValid()) continue;
        b.s = roundTrip(s, b.text);
      } catch (const Standard_Failure &) {
        continue;
      }
      all.push_back(b);
    }
  } else {
    all = bodies();
    for (auto &b : openBodies()) all.push_back(b);
  }
  for (auto &b : all) {
    IMap m;
    TopExp::MapShapes(b.s, TopAbs_SOLID, m);
    std::string runs;
    for (int solid = 0; solid < (m.Extent() == 0 ? 2 : 1); ++solid)
      for (double off : {0.5, -0.5, 1e-3, 2.5}) {
        // Each time from the text: a run changes the edges of the body.
        TopoDS_Shape s = fromText(b.text);
        runs += (runs.empty() ? "" : ",") + apart([&] { return "{" + run(s, off, solid) + "}"; });
      }
    out.case_("{\"name\":" + oracle::str(b.name) + ",\"in\":" + jstr(b.text) + ",\"runs\":[" + runs + "]}");
  }
  out.end();
  return 0;
}
