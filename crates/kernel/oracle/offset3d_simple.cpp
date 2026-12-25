// BRepOffset_MakeSimpleOffset on the bodies of offset3d_common.hxx: the parallel shell ("solid":0) and, for bodies with
// a free border, the solid between both ("solid":1). "err": the status, or "x" for an exception; "safe": GetSafeOffset
// for a tolerance of 0.1; "shape": the text of the result; "gen", "mod": for each subshape of the body its place in the
// result, by Generated and Modified. "nd": PerformBySimple and MakeThickSolidBySimple of BRepOffsetAPI have a result.
#include "offset3d_common.hxx"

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

/// More bodies with a free border.
static std::vector<Body> open() {
  std::vector<std::pair<const char *, TopoDS_Shape>> l = {
      {"open_fillet", withoutFaces(fillet(box(0, 0, 0, 10, 20, 30), 2, {1, 2}), {3, 4})},
      {"open_loft", loft({circle(0, 5), circle(6, 8), circle(12, 4, 1)}, false, false)},
      {"open_loft_square", loft({square(0, 5), square(6, 8, 0.3), square(12, 4)}, false, false)},
      {"cylinder_side", withoutFaces(cyl(0, 0, 0, 5, 12), {2, 3})},
      {"half_cylinder_side", withoutFaces(BRepPrimAPI_MakeCylinder(5, 12, M_PI).Shape(), {2, 3, 4, 5})},
      {"cone_side", withoutFaces(BRepPrimAPI_MakeCone(6, 2, 9).Shape(), {2, 3})},
      {"sphere_cap", withoutFaces(BRepPrimAPI_MakeSphere(7, 0.3, M_PI / 2).Shape(), {2})},
      {"sphere_patch", BRepBuilderAPI_MakeFace(gp_Sphere(gp_Ax3(), 7), 0.2, 1.4, -0.5, 0.8).Face()},
      {"torus_patch", moved(BRepBuilderAPI_MakeFace(gp_Torus(gp_Ax3(), 10, 3), 0.2, 1.4, -0.5, 0.8).Face(), 1, 2, 3, 0.4)},
      {"nurbs_patch", nurbs(BRepBuilderAPI_MakeFace(gp_Torus(gp_Ax3(), 10, 3), 0.2, 1.4, -0.5, 0.8).Face())},
      {"ring", BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeFace(circle(0, 8), true).Face(), TopoDS::Wire(circle(0, 3).Reversed())).Shape()},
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

int main() {
  oracle::Out out;
  out.begin("offset3d_simple");
  std::vector<Body> all = bodies();
  for (auto &b : open()) all.push_back(b);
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
}
