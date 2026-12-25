// BOPAlgo_MakerVolume on random sets of faces, edges, vertices, wires, shells and solids. "in": the text of a compound
// with the arguments. "runs": for each choice of [intersect, avoid internal shapes, fuzzy value]: "e", "w": whether
// there are errors and warnings; "s": the text of the result; "f": the number of faces the solids were built from; "h",
// "g", "d": for each subshape of the arguments Modified and Generated as places in the result (4 * place +
// orientation, -2 when it is not there), and IsDeleted. "other": the same with other addresses in memory, when
// something comes out different. "x": an exception. An argument is the number of cases (11 for
// goldens/bop_maker_volume_small.json).
#include "offset3d_common.hxx"

#include <BOPAlgo_MakerVolume.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <algorithm>

using namespace o3;
using oracle::num;
using oracle::Rng;

/// Other blocks taken before give other addresses, in the order of which OCCT walks its maps.
static void otherAddresses(int variant) {
  Rng g(variant);
  std::vector<void *> p;
  for (int i = 0; i < 3000 * variant; ++i) p.push_back(std::malloc(16 + g.next() % 700));
  for (size_t i = 0; i < p.size(); ++i)
    if (g.next() % 3) std::free(p[i]);
}

static std::string run(const std::string &t, bool intersect, bool avoid, double fuzz, int variant) {
  return apart([&]() -> std::string {
    alarm(20);
    otherAddresses(variant);
    TopoDS_Shape c = fromText(t);
    try {
      BOPAlgo_MakerVolume m;
      List l;
      for (TopoDS_Iterator it(c); it.More(); it.Next()) l.Append(it.Value());
      m.SetArguments(l);
      m.SetIntersect(intersect);
      m.SetAvoidInternalShapes(avoid);
      m.SetFuzzyValue(fuzz);
      m.Perform();
      std::string o = "{\"e\":" + std::to_string(int(m.HasErrors())) + ",\"w\":" + std::to_string(int(m.HasWarnings()));
      if (m.HasErrors()) return o + "}";
      o += ",\"s\":" + jstr(text(m.Shape())) + ",\"f\":" + std::to_string(m.Faces().Extent());
      Index from(c), to(m.Shape());
      std::string h, g;
      std::vector<int> d;
      for (int i = 1; i <= from.m.Extent(); ++i) {
        const TopoDS_Shape &x = from.m(i);
        h += (i > 1 ? "," : "") + to.list(m.Modified(x));
        g += (i > 1 ? "," : "") + to.list(m.Generated(x));
        d.push_back(m.IsDeleted(x));
      }
      return o + ",\"h\":[" + h + "],\"g\":[" + g + "],\"d\":" + iarr(d) + "}";
    } catch (const Standard_Failure &) {
      return "\"x\"";
    }
  });
}

static double grid(Rng &r) { return std::floor(r.uniform(-6, 7)); }

static TopoDS_Shape part(Rng &r) {
  auto p = [&] { return gp_Pnt(grid(r), grid(r), grid(r)); };
  switch (r.next() % 9) {
    case 0: return box(grid(r), grid(r), grid(r), std::ceil(r.uniform(1, 9)), std::ceil(r.uniform(1, 9)), std::ceil(r.uniform(1, 9)));
    case 1: return withoutFaces(box(grid(r), grid(r), grid(r), 6, 7, 8), {int(1 + r.next() % 6)});
    case 2: return cyl(grid(r), grid(r), grid(r), r.uniform(1, 4), r.uniform(3, 9));
    case 3: {
      gp_Pnt a = p(), b = p();
      return a.Distance(b) < 0.5 ? BRepBuilderAPI_MakeVertex(a).Shape() : BRepBuilderAPI_MakeEdge(a, b).Shape();
    }
    case 4: return BRepBuilderAPI_MakeVertex(p()).Shape();
    case 5: return square(grid(r), r.uniform(2, 7), r.uniform(0, 1));
    case 6: return moved(BRepBuilderAPI_MakeFace(square(0, 12)).Shape(), grid(r), grid(r), grid(r), r.uniform(0, 1.5));
    case 7: return polygon({{-9, -9, 0}, {9, -9, 0}, {9, 9, 0}, {-9, 9, 0}}).Moved(TopLoc_Location([&] { gp_Trsf t; t.SetTranslation(gp_Vec(0, 0, grid(r))); return t; }()));
    default: return BRepPrimAPI_MakeSphere(gp_Pnt(grid(r), grid(r), grid(r)), r.uniform(2, 5)).Shape();
  }
}

int main(int argc, char **argv) {
  const int cases = argc > 1 ? std::atoi(argv[1]) : 220;
  oracle::Out out;
  out.begin("bop_maker_volume");
  Rng r(2026);
  for (int n = 0; n < cases; ++n) {
    List l;
    if (n % 4 == 0) {
      // The faces of a body, one after the other, and something inside.
      TopoDS_Shape b = n % 8 ? box(-6, -6, -6, 12, 12, 12) : cyl(0, 0, -6, 6, 12);
      for (TopExp_Explorer x(b, TopAbs_FACE); x.More(); x.Next()) l.Append(x.Current());
    }
    int k = 1 + int(r.next() % 5);
    if (n == 1) k = 0;
    for (int i = 0; i < k; ++i) l.Append(part(r));
    std::string t = text(compound(l)), runs;
    for (int mode = 0; mode < 6; ++mode) {
      bool intersect = mode < 3, avoid = mode % 3 == 1;
      double fuzz = mode % 3 == 2 ? 1e-3 : 0;
      std::string first = run(t, intersect, avoid, fuzz, 0), others;
      for (int variant = 1; variant < 4; ++variant) {
        std::string v = run(t, intersect, avoid, fuzz, variant);
        if (v != first && others.find(v) == std::string::npos) others += (others.empty() ? "" : ",") + v;
      }
      runs += std::string(runs.empty() ? "" : ",\n") + "{\"o\":[" + std::to_string(intersect) + "," + std::to_string(avoid) + "," + num(fuzz) + "],\"r\":" + first + ",\"other\":[" + others + "]}";
    }
    out.case_("{\"in\":" + jstr(t) + ",\"runs\":[" + runs + "]}");
  }
  out.end();
}
