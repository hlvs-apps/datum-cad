// BRepOffsetAPI_MiddlePath on pipes and on the bodies of offset3d_common.hxx: for pairs of faces (or wires, with "wire")
// the text of the path, "x" for an exception, "none" when it is not done. "crash" also stands for more than 0.2 seconds.
#include "offset3d_common.hxx"

#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MiddlePath.hxx>
#include <BRepTools.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomAPI_Interpolate.hxx>

using namespace o3;

static std::string path(const TopoDS_Shape &s, const TopoDS_Shape &a, const TopoDS_Shape &b) {
  return apart([&] {
    ualarm(200000, 0);
    try {
      BRepOffsetAPI_MiddlePath m(s, a, b);
      m.Build();
      if (!m.IsDone()) return std::string("\"none\"");
      return jstr(text(m.Shape()));
    } catch (const Standard_Failure &) {
      return std::string("\"x\"");
    }
  });
}

static TopoDS_Face polygonFace(int n, double r) {
  std::vector<gp_Pnt> p;
  for (int i = 0; i < n; ++i) p.push_back(gp_Pnt(r * std::cos(0.3 + i * 2 * M_PI / n), r * std::sin(0.3 + i * 2 * M_PI / n), 0));
  return polygon(p);
}
static TopoDS_Face disk(double r) { return BRepBuilderAPI_MakeFace(TopoDS::Wire(circle(0, r))).Face(); }
static TopoDS_Wire bent() {
  BRepBuilderAPI_MakeWire w(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(0, 0, 10)).Edge());
  double q = std::sqrt(0.5);
  w.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(gp_Pnt(0, 0, 10), gp_Pnt(8 - 8 * q, 0, 10 + 8 * q), gp_Pnt(8, 0, 18)).Value()).Edge());
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(8, 0, 18), gp_Pnt(20, 0, 18)).Edge());
  return w.Wire();
}
static TopoDS_Wire wavy() {
  occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, 4);
  p->SetValue(1, gp_Pnt(0, 0, 0));
  p->SetValue(2, gp_Pnt(3, 0, 10));
  p->SetValue(3, gp_Pnt(-2, 3, 20));
  p->SetValue(4, gp_Pnt(0, 0, 32));
  GeomAPI_Interpolate i(p, false, 1e-6);
  i.Load(gp_Vec(0, 0, 1), gp_Vec(0, 0, 1));
  i.Perform();
  return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(i.Curve()).Edge()).Wire();
}

int main() {
  std::vector<std::pair<const char *, TopoDS_Shape>> l = {
      {"bent_square", BRepOffsetAPI_MakePipe(bent(), polygonFace(4, 3)).Shape()},
      {"bent_hexagon", BRepOffsetAPI_MakePipe(bent(), polygonFace(6, 3)).Shape()},
      {"bent_round", BRepOffsetAPI_MakePipe(bent(), disk(3)).Shape()},
      {"wavy_square", BRepOffsetAPI_MakePipe(wavy(), polygonFace(4, 2)).Shape()},
      {"wavy_round", BRepOffsetAPI_MakePipe(wavy(), disk(2)).Shape()},
      {"revolved_square", BRepPrimAPI_MakeRevol(polygon({{8, 0, 0}, {12, 0, 0}, {12, 0, 4}, {8, 0, 4}}), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 1.2).Shape()},
      {"revolved_whole", BRepPrimAPI_MakeRevol(polygon({{8, 0, 0}, {12, 0, 0}, {12, 0, 4}, {8, 0, 4}}), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))).Shape()},
      {"z_prism", prism({{0, 0, 0}, {20, 0, 0}, {20, 20, 0}, {40, 20, 0}, {40, 24, 0}, {16, 24, 0}, {16, 4, 0}, {0, 4, 0}}, gp_Vec(0, 0, 5))},
      {"twisted", loft({square(0, 5), square(10, 5, 0.5), square(20, 4, 1.0)}, true, true)},
  };
  std::vector<Body> all;
  for (auto &m : l) {
    Body b;
    b.name = m.first;
    b.s = roundTrip(m.second, b.text);
    all.push_back(b);
  }
  for (auto &b : bodies()) all.push_back(b);
  oracle::Out out;
  out.begin("offset3d_middle");
  for (auto &b : all) {
    IMap fs;
    TopExp::MapShapes(b.s, TopAbs_FACE, fs);
    std::string runs;
    int n = fs.Extent();
    for (int i = 1; i <= n; ++i)
      for (int j = i + 1; j <= n; ++j)
        for (int wire = 0; wire < 2; ++wire) {
          if (!(j <= 3 || i >= n - 1 || (i == 1 && j == n) || (i == 2 && j == 4) || (i == 3 && j == 5))) continue;
          // The wires are taken from a body without the two faces: an open tube.
          TopoDS_Shape s = b.s, a = fs(i), e = fs(j);
          if (wire) {
            s = withoutFaces(b.s, {i, j});
            a = BRepTools::OuterWire(TopoDS::Face(a));
            e = BRepTools::OuterWire(TopoDS::Face(e));
          }
          runs += (runs.empty() ? "" : ",") + ("{\"i\":" + std::to_string(i)) + ",\"j\":" + std::to_string(j) + ",\"wire\":" + std::to_string(wire) + ",\"r\":" + path(s, a, e) + "}";
        }
    out.case_("{\"name\":" + oracle::str(b.name) + ",\"in\":" + jstr(b.text) + ",\"runs\":[" + runs + "]}");
  }
  out.end();
  return 0;
}
