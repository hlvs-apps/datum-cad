// BRepAlgoAPI_Defeaturing: a base with one feature (a hole, a boss, a round edge); its faces are taken away again, and
// the volume has to be that of the base.
//   gchk_defeature <seed> ... > gchk_defeature.json     {name, brep, remove: [numbers of faces], volume: of the base, occt: volume or null, faces}
#include "gchk_bodies.hxx"
#include <BRepAlgoAPI_Defeaturing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <sstream>
using namespace gchk;
static double volume(const TopoDS_Shape& s) {
  GProp_GProps g;
  BRepGProp::VolumeProperties(s, g);
  return g.Mass();
}
int main(int count, char** v) {
  oracle::Out out;
  out.begin("gchk_defeature");
  for (int a = 1; a < count; ++a) {
    const int i = std::atoi(v[a]);
    rng = oracle::Rng(i + 9000);
    try {
      Body b;
      std::string name;
      switch (i % 7) {
        case 0: b = box(0, 0, 0, 20, 14, 8), name = "box"; break;
        case 1: b = up({slab(0, 0, 20, 14, 3)}, 0, 8), name = "slab"; break;
        case 2: b = cyl(10, 7, 0, 7, 8), name = "drum"; break;
        case 3: b = join('f', box(0, 0, 0, 20, 14, 8), box(0, 0, 0, 5, 14, 16)), name = "bracket"; break;
        case 4: b = moved(up({blob(0, 0, 8, true)}, 0, 8), shift(10, 7, 0), true), name = "spline"; break;
        case 5: b = join('x', box(0, 0, 0, 20, 14, 8), cyl(3, 3, -1, 1.5, 10)), name = "bored"; break;
        default: b = join('f', box(0, 0, 0, 20, 14, 8), cyl(15, 7, 8, 3, 6)), name = "boss"; break;
      }
      TopoDS_Shape s;
      std::vector<TopoDS_Shape> gone;
      const double x = whole(8, 12), y = whole(5, 9);
      const int k = whole(0, 3);
      if (k < 3) {
        const Body t = k == 0 ? cyl(x, y, -1, whole(1, 2), 12) : k == 1 ? cyl(x, y, 4, whole(1, 2), 14) : box(x, y, 5, 2, 2, 9);
        const bool add = k > 0 && yes(0.5);
        name += add ? (k == 1 ? "+pin" : "+block") : k == 0 ? "-bore" : k == 1 ? "-blind" : "-pocket";
        BRepAlgoAPI_BooleanOperation* o = add ? static_cast<BRepAlgoAPI_BooleanOperation*>(new BRepAlgoAPI_Fuse(b.s, t.s)) : new BRepAlgoAPI_Cut(b.s, t.s);
        s = o->Shape();
        for (TopExp_Explorer e(t.s, TopAbs_FACE); e.More(); e.Next()) {
          if (o->IsDeleted(e.Current())) continue;
          const NCollection_List<TopoDS_Shape>& m = o->Modified(e.Current());
          if (m.IsEmpty()) gone.push_back(e.Current());
          for (const TopoDS_Shape& f : m) gone.push_back(f);
        }
      } else {
        name += "-round";
        BRepFilletAPI_MakeFillet f(b.s);
        std::vector<TopoDS_Edge> edges;
        for (TopExp_Explorer e(b.s, TopAbs_EDGE); e.More(); e.Next()) if (!BRep_Tool::IsClosed(TopoDS::Edge(e.Current()), TopoDS::Face(TopExp_Explorer(b.s, TopAbs_FACE).Current()))) edges.push_back(TopoDS::Edge(e.Current()));
        const TopoDS_Edge e = edges[whole(0, int(edges.size()) - 1)];
        f.Add(0.8, e);
        f.Build();
        if (!f.IsDone()) continue;
        s = f.Shape();
        for (const TopoDS_Shape& g : f.Generated(e)) gone.push_back(g);
      }
      NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
      TopExp::MapShapes(s, TopAbs_FACE, m);
      std::string numbers;
      bool all = !gone.empty();
      for (const TopoDS_Shape& f : gone) {
        const int n = m.FindIndex(f);
        all = all && n;
        numbers += (numbers.empty() ? "" : ",") + std::to_string(n);
      }
      if (!all || int(gone.size()) >= m.Extent() || !BRepCheck_Analyzer(s).IsValid()) continue;
      std::ostringstream w;
      BRepTools::Write(s, w);
      TopoDS_Shape r;
      std::istringstream in(w.str());
      BRepTools::Read(r, in, BRep_Builder());
      m.Clear();
      TopExp::MapShapes(r, TopAbs_FACE, m);
      BRepAlgoAPI_Defeaturing d;
      d.SetShape(r);
      std::istringstream n(numbers);
      for (std::string z; std::getline(n, z, ',');) d.AddFaceToRemove(m(std::stoi(z)));
      d.Build();
      std::string text;
      for (const char c : w.str()) text += c == '\n' ? "\\n" : std::string(1, c);
      NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> h;
      if (!d.HasErrors()) TopExp::MapShapes(d.Shape(), TopAbs_FACE, h);
      out.case_("{\"name\":\"" + name + std::to_string(i) + "\",\"brep\":\"" + text + "\",\"remove\":[" + numbers + "],\"volume\":" + oracle::num(volume(b.s)) +
                ",\"occt\":" + (d.HasErrors() ? "null" : oracle::num(volume(d.Shape()))) + ",\"faces\":" + std::to_string(h.Extent()) + "}");
    } catch (const Standard_Failure&) {}
  }
  out.end();
}
