// Whole calls of BRepFilletAPI_MakeFillet and MakeChamfer, read from the file named as its argument (fillet_calls.txt of OCCT_GOLDENS): the text of the made shape
// as a hash, its volume and area, and Generated, Modified and IsDeleted of every shape of the body.
//
// The input holds for each call a line "== <name> <bytes>" and that many bytes: the number of edges that are added, for
// each a line "<kind> <edge> <face> <numbers>", and the body. The kinds: r one radius, v two radii, u parameters and
// radii, d one distance, t two distances, a distance and angle.
#include "chfi3d_compute.hxx"

#include <BRepCheck_Analyzer.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>

#include <fstream>
#include <sstream>

using namespace cf;

static std::string call(const std::string &text) {
  std::istringstream in(text);
  size_t n;
  in >> n;
  struct Op {
    char kind;
    int edge, face;
    std::vector<double> a;
  };
  std::vector<Op> ops(n);
  bool chamfer = false;
  for (Op &x : ops) {
    size_t m;
    in >> x.kind >> x.edge >> x.face >> m;
    x.a.resize(m);
    for (double &d : x.a) in >> d;
    chamfer = chamfer || x.kind == 'd' || x.kind == 't' || x.kind == 'a';
  }
  in.get();
  TopoDS_Shape s;
  BRep_Builder bb;
  BRepTools::Read(s, in, bb);
  IMap es, fs, all;
  TopExp::MapShapes(s, TopAbs_EDGE, es);
  TopExp::MapShapes(s, TopAbs_FACE, fs);
  TopExp::MapShapes(s, all);
  BRepFilletAPI_MakeFillet f(s);
  BRepFilletAPI_MakeChamfer c(s);
  for (const Op &x : ops) {
    const TopoDS_Edge &e = TopoDS::Edge(es(x.edge));
    switch (x.kind) {
      case 'r': f.Add(x.a[0], e); break;
      case 'v': f.Add(x.a[0], x.a[1], e); break;
      case 'u': {
        NCollection_Array1<gp_Pnt2d> t(1, int(x.a.size() / 2));
        for (int i = 1; i <= t.Length(); ++i) t(i) = gp_Pnt2d(x.a[2 * i - 2], x.a[2 * i - 1]);
        f.Add(t, e);
        break;
      }
      case 'd': c.Add(x.a[0], e); break;
      case 't': c.Add(x.a[0], x.a[1], e, TopoDS::Face(fs(x.face))); break;
      default: c.AddDA(x.a[0], x.a[1], e, TopoDS::Face(fs(x.face)));
    }
  }
  BRepBuilderAPI_MakeShape &m = chamfer ? static_cast<BRepBuilderAPI_MakeShape &>(c) : f;
  m.Build();
  if (!m.IsDone()) return "\"done\":false";
  const TopoDS_Shape r = m.Shape();
  IMap rm;
  TopExp::MapShapes(r, rm);
  std::string h;
  auto list = [&](const NCollection_List<TopoDS_Shape> &l) {
    h += "[";
    for (const TopoDS_Shape &x : l) h += std::to_string(rm.FindIndex(x)) + ",";
    h += "]";
  };
  for (int i = 1; i <= all.Extent(); ++i) {
    list(m.Generated(all(i)));
    list(m.Modified(all(i)));
    h += m.IsDeleted(all(i)) ? "x" : "o";
  }
  GProp_GProps v, a;
  BRepGProp::VolumeProperties(r, v);
  BRepGProp::SurfaceProperties(r, a);
  char b[128];
  snprintf(b, sizeof b, ",\"volume\":%.17g,\"area\":%.17g,\"valid\":%s", v.Mass(), a.Mass(),
           BRepCheck_Analyzer(r).IsValid() ? "true" : "false");
  return "\"done\":true,\"text\":" + brep(r) + b + ",\"history\":\"" + h + "\"";
}

int main(int argc, char **argv) {
  hashes = true;
  std::ifstream in(argc > 1 ? argv[1] : "../goldens/fillet_calls.txt");
  std::string mark, name;
  size_t bytes;
  printf("[");
  for (bool first = true; in >> mark >> name >> bytes; first = false) {
    in.get();
    std::string text(bytes, ' ');
    in.read(text.data(), std::streamsize(bytes));
    printf("%s\n{\"name\":\"%s\",%s}", first ? "" : ",", name.c_str(), call(text).c_str());
  }
  printf("\n]\n");
}
