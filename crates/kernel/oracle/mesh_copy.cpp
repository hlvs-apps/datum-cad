// BRepBuilderAPI_Copy, BRepBuilderAPI_Transform and BRepTools_GTrsfModification on shapes that carry a mesh, with
// normals (goldens/mesh_copy.json).
//
//   mesh_copy <file.brep> ...
//
// Every file is meshed, and written with triangles and normals: that text is the input of the case ("brep"), read
// again for every operation. A case more has only what the mesh is, without geometry. An operation has a name, numbers,
// and the hash of the text of the result.
//
//   mesh_copy nurbs <file.brep> ... > goldens/mesh_nurbs.json
//
// BRepBuilderAPI_NurbsConvert, which looks for the new parameters of the mesh.
#include "oracle.hxx"

#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRepTools_GTrsfModification.hxx>
#include <BRepTools_Modifier.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Polygon3D.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_GTrsf.hxx>

#include <functional>
#include <sstream>

namespace {

std::string written(const TopoDS_Shape& s) {
  std::ostringstream o;
  BRepTools::Write(s, o, true, true, TopTools_FormatVersion_CURRENT);
  return o.str();
}

TopoDS_Shape read(const std::string& text) {
  TopoDS_Shape s;
  std::istringstream i(text);
  BRepTools::Read(s, i, BRep_Builder());
  return s;
}

std::string hashed(const std::string& text) {
  uint64_t h = 0xcbf29ce484222325ull;
  for (const char c : text) h = (h ^ static_cast<unsigned char>(c)) * 0x100000001b3ull;
  char b[20];
  std::snprintf(b, sizeof b, "\"%016llx\"", static_cast<unsigned long long>(h));
  return b;
}

std::string escaped(const std::string& text) {
  std::string out;
  for (const char c : text) out += c == '\n' ? std::string("\\n") : std::string(1, c);
  return oracle::str(out);
}

void meshed(const TopoDS_Shape& s) {
  BRepMesh_IncrementalMesh(s, 0.3, false, 0.8);
  for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
    TopLoc_Location l;
    const occ::handle<Poly_Triangulation> t = BRep_Tool::Triangulation(TopoDS::Face(f.Current()), l);
    if (!t.IsNull()) t->ComputeNormals();
  }
}

// The triangulations as faces without a surface, a polygon as an edge without a curve.
TopoDS_Shape bare(const TopoDS_Shape& s) {
  BRep_Builder b;
  TopoDS_Compound c;
  b.MakeCompound(c);
  for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
    TopLoc_Location l;
    const occ::handle<Poly_Triangulation> t = BRep_Tool::Triangulation(TopoDS::Face(f.Current()), l);
    if (t.IsNull()) continue;
    TopoDS_Face n;
    b.MakeFace(n, t);
    b.Add(c, n.Located(l));
  }
  NCollection_Array1<gp_Pnt> nodes(1, 3);
  nodes(1) = gp_Pnt(1, 2, 3);
  nodes(2) = gp_Pnt(4, 2.5, 3);
  nodes(3) = gp_Pnt(5, 5, 0.1);
  NCollection_Array1<double> u(1, 3);
  u(1) = 0;
  u(2) = 0.4;
  u(3) = 1;
  TopoDS_Edge e;
  b.MakeEdge(e, new Poly_Polygon3D(nodes, u));
  b.Add(c, e);
  return c;
}

bool is_first = true;

void op(std::string& j, const char* name, const std::vector<double>& a, const std::string& text,
        const std::function<TopoDS_Shape(const TopoDS_Shape&)>& f) {
  std::string out = "null";
  try {
    out = hashed(written(f(read(text))));
  } catch (const Standard_Failure&) {
  }
  j += std::string(is_first ? "" : ",\n") + "{\"o\":\"" + name + "\",\"a\":" + oracle::arr(a) + ",\"h\":" + out + "}";
  is_first = false;
}

std::string operations(const std::string& text, bool with_gtrsf) {
  std::string j;
  is_first = true;
  for (int k = 0; k < 4; ++k) {
    const bool geom = k & 1, mesh = k & 2;
    op(j, "copy", {double(geom), double(mesh)}, text,
       [&](const TopoDS_Shape& s) { return BRepBuilderAPI_Copy(s, geom, mesh).Shape(); });
  }
  const auto transform = [&](const char* name, const std::vector<double>& a, const gp_Trsf& t) {
    for (int mesh = 0; mesh < 2; ++mesh) {
      std::vector<double> with = a;
      with.insert(with.begin(), mesh);
      op(j, name, with, text, [&](const TopoDS_Shape& s) { return BRepBuilderAPI_Transform(s, t, true, mesh).Shape(); });
    }
  };
  gp_Trsf t;
  t.SetRotation(gp_Ax1(gp_Pnt(1, -2, 0.5), gp_Dir(1, 2, -3)), 0.7);
  transform("rotate", {1, -2, 0.5, 1, 2, -3, 0.7}, t);
  for (const double by : {2.5, 0.3, -1.5}) {
    t.SetScale(gp_Pnt(3, 1, -4), by);
    transform("scale", {3, 1, -4, by}, t);
  }
  t.SetMirror(gp_Ax2(gp_Pnt(0.5, 0, 2), gp_Dir(1, 1, 0.2)));
  transform("mirror", {0.5, 0, 2, 1, 1, 0.2}, t);
  if (with_gtrsf) {
    for (const double sign : {1.0, -1.0}) {
      const std::vector<double> a = {sign * 1.5, 0.2, 0, 3, 0.1, 0.7, 0.3, -2, 0, -0.4, 2.1, 0.25};
      gp_GTrsf g;
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c) g.SetValue(r + 1, c + 1, a[4 * r + c]);
      op(j, "general", a, text, [&](const TopoDS_Shape& s) {
        BRepTools_Modifier m(s);
        m.Perform(new BRepTools_GTrsfModification(g));
        return m.ModifiedShape(s);
      });
    }
  }
  return j;
}

}  // namespace

int main(int argc, char** argv) {
  oracle::Out o;
  if (argc > 1 && std::string(argv[1]) == "nurbs") {
    o.begin("mesh_nurbs");
    for (int i = 2; i < argc; ++i) {
      TopoDS_Shape s;
      BRepTools::Read(s, argv[i], BRep_Builder());
      meshed(s);
      const std::string text = written(s);
      std::string j;
      is_first = true;
      op(j, "nurbs", {}, text, [](const TopoDS_Shape& x) { return BRepBuilderAPI_NurbsConvert(x).Shape(); });
      std::string name = argv[i];
      name = name.substr(name.find_last_of('/') + 1);
      o.case_("{\"name\":" + oracle::str(name) + ",\"brep\":" + escaped(text) + ",\"ops\":[" + j + "]}");
    }
    o.end();
    return 0;
  }
  o.begin("mesh_copy");
  gp_Trsf at;
  at.SetRotation(gp_Ax1(gp_Pnt(0, 1, 0), gp_Dir(0.3, -1, 2)), 1.1);
  const auto one = [&](const std::string& name, const TopoDS_Shape& s, bool with_gtrsf) {
    const std::string text = written(s);
    o.case_("{\"name\":" + oracle::str(name) + ",\"brep\":" + escaped(text) + ",\"ops\":[" + operations(text, with_gtrsf) + "]}");
  };
  for (int i = 1; i < argc; ++i) {
    TopoDS_Shape s;
    BRepTools::Read(s, argv[i], BRep_Builder());
    if (i % 2) s.Move(TopLoc_Location(at));
    std::string name = argv[i];
    name = name.substr(name.find_last_of('/') + 1);
    TopoDS_Shape splines = BRepBuilderAPI_NurbsConvert(s).Shape();
    meshed(s);
    meshed(splines);
    one(name, s, false);
    one(name + " as splines", splines, true);
    if (i < 3) one(name + " bare", bare(s), true);
  }
  o.end();
  return 0;
}
