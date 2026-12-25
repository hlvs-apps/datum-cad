// The meshes that OCCT 8.0.2 makes of shapes in .brep files, as BRep_Tool finds them on the shape afterwards.
//
//   mesh_corpus list <presets> <file.brep> ...    JSON: a hash of each face's mesh (goldens/mesh_corpus.json)
//   mesh_corpus embed <presets> <file.brep> ...   the same with the text of the files (goldens/mesh_small.json)
//   mesh_corpus dump <preset> <file.brep>         everything, one thing a line, numbers by their bits
//   mesh_corpus time <preset> <file.brep> ...     seconds for each, best of 3
//   mesh_corpus write <preset> <file.brep> ...    JSON: what BRepTools::Write makes of the meshed shape, with
//                                                 triangles, and hashed: with normals too, without triangles,
//                                                 and what it makes of the text read again with normals
//                                                 (goldens/mesh_write.json)
//
// Presets are parted by commas. One of several letters meshes the same shape once for each, one after the other: what
// the first one left on the shape is kept or replaced.
//
// The shape is the one that BRepTools::Read makes of the file: the port reads the same file and starts from the same
// numbers. examples/dump.rs of occt-mesh prints the same text.
#include "oracle.hxx"

#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <IMeshTools_Parameters.hxx>
#include <Poly_Polygon3D.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>

#include <chrono>
#include <cstring>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

namespace {

// The parameters by a letter: d as OCCT has them, c as datum exports, f finer, r relative, v without internal
// vertices, b Delabella, B Delabella as c.
IMeshTools_Parameters preset(char k) {
  IMeshTools_Parameters p;
  p.Deflection = 0.05;
  p.Angle = 0.5;
  p.InParallel = false;
  if (k == 'c' || k == 'B') {
    p.Deflection = p.DeflectionInterior = 0.02;
    p.AngleInterior = 0.5;
    p.ControlSurfaceDeflection = p.EnableControlSurfaceDeflectionAllSurfaces = true;
  }
  if (k == 'f') p.Deflection = 0.004;
  if (k == 'r') { p.Relative = true; p.Deflection = 0.01; }
  if (k == 'v') p.InternalVerticesMode = false;
  p.MeshAlgo = k == 'b' || k == 'B' ? IMeshTools_MeshAlgoType_Delabella : IMeshTools_MeshAlgoType_Watson;
  return p;
}

using Line = std::function<void(const std::string&)>;

std::string bits(double v) {
  uint64_t u;
  std::memcpy(&u, &v, 8);
  char b[24];
  std::snprintf(b, sizeof b, " %016llx", static_cast<unsigned long long>(u));
  return b;
}

void polygon(const occ::handle<Poly_PolygonOnTriangulation>& p, const Line& out) {
  if (p.IsNull()) {
    out("  none");
    return;
  }
  std::string s = "  polygon" + bits(p->Deflection());
  for (int i = 1; i <= p->NbNodes(); ++i) s += " " + std::to_string(p->Node(i));
  out(s);
  if (p->HasParameters()) {
    s = "  at";
    for (int i = 1; i <= p->NbNodes(); ++i) s += bits(p->Parameter(i));
    out(s);
  }
}

void face(const TopoDS_Face& f, const Line& out) {
  TopLoc_Location l;
  const occ::handle<Poly_Triangulation> t = BRep_Tool::Triangulation(f, l);
  if (t.IsNull()) {
    out(" bare");
    return;
  }
  out(" mesh " + std::to_string(t->NbNodes()) + " " + std::to_string(t->NbTriangles()) + bits(t->Deflection()));
  for (int i = 1; i <= t->NbNodes(); ++i) {
    const gp_Pnt p = t->Node(i);
    std::string s = "  n" + bits(p.X()) + bits(p.Y()) + bits(p.Z());
    if (t->HasUVNodes()) s += bits(t->UVNode(i).X()) + bits(t->UVNode(i).Y());
    out(s);
  }
  for (int i = 1; i <= t->NbTriangles(); ++i) {
    int a, b, c;
    t->Triangle(i).Get(a, b, c);
    out("  t " + std::to_string(a) + " " + std::to_string(b) + " " + std::to_string(c));
  }
  for (TopExp_Explorer e(f, TopAbs_EDGE); e.More(); e.Next()) {
    polygon(BRep_Tool::PolygonOnTriangulation(TopoDS::Edge(e.Current()), t, l), out);
  }
}

void free_edge(const TopoDS_Edge& e, const Line& out) {
  TopLoc_Location l;
  const occ::handle<Poly_Polygon3D> p = BRep_Tool::Polygon3D(e, l);
  if (p.IsNull()) {
    out("  none");
    return;
  }
  out("  line " + std::to_string(p->NbNodes()) + bits(p->Deflection()));
  for (int i = 1; i <= p->NbNodes(); ++i) {
    const gp_Pnt& q = p->Nodes()(i);
    out("  n" + bits(q.X()) + bits(q.Y()) + bits(q.Z()) + (p->HasParameters() ? bits(p->Parameters()(i)) : ""));
  }
}

int mesh(const TopoDS_Shape& s, const std::string& presets) {
  int status = 0;
  for (const char k : presets) {
    try {
      BRepMesh_IncrementalMesh m(s, preset(k));
      status = m.GetStatusFlags();
    } catch (const Standard_Failure&) {
      status = -1;
    }
  }
  return status;
}

std::string escaped(std::istream& in) {
  std::string out;
  for (char c; in.get(c);) {
    if (c == '\n') out += "\\n";
    else if (c == '"' || c == '\\') { out += '\\'; out += c; }
    else out += c;
  }
  return out;
}

TopoDS_Shape read(const char* file) {
  TopoDS_Shape s;
  BRep_Builder b;
  if (!BRepTools::Read(s, file, b)) std::fprintf(stderr, "cannot read %s\n", file);
  return s;
}

uint64_t hashed(const std::function<void(const Line&)>& text) {
  uint64_t h = 0xcbf29ce484222325ull;
  text([&](const std::string& s) {
    for (const char c : s) h = (h ^ static_cast<unsigned char>(c)) * 0x100000001b3ull;
    h = (h ^ 10) * 0x100000001b3ull;
  });
  return h;
}

std::string stem(const std::string& f) {
  const size_t a = f.find_last_of('/') + 1;
  return f.substr(a, f.find_last_of('.') - a);
}

}  // namespace

int main(int argc, char** argv) {
  const std::string what = argc > 3 ? argv[1] : "";
  if (what == "dump") {
    const TopoDS_Shape s = read(argv[3]);
    const Line out = [](const std::string& l) { std::puts(l.c_str()); };
    std::printf("status %d\n", mesh(s, argv[2]));
    int n = 0;
    for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
      std::printf("face %d\n", n++);
      face(TopoDS::Face(f.Current()), out);
    }
    for (TopExp_Explorer e(s, TopAbs_EDGE, TopAbs_FACE); e.More(); e.Next()) {
      std::puts("free");
      free_edge(TopoDS::Edge(e.Current()), out);
    }
  } else if (what == "time") {
    for (int i = 3; i < argc; ++i) {
      double best = 1e9;
      for (int k = 0; k < 3; ++k) {
        const TopoDS_Shape s = read(argv[i]);
        const auto t = std::chrono::steady_clock::now();
        mesh(s, argv[2]);
        best = std::min(best, std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count());
      }
      std::printf("%s %.6f\n", stem(argv[i]).c_str(), best);
    }
  } else if (what == "list" || what == "embed") {
    oracle::Out o;
    o.begin("mesh_corpus");
    for (int i = 3; i < argc; ++i) {
      std::istringstream presets(argv[2]);
      bool is_first = true;
      for (std::string k; std::getline(presets, k, ',');) {
        const TopoDS_Shape s = read(argv[i]);
        std::string j = "{\"file\":" + oracle::str(stem(argv[i])) + ",\"preset\":\"" + k + "\",\"status\":" +
                        std::to_string(mesh(s, k)) + ",\"parts\":[";
        bool first = true;
        const auto part = [&](uint64_t h, int triangles) {
          char b[60];
          std::snprintf(b, sizeof b, "%s[\"%016llx\",%d]", first ? "" : ",", static_cast<unsigned long long>(h), triangles);
          j += b;
          first = false;
        };
        for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
          TopLoc_Location l;
          const occ::handle<Poly_Triangulation> t = BRep_Tool::Triangulation(TopoDS::Face(f.Current()), l);
          part(hashed([&](const Line& out) { face(TopoDS::Face(f.Current()), out); }), t.IsNull() ? 0 : t->NbTriangles());
        }
        for (TopExp_Explorer e(s, TopAbs_EDGE, TopAbs_FACE); e.More(); e.Next()) {
          part(hashed([&](const Line& out) { free_edge(TopoDS::Edge(e.Current()), out); }), 0);
        }
        j += "]";
        if (what == "embed" && is_first) {
          std::ifstream in(argv[i]);
          j += ",\"brep\":\"" + escaped(in) + "\"";
        }
        is_first = false;
        o.case_(j + "}");
      }
    }
    o.end();
  } else if (what == "write") {
    oracle::Out o;
    o.begin("mesh_write");
    for (int i = 3; i < argc; ++i) {
      const TopoDS_Shape s = read(argv[i]);
      mesh(s, argv[2]);
      std::stringstream text;
      BRepTools::Write(s, text);
      for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
        TopLoc_Location l;
        const occ::handle<Poly_Triangulation> t = BRep_Tool::Triangulation(TopoDS::Face(f.Current()), l);
        if (!t.IsNull()) t->ComputeNormals();
      }
      std::stringstream with_normals;
      BRepTools::Write(s, with_normals, true, true, TopTools_FormatVersion_CURRENT);
      TopoDS_Shape again;
      BRepTools::Read(again, with_normals, BRep_Builder());
      const auto hash = [&](const TopoDS_Shape& shape, bool triangles) {
        std::ostringstream w;
        BRepTools::Write(shape, w, triangles, triangles, TopTools_FormatVersion_CURRENT);
        char b[20];
        const uint64_t h = hashed([&](const Line& out) { out(w.str()); });
        std::snprintf(b, sizeof b, "%016llx", static_cast<unsigned long long>(h));
        return oracle::str(b);
      };
      o.case_("{\"file\":" + oracle::str(stem(argv[i])) + ",\"preset\":\"" + argv[2] + "\",\"normals\":" +
              hash(s, true) + ",\"plain\":" + hash(s, false) + ",\"again\":" + hash(again, true) +
              ",\"text\":\"" + escaped(text) + "\"}");
    }
    o.end();
  } else {
    std::fprintf(stderr, "usage: mesh_corpus list|dump|write|time <preset> <file.brep> ...\n");
    return 2;
  }
  return 0;
}
