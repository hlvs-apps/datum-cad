// The meshes of OCCT 8.0.2 for shapes in .brep files with any parameters, in the words of oracle/mesh_corpus.cpp.
//
//   meshcheck hash <specs> <file.brep> ...     for each spec and file: file, spec, status, triangles and a hash for each part
//   meshcheck dump <spec> <file.brep>          everything, one thing a line
//
// A spec is a row of steps parted by "+", each done on the shape after the one before. A step is a row of letters with a
// number behind some of them: D deflection, A angle, d deflection inside, a angle inside, m least size, and the flags
// R relative, v no internal vertices, s no control of the surface deflection, S that for all surfaces, j AdjustMinSize,
// F ForceFaceDeflection, q AllowQualityDecrease, b Delabella. The step "clean" is BRepTools::Clean, "clean!" that by force,
// "face" meshes the first face only, with the parameters of the step behind it.
//
//   meshcheck text <specs> <file.brep> ...     for each spec and file a hash of what BRepTools::Write makes of the shape in the
//                                              end, with triangles and normals
//   meshcheck onmesh <specs> <file.brep> ...   the same of BRepBuilderAPI_MakeShapeOnMesh for the mesh of each face
//   meshcheck box <specs> <file.brep> ...      the bits of BRepBndLib::Add with triangulation
//   meshcheck golden <folder> <n> <seed>       JSON: `n` random specs for each shape that meshcheck_gen or meshcheck_odd wrote
//                                              into the folder (goldens/meshcheck.json), half of them with steps that make
//                                              other shapes. With a fourth number the shapes whose files are smaller than that,
//                                              and one of `every` only, with their text (goldens/meshcheck_small.json)
//   meshcheck cases <specs> <file.brep> ...    JSON: these specs for these files, with their text where EMBED is set
//                                              (goldens/meshcheck_relative.json: D0.01A0.5R,D0.003A0.5d0.01a0.3RS for all
//                                              but the needles; meshcheck_relative_small.json: D0.005A0.5R and
//                                              D0.01A0.5d0.02S+D0.03A0.3R for some small ones)
//
// Here some steps give another shape: "copy", "copymesh" and "sharemesh" are BRepBuilderAPI_Copy, "turn", "turnmesh", "grow",
// "growmesh", "mirror" and "mirrormesh" BRepBuilderAPI_Transform with a copy, "move" and "back" move the shape, "reverse" turns
// it round, "text" writes and reads it, "last" goes on with its last face, "beside" puts it beside itself in another place,
// "normals" makes normals, "nurbs" is BRepBuilderAPI_NurbsConvert, "stretch" BRepBuilderAPI_GTransform.
#define main mesh_corpus_main
#include "mesh_corpus.cpp"
#undef main

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepBuilderAPI_MakeShapeOnMesh.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <Bnd_Box.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_GTrsf.hxx>
#include <gp_Trsf.hxx>

#include <sys/wait.h>
#include <unistd.h>

#include <cstdlib>
#include <iostream>

static IMeshTools_Parameters parameters(const std::string& s) {
  IMeshTools_Parameters p;
  p.InParallel = false;
  for (size_t i = 0; i < s.size();) {
    const char k = s[i++];
    size_t n = i;
    while (n < s.size() && std::strchr("0123456789.-", s[n])) ++n;
    const double v = std::atof(s.substr(i, n - i).c_str());
    i = n;
    switch (k) {
      case 'D': p.Deflection = v; break;
      case 'A': p.Angle = v; break;
      case 'd': p.DeflectionInterior = v; break;
      case 'a': p.AngleInterior = v; break;
      case 'm': p.MinSize = v; break;
      case 'R': p.Relative = true; break;
      case 'v': p.InternalVerticesMode = false; break;
      case 's': p.ControlSurfaceDeflection = false; break;
      case 'S': p.EnableControlSurfaceDeflectionAllSurfaces = true; break;
      case 'j': p.AdjustMinSize = true; break;
      case 'F': p.ForceFaceDeflection = true; break;
      case 'q': p.AllowQualityDecrease = true; break;
      case 'b': p.MeshAlgo = IMeshTools_MeshAlgoType_Delabella; break;
      default: std::fprintf(stderr, "no such letter: %c\n", k); std::exit(2);
    }
  }
  return p;
}

/// The step that makes another shape of `s`; false where the step is none of these.
static bool changed(TopoDS_Shape& s, const std::string& k) {
  const bool mesh = k.size() > 4 && k.substr(k.size() - 4) == "mesh";
  const auto is = [&](const char* name) { return k == name || k == std::string(name) + "mesh"; };
  gp_Trsf turn, grow, mirror;
  turn.SetRotation(gp_Ax1(gp_Pnt(1, -2, .5), gp_Dir(1, 2, -3)), .7);
  grow.SetScale(gp_Pnt(3, 1, -4), 2.5);
  mirror.SetMirror(gp_Ax2(gp_Pnt(.5, 0, 2), gp_Dir(1, 1, .2)));
  if (is("copy")) s = BRepBuilderAPI_Copy(s, true, mesh).Shape();
  else if (k == "sharemesh") s = BRepBuilderAPI_Copy(s, false, true).Shape();
  else if (is("turn")) s = BRepBuilderAPI_Transform(s, turn, true, mesh).Shape();
  else if (is("grow")) s = BRepBuilderAPI_Transform(s, grow, true, mesh).Shape();
  else if (is("mirror")) s = BRepBuilderAPI_Transform(s, mirror, true, mesh).Shape();
  else if (k == "move") s.Move(TopLoc_Location(turn));
  else if (k == "back") s.Move(TopLoc_Location(turn).Inverted());
  else if (k == "reverse") s.Reverse();
  else if (k == "last") {
    TopoDS_Shape last = s;
    for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) last = f.Current();
    s = last;
  } else if (k == "beside") {
    TopoDS_Compound c;
    BRep_Builder().MakeCompound(c);
    BRep_Builder().Add(c, s);
    BRep_Builder().Add(c, s.Moved(TopLoc_Location(turn)));
    s = c;
  } else if (k == "text") {
    std::stringstream t;
    BRepTools::Write(s, t, true, true, TopTools_FormatVersion_CURRENT);
    TopoDS_Shape again;
    BRepTools::Read(again, t, BRep_Builder());
    s = again;
  } else if (k == "normals") {
    for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
      TopLoc_Location l;
      const occ::handle<Poly_Triangulation> t = BRep_Tool::Triangulation(TopoDS::Face(f.Current()), l);
      if (!t.IsNull()) t->ComputeNormals();
    }
  } else if (k == "nurbs") {
    s = BRepBuilderAPI_NurbsConvert(s).Shape();
  } else if (k == "stretch") {
    gp_GTrsf t;
    t.SetAffinity(gp_Ax1(gp_Pnt(1, 2, 3), gp_Dir(1, 1, .5)), 1.7);
    s = BRepBuilderAPI_GTransform(s, t).Shape();
  } else return false;
  return true;
}

static int run(TopoDS_Shape& s, const std::string& spec) {
  int status = 0;
  std::istringstream steps(spec);
  for (std::string k; std::getline(steps, k, '+');) {
    try {
      if (changed(s, k)) continue;
      if (k == "clean") BRepTools::Clean(s);
      else if (k == "clean!") BRepTools::Clean(s, true);
      else if (k.rfind("face", 0) == 0) {
        TopExp_Explorer f(s, TopAbs_FACE);
        if (f.More()) status = BRepMesh_IncrementalMesh(f.Current(), parameters(k.substr(4))).GetStatusFlags();
      } else status = BRepMesh_IncrementalMesh(s, parameters(k)).GetStatusFlags();
    } catch (const Standard_Failure&) {
      status = -1;
    }
  }
  return status;
}

static std::string part_hashes(const TopoDS_Shape& s) {
  std::string line;
  const auto part = [&](uint64_t h, int triangles) {
    char b[60];
    std::snprintf(b, sizeof b, " %d:%016llx", triangles, static_cast<unsigned long long>(h));
    line += b;
  };
  for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
    TopLoc_Location l;
    const occ::handle<Poly_Triangulation> t = BRep_Tool::Triangulation(TopoDS::Face(f.Current()), l);
    part(hashed([&](const Line& out) { face(TopoDS::Face(f.Current()), out); }), t.IsNull() ? 0 : t->NbTriangles());
  }
  for (TopExp_Explorer e(s, TopAbs_EDGE, TopAbs_FACE); e.More(); e.Next())
    part(hashed([&](const Line& out) { free_edge(TopoDS::Edge(e.Current()), out); }), 0);
  return line;
}

static std::string written(const TopoDS_Shape& s) {
  std::ostringstream t;
  BRepTools::Write(s, t, true, true, TopTools_FormatVersion_CURRENT);
  char b[60];
  std::snprintf(b, sizeof b, "%zu:%016llx", t.str().size(), static_cast<unsigned long long>(hashed([&](const Line& out) { out(t.str()); })));
  return b;
}

/// Random parameters for a shape of that size.
static std::string random_mesh(oracle::Rng& r, double size) {
  const auto one_of = [&](std::initializer_list<const char*> v) { return std::string(v.begin()[int(r.uniform(0, double(v.size())))]); };
  const auto number = [](double v) { char b[40]; std::snprintf(b, sizeof b, "%.9f", std::max(v, 1.1e-7)); return std::string(b); };
  const double d = size * std::pow(10, r.uniform(-3.3, -1.2));
  std::string s = "D" + number(d) + "A" + one_of({"0.5", "0.5", "0.2", "1", "3"});
  if (r.uniform(0, 1) < .5) s += "d" + number(d * r.uniform(.3, 5));
  if (r.uniform(0, 1) < .4) s += "a" + one_of({"0.5", "0.1", "1.5"});
  if (r.uniform(0, 1) < .4) s += "m" + number(d * std::pow(10, r.uniform(-2, .5)));
  const std::pair<const char*, double> flags[] = {{"S", .4}, {"v", .2}, {"s", .15}, {"j", .2}, {"F", .15}, {"q", .15}, {"b", .25}};
  for (const auto& [f, p] : flags) if (r.uniform(0, 1) < p) s += f;
  return s;
}

/// What `make` gives, made in a process of its own: nothing where OCCT crashes there or needs more than a minute.
static std::string in_a_child(const std::function<std::string()>& make) {
  std::fflush(stdout);
  int ends[2];
  if (pipe(ends)) return "";
  const pid_t child = fork();
  if (child == 0) {
    alarm(60);
    const std::string text = make();
    for (size_t at = 0; at < text.size();) {
      const ssize_t n = write(ends[1], text.data() + at, text.size() - at);
      if (n <= 0) _exit(1);
      at += size_t(n);
    }
    _exit(0);
  }
  close(ends[1]);
  std::string out;
  char b[4096];
  for (ssize_t n; (n = read(ends[0], b, sizeof b)) > 0;) out.append(b, size_t(n));
  close(ends[0]);
  int status = 0;
  waitpid(child, &status, 0);
  return WIFEXITED(status) && WEXITSTATUS(status) == 0 ? out : "";
}

static std::string case_of(const std::string& file, const std::string& spec, bool is_text) {
  TopoDS_Shape s = read(file.c_str());
  const int status = run(s, spec);
  return "{\"file\":" + oracle::str(stem(file.c_str())) + ",\"spec\":" + oracle::str(spec) + ",\"status\":" + std::to_string(status) + ",\"" +
         (is_text ? "text" : "parts") + "\":" + oracle::str(is_text ? written(s) : part_hashes(s)) + "}";
}

static void golden(const std::string& folder, int n, int seed, size_t largest, int every) {
  static const char* STEPS[] = {"copy", "copymesh", "sharemesh", "turn", "turnmesh", "growmesh", "mirror", "mirrormesh", "move", "back",
                                "reverse", "last", "beside", "text", "normals", "clean", "clean!"};
  oracle::Rng r(seed);
  oracle::Out o;
  o.begin(largest ? "meshcheck_small" : "meshcheck");
  std::ifstream known(folder + "/known.tsv");
  int at = 0;
  for (std::string row; std::getline(known, row);) {
    std::istringstream w(row);
    std::string name;
    double volume, surface, size;
    w >> name >> volume >> surface >> size;
    if (name.find("needle") == 0) continue;
    const std::string file = folder + "/" + name + ".brep";
    std::ifstream in(file);
    const std::string text = escaped(in);
    if (largest && (text.size() > largest || at++ % every)) continue;
    if (largest)
      o.case_("{\"file\":" + oracle::str(name) + ",\"volume\":" + oracle::num(volume) + ",\"surface\":" + oracle::num(surface) +
              ",\"size\":" + oracle::num(size) + ",\"brep\":\"" + text + "\"}");
    for (int k = 0; k < n; ++k) {
      std::string spec = random_mesh(r, size);
      const bool is_text = k % 2;
      if (is_text) {
        for (int i = int(r.uniform(1, 5)); i > 0; --i) spec += std::string("+") + STEPS[int(r.uniform(0, 17))] + (r.uniform(0, 1) < .3 ? "+" + random_mesh(r, size) : "");
      } else if (r.uniform(0, 1) < .3) {
        spec = (r.uniform(0, 1) < .3 ? "face" : "") + random_mesh(r, size) + "+" + spec;
      }
      const std::string answer = in_a_child([&] { return case_of(file, spec, is_text); });
      if (!answer.empty()) o.case_(answer);
    }
  }
  o.end();
}

static void cases(const std::string& specs, char** files, int n) {
  oracle::Out o;
  o.begin("meshcheck_relative");
  for (int i = 0; i < n; ++i) {
    if (std::getenv("EMBED")) {
      std::ifstream in(files[i]);
      o.case_("{\"file\":" + oracle::str(stem(files[i])) + ",\"brep\":\"" + escaped(in) + "\"}");
    }
    std::istringstream all(specs);
    for (std::string k; std::getline(all, k, ',');) {
      const std::string answer = in_a_child([&] { return case_of(files[i], k, false); });
      if (!answer.empty()) o.case_(answer);
    }
  }
  o.end();
}

int main(int argc, char** argv) {
  if (argc < 4) return 2;
  if (std::string(argv[1]) == "cases") {
    cases(argv[2], argv + 3, argc - 3);
    return 0;
  }
  if (std::string(argv[1]) == "golden") {
    golden(argv[2], std::atoi(argv[3]), argc > 4 ? std::atoi(argv[4]) : 1, argc > 5 ? std::atoi(argv[5]) : 0, argc > 6 ? std::atoi(argv[6]) : 1);
    return 0;
  }
  if (std::string(argv[1]) == "dump") {
    TopoDS_Shape s = read(argv[3]);
    const Line out = [](const std::string& l) { std::puts(l.c_str()); };
    std::printf("status %d\n", run(s, argv[2]));
    int n = 0;
    for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) { std::printf("face %d\n", n++); face(TopoDS::Face(f.Current()), out); }
    for (TopExp_Explorer e(s, TopAbs_EDGE, TopAbs_FACE); e.More(); e.Next()) { std::puts("free"); free_edge(TopoDS::Edge(e.Current()), out); }
    return 0;
  }
  for (int i = 3; i < argc; ++i) {
    std::istringstream specs(argv[2]);
    for (std::string k; std::getline(specs, k, ',');) {
      TopoDS_Shape s = read(argv[i]);
      const int status = run(s, k);
      if (std::string(argv[1]) == "text") {
        if (std::getenv("SHOW")) BRepTools::Write(s, std::cout, true, true, TopTools_FormatVersion_CURRENT);
        std::printf("%s\t%s\t%d\t %s\n", stem(argv[i]).c_str(), k.c_str(), status, written(s).c_str());
        continue;
      }
      std::string line = stem(argv[i]) + "\t" + k + "\t" + std::to_string(status) + "\t";
      if (std::string(argv[1]) == "box") {
        Bnd_Box b;
        BRepBndLib::Add(s, b, true);
        double v[6] = {};
        if (!b.IsVoid()) b.Get(v[0], v[1], v[2], v[3], v[4], v[5]);
        for (const double x : v) line += bits(x);
        std::puts(line.c_str());
        continue;
      }
      if (std::string(argv[1]) == "onmesh") {
        for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
          TopLoc_Location l;
          const occ::handle<Poly_Triangulation> t = BRep_Tool::Triangulation(TopoDS::Face(f.Current()), l);
          std::ostringstream w;
          try {
            BRepBuilderAPI_MakeShapeOnMesh made(t);
            made.Build();
            if (made.IsDone()) BRepTools::Write(made.Shape(), w, false, false, TopTools_FormatVersion_CURRENT);
            else w << "not done";
          } catch (const Standard_Failure&) { w << "raised"; }
          char h[30];
          std::snprintf(h, sizeof h, " %016llx", static_cast<unsigned long long>(hashed([&](const Line& out) { out(w.str()); })));
          line += h;
        }
        std::puts(line.c_str());
        continue;
      }
      line += part_hashes(s);
      std::puts(line.c_str());
      std::fflush(stdout);
    }
  }
  return 0;
}
