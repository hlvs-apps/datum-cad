// Booleans on bodies as designs have them (gchk_pairs.hxx).
//   gchk_bool json <family>-<seed> ... > gchk_booleans.json   {name, brep: [first body, tools ...], pts, occt}, as below
//   gchk_bool <family> <seed> <folder>   writes <folder>/<family>-<seed>.{a.brep, t0.brep ..., pts, occt}
// pts: up to 400 points near the surfaces, with what the formulas say of each body: x y z a b (1 inside, 0 outside)
// occt: what OCCT makes of common, fuse, cut and section, a line for each.
#include "gchk_pairs.hxx"
#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <Message_Report.hxx>
#include <Standard_Failure.hxx>
#include <chrono>
#include <fstream>
#include <map>
using namespace gchk;

/// A classifier is kept for each solid: making one takes long.
static bool inside(const TopoDS_Shape& s, const gp_Pnt& p) {
  static std::vector<std::pair<TopoDS_Shape, std::unique_ptr<BRepClass3d_SolidClassifier>>> known;
  for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) {
    BRepClass3d_SolidClassifier* c = nullptr;
    for (auto& k : known) if (k.first.IsEqual(e.Current())) c = k.second.get();
    if (!c) known.push_back({e.Current(), std::make_unique<BRepClass3d_SolidClassifier>(e.Current())}), c = known.back().second.get();
    c->Perform(p, 1e-7);
    if (c->State() == TopAbs_IN) return true;
  }
  return false;
}
static std::string measure(const TopoDS_Shape& s) {
  int n[9] = {0};
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
  TopExp::MapShapes(s, m);
  for (int i = 1; i <= m.Extent(); ++i) ++n[m(i).ShapeType()];
  GProp_GProps v, a, l;
  BRepGProp::VolumeProperties(s, v), BRepGProp::SurfaceProperties(s, a), BRepGProp::LinearProperties(s, l);
  char b[400];
  std::snprintf(b, sizeof b, "%d %d %d %d %d %d %.17g %.17g %.17g %d", n[2], n[3], n[4], n[5], n[6], n[7], v.Mass(), a.Mass(), l.Mass(), int(BRepCheck_Analyzer(s).IsValid()));
  return b;
}

/// What became of the faces, edges and vertices of the arguments: for each its modified, its generated and its deleted
/// state, as numbers in the map of the result.
static std::string history(BRepAlgoAPI_BooleanOperation& b, const std::vector<TopoDS_Shape>& all) {
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> r;
  TopExp::MapShapes(b.Shape(), r);
  std::string o;
  const auto list = [&](char k, const NCollection_List<TopoDS_Shape>& l) {
    if (l.IsEmpty()) return;
    o += k;
    for (const TopoDS_Shape& s : l) o += std::to_string(r.FindIndex(s)) + (s.Orientation() == TopAbs_REVERSED ? "r" : "") + ",";
  };
  for (const TopoDS_Shape& a : all)
    for (const TopAbs_ShapeEnum t : {TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX}) {
      NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
      TopExp::MapShapes(a, t, m);
      for (int i = 1; i <= m.Extent(); ++i) {
        o += ";";
        list('m', b.Modified(m(i))), list('g', b.Generated(m(i)));
        if (b.IsDeleted(m(i))) o += "d";
      }
    }
  o += "|";
  list('s', b.SectionEdges());
  return o;
}

static int one(int family, uint64_t seed, const std::string& base, std::size_t& bodies) {
  Case c;
  try { c = make(family, seed); } catch (const Standard_Failure& e) { std::fprintf(stderr, "%s not made: %s\n", base.c_str(), e.what()); return 1; }
  if (c.a.s.IsNull()) return 1;
  std::vector<TopoDS_Shape> all = {c.a.s};
  for (const Body& t : c.tools) all.push_back(t.s);
  for (const TopoDS_Shape& s : all) {
    if (s.IsNull()) return 1;
    int solids = 0;
    for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) ++solids;
    if (!c.any && (!solids || !BRepCheck_Analyzer(s).IsValid())) { std::fprintf(stderr, "%s: an input is not valid\n", base.c_str()); return 1; }
  }
  // Points on both sides of the surfaces.
  F fb = c.tools[0].f;
  for (std::size_t i = 1; i < c.tools.size(); ++i) fb = fb && c.tools[i].f ? both('f', fb, c.tools[i].f) : F();
  Bnd_Box k;
  for (const TopoDS_Shape& s : all) BRepBndLib::Add(s, k, false);
  double x[6];
  k.Get(x[0], x[1], x[2], x[3], x[4], x[5]);
  const double size = std::max({x[3] - x[0], x[4] - x[1], x[5] - x[2]}), near = std::max(size * 1e-4, 2e-5);
  const auto random = [&]() { return gp_Pnt(real(x[0], x[3]), real(x[1], x[4]), real(x[2], x[5])); };
  const auto inA = [&](const gp_Pnt& p) { return c.a.f ? c.a.f(p) < 0 : inside(c.a.s, p); };
  const auto inB = [&](const gp_Pnt& p) {
    if (fb) return fb(p) < 0;
    for (const Body& t : c.tools) if (t.f ? t.f(p) < 0 : inside(t.s, p)) return true;
    return false; };
  std::ofstream pts(base + ".pts");
  pts.precision(17);
  int wrongA = 0, wrongB = 0, n = 0;
  const int most = c.any ? 0 : c.a.f && fb ? 400 : 120;
  for (int tries = 0; n < most && tries < 4000; ++tries) {
    gp_Pnt p = random();
    if (tries % 4) {  // Go to a surface, and to one side of it.
      const bool ofA = tries % 2;
      gp_Pnt q = random();
      const auto in = [&](const gp_Pnt& r) { return ofA ? inA(r) : inB(r); };
      const bool side = in(p);
      if (in(q) == side) continue;
      for (int i = 0; i < 16; ++i) {
        const gp_Pnt m((p.XYZ() + q.XYZ()) / 2);
        (in(m) == side ? p : q) = m;
      }
      gp_Dir d(real(-1, 1), real(-1, 1), real(-1, 1));
      p.Translate(gp_Vec(d) * near * real(1, 30));
    }
    if (c.a.f && std::abs(c.a.f(p)) < near / 2) continue;
    if (fb && std::abs(fb(p)) < near / 2) continue;
    const bool a = inA(p), b = inB(p);
    ++n;
    if (n % 5 == 0) {  // The inputs have to be what the formulas say.
      wrongA += c.a.f && inside(c.a.s, p) != a;
      bool really = false;
      for (const Body& t : c.tools) really = really || inside(t.s, p);
      wrongB += fb && really != b;
    }
    pts << p.X() << " " << p.Y() << " " << p.Z() << " " << a << " " << b << "\n";
  }
  pts.close();
  if (wrongA + wrongB) { std::fprintf(stderr, "%s: %d and %d points of the inputs are not where the formula has them\n", base.c_str(), wrongA, wrongB); return 1; }
  bodies = all.size();
  for (std::size_t i = 0; i < all.size(); ++i) {  // Read back: the text has fewer digits, and the port reads it too.
    const std::string file = base + (i ? ".t" + std::to_string(i - 1) : ".a") + ".brep";
    BRepTools::Write(all[i], file.c_str());
    BRepTools::Read(all[i], file.c_str(), BRep_Builder());
  }
  std::ofstream o(base + ".occt");
  o.precision(17);
  o << "family " << c.family << " formula " << (c.a.f && fb) << " fuzzy " << c.fuzzy << " glue " << c.glue << "\n";
  for (const char* op : {"common", "fuse", "cut", "section"}) {
    int pipes[2];
    if (pipe(pipes)) return 2;
    const pid_t child = fork();
    if (child == 0) {
      const itimerval limit = {{0, 0}, {30, 0}};
      setitimer(ITIMER_VIRTUAL, &limit, nullptr);
      std::string said;
      try {
        NCollection_List<TopoDS_Shape> p, q;
        p.Append(all[0]);
        for (std::size_t i = 1; i < all.size(); ++i) q.Append(all[i]);
        BRepAlgoAPI_BooleanOperation b;
        b.SetArguments(p), b.SetTools(q), b.SetRunParallel(false), b.SetNonDestructive(true), b.SetFuzzyValue(c.fuzzy), b.SetGlue(BOPAlgo_GlueEnum(c.glue));
        b.SetOperation(op[0] == 's' ? BOPAlgo_SECTION : op[1] == 'o' ? BOPAlgo_COMMON : op[0] == 'f' ? BOPAlgo_FUSE : BOPAlgo_CUT);
        const auto start = std::chrono::steady_clock::now();
        b.Build();
        const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        if (b.HasErrors()) said = "errors";
        else {
          said = measure(b.Shape());
          std::string marks;
          std::ifstream in(base + ".pts");
          double x, y, z;
          int sa, sb, wrong = 0;
          if (op[0] != 's') while (in >> x >> y >> z >> sa >> sb) {
            const bool right = op[1] == 'o' ? sa && sb : op[0] == 'f' ? sa || sb : sa && !sb;
            wrong += inside(b.Shape(), gp_Pnt(x, y, z)) != right;
          }
          said += " wrong " + std::to_string(wrong) + " seconds " + std::to_string(t) + " history " + history(b, all);
        }
      } catch (const Standard_Failure& e) { said = std::string("exception ") + e.what(); }
      (void)!write(pipes[1], said.data(), said.size());
      _exit(0);
    }
    close(pipes[1]);
    std::string said;
    char buffer[4000];
    for (ssize_t r; (r = read(pipes[0], buffer, sizeof buffer)) > 0;) said.append(buffer, r);
    close(pipes[0]);
    int status = 0;
    waitpid(child, &status, 0);
    if (WIFSIGNALED(status)) said = WTERMSIG(status) == SIGVTALRM ? "hang" : "crash";
    o << op << " " << said << "\n";
  }
  return 0;
}

/// The content of a file as a string of JSON; the file is deleted.
static std::string taken(const std::string& file) {
  std::ifstream in(file);
  std::string o = "\"";
  for (char c; in.get(c);) o += c == '\n' ? std::string("\\n") : std::string(1, c);
  std::remove(file.c_str());
  return o + "\"";
}

int main(int count, char** v) {
  std::size_t bodies = 0;
  if (std::string(v[1]) != "json") return one(std::atoi(v[1]), std::atoll(v[2]), std::string(v[3]) + "/" + v[1] + "-" + v[2], bodies);
  const char* folder = std::getenv("TMPDIR");
  const std::string base = std::string(folder ? folder : "/tmp") + "/gchk-" + std::to_string(getpid());
  oracle::Out out;
  out.begin("gchk_booleans");
  for (int i = 2; i < count; ++i) {
    const std::string name = v[i];
    const std::size_t dash = name.find('-');
    if (one(std::atoi(name.c_str()), std::atoll(name.c_str() + dash + 1), base, bodies)) continue;
    std::string breps = taken(base + ".a.brep");
    for (std::size_t t = 0; t + 1 < bodies; ++t) breps += "," + taken(base + ".t" + std::to_string(t) + ".brep");
    const std::string pts = taken(base + ".pts");
    out.case_("{\"name\":\"" + name + "\",\"brep\":[" + breps + "],\"pts\":" + pts + ",\"occt\":" + taken(base + ".occt") + "}");
  }
  out.end();
  return 0;
}
