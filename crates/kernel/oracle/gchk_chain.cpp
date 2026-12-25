// Booleans one after the other, each on the result of the one before as it lies in memory, as a design is built.
//   gchk_chain <seed> ... > gchk_chain.json
//     {name, brep: [bodies], ops: a letter for each body after the first (c common, f fuse, x cut), pts, occt}
// pts: points near the surfaces of the last result: x y z inside, by the formulas; occt: counts, volume, area, validity
// and wrong points of the last result, as gchk_bool has them.
#include "gchk_pairs.hxx"
#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <sstream>
using namespace gchk;

static std::string text(const TopoDS_Shape& s) {
  std::ostringstream w;
  BRepTools::Write(s, w);
  std::string o = "\"";
  for (const char c : w.str()) o += c == '\n' ? "\\n" : std::string(1, c);
  return o + "\"";
}
static bool one(const std::string& name, oracle::Out& out) {
  rng = oracle::Rng(std::atoll(name.c_str()) * 7919 + 5);
  for (int i = 0; i < 5; ++i) rng.next();
  const int kind = whole(0, 3), steps = whole(3, 9);
  const gp_Trsf t = yes(0.4) ? anyhow() : gp_Trsf();
  const bool copy = yes(0.5);
  std::vector<Body> b;
  std::string ops;
  b.push_back(kind == 0 ? prim(whole(0, 9)) : kind == 1 ? up({slab(0, 0, 30, 20, whole(1, 4))}, 0, 6) : kind == 2 ? rounded(0, 0, 0, 30, 20, 8, 2) : box(0, 0, 0, 30, 20, 6));
  for (int i = 0; i < steps; ++i) {
    if (kind == 0) b.push_back(moved(yes(0.8) ? prim(whole(0, 9)) : part(), shift(whole(-4, 4), whole(-4, 4), whole(-4, 4)) * turn(whole(0, 2), whole(0, 4) * M_PI / 4), true)), ops += "cffxx"[whole(0, 4)];
    else if (yes(0.25) && b.size() > 2) b.push_back(b[whole(1, int(b.size()) - 1)]), ops += "fx"[whole(0, 1)];
    else b.push_back(tool_on_plate()), ops += "fxx"[whole(0, 2)];
  }
  std::string breps;
  for (Body& x : b) {
    x = moved(x, t, copy);
    breps += (breps.empty() ? "" : ",") + text(x.s);
    std::ostringstream w;  // What the port reads: a direction that is read again differs in the last digit.
    BRepTools::Write(x.s, w);
    std::istringstream back(w.str());
    x.s = TopoDS_Shape();
    BRepTools::Read(x.s, back, BRep_Builder());
  }
  TopoDS_Shape s = b[0].s;
  F f = b[0].f;
  for (std::size_t i = 1; i < b.size(); ++i) {
    BRepAlgoAPI_BooleanOperation o;
    NCollection_List<TopoDS_Shape> p, q;
    p.Append(s), q.Append(b[i].s);
    o.SetArguments(p), o.SetTools(q), o.SetRunParallel(false), o.SetNonDestructive(true);
    o.SetOperation(ops[i - 1] == 'c' ? BOPAlgo_COMMON : ops[i - 1] == 'f' ? BOPAlgo_FUSE : BOPAlgo_CUT);
    o.Build();
    if (o.HasErrors()) { std::fprintf(stderr, "%s: refused\n", name.c_str()); return false; }
    s = o.Shape(), f = both(ops[i - 1], f, b[i].f);
  }
  std::vector<std::unique_ptr<BRepClass3d_SolidClassifier>> solids;
  for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) solids.push_back(std::make_unique<BRepClass3d_SolidClassifier>(e.Current()));
  Bnd_Box k;
  BRepBndLib::Add(b[0].s, k), BRepBndLib::Add(b[1].s, k);
  double x[6];
  k.Get(x[0], x[1], x[2], x[3], x[4], x[5]);
  const double near = 2e-3;
  std::string pts;
  int wrong = 0;
  for (int n = 0, tries = 0; n < 150 && tries < 3000; ++tries) {
    const auto random = [&]() { return gp_Pnt(real(x[0], x[3]), real(x[1], x[4]), real(x[2], x[5])); };
    gp_Pnt p = random(), q = random();
    if (tries % 3) {
      const bool side = f(p) < 0;
      if ((f(q) < 0) == side) continue;
      for (int i = 0; i < 16; ++i) {
        const gp_Pnt m((p.XYZ() + q.XYZ()) / 2);
        ((f(m) < 0) == side ? p : q) = m;
      }
      p.Translate(gp_Vec(gp_Dir(real(-1, 1), real(-1, 1), real(-1, 1))) * near * real(1, 30));
    }
    const double d = f(p);
    if (std::abs(d) < near / 2) continue;
    ++n;
    bool in = false;
    for (auto& c : solids) c->Perform(p, 1e-7), in = in || c->State() == TopAbs_IN;
    wrong += in != (d < 0);
    char l[120];
    std::snprintf(l, sizeof l, "%.17g %.17g %.17g %d\\n", p.X(), p.Y(), p.Z(), int(d < 0));
    pts += l;
  }
  int n[9] = {0};
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
  TopExp::MapShapes(s, m);
  for (int i = 1; i <= m.Extent(); ++i) ++n[m(i).ShapeType()];
  GProp_GProps v, a, l;
  BRepGProp::VolumeProperties(s, v), BRepGProp::SurfaceProperties(s, a), BRepGProp::LinearProperties(s, l);
  char w[400];
  std::snprintf(w, sizeof w, "chain %d %d %d %d %d %d %.17g %.17g %.17g %d wrong %d", n[2], n[3], n[4], n[5], n[6], n[7], v.Mass(), a.Mass(), l.Mass(), int(BRepCheck_Analyzer(s).IsValid()), wrong);
  out.case_("{\"name\":\"" + name + "\",\"brep\":[" + breps + "],\"ops\":\"" + ops + "\",\"pts\":\"" + pts + "\",\"occt\":\"" + w + "\"}");
  return true;
}

int main(int count, char** v) {
  oracle::Out out;
  out.begin("gchk_chain");
  for (int i = 1; i < count; ++i) {
    std::fflush(stdout);
    const pid_t child = fork();
    if (child) {
      int status = 0;
      waitpid(child, &status, 0);
      if (WIFSIGNALED(status)) std::fprintf(stderr, "%s: signal %d\n", v[i], WTERMSIG(status));
      else if (WEXITSTATUS(status) == 1) out.first = false;
      continue;
    }
    const itimerval limit = {{0, 0}, {40, 0}};
    setitimer(ITIMER_VIRTUAL, &limit, nullptr);
    bool said = false;
    try { said = one(v[i], out); } catch (const Standard_Failure& e) { std::fprintf(stderr, "%s: %s\n", v[i], e.what()); }
    std::fflush(stdout);
    _exit(said);
  }
  out.end();
}
