// The tools beside the booleans, on the bodies of gchk_pairs.hxx.
//   gchk_tools <kind>-<family>-<seed> ... > gchk_tools.json   {name, args: [breps], flags, result: brep or null, said}
// Kinds: volume   BOPAlgo_MakerVolume from the loose faces of the bodies
//        wires    BOPAlgo_Tools::EdgesToWires and WiresToFaces from the lines in which planes cut the first body
//        fuse     BRepAlgoAPI_BuilderAlgo with boxes that lean (SetUseOBB), its result simplified with the tolerance as it is
//        inside   BOPAlgo_Tools::ClassifyFaces: the faces of all pieces against the solids among them
//        ray      IntCurvesFace_ShapeIntersector, one after the other: PerformNearest, then Perform
#include "gchk_pairs.hxx"
#include <BOPAlgo_MakerVolume.hxx>
#include <BOPAlgo_Tools.hxx>
#include <BRepAlgoAPI_BuilderAlgo.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <IntTools_Context.hxx>
#include <Standard_Failure.hxx>
#include <sstream>
using namespace gchk;
typedef NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> Map;
typedef NCollection_List<TopoDS_Shape> List;

static std::string text(const TopoDS_Shape& s) {
  std::ostringstream w;
  BRepTools::Write(s, w);
  std::string o = "\"";
  for (const char c : w.str()) o += c == '\n' ? "\\n" : std::string(1, c);
  return o + "\"";
}
static TopoDS_Shape again(const TopoDS_Shape& s) {
  std::ostringstream w;
  BRepTools::Write(s, w);
  std::istringstream back(w.str());
  TopoDS_Shape r;
  BRepTools::Read(r, back, BRep_Builder());
  return r;
}
static TopoDS_Shape together(const TopoDS_Shape& s, TopAbs_ShapeEnum type, double part) {
  Map m;
  TopExp::MapShapes(s, type, m);
  TopoDS_Compound c;
  BRep_Builder().MakeCompound(c);
  for (int i = 1; i <= m.Extent(); ++i) if (yes(part)) BRep_Builder().Add(c, m(i));
  return c;
}

static bool one(const std::string& name, oracle::Out& out) {
  const std::size_t d = name.find('-'), e = name.find('-', d + 1);
  const std::string kind = name.substr(0, d);
  Case c = make(std::atoi(name.c_str() + d + 1), std::atoll(name.c_str() + e + 1));
  if (c.a.s.IsNull()) return false;
  std::vector<TopoDS_Shape> args = {c.a.s};
  for (const Body& t : c.tools) args.push_back(t.s);
  std::string flags, said, result = "null";
  const auto put = [&](std::string& s, double x) { s += (s.empty() ? "" : ",") + oracle::num(x); };
  if (kind == "volume") {
    const double part = yes(0.7) ? 1 : 0.8;
    for (TopoDS_Shape& s : args) s = together(s, TopAbs_FACE, part);
    if (yes(0.4)) args.push_back(together(args[0], TopAbs_EDGE, 0.3));
  }
  if (kind == "wires") {
    TopoDS_Compound k;
    BRep_Builder().MakeCompound(k);
    Bnd_Box b;
    BRepBndLib::Add(c.a.s, b);
    const gp_Pnt lo = b.CornerMin(), hi = b.CornerMax();
    for (int i = whole(1, 3); i > 0; --i) {
      const gp_Pnt p(real(lo.X(), hi.X()), real(lo.Y(), hi.Y()), real(lo.Z(), hi.Z()));
      const int a = whole(0, 3);
      BRepAlgoAPI_Section x(c.a.s, gp_Pln(p, a < 3 ? gp_Dir(a == 0, a == 1, a == 2) : gp_Dir(real(-1, 1), real(-1, 1), 1)), true);
      if (x.HasErrors()) continue;
      for (TopExp_Explorer q(x.Shape(), TopAbs_EDGE); q.More(); q.Next()) BRep_Builder().Add(k, q.Current());
    }
    args = {k};
  }
  std::string breps;
  for (TopoDS_Shape& s : args) breps += (breps.empty() ? "" : ",") + text(s), s = again(s);  // What the port reads.
  List l;
  for (const TopoDS_Shape& s : args) l.Append(s);
  if (kind == "volume") {
    const bool cut = yes(0.8), avoid = yes(0.5);
    put(flags, cut), put(flags, avoid);
    BOPAlgo_MakerVolume m;
    m.SetArguments(l), m.SetIntersect(cut), m.SetAvoidInternalShapes(avoid), m.SetRunParallel(false), m.SetNonDestructive(true);
    m.Perform();
    if (!m.HasErrors()) result = text(m.Shape());
  } else if (kind == "wires") {
    const bool shared = yes(0.3);
    put(flags, shared);
    TopoDS_Shape w, f;
    put(said, BOPAlgo_Tools::EdgesToWires(args[0], w, shared));
    if (!w.IsNull()) {
      Map m;
      TopExp::MapShapes(w, TopAbs_WIRE, m);
      put(said, m.Extent());
      put(said, BOPAlgo_Tools::WiresToFaces(w, f));
      if (!f.IsNull()) result = text(f);
    }
  } else if (kind == "fuse" || kind == "inside") {
    BRepAlgoAPI_BuilderAlgo b;
    b.SetArguments(l), b.SetRunParallel(false), b.SetNonDestructive(true), b.SetUseOBB(yes(0.5) || kind == "inside");
    b.Build();
    if (b.HasErrors()) return false;
    if (kind == "fuse") {
      const bool edges = yes(0.6), faces = !edges || yes(0.8);
      put(flags, edges), put(flags, faces);
      b.SimplifyResult(edges, faces);
      result = text(b.Shape());
    } else {
      breps = text(b.Shape());
      const TopoDS_Shape s = again(b.Shape());
      Map f, v;
      TopExp::MapShapes(s, TopAbs_FACE, f), TopExp::MapShapes(s, TopAbs_SOLID, v);
      List faces, solids;
      for (int i = 1; i <= f.Extent(); ++i) faces.Append(f(i));
      for (int i = 1; i <= v.Extent(); ++i) solids.Append(v(i));
      occ::handle<IntTools_Context> x = new IntTools_Context;
      NCollection_IndexedDataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> in;
      BOPAlgo_Tools::ClassifyFaces(faces, solids, false, x, in);
      for (int i = 1; i <= in.Extent(); ++i) {
        put(said, -v.FindIndex(in.FindKey(i)));
        for (const TopoDS_Shape& g : in(i)) put(said, f.FindIndex(g));
      }
    }
  } else {
    Bnd_Box b;
    BRepBndLib::Add(args[0], b);
    const gp_Pnt lo = b.CornerMin(), hi = b.CornerMax();
    Map f;
    TopExp::MapShapes(args[0], TopAbs_FACE, f);
    IntCurvesFace_ShapeIntersector x;
    x.Load(args[0], 1e-7);
    for (int i = 0; i < 25; ++i) {
      const auto some = [&]() { return gp_Pnt(real(lo.X(), hi.X()), real(lo.Y(), hi.Y()), real(lo.Z(), hi.Z())); };
      const int a = whole(0, 5);
      const gp_Pnt p = some();
      const gp_Dir n = a < 3 ? gp_Dir(a == 0, a == 1, a == 2) : gp_Dir(gp_Vec(p, some())), w(n.X(), n.Y(), n.Z());
      const double from = yes(0.5) ? 0 : -1e9;
      for (const double y : {p.X(), p.Y(), p.Z(), n.X(), n.Y(), n.Z(), from}) put(flags, y);
      if (i % 3) x.PerformNearest(gp_Lin(p, w), from, 1e9); else x.Perform(gp_Lin(p, w), from, 1e9);
      put(said, x.IsDone()), put(said, x.NbPnt());
      for (int k = 1; k <= x.NbPnt(); ++k) put(said, f.FindIndex(x.Face(k))), put(said, x.WParameter(k)), put(said, x.UParameter(k)), put(said, x.VParameter(k)), put(said, int(x.State(k))), put(said, int(x.Transition(k)));
    }
  }
  out.case_("{\"name\":\"" + name + " " + c.family + "\",\"args\":[" + breps + "],\"flags\":[" + flags + "],\"result\":" + result + ",\"said\":[" + said + "]}");
  return true;
}

int main(int count, char** v) {
  oracle::Out out;
  out.begin("gchk_tools");
  for (int i = 1; i < count; ++i) {
    std::fflush(stdout);
    const pid_t child = fork();  // Some do not end, or crash.
    if (child) {
      int status = 0;
      waitpid(child, &status, 0);
      if (WIFSIGNALED(status)) std::fprintf(stderr, "%s: signal %d\n", v[i], WTERMSIG(status));
      else if (WEXITSTATUS(status) == 1) out.first = false;
      continue;
    }
    const itimerval limit = {{0, 0}, {20, 0}};
    setitimer(ITIMER_VIRTUAL, &limit, nullptr);
    bool said = false;
    try { said = one(v[i], out); } catch (const Standard_Failure& e) { std::fprintf(stderr, "%s: %s\n", v[i], e.what()); }
    std::fflush(stdout);
    _exit(said);
  }
  out.end();
}
