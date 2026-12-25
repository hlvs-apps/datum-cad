// BRepAlgoAPI_BooleanOperation::SimplifyResult on the pairs of gchk_pairs.hxx.
//   gaps_simplify <family>-<seed> ... > gaps_simplify.json
//     {name, args: [brep, ...], op, fuzzy, glue, edges, faces, result: brep, warnings, history, section: numbers}
// history: as in gaps_defeature, for the shapes of the arguments; section: the numbers of SectionEdges in the result.
#include "gchk_pairs.hxx"
#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <Message_Report.hxx>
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

int main(int count, char** v) {
  oracle::Out out;
  out.begin("gaps_simplify");
  for (int i = 1; i < count; ++i) {
    const std::string name = v[i];
    std::fflush(stdout);
    const pid_t child = fork();
    if (child) {
      int status = 0;
      waitpid(child, &status, 0);
      if (WIFSIGNALED(status)) std::fprintf(stderr, "%s: signal %d\n", v[i], WTERMSIG(status));
      else if (WEXITSTATUS(status) == 1) out.first = false;
      continue;
    }
    const itimerval limit = {{0, 0}, {20, 0}};
    setitimer(ITIMER_VIRTUAL, &limit, nullptr);
    try {
      Case c = make(std::atoi(name.c_str()), std::atoll(name.c_str() + name.find('-') + 1));
      std::vector<TopoDS_Shape> args = {c.a.s};
      for (const Body& t : c.tools) args.push_back(t.s);
      std::string breps;
      for (TopoDS_Shape& s : args) {
        std::ostringstream w;
        BRepTools::Write(s, w);
        std::istringstream back(w.str());
        TopoDS_Shape r;
        BRepTools::Read(r, back, BRep_Builder());
        s = r, breps += (breps.empty() ? "" : ",") + text(s);
      }
      const int op = whole(0, 2), parts = whole(0, 3);
      const bool edges = parts != 1, faces = parts != 2;
      List p, q;
      p.Append(args[0]);
      for (std::size_t k = 1; k < args.size(); ++k) q.Append(args[k]);
      BRepAlgoAPI_BooleanOperation b;
      b.SetArguments(p), b.SetTools(q), b.SetRunParallel(false), b.SetNonDestructive(true), b.SetFuzzyValue(c.fuzzy), b.SetGlue(BOPAlgo_GlueEnum(c.glue));
      b.SetOperation(op == 0 ? BOPAlgo_COMMON : op == 1 ? BOPAlgo_FUSE : BOPAlgo_CUT);
      b.Build();
      if (b.HasErrors()) _exit(0);
      b.SimplifyResult(edges, faces);
      std::string h, section;
      Map r;
      TopExp::MapShapes(b.Shape(), r);
      const auto numbers = [&](const List& l) {
        std::string n;
        for (const TopoDS_Shape& s : l) n += std::to_string(r.FindIndex(s)) + ",";
        return n;
      };
      for (const TopoDS_Shape& a : args) {
        Map all;
        TopExp::MapShapes(a, all);
        for (int k = 1; k <= all.Extent(); ++k) {
          h += ";";
          if (!b.Modified(all(k)).IsEmpty()) h += "m" + numbers(b.Modified(all(k)));
          if (!b.Generated(all(k)).IsEmpty()) h += "g" + numbers(b.Generated(all(k)));
          if (b.IsDeleted(all(k))) h += "d";
        }
      }
      out.case_("{\"name\":\"" + name + " " + c.family + "\",\"args\":[" + breps + "],\"op\":" + std::to_string(op) + ",\"fuzzy\":" + oracle::num(c.fuzzy) + ",\"glue\":" + std::to_string(c.glue) +
                ",\"edges\":" + (edges ? "true" : "false") + ",\"faces\":" + (faces ? "true" : "false") + ",\"result\":" + text(b.Shape()) +
                ",\"warnings\":" + std::to_string(b.GetReport()->GetAlerts(Message_Warning).Extent()) + ",\"history\":\"" + h + "\",\"section\":\"" + numbers(b.SectionEdges()) + "\"}");
      std::fflush(stdout);
    } catch (const Standard_Failure&) { _exit(0); }
    _exit(1);
  }
  out.end();
}
