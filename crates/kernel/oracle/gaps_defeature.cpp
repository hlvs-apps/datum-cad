// BRepAlgoAPI_Defeaturing on solids, compounds and compsolids with several features (bores, blind holes, pins, blocks,
// round edges), some of which cannot be taken away.
//   gaps_defeature <how many> [first seed] > gaps_defeature.json
//     {name, brep, remove: [numbers of faces], result: brep or null, warnings, history}
// history: for each face, edge and vertex and solid of the input its modified (m), its generated (g) and its deleted (d)
// state, as numbers in the map of the result.
#include "gchk_bodies.hxx"
#include <BOPAlgo_Builder.hxx>
#include <BRepAlgoAPI_BuilderAlgo.hxx>
#include <BRepAlgoAPI_Defeaturing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <Message_Report.hxx>
#include <Standard_Failure.hxx>
#include <sstream>
using namespace gchk;
typedef NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> Map;

static std::string text(const TopoDS_Shape& s) {
  std::ostringstream w;
  BRepTools::Write(s, w);
  std::string o = "\"";
  for (const char c : w.str()) o += c == '\n' ? "\\n" : std::string(1, c);
  return o + "\"";
}

static std::string history(BRepAlgoAPI_Defeaturing& d, const TopoDS_Shape& input) {
  Map r, all;
  TopExp::MapShapes(d.Shape(), r);
  TopExp::MapShapes(input, all);
  std::string o;
  const auto list = [&](char k, const NCollection_List<TopoDS_Shape>& l) {
    if (l.IsEmpty()) return;
    o += k;
    for (const TopoDS_Shape& s : l) o += std::to_string(r.FindIndex(s)) + ",";
  };
  for (int i = 1; i <= all.Extent(); ++i) {
    o += ";";
    list('m', d.Modified(all(i))), list('g', d.Generated(all(i)));
    if (d.IsDeleted(all(i))) o += "d";
  }
  return o;
}

/// The body with one more feature; the faces of all features are kept up to date.
static bool feature(TopoDS_Shape& s, std::vector<TopoDS_Shape>& gone, std::string& name) {
  const double x = whole(3, 17), y = whole(3, 11);
  const int k = whole(0, 4);
  const auto follow = [&](auto& o, std::vector<TopoDS_Shape> old) {
    std::vector<TopoDS_Shape> now;
    for (const TopoDS_Shape& f : old) {
      if (o.IsDeleted(f)) continue;
      const NCollection_List<TopoDS_Shape>& m = o.Modified(f);
      if (m.IsEmpty()) now.push_back(f);
      for (const TopoDS_Shape& g : m) now.push_back(g);
    }
    return now;
  };
  if (k < 4) {
    const Body t = k == 0 ? cyl(x, y, -1, whole(1, 2), 12) : k == 1 ? cyl(x, y, 4, whole(1, 2), 14) : k == 2 ? box(x, y, 5, 2, 2, 9) : sphere(x, y, 8, 1.5);
    const bool add = k > 0 && yes(0.5);
    name += add ? "+" : "-";
    name += k == 0 ? "bore" : k == 1 ? "blind" : k == 2 ? "block" : "ball";
    BRepAlgoAPI_BooleanOperation o;
    NCollection_List<TopoDS_Shape> p, q;
    p.Append(s), q.Append(t.s);
    o.SetArguments(p), o.SetTools(q), o.SetOperation(add ? BOPAlgo_FUSE : BOPAlgo_CUT), o.SetRunParallel(false), o.Build();
    if (o.HasErrors()) return false;
    gone = follow(o, gone);
    std::vector<TopoDS_Shape> faces;
    for (TopExp_Explorer e(t.s, TopAbs_FACE); e.More(); e.Next()) faces.push_back(e.Current());
    for (const TopoDS_Shape& f : follow(o, faces)) gone.push_back(f);
    s = o.Shape();
  } else {
    name += "-round";
    BRepFilletAPI_MakeFillet f(s);
    std::vector<TopoDS_Edge> edges;
    for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) edges.push_back(TopoDS::Edge(e.Current()));
    const TopoDS_Edge e = edges[whole(0, int(edges.size()) - 1)];
    f.Add(0.8, e), f.Build();
    if (!f.IsDone()) return false;
    gone = follow(f, gone);
    for (const TopoDS_Shape& g : f.Generated(e)) gone.push_back(g);
    s = f.Shape();
  }
  return true;
}

int main(int count, char** v) {
  oracle::Out out;
  out.begin("gaps_defeature");
  const int most = count > 1 ? std::atoi(v[1]) : 24, first = count > 2 ? std::atoi(v[2]) : 1;
  for (int i = first; i < first + most; ++i) {
    // Each in a process of its own: some do not end in OCCT.
    std::fflush(stdout);
    const pid_t child = fork();
    if (child) {
      int status = 0;
      waitpid(child, &status, 0);
      if (WIFSIGNALED(status)) std::fprintf(stderr, "%d: signal %d\n", i, WTERMSIG(status));
      else if (WEXITSTATUS(status) == 1) out.first = false;
      continue;
    }
    const itimerval limit = {{0, 0}, {20, 0}};
    setitimer(ITIMER_VIRTUAL, &limit, nullptr);
    rng = oracle::Rng(i + 77000);
    bool said = false;
    try {
      std::string name = std::to_string(i);
      TopoDS_Shape s;
      switch (i % 6) {
        case 0: s = box(0, 0, 0, 20, 14, 8).s; break;
        case 1: s = up({slab(0, 0, 20, 14, 3)}, 0, 8).s; break;
        case 2: s = cyl(10, 7, 0, 7, 8).s; break;
        case 3: s = join('f', box(0, 0, 0, 20, 14, 8), box(0, 0, 0, 5, 14, 16)).s; break;
        case 4: s = moved(up({blob(0, 0, 8, true)}, 0, 8), shift(10, 7, 0), true).s; break;
        default: s = join('x', box(0, 0, 0, 20, 14, 8), cyl(3, 3, -1, 1.5, 10)).s; break;
      }
      std::vector<TopoDS_Shape> gone;
      bool fine = true;
      for (int n = whole(1, 3); n > 0 && fine; --n) fine = feature(s, gone, name);
      if (!fine) _exit(0);
      const int kind = whole(0, 5);
      if (kind == 1) {  // Two solids that share faces.
        BRepAlgoAPI_BuilderAlgo g;
        NCollection_List<TopoDS_Shape> l;
        l.Append(s), l.Append(box(20, 0, 0, 6, 14, 8).s);
        g.SetArguments(l), g.SetRunParallel(false), g.Build();
        std::vector<TopoDS_Shape> now;
        for (const TopoDS_Shape& f : gone) {
          if (g.Modified(f).IsEmpty() && !g.IsDeleted(f)) now.push_back(f);
          for (const TopoDS_Shape& h : g.Modified(f)) now.push_back(h);
        }
        gone = now, s = g.Shape(), name += " glued";
        if (yes(0.5)) {
          TopoDS_CompSolid c;
          BRep_Builder().MakeCompSolid(c);
          for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) BRep_Builder().Add(c, e.Current());
          s = c, name += " compsolid";
        }
      } else if (kind == 2) {  // A compound with another body and an edge.
        TopoDS_Compound c;
        BRep_Builder().MakeCompound(c);
        BRep_Builder().Add(c, s), BRep_Builder().Add(c, box(40, 0, 0, 6, 14, 8).s);
        if (yes(0.5)) BRep_Builder().Add(c, BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 50), gp_Pnt(0, 5, 50)).Edge());
        s = c, name += " compound";
      }
      Map m;
      TopExp::MapShapes(s, TopAbs_FACE, m);
      std::string numbers;
      std::vector<int> in;
      for (const TopoDS_Shape& f : gone) if (const int n = m.FindIndex(f)) in.push_back(n), numbers += (numbers.empty() ? "" : ",") + std::to_string(n);
      if (whole(0, 5) == 0) in.push_back(whole(1, m.Extent())), numbers += (numbers.empty() ? "" : ",") + std::to_string(in.back());
      if (in.empty()) _exit(0);
      const std::string before = text(s);
      TopoDS_Shape r;
      std::ostringstream w;
      BRepTools::Write(s, w);
      std::istringstream back(w.str());
      BRepTools::Read(r, back, BRep_Builder());
      m.Clear();
      TopExp::MapShapes(r, TopAbs_FACE, m);
      BRepAlgoAPI_Defeaturing d;
      d.SetShape(r), d.SetRunParallel(false);
      for (const int n : in) d.AddFaceToRemove(m(n));
      d.Build();
      out.case_("{\"name\":\"" + name + "\",\"brep\":" + before + ",\"remove\":[" + numbers + "],\"result\":" + (d.HasErrors() ? "null" : text(d.Shape())) +
                ",\"warnings\":" + std::to_string(d.GetReport()->GetAlerts(Message_Warning).Extent()) + ",\"history\":\"" + (d.HasErrors() ? "" : history(d, r)) + "\"}");
      std::fflush(stdout);
      said = true;
    } catch (const Standard_Failure&) {}
    _exit(said);
  }
  out.end();
}
