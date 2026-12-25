// BOPAlgo_MakePeriodic and BOPAlgo_MakeConnected on blocks with bores, pins and grooves that reach their sides.
//   gaps_periodic <how many> > gaps_periodic.json
//     {name, args: [brep, ...], connected, periodic, period, trimmed, first: three each, repeat: [[direction, times], ...],
//      result: brep or null, warnings, history, twins}
// history: as in gaps_defeature, for the shapes of the arguments. twins: for each shape of the result the numbers of its
// twins, or, with connected, the numbers of its origins, and of the solids on its positive and its negative side, among
// the shapes of the arguments.
#include "gchk_bodies.hxx"
#include <BOPAlgo_MakeConnected.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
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
static std::string numbers(const Map& m, const List& l) {
  std::string n;
  for (const TopoDS_Shape& s : l) n += std::to_string(m.FindIndex(s)) + ",";
  return n;
}

int main(int count, char** v) {
  oracle::Out out;
  out.begin("gaps_periodic");
  const int most = count > 1 ? std::atoi(v[1]) : 24;
  for (int i = 1; i <= most; ++i) {
    rng = oracle::Rng(i + 33000);
    try {
      const bool connected = yes(0.5);
      std::vector<TopoDS_Shape> args;
      Body b = box(0, 0, 0, 10, 8, 6);
      for (int n = whole(0, 2); n > 0; --n) {
        const int k = whole(0, 3);
        const double y = whole(1, 7), z = whole(1, 5), x = whole(1, 9);
        const Body t = k == 0 ? moved(cyl(0, 0, -1, 1, 5), shift(0, y, z) * turn(1, M_PI / 2), true) : k == 1 ? cyl(x, y, -1, 1, 4) : k == 2 ? sphere(whole(0, 1) * 10, y, z, 1) : box(-1, y, 5, 3, 1, 3);
        b = join('x', b, t);
      }
      args.push_back(b.s);
      if (connected) {
        args.push_back(yes(0.5) ? box(10, 0, 0, 4, 8, 6).s : box(0, 0, 6, 10, 4, 3).s);
        if (yes(0.3)) args.push_back(box(0, 8, 0, 10, 2, 6).s);
      }
      std::string breps;
      for (TopoDS_Shape& s : args) {
        std::ostringstream w;
        BRepTools::Write(s, w);
        std::istringstream back(w.str());
        TopoDS_Shape r;
        BRepTools::Read(r, back, BRep_Builder());
        s = r, breps += (breps.empty() ? "" : ",") + text(r);
      }
      BOPAlgo_MakePeriodic::PeriodicityParams p;
      Bnd_Box k;
      for (const TopoDS_Shape& s : args) BRepBndLib::Add(s, k);
      double x[6];
      k.Get(x[0], x[1], x[2], x[3], x[4], x[5]);
      std::string periodic, period, trimmed, first;
      for (int d = 0; d < 3; ++d) {
        p.myPeriodic[d] = yes(0.6);
        p.myIsTrimmed[d] = !p.myPeriodic[d] || yes(0.7);
        const double full = std::round(x[d + 3] - x[d]);
        p.myPeriod[d] = p.myPeriodic[d] ? (p.myIsTrimmed[d] ? full : full - 2) : 0, p.myPeriodFirst[d] = p.myIsTrimmed[d] ? 0 : 1;
        periodic += (d ? "," : "") + std::string(p.myPeriodic[d] ? "true" : "false"), period += (d ? "," : "") + oracle::num(p.myPeriod[d]);
        trimmed += (d ? "," : "") + std::string(p.myIsTrimmed[d] ? "true" : "false"), first += (d ? "," : "") + oracle::num(p.myPeriodFirst[d]);
      }
      std::string repeat;
      std::vector<std::pair<int, int>> times;
      for (int n = whole(0, 2); n > 0; --n) times.push_back({whole(0, 2), whole(-1, 2)}), repeat += (repeat.empty() ? "[" : ",[") + std::to_string(times.back().first) + "," + std::to_string(times.back().second) + "]";
      Map in, r;
      for (const TopoDS_Shape& s : args) TopExp::MapShapes(s, in);
      TopoDS_Shape result;
      std::string h, twins;
      int warnings = 0;
      const auto history = [&](const occ::handle<BRepTools_History>& of) {
        TopExp::MapShapes(result, r);
        for (int j = 1; j <= in.Extent(); ++j) {
          h += ";";
          if (!BRepTools_History::IsSupportedType(in(j)) || of.IsNull()) continue;
          if (!of->Modified(in(j)).IsEmpty()) h += "m" + numbers(r, of->Modified(in(j)));
          if (!of->Generated(in(j)).IsEmpty()) h += "g" + numbers(r, of->Generated(in(j)));
          if (of->IsRemoved(in(j))) h += "d";
        }
      };
      if (connected) {
        BOPAlgo_MakeConnected c;
        for (const TopoDS_Shape& s : args) c.AddArgument(s);
        c.SetRunParallel(false), c.Perform();
        if (yes(0.7)) {
          c.MakePeriodic(p);
          for (const auto& t : times) c.RepeatShape(t.first, t.second);
        } else {
          periodic = "";
        }
        if (!c.HasErrors()) {
          result = c.PeriodicShape(), warnings = c.GetReport()->GetAlerts(Message_Warning).Extent();
          history(c.History());
          for (int j = 1; j <= r.Extent(); ++j) twins += ";m" + numbers(in, c.GetOrigins(r(j))) + "g" + numbers(in, c.MaterialsOnPositiveSide(r(j))) + "d" + numbers(in, c.MaterialsOnNegativeSide(r(j)));
        }
      } else {
        BOPAlgo_MakePeriodic c;
        c.SetShape(args[0]), c.SetPeriodicityParameters(p), c.SetRunParallel(false), c.Perform();
        if (!c.HasErrors()) {
          result = c.Shape();
          for (const auto& t : times) result = c.RepeatShape(t.first, t.second);
          warnings = c.GetReport()->GetAlerts(Message_Warning).Extent();
          history(c.History());
          for (int j = 1; j <= r.Extent(); ++j) twins += ";m" + numbers(r, c.GetTwins(r(j)));
        }
      }
      out.case_("{\"name\":\"" + std::to_string(i) + "\",\"args\":[" + breps + "],\"connected\":" + (connected ? "true" : "false") + ",\"periodic\":[" + periodic + "],\"period\":[" + period +
                "],\"trimmed\":[" + trimmed + "],\"first\":[" + first + "],\"repeat\":[" + repeat + "],\"result\":" + (result.IsNull() ? "null" : text(result)) + ",\"warnings\":" +
                std::to_string(warnings) + ",\"history\":\"" + h + "\",\"twins\":\"" + twins + "\"}");
    } catch (const Standard_Failure& e) { std::fprintf(stderr, "%d: %s\n", i, e.what()); }
  }
  out.end();
}
