// BOPAlgo_CellsBuilder on solids, faces in one plane, faces on one cylinder, edges on one line or circle, and mixtures.
//   gaps_cells <how many> > gaps_cells.json
//     {name, args: [brep, ...], steps: [text, ...], result: brep, warnings, history}
// steps: "add <taken> <avoided> <material> <update>", "all <material> <update>", "remove <taken> <avoided>", "bounds",
// "containers"; the taken and avoided arguments as digits, "-" for none.
// history: as in gaps_defeature, for the shapes of the arguments.
#include "gchk_bodies.hxx"
#include <BOPAlgo_CellsBuilder.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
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

static TopoDS_Shape argument(int kind) {
  switch (kind) {
    case 0: return box(whole(0, 3), whole(0, 3), whole(0, 2), whole(2, 5), whole(2, 5), whole(2, 4)).s;
    case 1: return cyl(whole(0, 4), whole(0, 4), 0, whole(1, 3), whole(3, 6)).s;
    case 2: return sphere(whole(0, 4), whole(0, 4), whole(0, 3), whole(1, 3)).s;
    case 3: {  // A rectangle in the plane z = 0.
      const double x = whole(0, 4), y = whole(0, 4);
      return BRepBuilderAPI_MakeFace(gp_Pln(gp::XOY()), x, x + whole(1, 4), y, y + whole(1, 4)).Face();
    }
    case 4: {  // A disc there.
      const TopoDS_Edge e = BRepBuilderAPI_MakeEdge(gp_Circ(at(whole(0, 4), whole(0, 4), 0), whole(1, 3))).Edge();
      return BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(e).Wire(), true).Face();
    }
    case 5: {  // A piece of one cylinder.
      const double u = 0.7 * whole(0, 5), v = whole(0, 4);
      return BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(gp::XOY()), 3), u, u + 0.7 * whole(1, 3), v, v + whole(1, 3)).Face();
    }
    case 6: {  // A piece of the x axis.
      const double x = whole(0, 5);
      return BRepBuilderAPI_MakeEdge(gp_Pnt(x, 0, 0), gp_Pnt(x + whole(1, 4), 0, 0)).Edge();
    }
    default: {  // A piece of one circle.
      const double a = 0.6 * whole(0, 5);
      return BRepBuilderAPI_MakeEdge(gp_Circ(at(0, 0, 0), 4), a, a + 0.6 * whole(1, 4)).Edge();
    }
  }
}

int main(int count, char** v) {
  oracle::Out out;
  out.begin("gaps_cells");
  const int most = count > 1 ? std::atoi(v[1]) : 24;
  for (int i = 1; i <= most; ++i) {
    rng = oracle::Rng(i + 51000);
    try {
      const int family = i % 6, n = whole(2, 4);
      std::vector<TopoDS_Shape> args;
      std::string breps, steps;
      for (int k = 0; k < n; ++k) {
        const int kind = family == 0 ? whole(0, 2) : family == 1 ? whole(3, 4) : family == 2 ? 5 : family == 3 ? 6 : family == 4 ? 7 : whole(0, 6);
        std::ostringstream w;
        BRepTools::Write(argument(kind), w);
        std::istringstream back(w.str());
        TopoDS_Shape r;
        BRepTools::Read(r, back, BRep_Builder());
        args.push_back(r), breps += (k ? "," : "") + text(r);
      }
      BOPAlgo_CellsBuilder c;
      for (const TopoDS_Shape& s : args) c.AddArgument(s);
      c.SetRunParallel(false);
      c.Perform();
      const auto pick = [&](std::string& name, double p, const std::string& without) {
        List l;
        for (int k = 0; k < n; ++k) if (without.find(char('0' + k)) == std::string::npos && yes(p)) l.Append(args[k]), name += char('0' + k);
        if (name.empty()) name = "-";
        return l;
      };
      const int nb = c.HasErrors() ? 0 : whole(1, 6);
      for (int k = 0; k <= nb && !c.HasErrors(); ++k) {
        const int what = k == nb ? whole(0, 1) + 3 : k == 0 ? whole(0, 1) : whole(0, 3);
        std::string take, avoid, step;
        if (what == 0) {
          const List a = pick(take, 0.5, ""), b = pick(avoid, 0.4, take);
          const int material = whole(0, 2);
          const bool update = whole(0, 2) == 0;
          c.AddToResult(a, b, material, update);
          step = "add " + take + " " + avoid + " " + std::to_string(material) + " " + std::to_string(update);
        } else if (what == 1) {
          const int material = whole(0, 2);
          const bool update = yes(0.5);
          c.AddAllToResult(material, update);
          step = "all " + std::to_string(material) + " " + std::to_string(update);
        } else if (what == 2) {
          const List a = pick(take, 0.5, ""), b = pick(avoid, 0.4, take);
          c.RemoveFromResult(a, b);
          step = "remove " + take + " " + avoid;
        } else if (what == 3) {
          c.RemoveInternalBoundaries(), step = "bounds";
        } else {
          c.MakeContainers(), step = "containers";
        }
        steps += (steps.empty() ? "\"" : ",\"") + step + "\"";
      }
      std::string h;
      if (!c.HasErrors()) {
        Map r;
        TopExp::MapShapes(c.Shape(), r);
        const auto list = [&](char k, const List& l) {
          if (l.IsEmpty()) return;
          h += k;
          for (const TopoDS_Shape& s : l) h += std::to_string(r.FindIndex(s)) + ",";
        };
        for (const TopoDS_Shape& a : args) {
          Map all;
          TopExp::MapShapes(a, all);
          for (int k = 1; k <= all.Extent(); ++k) {
            h += ";";
            list('m', c.Modified(all(k))), list('g', c.Generated(all(k)));
            if (c.IsDeleted(all(k))) h += "d";
          }
        }
      }
      out.case_("{\"name\":\"" + std::to_string(i) + "\",\"args\":[" + breps + "],\"steps\":[" + steps + "],\"result\":" + (c.HasErrors() ? "null" : text(c.Shape())) +
                ",\"warnings\":" + std::to_string(c.GetReport()->GetAlerts(Message_Warning).Extent()) + ",\"history\":\"" + h + "\"}");
    } catch (const Standard_Failure& e) { std::fprintf(stderr, "%d: %s\n", i, e.what()); }
  }
  out.end();
}
