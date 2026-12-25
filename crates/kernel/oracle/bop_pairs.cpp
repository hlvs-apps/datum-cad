// Golden generator for the booleans: what the pave filler knows at its end and what the boolean makes of it, for pairs
// of bodies (bop_bodies.hxx).
//   bop_pairs <plain pairs> <with several tools> <with free-form faces>
#include "bop_bodies.hxx"
#include "bop_dump.hxx"
#include <Standard_Failure.hxx>
#include <sstream>

static std::string text(const TopoDS_Shape& s) {
  std::ostringstream o;
  BRepTools::Write(s, o);
  return o.str();
}

/// The body as the port reads it.
static TopoDS_Shape read(const std::string& t) {
  std::istringstream i(t);
  TopoDS_Shape s;
  BRepTools::Read(s, i, BRep_Builder());
  return s;
}

static std::string lines(const std::string& s) {
  std::string o = "\"";
  for (const char c : s) o += c == '\n' ? "\\n" : std::string(1, c);
  return o + "\"";
}

int main(int, char** a) {
  oracle::Out out;
  out.begin("bop_pairs");
  const int n[] = {std::atoi(a[1]), std::atoi(a[2]), std::atoi(a[3])};
  for (int kind = 0; kind < 3; ++kind)
    for (int i = 0; i < n[kind]; ++i) {
      try {
        const bodies::Pair p = kind == 2 ? bodies::free(i) : bodies::plain(i, kind == 1);
        const std::string x = text(p.a), y = text(p.b);
        std::string runs;
        for (const char* op : {"common", "fuse", "cut", "section"}) {
          const std::string name = std::string(op) + (kind == 1 ? "+" : "");
          said.clear();
          run(name, read(x), read(y), false, 0);
          runs += std::string(runs.empty() ? "" : ",") + "\"" + name + "\":" + lines(said);
        }
        out.case_("{\"name\":" + oracle::str(p.name) + ",\"a\":" + lines(x) + ",\"b\":" + lines(y) + ",\"runs\":{" + runs + "}}");
      } catch (const Standard_Failure&) {
      }
    }
  out.end();
}
