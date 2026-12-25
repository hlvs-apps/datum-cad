// What a boolean knows, step by step:
//   gaps_ds <common|fuse|cut|tuc|section|filler>[+] <a.brep> <b.brep> [steps|last] [fuzzy value]
// A file .bin is a binary one. With a + every child of the second body is a tool of its own. With RESULT=<file> set, the result is written there.
#include "bop_dump.hxx"
#include <BinTools.hxx>

static bool read(TopoDS_Shape& s, const std::string& file) {
  if (file.size() > 4 && file.substr(file.size() - 4) == ".bin") return BinTools::Read(s, file.c_str());
  return BRepTools::Read(s, file.c_str(), BRep_Builder());
}

int main(int n, char** a) {
  if (n < 4) return 2;
  TopoDS_Shape s, t;
  if (!read(s, a[2]) || !read(t, a[3])) return std::printf("not read\n"), 1;
  const TopoDS_Shape r = run(a[1], s, t, n > 4 && !std::strcmp(a[4], "steps"), n > 5 ? std::atof(a[5]) : 0);
  std::fputs(said.c_str(), stdout);
  if (const char* w = std::getenv("RESULT"); w && !r.IsNull()) BRepTools::Write(r, w);
  return 0;
}
