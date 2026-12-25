// Shared by the heal_* programs: B-rep texts whose numbers keep all 17 digits, and a splitmix64 random source.
#pragma once
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Shape.hxx>
#include <fstream>
#include <locale>
#include <sstream>
#include <string>

#include "oracle.hxx"

namespace heal {
struct AllDigits : std::num_put<char> {
  iter_type do_put(iter_type s, std::ios_base &, char, double v) const override {
    char b[40];
    int n = std::snprintf(b, sizeof b, "%.17g", v);
    for (int i = 0; i < n; ++i) *s++ = b[i];
    return s;
  }
};
inline std::string text(const TopoDS_Shape &s) {
  if (s.IsNull()) return "";
  std::ostringstream o;
  o.imbue(std::locale(std::locale::classic(), new AllDigits));
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
  return o.str();
}
inline TopoDS_Shape read(const std::string &t) {
  std::istringstream i(t);
  TopoDS_Shape s;
  BRep_Builder b;
  BRepTools::Read(s, i, b);
  return s;
}
inline std::string slurp(const std::string &path) {
  std::ifstream f(path);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}
inline void save(const std::string &path, const std::string &t) { std::ofstream(path) << t; }
}  // namespace heal
