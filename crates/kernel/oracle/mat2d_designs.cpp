// Oracle for occt-mat2d on the designs of offset2d_check.cpp and offset2d_designs.cpp: the maps of bisectors in the form of
// mat2d_locus.cpp, which occt-mat2d/tests/locus.rs reads as well.
//   mat2d_designs <count> <seed>
#define DESIGNS_ONLY
#include "offset2d_designs.cpp"
#define main mat2d_locus_main
#include "mat2d_locus.cpp"
#undef main

int main(int argc, char **argv) {
  int count = argc > 1 ? atoi(argv[1]) : 20;
  Rng g(argc > 2 ? atoi(argv[2]) : 1);
  std::vector<Job> jobs;
  for (auto f : {housings, gears, plates, covers, texts, booleans, sections, curves, polygons, ribs, bosses, slots, threads, spirals, nameplates, solids, odd, again, grid}) f(g, count, jobs);
  Out out;
  out.begin("mat2d_locus");
  for (auto &j : jobs) {
    std::string t = text(j.shape);
    TopoDS_Face f = TopoDS::Face(parse(t));
    std::string s = "{\"name\":\"" + j.name + "\",\"brep\":\"" + escape(t) + "\",\"open\":false,\"r\":[";
    bool first = true;
    for (auto side : {MAT_Left, MAT_Right})
      for (auto k : {GeomAbs_Arc, GeomAbs_Intersection}) {
        s += (first ? "" : ",") + isolated([&] { return locus(f, false, side, k); }, 20);
        first = false;
      }
    out.case_(s + "]}");
  }
  out.end();
}
