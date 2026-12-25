// BRepOffset_MakeOffset with the join by intersection and all faces intersected with each other, on bodies of plane
// faces: that is where BRepOffset_MakeOffset_1.cxx cuts the enlarged faces and rebuilds the invalid ones. The offsets
// are large enough that faces, edges and holes vanish. Written like offset3d_make. With an argument only the bodies that
// have it in their name.
#include "offset3d_planar.hxx"

int main(int argc, char **argv) {
  oracle::Out out;
  out.begin("offset3d_splits");
  for (auto &m : planar()) {
    if (argc > 1 && !std::strstr(m.first.c_str(), argv[1])) continue;
    std::string in;
    TopoDS_Shape s;
    try {
      s = roundTrip(m.second(), in);
    } catch (const Standard_Failure &) {
      continue;
    }
    int nf = count(s, TopAbs_FACE);
    if (nf == 0) continue;
    std::vector<Run> rs;
    for (double o : {0.25, 1.0, 3.0, -0.25, -1.0, -3.0}) {
      rs.push_back({o, 2, 1, 0, 0, {}, {}});
      rs.push_back({o, 2, 1, 0, 0, {nf}, {}});
    }
    for (double o : {1.0, -1.0}) {
      rs.push_back({o, 2, 1, 0, 1, {}, {}});
      if (nf > 2) rs.push_back({o, 2, 1, 0, 0, {1, 2}, {}});
      if (nf > 2) rs.push_back({o, 2, 1, 0, 0, {}, {{1, 2 * o}}});
    }
    out.case_(caseOf(m.first, in, rs));
  }
  out.end();
}
