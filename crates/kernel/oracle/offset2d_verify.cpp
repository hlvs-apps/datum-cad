// Asks OCCT about parallels that the port made: offset2d_verify <file.brep> ... prints for each file the number of wires,
// whether each of them is closed and bounds a valid face as datum makes it (BRepBuilderAPI_MakeFace with OnlyPlane,
// BRepCheck_Analyzer), and the areas. offset2d_check.rs writes the files into the folder that DUMP names.
#include "offset2d_common.hxx"

#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>

int main(int argc, char **argv) {
  for (int i = 1; i < argc; ++i) {
    std::string r = o2d::isolated([&] {
      BRep_Builder b;
      TopoDS_Shape s;
      if (!BRepTools::Read(s, argv[i], b)) return std::string("unreadable");
      int wires = 0, open = 0, noface = 0, invalid = 0;
      std::string areas;
      for (TopExp_Explorer w(s, TopAbs_WIRE); w.More(); w.Next()) {
        ++wires;
        if (!BRep_Tool::IsClosed(w.Current())) { ++open; continue; }
        BRepBuilderAPI_MakeFace f(TopoDS::Wire(w.Current()), true);
        if (!f.IsDone()) { ++noface; continue; }
        if (!BRepCheck_Analyzer(f.Face()).IsValid()) ++invalid;
        GProp_GProps g;
        BRepGProp::SurfaceProperties(f.Face(), g);
        areas += " " + oracle::num(g.Mass());
      }
      return std::to_string(wires) + " wires, " + std::to_string(open) + " open, " + std::to_string(noface) + " without a face, " + std::to_string(invalid) + " invalid; areas" + areas;
    }, 30);
    std::printf("%s: %s\n", argv[i], r.c_str());
  }
}
