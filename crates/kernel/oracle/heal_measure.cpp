// heal_measure <in.brep> ...: name, volume, area, whether the body is valid, the largest tolerance, the numbers of solids,
// faces, edges and vertices. Every body in a process of its own.
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <ShapeAnalysis_ShapeTolerance.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <sys/wait.h>
#include <unistd.h>

#include "heal_common.hxx"

int main(int argc, char **argv) {
  for (int i = 1; i < argc; ++i) {
    std::string name = argv[i];
    name = name.substr(name.rfind('/') + 1);
    name = name.substr(0, name.rfind('.'));
    std::fflush(stdout);
    pid_t p = fork();
    if (p == 0) {
      alarm(30);
      std::string o = name;
      try {
        TopoDS_Shape s = heal::read(heal::slurp(argv[i]));
        if (s.IsNull()) o += " null";
        else {
          GProp_GProps v, a;
          BRepGProp::VolumeProperties(s, v);
          BRepGProp::SurfaceProperties(s, a);
          o += " " + oracle::num(v.Mass()) + " " + oracle::num(a.Mass()) + (BRepCheck_Analyzer(s).IsValid() ? " valid " : " bad ") + oracle::num(ShapeAnalysis_ShapeTolerance().Tolerance(s, 1));
          for (auto k : {TopAbs_SOLID, TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX}) { TopTools_IndexedMapOfShape m; TopExp::MapShapes(s, k, m); o += " " + std::to_string(m.Extent()); }
        }
      } catch (const Standard_Failure &e) { o += " threw"; }
      std::printf("%s\n", o.c_str());
      std::fflush(stdout);
      _exit(0);
    }
    int st;
    waitpid(p, &st, 0);
    if (WIFSIGNALED(st)) std::printf("%s signal %d\n", name.c_str(), WTERMSIG(st));
  }
}
