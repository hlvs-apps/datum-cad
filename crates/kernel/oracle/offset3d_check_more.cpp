// The oracles of drafts, middle paths, simple offsets, normal projections and the history of the API on the bodies of
// offset3d_check, or with a fourth argument on those of offset3d_second.
// Arguments: "draft", "middle", "simple", "api" or "normproj", the first and the last number of the bodies.
#define BODIES_ONLY
#include "offset3d_second.cpp"

#include <BRepAlgo_NormalProjection.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <Geom_BezierCurve.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffsetAPI_MiddlePath.hxx>
#include <BRepOffset_MakeSimpleOffset.hxx>
#include <BRepTools.hxx>
#include <Draft.hxx>
#include <Draft_ErrorStatus.hxx>

static int first = 0, last = 0;
static bool second = false;
static std::vector<Body> checkBodies() {
  std::vector<Body> l;
  for (int i = first; i <= last; ++i) {
    Body b;
    double size = 1;
    Sized z;
    Rng r(171000 + i);
    if (second ? secondNumbered(i, b, z, r) : numbered(i, b, size)) l.push_back(b);
  }
  return l;
}
static std::vector<Body> noBodies() { return {}; }
#define bodies checkBodies
#define openBodies noBodies
#define main run
namespace draft {
#include "offset3d_draft.cpp"
}
namespace middle {
#include "offset3d_middle.cpp"
}
namespace simple {
#include "offset3d_simple.cpp"
}
namespace normproj {
#include "offset3d_normproj.cpp"
}
namespace api {
#include "offset3d_api.cpp"
}
#undef main

int main(int argc, char **argv) {
  first = std::atoi(argv[2]);
  last = std::atoi(argv[3]);
  second = argc > 4;
  std::string what = argv[1];
  if (what == "draft") return draft::run();
  if (what == "middle") return middle::run();
  if (what == "simple") return simple::run(1, argv);
  if (what == "api") return api::run();
  if (what == "normproj") return normproj::run();
  return 1;
}
