// BRepOffsetAPI_DraftAngle on the bodies of offset3d_common.hxx: random faces, angles, directions and neutral planes.
// "faces": [face, angle in degrees, flag]. "r": "crash", or for each face 1 or the status and the shape that failed; then
// the same for the build, the result, how many faces Generated and Modified give for each face of the body, and the
// connected and modified faces. "angle": Draft::Angle.
#include "offset3d_common.hxx"

#include <BRepOffsetAPI_DraftAngle.hxx>
#include <Draft.hxx>
#include <Draft_ErrorStatus.hxx>

using namespace o3;

template <class F> static std::string guarded(F f) {
  try {
    return f();
  } catch (const Standard_Failure &) {
    return "\"x\"";
  }
}

int main() {
  oracle::Out out;
  out.begin("offset3d_draft");
  oracle::Rng rng(12);
  auto pick = [&](int n) { return int(rng.next() % n); };
  for (auto &b : bodies())
    for (int n = 0; n < 16; ++n) {
      // Every case works on a fresh body: a failed draft may leave changed tolerances behind.
      std::string in;
      TopoDS_Shape s = roundTrip(b.s, in);
      Index ix(s);
      IMap fs;
      TopExp::MapShapes(s, TopAbs_FACE, fs);
      gp_Dir d = n % 8 == 7 ? gp_Dir(rng.uniform(-1, 1), rng.uniform(-1, 1), 1) : (pick(2) ? gp_Dir(0, 0, 1) : gp_Dir(0, 0, -1));
      double z = pick(3) == 0 ? 0 : rng.uniform(-2, 6);
      gp_Pln pl(gp_Pnt(0, 0, z), n % 8 == 6 ? gp_Dir(0.1, 0.05, 1) : gp_Dir(0, 0, 1));
      int count = 1 + pick(3);
      std::string rec = "{\"name\":" + oracle::str(b.name) + ",\"n\":" + std::to_string(n) + ",\"in\":" + jstr(in) + ",\"d\":" + oracle::arr({d.X(), d.Y(), d.Z()}) + ",\"pl\":" +
                        oracle::arr({z, n % 8 == 6 ? 1.0 : 0.0}) + ",\"faces\":[";
      std::vector<int> used, angles, flags;
      for (int k = 0; k < count; ++k) {
        used.push_back(1 + pick(fs.Extent()));
        angles.push_back((1 + pick(10)) * (pick(3) ? 1 : -1));
        flags.push_back(pick(3) != 0);
        rec += (k ? "," : "") + iarr({used[k], angles[k], flags[k]});
      }
      rec += "],\"r\":" + apart([&] {
        std::string r = "{\"add\":[";
        BRepOffsetAPI_DraftAngle a(s);
        for (int k = 0; k < count; ++k)
          r += (k ? "," : "") + guarded([&] {
            const TopoDS_Face &f = TopoDS::Face(fs(used[k]));
            a.Add(f, d, angles[k] * M_PI / 180, pl, flags[k]);
            if (a.AddDone()) return std::string("1");
            std::string r = "[" + std::to_string(int(a.Status())) + "," + std::to_string(ix.of(a.ProblematicShape())) + "]";
            a.Remove(f);
            return r;
          });
        return r + "],\"build\":" + guarded([&] {
          a.Build();
          std::string r = "{\"done\":" + std::to_string(a.IsDone()) + ",\"status\":" + std::to_string(int(a.Status())) + ",\"bad\":" + std::to_string(ix.of(a.ProblematicShape()));
          if (!a.IsDone()) return r + "}";
          r += ",\"s\":" + jstr(text(a.Shape())) + ",\"hist\":[";
          for (int i = 1; i <= fs.Extent(); ++i)
            r += std::string(i > 1 ? "," : "") + "[" + std::to_string(a.Generated(fs(i)).Extent()) + "," + std::to_string(a.Modified(fs(i)).Extent()) + "]";
          r += "],\"connected\":[";
          for (size_t i = 0; i < used.size(); ++i) r += (i ? "," : "") + guarded([&] { return ix.list(a.ConnectedFaces(TopoDS::Face(fs(used[i])))); });
          return r + "],\"modified\":" + ix.list(a.ModifiedFaces()) + "}";
        }) + "}";
      });
      rec += ",\"angle\":[";
      for (int i = 1; i <= fs.Extent(); ++i) rec += (i > 1 ? "," : "") + guarded([&] { return oracle::num(Draft::Angle(TopoDS::Face(fs(i)), d)); });
      out.case_(rec + "]}");
    }
  out.end();
}
