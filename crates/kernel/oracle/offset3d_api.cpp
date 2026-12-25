// The history of BRepOffsetAPI_MakeThickSolid and BRepOffsetAPI_MakeOffsetShape on the bodies of offset3d_common.hxx.
// "c": the closing faces, "o": the offset, "t": 0 for MakeOffsetShape, 1 for MakeThickSolid. "s": the text of the
// result, "g", "h": for each subshape of the body the shapes by Generated and Modified as places in the result, "d":
// IsDeleted; "x" for an exception, "n" when it is not done.
#include "offset3d_common.hxx"

#include <BRepOffsetAPI_MakeThickSolid.hxx>

using namespace o3;

static std::string lists(BRepOffsetAPI_MakeOffsetShape &m, const Index &from, const Index &to) {
  auto all = [&](auto f) {
    std::string o = "[";
    for (int i = 1; i <= from.m.Extent(); ++i) {
      try {
        o += (i > 1 ? "," : "") + to.list(f(from.m(i)));
      } catch (const Standard_Failure &) {
        o += (i > 1 ? ",\"x\"" : "\"x\"");
      }
    }
    return o + "]";
  };
  std::string r = ",\"g\":" + all([&](const TopoDS_Shape &x) { return m.Generated(x); });
  r += ",\"h\":" + all([&](const TopoDS_Shape &x) { return m.Modified(x); });
  std::vector<int> d;
  for (int i = 1; i <= from.m.Extent(); ++i) d.push_back(m.IsDeleted(from.m(i)));
  return r + ",\"d\":" + iarr(d);
}

int main() {
  oracle::Out out;
  out.begin("offset3d_api");
  for (auto &b : bodies()) {
    IMap fs;
    TopExp::MapShapes(b.s, TopAbs_FACE, fs);
    std::string runs;
    for (double o : {-1.0, 1.0})
      for (int thick = 0; thick < 2; ++thick)
        for (int c = 1; c <= (thick ? std::min(4, fs.Extent()) : 1); ++c) {
          std::string r = "{\"o\":" + oracle::num(o) + ",\"t\":" + std::to_string(thick) + ",\"c\":" + std::to_string(c);
          std::string a = apart([&]() -> std::string {
            TopoDS_Shape s = fromText(b.text);
            IMap f;
            TopExp::MapShapes(s, TopAbs_FACE, f);
            Index from(s);
            try {
              if (thick) {
                List l;
                l.Append(f(c));
                BRepOffsetAPI_MakeThickSolid m;
                m.MakeThickSolidByJoin(s, l, o, 1e-3);
                if (!m.IsDone()) return "\"n\"";
                return jstr(text(m.Shape())) + lists(m, from, Index(m.Shape()));
              }
              BRepOffsetAPI_MakeOffsetShape m;
              m.PerformByJoin(s, o, 1e-3);
              if (!m.IsDone()) return "\"n\"";
              return jstr(text(m.Shape())) + lists(m, from, Index(m.Shape()));
            } catch (const Standard_Failure &) {
              return "\"x\"";
            }
          });
          runs += (runs.empty() ? "" : ",\n") + r + ",\"s\":" + a + "}";
        }
    out.case_("{\"name\":" + oracle::str(b.name) + ",\"in\":" + jstr(b.text) + ",\"runs\":[" + runs + "]}");
  }
  out.end();
  return 0;
}
