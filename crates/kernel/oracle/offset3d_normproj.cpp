// BRepAlgo_NormalProjection: edges and wires near the bodies of offset3d_common.hxx, projected onto their faces.
// Per case: the text of the result, for each resulting edge the number of the edge it comes from and of its face, the
// number of edges Generated gives for each given edge, and the wire of BuildWire.
#include "offset3d_common.hxx"

#include <BRepAlgo_NormalProjection.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Geom_BezierCurve.hxx>

using namespace o3;

int main() {
  oracle::Out out;
  out.begin("offset3d_normproj");
  oracle::Rng rng(31);
  auto pick = [&](int n) { return int(rng.next() % n); };
  for (auto &b : bodies())
    for (int n = 0; n < 6; ++n) {
      Bnd_Box bx;
      BRepBndLib::Add(b.s, bx);
      double x1, y1, z1, x2, y2, z2;
      bx.Get(x1, y1, z1, x2, y2, z2);
      auto pnt = [&] { return gp_Pnt(rng.uniform(x1 - 1, x2 + 1), rng.uniform(y1 - 1, y2 + 1), rng.uniform(z1 - 1, z2 + 1)); };
      BRep_Builder B;
      TopoDS_Compound c;
      B.MakeCompound(c);
      gp_Pnt a = pnt(), m = pnt(), e = pnt();
      try {
        if (n % 3 == 0) B.Add(c, BRepBuilderAPI_MakeEdge(a, e).Edge());
        if (n % 3 == 1) B.Add(c, BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(a, m, e).Value()).Edge());
        if (n % 3 == 2) {
          NCollection_Array1<gp_Pnt> p(1, 4);
          p(1) = a;
          p(2) = m;
          p(3) = pnt();
          p(4) = e;
          B.Add(c, BRepBuilderAPI_MakeEdge(occ::handle<Geom_Curve>(new Geom_BezierCurve(p))).Edge());
        }
        // A line that lies on the boxes, at an iso of their faces.
        if (n == 3) B.Add(c, BRepBuilderAPI_MakeEdge(gp_Pnt(2, 3, z2), gp_Pnt(2, 9, z2)).Edge());
      } catch (const Standard_Failure &) {
        continue;
      }
      double maxDist = pick(3) == 0 ? rng.uniform(1, 10) : -1;
      bool with3d = pick(4) != 0, limit = pick(4) != 0;
      std::string in1;
      TopoDS_Shape proj = roundTrip(c, in1);
      std::string rec = "{\"name\":" + oracle::str(b.name) + ",\"n\":" + std::to_string(n) + ",\"body\":" + jstr(b.text) + ",\"in\":" + jstr(in1) + ",\"max\":" + oracle::num(maxDist) + ",\"with3d\":" + std::to_string(with3d) + ",\"limit\":" + std::to_string(limit);
      try {
        BRepAlgo_NormalProjection p(b.s);
        IMap es, fs;
        TopExp::MapShapes(proj, TopAbs_EDGE, es);
        TopExp::MapShapes(b.s, TopAbs_FACE, fs);
        for (int i = 1; i <= es.Extent(); ++i) p.Add(es(i));
        p.SetMaxDistance(maxDist);
        p.Compute3d(with3d);
        p.SetLimit(limit);
        p.Build();
        std::string r = ",\"done\":" + std::to_string(p.IsDone()) + ",\"r\":" + jstr(text(p.Projection())) + ",\"of\":[";
        bool first = true;
        for (TopExp_Explorer x(p.Projection(), TopAbs_EDGE); x.More(); x.Next()) {
          r += (first ? "" : ",") + iarr({es.FindIndex(p.Ancestor(TopoDS::Edge(x.Current()))), fs.FindIndex(p.Couple(TopoDS::Edge(x.Current())))});
          first = false;
        }
        r += "],\"gen\":[";
        for (int i = 1; i <= es.Extent(); ++i) r += (i > 1 ? "," : "") + std::to_string(p.Generated(es(i)).Extent());
        List l;
        std::string w;
        try {
          w = std::to_string(p.BuildWire(l));
        } catch (const Standard_Failure &) {
          w = "\"x\"";
        }
        rec += r + "],\"wire\":" + w + ",\"w\":" + jstr(l.IsEmpty() ? "" : text(l.First()));
      } catch (const Standard_Failure &) {
        rec += ",\"done\":\"x\"";
      }
      out.case_(rec + "}");
    }
  out.end();
  return 0;
}
