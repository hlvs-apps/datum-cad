// BRepOffset_Analyse, ChFi3d::DefineConnectType, ChFi3d::IsTangentFaces and LocalAnalysis_SurfaceContinuity on the
// bodies of offset3d_common.hxx. "edges": for each edge its intervals [first, last, type]; "conn": for each edge between
// two faces the kinds of connection and the measures in its middle; "of": per vertex and type the edges, and the edges
// that go on tangentially; "explode"; "desc": the edges of each face. "off": the analysis with offsets of single faces,
// which puts faces between tangent ones.
#include "offset3d_common.hxx"

#include <BRepOffset_Analyse.hxx>
#include <BRepOffset_Interval.hxx>
#include <ChFi3d.hxx>
#include <LocalAnalysis_SurfaceContinuity.hxx>
#include <TopTools_ShapeMapHasher.hxx>

using namespace o3;
using oracle::num;

static const ChFiDS_TypeOfConcavity TYPES[] = {ChFiDS_Concave, ChFiDS_Convex, ChFiDS_Tangential, ChFiDS_FreeBound, ChFiDS_Other, ChFiDS_Mixed};

static std::string intervals(const BRepOffset_Analyse &a, const TopoDS_Edge &e) {
  std::string s = "[";
  const NCollection_List<BRepOffset_Interval> &l = a.Type(e);
  for (NCollection_List<BRepOffset_Interval>::Iterator it(l); it.More(); it.Next())
    s += (s.size() > 1 ? "," : "") + oracle::arr({it.Value().First(), it.Value().Last(), double(it.Value().Type())});
  return s + "]";
}

template <class F> static std::string guarded(F f) {
  try {
    return f();
  } catch (const Standard_Failure &) {
    return "\"x\"";
  }
}

static std::string analysis(const TopoDS_Shape &s, const Index &ix, BRepOffset_Analyse &a, double angle) {
  a.Perform(s, angle);
  std::string o = "\"edges\":[";
  IMap es, vs, fs;
  TopExp::MapShapes(s, TopAbs_EDGE, es);
  TopExp::MapShapes(s, TopAbs_VERTEX, vs);
  TopExp::MapShapes(s, TopAbs_FACE, fs);
  for (int i = 1; i <= es.Extent(); ++i) o += (i > 1 ? "," : "") + intervals(a, TopoDS::Edge(es(i)));
  o += "],\"anc\":[";
  bool first = true;
  for (auto *m : {&es, &vs})
    for (int i = 1; i <= m->Extent(); ++i) {
      o += (first ? "" : ",") + guarded([&] { return ix.list(a.Ancestors((*m)(i))); });
      first = false;
    }
  o += "],\"of\":[";
  first = true;
  for (int i = 1; i <= vs.Extent(); ++i) {
    const TopoDS_Vertex &v = TopoDS::Vertex(vs(i));
    for (auto t : TYPES) {
      List l;
      a.Edges(v, t, l);
      o += (first ? "" : ",") + ix.list(l);
      first = false;
    }
    const List &anc = a.Ancestors(v);
    for (List::Iterator it(anc); it.More(); it.Next())
      o += "," + guarded([&] {
        List l;
        a.TangentEdges(TopoDS::Edge(it.Value()), v, l);
        return ix.list(l);
      });
  }
  o += "],\"faces\":[";
  first = true;
  for (int i = 1; i <= fs.Extent(); ++i) {
    for (auto t : TYPES) {
      List l;
      a.Edges(TopoDS::Face(fs(i)), t, l);
      o += (first ? "" : ",") + ix.list(l);
      first = false;
    }
    const List *d = a.Descendants(fs(i));
    o += "," + (d ? ix.list(*d) : std::string("null"));
  }
  o += "],\"explode\":[";
  auto groups = [&](const List &l) {
    std::string g = "[";
    for (List::Iterator it(l); it.More(); it.Next()) {
      List m;
      for (TopoDS_Iterator f(it.Value()); f.More(); f.Next()) m.Append(f.Value());
      g += (g.size() > 1 ? "," : "") + ix.list(m);
    }
    return g + "]";
  };
  for (auto t : TYPES) {
    List l;
    a.Explode(l, t);
    o += groups(l) + ",";
  }
  List l;
  a.Explode(l, ChFiDS_Tangential, ChFiDS_Convex);
  return o + groups(l) + "]";
}

static std::string connections(const TopoDS_Shape &s) {
  NCollection_IndexedDataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> m;
  TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, m);
  std::string o = "[";
  for (int i = 1; i <= m.Extent(); ++i) {
    if (m(i).Extent() != 2) continue;
    const TopoDS_Edge &e = TopoDS::Edge(m.FindKey(i));
    const TopoDS_Face &f1 = TopoDS::Face(m(i).First()), &f2 = TopoDS::Face(m(i).Last());
    std::string r = "[" + std::to_string(i);
    for (bool correct : {false, true})
      r += "," + guarded([&] { return std::to_string(int(ChFi3d::DefineConnectType(e, f1, f2, 0.001, correct))); });
    for (auto c : {GeomAbs_G1, GeomAbs_G2}) r += "," + guarded([&] { return std::to_string(int(ChFi3d::IsTangentFaces(e, f1, f2, c))); });
    double f, l;
    occ::handle<Geom2d_Curve> c1 = BRep_Tool::CurveOnSurface(e, f1, f, l), c2 = BRep_Tool::CurveOnSurface(e, f2, f, l);
    for (double t : {0.0, 0.3, 1.0})
      for (auto c : {GeomAbs_C0, GeomAbs_G1, GeomAbs_C1, GeomAbs_G2, GeomAbs_C2})
        r += "," + guarded([&] {
          LocalAnalysis_SurfaceContinuity a(c1, c2, f + t * (l - f), BRep_Tool::Surface(f1), BRep_Tool::Surface(f2), c, 0.001, 0.001, 0.1, 0.1, 0.1);
          if (!a.IsDone()) return std::to_string(-1);
          return oracle::arr({a.C0Value(), a.C1UAngle(), a.C1VAngle(), a.C2UAngle(), a.C2VAngle(), a.G1Angle(), a.C1URatio(), a.C2URatio(), a.C1VRatio(), a.C2VRatio(), a.G2CurvatureGap(),
                              double(a.IsC0()), double(a.IsC1()), double(a.IsC2()), double(a.IsG1()), double(a.IsG2())});
        });
    o += (o.size() > 1 ? ",\n" : "") + r + "]";
  }
  return o + "]";
}

int main() {
  oracle::Out out;
  out.begin("offset3d_analyse");
  oracle::Rng rng(5);
  for (auto &b : bodies()) {
    Index ix(b.s);
    std::string rec = "{\"name\":" + oracle::str(b.name) + ",\"in\":" + jstr(b.text) + ",\"conn\":" + connections(b.s);
    BRepOffset_Analyse a;
    rec += "," + analysis(b.s, ix, a, 0.01);
    // Two sets of offsets for single faces.
    rec += ",\"off\":[";
    IMap fs, es;
    TopExp::MapShapes(b.s, TopAbs_FACE, fs);
    TopExp::MapShapes(b.s, TopAbs_EDGE, es);
    for (int k = 0; k < 3; ++k) {
      NCollection_DataMap<TopoDS_Shape, double, TopTools_ShapeMapHasher> m;
      std::vector<int> v;
      for (int i = 1; i <= fs.Extent(); ++i) {
        int o = k == 0 ? (i == 1 ? 3 : 0) : int(rng.next() % 4);
        v.push_back(o);
        if (o) m.Bind(fs(i), k == 2 ? -0.5 * o : 0.5 * o);
      }
      rec += std::string(k ? "," : "") + "{\"v\":" + iarr(v) + ",\"k\":" + std::to_string(k) + ",\"r\":" + guarded([&] {
        BRepOffset_Analyse a;
        a.SetOffsetValue(1.0);
        a.SetFaceOffsetMap(m);
        a.Perform(b.s, 0.01);
        std::string r = "{\"new\":" + jstr(text(compound(a.NewFaces()))) + ",\"edges\":[";
        for (int i = 1; i <= es.Extent(); ++i) r += (i > 1 ? "," : "") + intervals(a, TopoDS::Edge(es(i)));
        r += "],\"gen\":[";
        IMap all = ix.m;
        for (int i = 1; i <= all.Extent(); ++i) {
          TopoDS_Shape g = a.Generated(all(i));
          r += (i > 1 ? "," : "") + std::to_string(g.IsNull() ? -1 : int(g.ShapeType()) * 4 + int(g.Orientation()));
        }
        r += "],\"rep\":[";
        bool first = true;
        for (int i = 1; i <= fs.Extent(); ++i)
          for (TopExp_Explorer x(fs(i), TopAbs_EDGE); x.More(); x.Next()) {
            const TopoDS_Edge &e = a.EdgeReplacement(TopoDS::Face(fs(i)), TopoDS::Edge(x.Current()));
            r += (first ? "" : ",") + std::to_string(ix.of(e) == -2 ? int(e.Orientation()) - 8 : ix.of(e));
            first = false;
          }
        r += "],\"anc\":[";
        for (int i = 1; i <= all.Extent(); ++i)
          r += (i > 1 ? "," : "") + (a.HasAncestor(all(i)) ? ix.list(a.Ancestors(all(i))) : std::string("null"));
        return r + "]}";
      }) + "}";
    }
    out.case_(rec + "]}");
  }
  out.end();
}
