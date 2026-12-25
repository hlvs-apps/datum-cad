// Oracle for occt-mat2d: BRepMAT2d_BisectingLocus of the contours of offset2d_common.hxx: the elements of the ring, the
// arcs with their bisectors and nodes, and the shapes they come from.
// goldens/mat2d_locus_small.json is the output for the arguments "3 small".
#include "offset2d_common.hxx"

#include <BRepMAT2d_BisectingLocus.hxx>
#include <BRepMAT2d_Explorer.hxx>
#include <BRepMAT2d_LinkTopoBilo.hxx>
#include <Bisector_Bisec.hxx>
#include <Bisector_BisecAna.hxx>
#include <Bisector_BisecCC.hxx>
#include <Bisector_BisecPC.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <Geom2d_CartesianPoint.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <MAT_Arc.hxx>
#include <MAT_BasicElt.hxx>
#include <MAT_Graph.hxx>
#include <MAT_Node.hxx>
#include <NCollection_IndexedMap.hxx>
#include <TopTools_ShapeMapHasher.hxx>
using namespace oracle;
using namespace o2d;

static void put(std::vector<double> &v, const gp_Pnt2d &p) { v.push_back(p.X()); v.push_back(p.Y()); }

static std::string locus(const TopoDS_Face &f, bool open, MAT_Side side, GeomAbs_JoinType join) {
  try {
    BRepMAT2d_Explorer ex;
    ex.Perform(f);
    BRepMAT2d_BisectingLocus bl;
    bl.Compute(ex, 1, side, join, open);
    std::string s = "{\"done\":" + std::to_string(bl.IsDone());
    if (!bl.IsDone()) return s + "}";
    BRepMAT2d_LinkTopoBilo link;
    link.Perform(ex, bl);
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> map;
    TopExp::MapShapes(ex.Shape(), map);
    auto g = bl.Graph();
    s += ",\"nb\":" + arr({(double)g->NumberOfArcs(), (double)g->NumberOfNodes(), (double)g->NumberOfBasicElts(), (double)g->NumberOfInfiniteNodes()});
    s += ",\"elts\":[";
    bool first = true;
    for (int c = 1; c <= bl.NumberOfContours(); ++c)
      for (int i = 1; i <= bl.NumberOfElts(c); ++i) {
        auto e = bl.BasicElt(c, i);
        std::vector<double> v = {(double)c, (double)e->Index(), (double)e->GeomIndex()};
        auto geo = bl.GeomElt(e);
        if (auto p = occ::down_cast<Geom2d_CartesianPoint>(geo)) { v.push_back(-1); put(v, p->Pnt2d()); }
        else { auto t = occ::down_cast<Geom2d_TrimmedCurve>(geo); v.push_back(Geom2dAdaptor_Curve(t).GetType()); v.push_back(t->FirstParameter()); v.push_back(t->LastParameter()); put(v, t->StartPoint()); put(v, t->EndPoint()); }
        const TopoDS_Shape sh = link.GeneratingShape(e);
        v.push_back(map.FindIndex(sh));
        v.push_back(sh.Orientation());
        s += (first ? "" : ",") + arr(v);
        first = false;
      }
    s += "],\"arcs\":[";
    for (int i = 1; i <= g->NumberOfArcs(); ++i) {
      auto a = g->Arc(i);
      bool rev;
      Bisector_Bisec b = bl.GeomBis(a, rev);
      auto t = b.Value();
      auto n1 = a->FirstNode(), n2 = a->SecondNode();
      std::vector<double> v = {(double)a->GeomIndex(), (double)a->FirstElement()->Index(), (double)a->SecondElement()->Index(), (double)n1->Index(), n1->Distance(), (double)n2->Index(), n2->Distance(), (double)rev};
      if (!n1->Infinite()) put(v, bl.GeomElt(n1));
      if (!n2->Infinite()) put(v, bl.GeomElt(n2));
      double kind = 30;
      if (auto x = occ::down_cast<Bisector_BisecAna>(t->BasisCurve())) kind = Geom2dAdaptor_Curve(x->Geom2dCurve()).GetType();
      else if (occ::down_cast<Bisector_BisecCC>(t->BasisCurve())) kind = 10;
      else if (occ::down_cast<Bisector_BisecPC>(t->BasisCurve())) kind = 20;
      double u1 = t->FirstParameter(), u2 = t->LastParameter();
      v.push_back(kind); v.push_back(u1); v.push_back(u2);
      double e = u2 > 1e50 ? u1 + 5 : u2;
      for (double u : {u1, 0.7 * u1 + 0.3 * e, e}) put(v, t->Value(u));
      s += (i > 1 ? "," : "") + arr(v);
    }
    return s + "]}";
  } catch (Standard_Failure const &) { return "\"throws\""; }
}

int main(int argc, char **argv) {
  int random = argc > 1 ? atoi(argv[1]) : 40;
  bool small = argc > 2;
  Out out;
  out.begin("mat2d_locus");
  for (auto &c : cases(random)) {
    if (small && std::string(" rounded lshape dshape ellipse4 bezier circle-in-square open-zigzag open-spline spline arcs1 hole2 ").find(" " + c.name + " ") == std::string::npos) continue;
    std::string t = text(c.shape);
    TopoDS_Face f = TopoDS::Face(parse(t));
    std::string s = "{\"name\":\"" + c.name + "\",\"brep\":\"" + escape(t) + "\",\"open\":" + (c.open ? "true" : "false") + ",\"r\":[";
    bool first = true;
    for (int o = 0; o <= (c.open ? 1 : 0); ++o)
      for (auto side : {MAT_Left, MAT_Right})
        for (auto j : {GeomAbs_Arc, GeomAbs_Intersection}) {
          s += (first ? "" : ",") + isolated([&] { return locus(f, o, side, j); }, 20);
          first = false;
        }
    out.case_(s + "]}");
  }
  out.end();
}
