// ChFi2d_Builder (and so BRepFilletAPI_MakeFillet2d, which passes on to it) on random plane outlines of lines, arcs and splines: fillets and chamfers
// added, changed and taken away.
// Case: {"face": text of the face, "ops": [[operation, arguments...], ...], "status": status after each operation or
//        -1 where OCCT throws (which ends the case), "counts": [fillets, chamfers], "changed": per edge of the first
//        face whether it has a descendant, "result": text of the face at the end or ""}.
// Operations: 0 vertex radius: AddFillet | 1 vertex d1 d2: AddChamfer(E1, E2, ..) | 2 vertex first d angle:
// AddChamfer(E, V, ..) | 3 fillet radius: ModifyFillet | 4 fillet: RemoveFillet | 5 chamfer d1 d2: ModifyChamfer |
// 6 chamfer: RemoveChamfer | 7 chamfer d angle: ModifyChamfer. A vertex is its place in the map of the first face; a
// fillet or chamfer its place among those there are. Status -2: nothing there to work on.
// Both sides start from the text, which rounds the numbers.
// Argument: number of outlines (default 60).
#include "oracle.hxx"
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <ChFi2d.hxx>
#include <ChFi2d_Builder.hxx>
#include <ElSLib.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <NCollection_IndexedMap.hxx>
#include <TopExp.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <cstdlib>
#include <algorithm>
#include <gp_Circ.hxx>
#include <gp_Pln.hxx>
#include <sstream>

using oracle::Rng;
using V = std::vector<double>;
using Map = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;

static std::string text(const TopoDS_Shape &s) {
  std::ostringstream o;
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
  return o.str();
}
static std::string json_text(const std::string &s) {
  std::string o = "\"";
  for (char c : s) o += c == '\n' ? std::string("\\n") : std::string(1, c);
  return o + "\"";
}

struct Outline {
  gp_Pln plane;
  Rng &r;
  gp_Pnt at(double x, double y) const { return ElSLib::Value(x, y, plane); }
  /// A closed or open chain through the points; `kinds`: 0 line, 1 arc bulging by `bulge`, 2 spline.
  TopoDS_Wire wire(const std::vector<gp_Pnt2d> &p, const std::vector<int> &kinds, const V &bulge, bool closed) {
    BRepBuilderAPI_MakeWire w;
    size_t n = p.size();
    for (size_t i = 0; i < (closed ? n : n - 1); i++) {
      gp_Pnt2d a = p[i], b = p[(i + 1) % n];
      gp_Vec2d t(a, b), nor(-t.Y(), t.X());
      gp_Pnt2d m = a.Translated(0.5 * t + bulge[i] * nor);
      gp_Pnt A = at(a.X(), a.Y()), B = at(b.X(), b.Y()), M = at(m.X(), m.Y());
      if (kinds[i] == 1) {
        w.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(A, M, B).Value()).Edge());
      } else if (kinds[i] == 2) {
        gp_Pnt2d m2 = a.Translated(0.75 * t + 0.3 * bulge[i] * nor);
        NCollection_Array1<gp_Pnt> q(1, 4);
        q(1) = A; q(2) = M; q(3) = at(m2.X(), m2.Y()); q(4) = B;
        w.Add(BRepBuilderAPI_MakeEdge(GeomAPI_PointsToBSpline(q, 3, 3).Curve()).Edge());
      } else {
        w.Add(BRepBuilderAPI_MakeEdge(A, B).Edge());
      }
    }
    return w.Wire();
  }
};

static gp_Pln plane(Rng &r) {
  if (r.next() % 3) return gp_Pln();
  gp_Dir z(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(0.2, 1));
  return gp_Pln(gp_Ax3(gp_Pnt(r.uniform(-9, 9), r.uniform(-9, 9), r.uniform(-9, 9)), z));
}

/// An outline: stars, regular polygons whose edges a fillet can use up, slots with tangent ends, spikes.
static TopoDS_Face outline(Rng &r) {
  Outline o{plane(r), r};
  std::vector<gp_Pnt2d> p;
  std::vector<int> k;
  V b;
  bool closed = true;
  int family = (int)(r.next() % 10);
  if (family < 6) {
    int n = 3 + (int)(r.next() % 5);
    double a = r.uniform(0, 6);
    for (int i = 0; i < n; i++) {
      double u = a + (i + r.uniform(-0.25, 0.25)) * 2 * M_PI / n, R = r.uniform(3, 9);
      p.push_back(gp_Pnt2d(R * std::cos(u), R * std::sin(u)));
      int kind = (int)(r.next() % 10);
      k.push_back(kind < 5 ? 0 : kind < 9 ? 1 : 2);
      b.push_back(r.uniform(-0.35, 0.35));
    }
    closed = r.next() % 5 != 0;
  } else if (family < 8) {
    // Whole numbers: a fillet or chamfer can end just at the next corner.
    int w = 2 + 2 * (int)(r.next() % 3), h = 2 + 2 * (int)(r.next() % 3);
    p = {gp_Pnt2d(0, 0), gp_Pnt2d(w, 0), gp_Pnt2d(w, h), gp_Pnt2d(0, h)};
    k = {0, 0, 0, 0};
    b = {0, 0, 0, 0};
    if (r.next() % 3 == 0) { k[1] = 1; b[1] = -0.5; }
  } else if (family < 9) {
    double w = r.uniform(2, 8);
    p = {gp_Pnt2d(0, 0), gp_Pnt2d(w, 0), gp_Pnt2d(w, 2), gp_Pnt2d(0, 2)};
    k = {0, 1, 0, 1};
    b = {0, -0.5, 0, -0.5};
  } else {
    double w = r.uniform(3, 8);
    p = {gp_Pnt2d(0, 0), gp_Pnt2d(w, 0), gp_Pnt2d(w, 4), gp_Pnt2d(w, 1), gp_Pnt2d(0, 1)};
    k = {0, 0, 0, 0, 0};
    b = {0, 0, 0, 0, 0};
    closed = false;
  }
  if (r.next() % 2) {  // the other way round
    std::reverse(p.begin(), p.end());
    std::reverse(k.begin(), k.end());
    std::reverse(b.begin(), b.end());
    if (closed) { std::rotate(k.begin(), k.begin() + 1, k.end()); std::rotate(b.begin(), b.begin() + 1, b.end()); }
    else { k.erase(k.begin()); k.push_back(0); b.erase(b.begin()); b.push_back(0); }
    for (double &x : b) x = -x;
  }
  BRepBuilderAPI_MakeFace f(o.plane, o.wire(p, k, b, closed));
  if (closed && r.next() % 6 == 0) {
    TopoDS_Edge c = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(o.at(0.5, 0.5), o.plane.Axis().Direction()), 0.2));
    f.Add(TopoDS::Wire(BRepBuilderAPI_MakeWire(c).Wire().Reversed()));
  }
  TopoDS_Face face = f.Face();
  if (r.next() % 5 == 0) {
    gp_Trsf t;
    t.SetRotation(gp_Ax1(gp_Pnt(1, 2, 3), gp_Dir(r.uniform(-1, 1), 1, 0.5)), r.uniform(-2, 2));
    face.Move(TopLoc_Location(t));
  }
  if (r.next() % 5 == 0) face.Reverse();
  return face;
}

static double size(Rng &r) { return r.next() % 2 ? 0.5 * (1 + (double)(r.next() % 5)) : r.uniform(0.05, 3); }

int main(int argc, char **argv) {
  int cases = argc > 1 ? std::atoi(argv[1]) : 60;
  oracle::Out out;
  out.begin("fillet2d_builder");
  Rng r(20261227);
  for (int c = 0; c < cases; c++) {
    std::string start = text(outline(r));
    std::vector<V> ops;
    int n = 1 + (int)(r.next() % 6);
    for (int i = 0; i < n; i++) {
      int k = (int)(r.next() % 20);
      double v = (double)(r.next() % 8), a = size(r), b = size(r), u = (double)(r.next() % 3);
      if (k < 9) ops.push_back({0, v, a});
      else if (k < 12) ops.push_back({1, v, a, b});
      else if (k < 14) ops.push_back({2, v, (double)(r.next() % 2), a, r.uniform(0.1, 1.4)});
      else if (k < 16) ops.push_back({3, u, a});
      else if (k < 17) ops.push_back({4, u});
      else if (k < 18) ops.push_back({5, u, a, b});
      else if (k < 19) ops.push_back({6, u});
      else ops.push_back({7, u, a, r.uniform(0.1, 1.4)});
    }
    std::string s = "{\"face\":" + json_text(start) + ",\"ops\":[";
    for (size_t i = 0; i < ops.size(); i++) s += (i ? "," : "") + oracle::arr(ops[i]);

    TopoDS_Shape shape;
    BRep_Builder B;
    std::istringstream is(start);
    BRepTools::Read(shape, is, B);
    TopoDS_Face face = TopoDS::Face(shape);
    Map verts, edges;
    TopExp::MapShapes(face, TopAbs_VERTEX, verts);
    TopExp::MapShapes(face, TopAbs_EDGE, edges);
    // BRepFilletAPI_MakeFillet2d passes on to a builder made like the second.
    ChFi2d_Builder m = c % 2 ? ChFi2d_Builder(face) : ChFi2d_Builder();
    if (c % 2 == 0) m.Init(face);
    V status;
    bool thrown = false;
    for (const V &o : ops) {
      try {
        int k = (int)o[0], i = (int)o[1] + 1;
        TopoDS_Edge e1, e2;
        bool skip = false;
        if (k <= 2) {
          i = (i - 1) % verts.Extent() + 1;
          TopoDS_Vertex v = TopoDS::Vertex(verts(i));
          if (k == 0) m.AddFillet(v, o[2]);
          else if (ChFi2d::FindConnectedEdges(m.Result(), v, e1, e2) != ChFi2d_IsDone) skip = true;
          else if (k == 1) m.AddChamfer(e1, e2, o[2], o[3]);
          else m.AddChamfer(o[2] ? e1 : e2, v, o[3], o[4]);
        } else if (k <= 4) {
          if (m.NbFillet()) i = (i - 1) % m.NbFillet() + 1;
          if (!m.NbFillet()) {
            skip = true;
          } else {
            // A copy: the builder drops its own edge while it still reads the argument.
            TopoDS_Edge fillet = TopoDS::Edge(m.FilletEdges()(i));
            if (k == 3) m.ModifyFillet(fillet, o[2]);
            else m.RemoveFillet(fillet);
          }
        } else if (!m.NbChamfer()) {
          skip = true;
        } else {
          TopoDS_Edge ch = TopoDS::Edge(m.ChamferEdges()((i - 1) % m.NbChamfer() + 1));
          TopoDS_Vertex f, l;
          TopExp::Vertices(ch, f, l);
          ChFi2d::FindConnectedEdges(m.Result(), l, e1, e2);
          TopoDS_Edge next = m.BasisEdge(e1.IsSame(ch) ? e2 : e1);
          if (k == 5) m.ModifyChamfer(ch, next, next, o[2], o[3]);
          else if (k == 6) m.RemoveChamfer(ch);
          else m.ModifyChamfer(ch, next, o[2], o[3]);
        }
        status.push_back(skip ? -2. : (double)m.Status());
      } catch (Standard_Failure &) {
        status.push_back(-1.);
        thrown = true;
        break;
      }
    }
    V changed;
    for (int i = 1; i <= edges.Extent(); i++) changed.push_back(m.HasDescendant(TopoDS::Edge(edges(i))) ? 1. : 0.);
    std::string result;
    if (!thrown && m.Status() == ChFi2d_IsDone) {
      result = text(m.Result());
    }
    s += "],\"status\":" + oracle::arr(status) + ",\"counts\":" + oracle::arr({(double)m.NbFillet(), (double)m.NbChamfer()})
         + ",\"changed\":" + oracle::arr(changed) + ",\"result\":" + json_text(result) + "}";
    out.case_(s);
  }
  out.end();
}
