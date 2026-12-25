// Shared by the oracle programs that sweep and loft: profiles, spines, and a small JSON writer for shapes.
// Every input shape is written, read back and only then used: the test reads the same text, so both sides start
// from the same bits.
#pragma once
#include "oracle.hxx"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepLib.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom2d_Line.hxx>
#include <NCollection_HArray1.hxx>
#include <NCollection_IndexedMap.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>
#include <gp_Lin2d.hxx>
#include <gp_Trsf.hxx>

#include <functional>
#include <sstream>

using std::string;
using std::vector;

// The inputs of the case that runs, for a program that tells of a crash.
inline string started;

inline string esc(const string& s) {
  string out = "\"";
  for (unsigned char c : s) {
    if (c == '"') out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if (c == '\n') out += "\\n";
    else if (c < 0x20) { char b[8]; std::snprintf(b, sizeof b, "\\u%04x", c); out += b; }
    else out.push_back(static_cast<char>(c));
  }
  return out + "\"";
}

inline string text(const TopoDS_Shape& s) {
  std::ostringstream o;
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
  return o.str();
}

// The text a shape was read from, where that is not the text it would be written as.
inline vector<std::pair<TopoDS_Shape, string>> read_from;

// Reading makes directions unit vectors again, which changes their last digits: read until the text stays the same.
// Some go round between two texts for ever: then both sides read the last of them.
inline TopoDS_Shape reread(const TopoDS_Shape& s) {
  TopoDS_Shape r = s;
  string t = text(s);
  for (int i = 0; i < 20; ++i) {
    std::istringstream in(t);
    r = TopoDS_Shape();
    BRep_Builder b;
    BRepTools::Read(r, in, b);
    const string u = text(r);
    if (u == t) return r;
    t = u;
  }
  std::istringstream in(t);
  r = TopoDS_Shape();
  BRep_Builder b;
  BRepTools::Read(r, in, b);
  read_from.emplace_back(r, t);
  return r;
}

inline string shape_json(const TopoDS_Shape& s) {
  if (s.IsNull()) return "null";
  for (const auto& q : read_from)
    if (q.first.IsEqual(s)) return esc(q.second);
  return esc(text(s));
}
inline const char* yes(bool b) { return b ? "true" : "false"; }

// ---- wires -------------------------------------------------------------------------------------------------

inline TopoDS_Wire wire_of(std::initializer_list<TopoDS_Edge> es) {
  BRepBuilderAPI_MakeWire w;
  for (const TopoDS_Edge& e : es) w.Add(e);
  return w.Wire();
}

inline TopoDS_Wire circle(double r, double z = 0, double x = 0, double y = 0) {
  return wire_of({BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(x, y, z), gp_Dir(0, 0, 1)), r)).Edge()});
}

inline TopoDS_Wire ellipse(double a, double b, double z = 0) {
  return wire_of({BRepBuilderAPI_MakeEdge(gp_Elips(gp_Ax2(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1)), a, b)).Edge()});
}

inline TopoDS_Wire polygon(const vector<gp_Pnt>& p, bool close = true) {
  BRepBuilderAPI_MakePolygon m;
  for (const gp_Pnt& q : p) m.Add(q);
  if (close) m.Close();
  return m.Wire();
}

inline TopoDS_Wire ngon(int n, double r, double z = 0, double turn = 0) {
  vector<gp_Pnt> p;
  for (int i = 0; i < n; ++i) {
    const double a = turn + 2 * M_PI * i / n;
    p.emplace_back(r * std::cos(a), r * std::sin(a), z);
  }
  return polygon(p);
}

inline TopoDS_Wire rect(double w, double h, double z = 0) {
  return polygon({{-w / 2, -h / 2, z}, {w / 2, -h / 2, z}, {w / 2, h / 2, z}, {-w / 2, h / 2, z}});
}

// A rectangle with round corners: lines and quarter circles.
inline TopoDS_Wire slot(double w, double h, double r, double z = 0) {
  BRepBuilderAPI_MakeWire m;
  const double x = w / 2, y = h / 2;
  const double cx[4] = {x - r, -x + r, -x + r, x - r}, cy[4] = {y - r, y - r, -y + r, -y + r};
  for (int i = 0; i < 4; ++i) {
    const double a = i * M_PI / 2;
    const gp_Circ c(gp_Ax2(gp_Pnt(cx[i], cy[i], z), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)), r);
    m.Add(BRepBuilderAPI_MakeEdge(c, a, a + M_PI / 2).Edge());
    const int j = (i + 1) % 4;
    const double b = a + M_PI / 2;
    m.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(cx[i] + r * std::cos(b), cy[i] + r * std::sin(b), z),
                                  gp_Pnt(cx[j] + r * std::cos(b), cy[j] + r * std::sin(b), z)).Edge());
  }
  return m.Wire();
}

inline Handle(Geom_BSplineCurve) through(const vector<gp_Pnt>& pts, const vector<double>& params, bool closed,
                                         const gp_Vec* d0 = nullptr, const gp_Vec* d1 = nullptr) {
  occ::handle<NCollection_HArray1<gp_Pnt>> hp = new NCollection_HArray1<gp_Pnt>(1, (int)pts.size());
  for (size_t i = 0; i < pts.size(); ++i) hp->SetValue((int)i + 1, pts[i]);
  occ::handle<NCollection_HArray1<double>> hu = new NCollection_HArray1<double>(1, (int)params.size());
  for (size_t i = 0; i < params.size(); ++i) hu->SetValue((int)i + 1, params[i]);
  GeomAPI_Interpolate in(hp, hu, closed, 1e-9);
  if (d0 && d1) in.Load(*d0, *d1, false);
  in.Perform();
  return in.Curve();
}

inline vector<double> chords(const vector<gp_Pnt>& p, bool closed) {
  vector<double> u{0.0};
  for (size_t i = 1; i < p.size() + (closed ? 1 : 0); ++i) u.push_back(u.back() + p[i - 1].Distance(p[i % p.size()]));
  return u;
}

// A closed spline outline through points of the plane z.
inline TopoDS_Wire outline(const vector<gp_Pnt>& p) {
  return wire_of({BRepBuilderAPI_MakeEdge(through(p, chords(p, true), true)).Edge()});
}

inline TopoDS_Wire blob(double k, double z = 0) {
  return outline({{2.0 * k, 0, z}, {1.4 * k, 0.9 * k, z}, {0.3 * k, 1.3 * k, z}, {-0.9 * k, 1.4 * k, z}, {-1.5 * k, 0.3 * k, z},
                  {-1.2 * k, -0.9 * k, z}, {0, -1.7 * k, z}, {1.1 * k, -0.9 * k, z}});
}

inline TopoDS_Shape moved(const TopoDS_Shape& s, const gp_Trsf& t) { return BRepBuilderAPI_Transform(s, t, true).Shape(); }

inline int vertex_index(const TopoDS_Shape& s, const TopoDS_Vertex& v) {
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
  TopExp::MapShapes(s, TopAbs_VERTEX, m);
  return m.FindIndex(v);
}
inline TopoDS_Vertex vertex_at(const TopoDS_Shape& s, int i) {
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
  TopExp::MapShapes(s, TopAbs_VERTEX, m);
  return TopoDS::Vertex(m(i));
}
