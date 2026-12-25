// The solids, spines and start sections that the oracles of the blend layer share.
#pragma once
#include "oracle.hxx"
#include <BRepAdaptor_Curve2d.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_TopolTool.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <ChFi3d.hxx>
#include <ChFiDS_ElSpine.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <Geom_BSplineCurve.hxx>
#include <NCollection_HArray1.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <cstdlib>
#include <functional>
#include <gp_Ax2.hxx>
#include <sstream>

namespace blend {
using oracle::arr;
using oracle::num;
using oracle::str;

inline TopoDS_Shape boxAt(double x, double y, double z, double dx, double dy, double dz) {
  return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), dx, dy, dz).Solid();
}

inline TopoDS_Wire rect(double cx, double cy, double z, double a, double b, double turn) {
  BRepBuilderAPI_MakePolygon p;
  for (int i = 0; i < 4; i++) {
    double x = (i == 0 || i == 3) ? -a : a, y = i < 2 ? -b : b;
    double c = std::cos(turn), s = std::sin(turn);
    p.Add(gp_Pnt(cx + c * x - s * y, cy + s * x + c * y, z));
  }
  p.Close();
  return p.Wire();
}

/// One case of so many is printed: the variable BLEND_THIN, or all.
inline int thin() {
  const char* s = std::getenv("BLEND_THIN");
  return s ? std::max(1, std::atoi(s)) : 1;
}

#ifndef BLEND_OWN_SOLIDS
/// The solids by name. Every surface type meets a plane, and two free-form faces meet each other.
inline std::vector<std::pair<std::string, TopoDS_Shape>> solids() {
  std::vector<std::pair<std::string, TopoDS_Shape>> r;
  r.push_back({"box", boxAt(0, 0, 0, 20, 16, 10)});
  r.push_back({"plate", boxAt(0, 0, 0, 20, 16, 2)});
  r.push_back({"ridge", boxAt(0, 0, 0, 20, 2, 1.5)});
  {
    // The front face is 1 high at one end and 5 at the other.
    BRepBuilderAPI_MakePolygon p;
    p.Add(gp_Pnt(0, 0, 0)); p.Add(gp_Pnt(20, 0, 0)); p.Add(gp_Pnt(20, 0, 5)); p.Add(gp_Pnt(0, 0, 1));
    p.Close();
    r.push_back({"wedge", BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(p.Wire()).Face(), gp_Vec(0, 12, 0)).Shape()});
  }
  r.push_back({"cylinder", BRepPrimAPI_MakeCylinder(5, 10).Solid()});
  r.push_back({"cone", BRepPrimAPI_MakeCone(6, 3, 8).Solid()});
  r.push_back({"boss", BRepAlgoAPI_Fuse(boxAt(0, 0, 0, 20, 20, 5),
                                        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(10, 10, 5), gp_Dir(0, 0, 1)), 4, 8).Solid()).Shape()});
  r.push_back({"tilted", BRepAlgoAPI_Fuse(boxAt(0, 0, 0, 20, 20, 5),
                                          BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(10, 10, 2), gp_Dir(0.3, 0.1, 1)), 4, 12).Solid()).Shape()});
  r.push_back({"cross", BRepAlgoAPI_Fuse(BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -12), gp_Dir(0, 0, 1)), 5, 24).Solid(),
                                         BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0.2)), 3, 14).Solid()).Shape()});
  r.push_back({"cone_cut", BRepAlgoAPI_Cut(boxAt(0, 0, 0, 20, 20, 8),
                                           BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(10, 9, -1), gp_Dir(0, 0, 1)), 3, 7, 12).Solid()).Shape()});
  r.push_back({"dome", BRepAlgoAPI_Fuse(boxAt(0, 0, 0, 20, 20, 5), BRepPrimAPI_MakeSphere(gp_Pnt(10, 10, 6), 5).Solid()).Shape()});
  r.push_back({"ring", BRepAlgoAPI_Fuse(boxAt(-12, -12, -4, 24, 24, 4), BRepPrimAPI_MakeTorus(6, 2).Solid()).Shape()});
  {
    occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, 5);
    p->SetValue(1, gp_Pnt(0, 0, 0)); p->SetValue(2, gp_Pnt(5, 3, 0)); p->SetValue(3, gp_Pnt(10, -1, 0));
    p->SetValue(4, gp_Pnt(15, 2, 0)); p->SetValue(5, gp_Pnt(20, 0, 0));
    GeomAPI_Interpolate it(p, false, 1e-7);
    it.Perform();
    BRepBuilderAPI_MakeWire w;
    w.Add(BRepBuilderAPI_MakeEdge(it.Curve()).Edge());
    w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(20, 0, 0), gp_Pnt(20, 12, 0)).Edge());
    w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(20, 12, 0), gp_Pnt(0, 12, 0)).Edge());
    w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 12, 0), gp_Pnt(0, 0, 0)).Edge());
    r.push_back({"wave", BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w.Wire()).Face(), gp_Vec(0, 0, 8)).Shape()});
  }
  {
    BRepOffsetAPI_ThruSections t(true, false);
    t.AddWire(rect(0, 0, 0, 8, 6, 0));
    t.AddWire(rect(0.5, 0, 5, 6, 5, 0.1));
    t.AddWire(rect(1.5, 0.5, 10, 7, 4, 0.25));
    t.Build();
    r.push_back({"loft", t.Shape()});
  }
  return r;
}
#else
std::vector<std::pair<std::string, TopoDS_Shape>> solids();
#endif

/// The spine of one edge: its curve as it is, a little longer where the curve allows it.
struct Spine {
  occ::handle<ChFiDS_ElSpine> el;
  double first, last;
  bool periodic;
};
inline Spine spineOf(const TopoDS_Edge& e, bool longer) {
  double f, l;
  occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, f, l);
  Spine s;
  s.periodic = c->IsPeriodic() && std::abs(l - f - c->Period()) < 1e-9;
  if (longer && !s.periodic && occ::down_cast<Geom_BSplineCurve>(c).IsNull()) {
    double d = 0.07 * (l - f);
    f -= d;
    l += d;
  }
  s.el = new ChFiDS_ElSpine();
  s.el->SetCurve(c);
  s.el->FirstParameter(f);
  s.el->LastParameter(l);
  if (s.periodic) s.el->SetPeriodic(true);
  s.first = f;
  s.last = l;
  return s;
}

inline bool isSpline(const TopoDS_Edge& e) {
  double f, l;
  return !occ::down_cast<Geom_BSplineCurve>(BRep_Tool::Curve(e, f, l)).IsNull();
}

/// A point of the face beside the edge, at about the given distance: the start of the search for a section.
inline bool beside(const TopoDS_Face& f, const occ::handle<BRepAdaptor_Surface>& hs, const gp_Pnt& p, const gp_Vec& t, double dist, double& u, double& v) {
  occ::handle<Geom_Surface> s = BRep_Tool::Surface(f);
  GeomAPI_ProjectPointOnSurf at(p, s);
  if (at.NbPoints() == 0) return false;
  at.LowerDistanceParameters(u, v);
  gp_Pnt q;
  gp_Vec du, dv;
  s->D1(u, v, q, du, dv);
  gp_Vec n = du.Crossed(dv);
  if (n.Magnitude() < 1e-9) return false;
  gp_Vec d = n.Crossed(t);
  if (d.Magnitude() < 1e-9) return false;
  d.Normalize();
  double ua, ub, va, vb;
  BRepTools::UVBounds(f, ua, ub, va, vb);
  occ::handle<BRepTopAdaptor_TopolTool> dom = new BRepTopAdaptor_TopolTool(hs);
  for (double sign : {1.0, -1.0}) {
    GeomAPI_ProjectPointOnSurf there(p.Translated(d * (sign * dist)), s, ua, ub, va, vb);
    if (there.NbPoints() == 0) continue;
    there.LowerDistanceParameters(u, v);
    if (dom->Classify(gp_Pnt2d(u, v), 1e-7, false) == TopAbs_IN) return true;
  }
  return false;
}

/// The text of a shape, which has 15 digits, and the shape that comes out when the text is read: the Rust test reads the
/// same text.
struct Written {
  std::string text;
  TopoDS_Shape shape;
};
inline Written asWritten(const TopoDS_Shape& s) {
  std::stringstream io;
  BRepTools::Write(s, io);
  Written w;
  w.text = io.str();
  BRep_Builder b;
  BRepTools::Read(w.shape, io, b);
  return w;
}

/// The text as a JSON string.
inline std::string brep(const Written& w) {
  std::string r = "\"";
  for (char c : w.text) {
    if (c == '\n') r += "\\n";
    else if (c == '"' || c == '\\') { r += '\\'; r += c; }
    else r += c;
  }
  return r + "\"";
}

inline void add(std::vector<double>& v, const gp_Pnt& p) { v.push_back(p.X()); v.push_back(p.Y()); v.push_back(p.Z()); }
inline void add(std::vector<double>& v, const gp_Vec& p) { v.push_back(p.X()); v.push_back(p.Y()); v.push_back(p.Z()); }
inline void add(std::vector<double>& v, const gp_Vec2d& p) { v.push_back(p.X()); v.push_back(p.Y()); }
}  // namespace blend
