// Drawings as datum makes them: harder bodies and loose lines from many directions with a page-up direction, the seen
// and hidden lines of each shape as compounds and as the points read off their edges.
#include "hlr_common.hxx"
#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffset_MakeOffset.hxx>
#include <GCPnts_UniformAbscissa.hxx>
#include <Geom2d_Line.hxx>
#include <GeomFill_Trihedron.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <chrono>
using namespace oracle;

static TopoDS_Shape cyl(gp_Pnt p, gp_Dir d, double r, double h) { return BRepPrimAPI_MakeCylinder(gp_Ax2(p, d), r, h); }
static TopoDS_Shape cone(gp_Pnt p, gp_Dir d, double r1, double r2, double h) { return BRepPrimAPI_MakeCone(gp_Ax2(p, d), r1, r2, h); }
static TopoDS_Shape block(gp_Pnt a, gp_Pnt b) { return BRepPrimAPI_MakeBox(a, b); }
static TopoDS_Shape cut(const TopoDS_Shape& a, const TopoDS_Shape& b) { return BRepAlgoAPI_Cut(a, b); }
static TopoDS_Shape fuse(const TopoDS_Shape& a, const TopoDS_Shape& b) { return BRepAlgoAPI_Fuse(a, b); }

static TopoDS_Shape plate() {
  TopoDS_Shape s = block(gp_Pnt(-25, -20, 0), gp_Pnt(25, 20, 6));
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 3; j++) {
      const gp_Pnt p(-18 + 12 * i, -12 + 12 * j, -1);
      s = cut(s, cyl(p, gp_Dir(0, 0, 1), 2, 8));
      if ((i + j) % 2) s = cut(s, cone(gp_Pnt(p.X(), p.Y(), 4), gp_Dir(0, 0, 1), 2, 4, 2.0));
    }
  return s;
}
static TopoDS_Shape gear() {
  TopoDS_Shape s = cyl(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 12, 5);
  for (int i = 0; i < 12; i++) s = cut(s, hlr::moved(block(gp_Pnt(9, -1.2, -1), gp_Pnt(14, 1.2, 6)), gp_Dir(0, 0, 1), 30 * i));
  return cut(s, cyl(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1), 3, 7));
}
static TopoDS_Shape thread() {
  occ::handle<Geom_CylindricalSurface> c = new Geom_CylindricalSurface(gp_Ax3(), 5);
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(2 * M_PI, 2)), c, 0, 3 * hypot(2 * M_PI, 2));
  BRepLib::BuildCurve3d(e);
  BRepOffsetAPI_MakePipeShell p(BRepBuilderAPI_MakeWire(e).Wire());
  p.SetMode(gp_Dir(0, 0, 1));
  BRepBuilderAPI_MakePolygon v(gp_Pnt(5, 0, -0.6), gp_Pnt(6, 0, 0), gp_Pnt(5, 0, 0.6), true);
  p.Add(v.Wire());
  p.Build();
  p.MakeSolid();
  return p.Shape();
}
static TopoDS_Shape twisted() {
  BRepOffsetAPI_ThruSections t(true, true);
  for (int i = 0; i < 3; i++) {
    BRepBuilderAPI_MakePolygon p;
    for (int k = 0; k < 4; k++) p.Add(gp_Pnt(6 * cos(k * M_PI / 2 + i * 0.4), 6 * sin(k * M_PI / 2 + i * 0.4), 8 * i));
    p.Close();
    t.AddWire(p.Wire());
  }
  return t.Shape();
}
static TopoDS_Shape lines() {
  BRep_Builder b;
  TopoDS_Compound c;
  b.MakeCompound(c);
  b.Add(c, BRepBuilderAPI_MakeEdge(gp_Pnt(-30, 3, 4), gp_Pnt(30, 4, 5)).Edge());
  b.Add(c, BRepBuilderAPI_MakeEdge(gp_Pnt(0, -30, 2), gp_Pnt(1, 30, 9)).Edge());
  b.Add(c, BRepBuilderAPI_MakeEdge(gp_Pnt(2, 1, -30), gp_Pnt(3, 2, 30)).Edge());
  return c;
}

static std::vector<hlr::Body> hard() {
  const gp_Dir x(1, 0, 0), y(0, 1, 0), z(0, 0, 1);
  std::vector<hlr::Body> v;
  auto add = [&](const std::string& n, auto f) {
    try { v.push_back(hlr::body(n, f())); } catch (const Standard_Failure& e) { std::cerr << n << ": " << e.what() << "\n"; }
  };
  add("plate", plate);
  add("gear", gear);
  add("thread", thread);
  add("threaded-rod", [&] { return fuse(cyl(gp_Pnt(0, 0, -2), z, 5.1, 10), thread()); });
  add("cup", [&] {
    TopoDS_Shape b = block(gp_Pnt(0, 0, 0), gp_Pnt(20, 14, 10));
    NCollection_List<TopoDS_Shape> open;
    for (TopExp_Explorer f(b, TopAbs_FACE); f.More(); f.Next())
      if (BRepAdaptor_Surface(TopoDS::Face(f.Current())).Plane().Location().Z() > 9) open.Append(f.Current());
    BRepOffsetAPI_MakeThickSolid t;
    t.MakeThickSolidByJoin(b, open, -1.5, 1e-3);
    return t.Shape();
  });
  add("drilled-ball", [&] { return cut(cut(cut(BRepPrimAPI_MakeSphere(8), cyl(gp_Pnt(-9, 0, 0), x, 2, 18)), cyl(gp_Pnt(0, -9, 0), y, 3, 18)), cyl(gp_Pnt(1, 1, -9), z, 1.5, 18)); });
  add("ring-in-box", [&] { return fuse(BRepPrimAPI_MakeTorus(9, 2.5), block(gp_Pnt(-4, -14, -1.5), gp_Pnt(4, 14, 1.5))); });
  add("ring-by-box", [&] { return BRepAlgoAPI_Common(BRepPrimAPI_MakeTorus(9, 3), block(gp_Pnt(-14, -3, -2), gp_Pnt(7, 14, 4))).Shape(); });
  add("twisted", twisted);
  add("tee", [&] { return cut(fuse(cyl(gp_Pnt(0, 0, -12), z, 5, 24), cyl(gp_Pnt(0, 0, 0), x, 3.5, 14)), fuse(cyl(gp_Pnt(0, 0, -13), z, 4, 26), cyl(gp_Pnt(0, 0, 0), x, 2.5, 15))); });
  add("cone-on-cylinder", [&] { return fuse(cyl(gp_Pnt(0, 0, 0), z, 6, 12), cone(gp_Pnt(0, 0, 6), gp_Dir(1, 0.3, 0.2), 5, 1, 14)); });
  add("oval-prism", [&] { return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(hlr::ring(0, 8, 4)), gp_Vec(3, 2, 12)).Shape(); });
  add("oval-turned", [&] {
    TopoDS_Shape f = hlr::moved(BRepBuilderAPI_MakeFace(hlr::ring(0, 3, 1.5)), x, 90, gp_Vec(9, 0, 0));
    return BRepPrimAPI_MakeRevol(f, gp_Ax1(gp_Pnt(0, 0, 0), z), 4.5).Shape();
  });
  add("nurbs-bolt", [&] { return BRepBuilderAPI_NurbsConvert(hlr::bolt()).Shape(); });
  add("nurbs-ring", [&] { return BRepBuilderAPI_NurbsConvert(BRepPrimAPI_MakeTorus(8, 3)).Shape(); });
  add("spline-skin", [&] {
    BRepOffset_MakeOffset o(hlr::turned_spline(), 0.8, 1e-3, BRepOffset_Skin, false, false, GeomAbs_Arc);
    o.MakeOffsetShape();
    return TopoDS_Shape(o.Shape());
  });
  add("rounded-ell", [&] {
    TopoDS_Shape l = fuse(block(gp_Pnt(0, 0, 0), gp_Pnt(20, 8, 6)), block(gp_Pnt(0, 0, 0), gp_Pnt(7, 8, 18)));
    return hlr::round_all(l, 1.2);
  });
  add("stair", [&] {
    TopoDS_Shape s = block(gp_Pnt(0, 0, 0), gp_Pnt(6, 20, 3));
    for (int i = 1; i < 6; i++) s = fuse(s, block(gp_Pnt(6 * i, 0, 3 * i), gp_Pnt(6 * i + 6, 20, 3 * i + 3)));
    return s;
  });
  add("lines", lines);
  return v;
}

struct Page { gp_Dir d; gp_Dir up; };
static std::vector<Page> pages(int n) {
  std::vector<Page> v;
  unsigned s = 4711;
  auto r = [&] { s = s * 1103515245u + 12345u; return ((s >> 16) & 0x7fff) / 16384.0 - 1.0; };
  while (int(v.size()) < n) {
    const gp_Vec d(r(), r(), r()), u(r(), r(), r());
    if (d.Magnitude() > 0.1 && d.Crossed(u).Magnitude() > 0.1) v.push_back({gp_Dir(d), gp_Dir(u)});
  }
  v.push_back({gp_Dir(0, 0, 1), gp_Dir(0, 1, 0)});
  v.push_back({gp_Dir(0, -1, 0), gp_Dir(0, 0, 1)});
  v.push_back({gp_Dir(1, 0, 0), gp_Dir(0, 0, 1)});
  v.push_back({gp_Dir(1, -1, 1), gp_Dir(0, 0, 1)});
  return v;
}
static std::string text(const TopoDS_Shape& s) {
  if (s.IsNull()) return "null";
  std::ostringstream o;
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
  return hlr::quoted(o.str());
}
// The points datum reads off the edges of a compound.
static void read_off(const TopoDS_Shape& c, std::vector<double>& out) {
  if (c.IsNull()) return;
  for (TopExp_Explorer ex(c, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge e = TopoDS::Edge(ex.Current());
    BRepAdaptor_Curve ac;
    try { ac = BRepAdaptor_Curve(e); } catch (const Standard_Failure&) { continue; }
    if (ac.GetType() == GeomAbs_Line) {
      TopoDS_Vertex v1, v2;
      TopExp::Vertices(e, v1, v2);
      if (v1.IsNull() || v2.IsNull()) continue;
      const gp_Pnt p1 = BRep_Tool::Pnt(v1), p2 = BRep_Tool::Pnt(v2);
      for (double x : {p1.X(), p1.Y(), p2.X(), p2.Y()}) out.push_back(x);
    } else {
      GCPnts_UniformAbscissa ua(ac, 32);
      if (!ua.IsDone() || ua.NbPoints() < 2) continue;
      for (int i = 1; i <= ua.NbPoints(); i++) { const gp_Pnt p = ac.Value(ua.Parameter(i)); out.push_back(p.X()); out.push_back(p.Y()); }
    }
  }
}
// With an argument: only the time each group of bodies takes, Update, Hide and the compounds, in ms for a drawing.
int main(int argc, char**) {
  const bool timed = argc > 1;
  Out o;
  o.begin("hlr_page");
  const std::vector<hlr::Body> bodies = hard();
  std::vector<std::vector<int>> groups;
  for (size_t i = 0; i < bodies.size(); i++) {
    o.case_("{\"body\":" + str(bodies[i].name) + ",\"text\":" + hlr::quoted(bodies[i].text) + "}");
    groups.push_back({int(i)});
  }
  auto at = [&](const std::string& n) { for (size_t i = 0; i < bodies.size(); i++) if (bodies[i].name == n) return int(i); throw n; };
  groups.push_back({at("plate"), at("lines")});
  groups.push_back({at("tee"), at("gear"), at("lines")});
  groups.push_back({at("stair"), at("twisted"), at("drilled-ball"), at("rounded-ell")});
  const std::vector<Page> views = pages(12);
  for (const std::vector<int>& g : groups) {
    double ms = 0;
    for (const Page& w : views) {
      std::string names;
      for (int i : g) names += (names.empty() ? "" : ",") + str(bodies[i].name);
      const gp_Dir x = w.up.Crossed(w.d);
      std::string s = "{\"on\":[" + names + "],\"n\":" + arr({w.d.X(), w.d.Y(), w.d.Z()}) + ",\"x\":" + arr({x.X(), x.Y(), x.Z()});
      try {
        const auto t0 = std::chrono::steady_clock::now();
        occ::handle<HLRBRep_Algo> a = new HLRBRep_Algo();
        for (int i : g) a->Add(bodies[i].shape);
        a->Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), w.d, x)));
        a->Update();
        a->Hide();
        HLRBRep_HLRToShape t(a);
        if (timed) {
          for (int k = 0; k < 4; k++) t.CompoundOfEdges(k % 2 ? HLRBRep_Sharp : HLRBRep_OutLine, k > 1, false);
          ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
          continue;
        }
        std::string by = "";
        for (int i : g) {
          const TopoDS_Shape of = g.size() == 1 ? TopoDS_Shape() : bodies[i].shape;
          std::vector<double> points;
          std::string c;
          for (const TopoDS_Shape& l : {t.VCompound(of), t.OutLineVCompound(of), t.HCompound(of), t.OutLineHCompound(of), t.Rg1LineVCompound(of), t.RgNLineVCompound(of)}) {
            c += (c.empty() ? "[" : ",") + text(l);
            read_off(l, points);
          }
          by += (by.empty() ? "" : ",") + std::string("{\"lines\":") + c + "],\"points\":" + arr(points) + "}";
        }
        s += ",\"by\":[" + by + "]";
      } catch (const Standard_Failure& f) { s += ",\"throws\":" + str(f.what()); }
      o.case_(s + "}");
    }
    if (timed) {
      for (int i : g) std::cerr << bodies[i].name << " ";
      std::cerr << ms / views.size() << "\n";
    }
  }
  o.end();
}
