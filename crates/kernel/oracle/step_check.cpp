// Bodies made by chance whose inside a formula knows, and what OCCT makes of them as STEP files.
//   step_check gen FIRST LAST DIR     DIR/N.brep, DIR/N.pts (points and whether they are inside) and a line on each
//   step_check back FILE.brep ...     FILE.occt.stp: the file of STEPControl_Writer; FILE.occt.brep: that file read again
//   step_check read FILE.stp ...      FILE.occt.brep
//   step_check measure FILE.brep ...  kind, numbers of parts, volume, area, validity, points of FILE's .pts on the wrong side
// Each case runs in a process of its own: a crash or a loop without end is an answer, too.
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <APIHeaderSection_MakeHeader.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepPrimAPI_MakeWedge.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Line.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <gp_Elips.hxx>
#include <gp_GTrsf.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Interface_Static.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <Standard_Failure.hxx>
#include <StepData_StepModel.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>

// How far a point is from the surface, less than nothing inside. `near`: from the nearest surface of any part.
struct Side {
  double d, near;
};
typedef std::function<Side(const gp_Pnt&)> Formula;
struct Body {
  TopoDS_Shape s;
  Formula f;  // none: nobody knows
  std::string text;
};

static std::mt19937_64 dice;
static double real(const double a, const double b) { return a + (b - a) * (double(dice() >> 11) / 9007199254740992.0); }
static int whole(const int a, const int b) { return a + int(dice() % (unsigned long)(b - a + 1)); }
static bool chance(const double p) { return real(0, 1) < p; }
static bool is_nice = true;  // Numbers that make faces touch and lie in each other.
static double size(const double a, const double b) {
  return is_nice ? std::max(1., std::round(real(a, b))) : real(a, b);
}
static double shift(const double r) { return is_nice ? double(whole(int(-r), int(r))) : real(-r, r); }
static std::string say(const char* name, const std::vector<double>& numbers) {
  std::string out = std::string("(") + name;
  for (const double x : numbers) {
    char b[40];
    std::snprintf(b, sizeof b, " %.10g", x);
    out += b;
  }
  return out + ")";
}

static Formula of(const std::function<double(const gp_Pnt&)>& f) {
  return [f](const gp_Pnt& p) {
    const double d = f(p);
    return Side{d, std::abs(d)};
  };
}
static double angle_of(const gp_Pnt& p) {
  const double a = std::atan2(p.Y(), p.X());
  return a < 0 ? a + 2 * M_PI : a;
}
// Outside of the wedge 0..a about the z axis: how far from its two planes (only the sign and the size near them count).
static double wedge(const gp_Pnt& p, const double a) {
  if (a >= 2 * M_PI) return -1e9;
  const double one = -p.Y(), two = -(std::sin(a) * p.X() - std::cos(a) * p.Y());
  return a <= M_PI ? std::max(one, two) : std::min(one, two);
}

static Body box() {
  const double a = size(2, 12), b = size(2, 12), c = size(2, 12);
  return {BRepPrimAPI_MakeBox(gp_Pnt(-a / 2, -b / 2, 0), a, b, c).Shape(), of([=](const gp_Pnt& p) {
            return std::max({std::abs(p.X()) - a / 2, std::abs(p.Y()) - b / 2, -p.Z(), p.Z() - c});
          }), say("box", {a, b, c})};
}
static double part_of_turn() {
  static const double some[] = {M_PI / 2, M_PI, 3 * M_PI / 2, M_PI / 3};
  return chance(0.6) ? 2 * M_PI : is_nice ? some[whole(0, 3)] : real(0.3, 6);
}
static Body cylinder() {
  const double r = size(1, 6), h = size(2, 12), a = part_of_turn();
  const TopoDS_Shape s = a >= 2 * M_PI ? BRepPrimAPI_MakeCylinder(r, h).Shape() : BRepPrimAPI_MakeCylinder(r, h, a).Shape();
  return {s, of([=](const gp_Pnt& p) {
            return std::max({std::hypot(p.X(), p.Y()) - r, -p.Z(), p.Z() - h, wedge(p, a)});
          }), say("cyl", {r, h, a})};
}
static Body cone() {
  double r1 = size(1, 6), r2 = chance(0.5) ? 0 : size(1, 6);
  const double h = size(2, 12), a = part_of_turn();
  if (r1 == r2) r2 = 0;
  if (chance(0.5)) std::swap(r1, r2);
  const TopoDS_Shape s = a >= 2 * M_PI ? BRepPrimAPI_MakeCone(r1, r2, h).Shape() : BRepPrimAPI_MakeCone(r1, r2, h, a).Shape();
  const double c = h / std::hypot(h, r2 - r1);
  return {s, of([=](const gp_Pnt& p) {
            return std::max({(std::hypot(p.X(), p.Y()) - (r1 + (r2 - r1) * p.Z() / h)) * c, -p.Z(), p.Z() - h, wedge(p, a)});
          }), say("cone", {r1, r2, h, a})};
}
static Body sphere() {
  const double r = size(2, 7), a = part_of_turn();
  double v1 = -M_PI / 2, v2 = M_PI / 2;
  if (chance(0.35)) (chance(0.5) ? v1 : v2) = is_nice ? M_PI / 6 * whole(-1, 1) : real(-1.2, 1.2);
  if (chance(0.1)) v1 = -0.5, v2 = 0.7;
  const TopoDS_Shape s = v2 - v1 > 3.1 && a >= 2 * M_PI ? BRepPrimAPI_MakeSphere(r).Shape() : BRepPrimAPI_MakeSphere(r, v1, v2, a).Shape();
  const double z1 = v1 < -1.57 ? -1e9 : r * std::sin(v1), z2 = v2 > 1.57 ? 1e9 : r * std::sin(v2);
  return {s, of([=](const gp_Pnt& p) {
            return std::max({p.Distance(gp_Pnt()) - r, z1 - p.Z(), p.Z() - z2, wedge(p, a)});
          }), say("sphere", {r, v1, v2, a})};
}
static Body torus() {
  const double r = size(1, 3), R = r + size(1, 5), a = part_of_turn();
  const TopoDS_Shape s = a >= 2 * M_PI ? BRepPrimAPI_MakeTorus(R, r).Shape() : BRepPrimAPI_MakeTorus(R, r, a).Shape();
  return {s, of([=](const gp_Pnt& p) {
            return std::max(std::hypot(std::hypot(p.X(), p.Y()) - R, p.Z()) - r, wedge(p, a));
          }), say("torus", {R, r, a})};
}
static Body wedge_block() {
  const double x = size(3, 10), y = size(2, 8), z = size(3, 10), t = chance(0.3) ? 0 : size(1, 9);
  if (t >= x) return box();
  const TopoDS_Shape s = BRepPrimAPI_MakeWedge(x, y, z, t).Shape();
  const double c = y / std::hypot(y, x - t);
  return {s, of([=](const gp_Pnt& p) {
            return std::max({-p.X(), -p.Y(), -p.Z(), p.Y() - y, p.Z() - z, (p.X() - (x + (t - x) * p.Y() / y)) * c});
          }), say("wedge", {x, y, z, t})};
}

// A closed outline made of straight lines and a spline, or a glyph of Bezier curves, as distance by polygon.
struct Outline {
  TopoDS_Wire w;
  std::vector<gp_Pnt> poly;
};
static double from_outline(const std::vector<gp_Pnt>& q, const double x, const double y) {
  double best = 1e9;
  bool in = false;
  for (size_t i = 0, j = q.size() - 1; i < q.size(); j = i++) {
    const double ax = q[j].X(), ay = q[j].Y(), bx = q[i].X(), by = q[i].Y(), dx = bx - ax, dy = by - ay;
    const double l = dx * dx + dy * dy;
    const double t = l < 1e-30 ? 0 : std::max(0., std::min(1., ((x - ax) * dx + (y - ay) * dy) / l));
    best = std::min(best, std::hypot(x - ax - t * dx, y - ay - t * dy));
    if ((ay > y) != (by > y) && x < ax + (y - ay) * dx / dy) in = !in;
  }
  return in ? -best : best;
}
static Outline outline_of(const std::vector<TopoDS_Edge>& edges) {
  BRepBuilderAPI_MakeWire w;
  Outline out;
  for (const TopoDS_Edge& e : edges) {
    w.Add(e);
    double a, b;
    const occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, b);
    for (int i = 0; i < 400; ++i) out.poly.push_back(c->Value(a + (b - a) * i / 400));
  }
  out.w = w.Wire();
  return out;
}
static Outline spline_ring(const int n, const double r, const double wild, const bool periodic) {
  Handle(TColgp_HArray1OfPnt) p = new TColgp_HArray1OfPnt(1, periodic ? n : n + 1);
  for (int i = 1; i <= n; ++i) {
    const double a = 2 * M_PI * (i - 1) / n, q = r * (1 + real(-wild, wild));
    p->SetValue(i, gp_Pnt(q * std::cos(a), q * std::sin(a), 0));
  }
  if (!periodic) p->SetValue(n + 1, p->Value(1));
  GeomAPI_Interpolate i(p, periodic, 1e-7);
  i.Perform();
  return outline_of({BRepBuilderAPI_MakeEdge(i.Curve()).Edge()});
}
static Outline bezier_glyph(const double w, const double h) {
  // Straight on the left and at the bottom, round on the right, like a letter D with a wave.
  const auto bez = [](std::vector<gp_Pnt> q) {
    TColgp_Array1OfPnt a(1, int(q.size()));
    for (size_t i = 0; i < q.size(); ++i) a.SetValue(int(i) + 1, q[i]);
    return BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(a)).Edge();
  };
  const gp_Pnt a(0, 0, 0), b(w, 0, 0), c(w * 0.9, h, 0), d(0, h, 0);
  return outline_of({BRepBuilderAPI_MakeEdge(a, b).Edge(), bez({b, gp_Pnt(w * 1.4, h * 0.3, 0), gp_Pnt(w * 1.3, h * 0.8, 0), c}),
                     bez({c, gp_Pnt(w * 0.5, h * real(1, 1.3), 0), d}), BRepBuilderAPI_MakeEdge(d, a).Edge()});
}
static Body prism() {
  const double h = size(2, 9);
  const int kind = whole(0, 2);
  const double r = size(3, 6);
  const Outline o = kind == 0 ? spline_ring(whole(5, 11), r, 0.25, true) : kind == 1 ? spline_ring(whole(5, 11), r, 0.2, false)
                                                                                     : bezier_glyph(r, size(3, 9));
  BRepBuilderAPI_MakeFace f(gp_Pln(), o.w);
  std::vector<gp_Pnt> hole;
  if (kind < 2 && chance(0.6)) {
    const Outline i = spline_ring(6, r * 0.4, 0.1, chance(0.5));
    f.Add(TopoDS::Wire(i.w.Reversed()));
    hole = i.poly;
  }
  const std::vector<gp_Pnt> poly = o.poly;
  return {BRepPrimAPI_MakePrism(f.Face(), gp_Vec(0, 0, h)).Shape(), of([=](const gp_Pnt& p) {
            double d = std::max({from_outline(poly, p.X(), p.Y()), -p.Z(), p.Z() - h});
            if (!hole.empty()) d = std::max(d, -from_outline(hole, p.X(), p.Y()));
            return d;
          }), say("prism", {double(kind), r, h, double(!hole.empty())})};
}
// An outline in the plane of x and z beside or on the z axis, turned round it.
static Body turned() {
  const double h = size(3, 9), a = part_of_turn();
  const int kind = whole(0, 3);
  std::vector<TopoDS_Edge> edges;
  const double r = kind < 2 ? 0 : size(1, 4);
  Handle(TColgp_HArray1OfPnt) p = new TColgp_HArray1OfPnt(1, 5);
  p->SetValue(1, gp_Pnt(r, 0, 0));
  for (int i = 2; i < 5; ++i) p->SetValue(i, gp_Pnt(r + size(1, 5), 0, h * (i - 1) / 4));
  p->SetValue(5, gp_Pnt(r, 0, h));
  if (kind == 1) p->ChangeValue(5).SetX(2);
  if (kind == 3) {  // A ring about the axis: a closed spline.
    Handle(TColgp_HArray1OfPnt) q = new TColgp_HArray1OfPnt(1, 6);
    for (int i = 1; i <= 6; ++i) {
      const double u = M_PI / 3 * i, k = real(0.7, 1.2);
      q->SetValue(i, gp_Pnt(r + 3 + 2 * k * std::cos(u), 0, 2 * k * std::sin(u)));
    }
    GeomAPI_Interpolate i(q, true, 1e-7);
    i.Perform();
    edges.push_back(BRepBuilderAPI_MakeEdge(i.Curve()));
  } else {
    GeomAPI_Interpolate i(p, false, 1e-7);
    i.Perform();
    edges.push_back(BRepBuilderAPI_MakeEdge(i.Curve()));
    if (kind == 1) edges.push_back(BRepBuilderAPI_MakeEdge(p->Value(5), gp_Pnt(0, 0, h)));
    edges.push_back(BRepBuilderAPI_MakeEdge(gp_Pnt(kind == 1 ? 0 : r, 0, h), gp_Pnt(r, 0, 0)));
  }
  const Outline o = outline_of(edges);
  std::vector<gp_Pnt> poly;
  for (const gp_Pnt& q : o.poly) poly.push_back(gp_Pnt(q.X(), q.Z(), 0));
  const TopoDS_Face f = BRepBuilderAPI_MakeFace(gp_Pln(gp::ZOX()), o.w, true);
  const TopoDS_Shape s = a >= 2 * M_PI ? BRepPrimAPI_MakeRevol(f, gp::OZ()).Shape() : BRepPrimAPI_MakeRevol(f, gp::OZ(), a).Shape();
  return {s, of([=](const gp_Pnt& q) { return std::max(from_outline(poly, std::hypot(q.X(), q.Y()), q.Z()), wedge(q, a)); }),
          say("turned", {double(kind), h, a})};
}

static Body move(const Body& b, const gp_Trsf& t, const std::string& text, const bool copy) {
  const gp_Trsf back = t.Inverted();
  const double k = std::abs(t.ScaleFactor());
  const Formula f = b.f;
  Formula g;
  if (f) {
    g = [=](const gp_Pnt& p) {
      const Side s = f(p.Transformed(back));
      return Side{s.d * k, s.near * k};
    };
  }
  const bool rigid = std::abs(k - 1) < 1e-12 && !t.IsNegative();
  const TopoDS_Shape s = rigid && !copy ? b.s.Moved(TopLoc_Location(t)) : BRepBuilderAPI_Transform(b.s, t, true).Shape();
  return {s, g, "(" + text + " " + b.text + ")"};
}
static gp_Trsf anywhere(const double r) {
  gp_Trsf a, b;
  if (is_nice) {
    static const gp_Dir axes[] = {gp::DX(), gp::DY(), gp::DZ()};
    a.SetRotation(gp_Ax1(gp_Pnt(), axes[whole(0, 2)]), M_PI / 2 * whole(0, 3));
  } else {
    a.SetRotation(gp_Ax1(gp_Pnt(), gp_Dir(real(-1, 1), real(-1, 1), real(-1, 1) + 0.01)), real(0, 2 * M_PI));
  }
  b.SetTranslation(gp_Vec(shift(r), shift(r), shift(r)));
  return b * a;
}
static Body placed(const Body& b, const double r) { return move(b, anywhere(r), "at", chance(0.5)); }

static Body part(const bool splines) {
  switch (whole(0, splines ? 7 : 5)) {
    case 0: return box();
    case 1: return cylinder();
    case 2: return cone();
    case 3: return sphere();
    case 4: return torus();
    case 5: return wedge_block();
    case 6: return prism();
    default: return turned();
  }
}
static Body join(const Body& a, const Body& b, const int how) {
  const Formula f = a.f, g = b.f;
  Formula h;
  if (f && g) {
    h = [=](const gp_Pnt& p) {
      const Side x = f(p), y = g(p);
      return Side{how == 0 ? std::min(x.d, y.d) : how == 1 ? std::max(x.d, -y.d) : std::max(x.d, y.d), std::min(x.near, y.near)};
    };
  }
  static const char* names[] = {"fuse", "cut", "common"};
  TopoDS_Shape s;
  if (how == 0) s = BRepAlgoAPI_Fuse(a.s, b.s).Shape();
  else if (how == 1) s = BRepAlgoAPI_Cut(a.s, b.s).Shape();
  else s = BRepAlgoAPI_Common(a.s, b.s).Shape();
  return {s, h, std::string("(") + names[how] + " " + a.text + " " + b.text + ")"};
}
static Body boolean(const int parts, const bool splines) {
  Body b = placed(part(splines), 2);
  for (int i = 1; i < parts; ++i) b = join(b, placed(part(splines), 5), whole(0, 5) < 3 ? 0 : whole(1, 2));
  return b;
}

// A plate as people draw them: bores, sinks, slots, bosses, ribs.
static Body at(const Body& b, const double x, const double y, const double z) {
  gp_Trsf t;
  t.SetTranslation(gp_Vec(x, y, z));
  return move(b, t, "at", true);
}
static Body plain_cylinder(const double r, const double h) {
  return {BRepPrimAPI_MakeCylinder(r, h).Shape(), of([=](const gp_Pnt& p) {
            return std::max({std::hypot(p.X(), p.Y()) - r, -p.Z(), p.Z() - h});
          }), say("cyl", {r, h})};
}
static Body plain_box(const double a, const double b, const double c) {
  return {BRepPrimAPI_MakeBox(gp_Pnt(-a / 2, -b / 2, 0), a, b, c).Shape(), of([=](const gp_Pnt& p) {
            return std::max({std::abs(p.X()) - a / 2, std::abs(p.Y()) - b / 2, -p.Z(), p.Z() - c});
          }), say("box", {a, b, c})};
}
static Body plain_cone(const double r1, const double r2, const double h) {
  const double c = h / std::hypot(h, r2 - r1);
  return {BRepPrimAPI_MakeCone(r1, r2, h).Shape(), of([=](const gp_Pnt& p) {
            return std::max({(std::hypot(p.X(), p.Y()) - (r1 + (r2 - r1) * p.Z() / h)) * c, -p.Z(), p.Z() - h});
          }), say("cone", {r1, r2, h})};
}
static Body plate() {
  const double a = whole(30, 80), b = whole(20, 60), t = whole(2, 8);
  Body s = plain_box(a, b, t);
  const int bosses = whole(0, 3), bores = whole(1, 5);
  for (int i = 0; i < bosses; ++i) {
    const double x = whole(-int(a / 2), int(a / 2)), y = whole(-int(b / 2), int(b / 2)), r = whole(2, 7), h = whole(3, 20);
    s = join(s, at(chance(0.7) ? plain_cylinder(r, h) : plain_cone(r, r * 0.6, h), x, y, chance(0.5) ? t : 0), 0);
    if (chance(0.6)) s = join(s, at(plain_cylinder(r * 0.5, h + t + 2), x, y, -1), 1);
  }
  if (chance(0.5)) s = join(s, at(plain_box(2, b, 10), whole(-9, 9), 0, 0), 0);
  for (int i = 0; i < bores; ++i) {
    const double x = whole(-int(a / 2), int(a / 2)), y = whole(-int(b / 2), int(b / 2)), r = whole(1, 5);
    s = join(s, at(plain_cylinder(r, t + 2), x, y, -1), 1);
    if (chance(0.4)) s = join(s, at(plain_cone(r, 2 * r, r), x, y, t - r), 1);
  }
  if (chance(0.3)) s = join(s, at(plain_box(6, 40, t), 0, 0, t / 2), 1);
  return s;
}

static Body rounded() {
  Body b = chance(0.5) ? plate() : boolean(2, false);
  b.f = nullptr;
  std::vector<TopoDS_Edge> edges;
  TopTools_IndexedMapOfShape map;
  TopExp::MapShapes(b.s, TopAbs_EDGE, map);
  for (int i = 1; i <= map.Extent(); ++i) if (!BRep_Tool::Degenerated(TopoDS::Edge(map(i)))) edges.push_back(TopoDS::Edge(map(i)));
  if (edges.empty()) return b;
  const double r = real(0.2, 1);
  const int nb = whole(1, 4);
  if (chance(0.7)) {
    BRepFilletAPI_MakeFillet f(b.s);
    for (int i = 0; i < nb; ++i) f.Add(r, edges[size_t(whole(0, int(edges.size()) - 1))]);
    b.s = f.Shape();
  } else {
    BRepFilletAPI_MakeChamfer f(b.s);
    for (int i = 0; i < nb; ++i) f.Add(r, edges[size_t(whole(0, int(edges.size()) - 1))]);
    b.s = f.Shape();
  }
  b.text = "(round " + b.text + ")";
  return b;
}
static TopoDS_Wire at_height(const TopoDS_Wire& w, const double z) {
  gp_Trsf t;
  t.SetTranslation(gp_Vec(0, 0, z));
  return TopoDS::Wire(w.Moved(TopLoc_Location(t)));
}
static Body swept() {
  const int kind = whole(0, 5);
  if (kind == 0 || kind == 1) {
    BRepOffsetAPI_ThruSections t(true, kind == 0);
    const int n = whole(2, 4);
    for (int i = 0; i < n; ++i) t.AddWire(at_height(spline_ring(8, real(2, 6), 0.1, true).w, 4. * i));
    if (kind == 1 && chance(0.4)) t.AddVertex(BRepBuilderAPI_MakeVertex(gp_Pnt(0, 0, 4. * n)));
    t.Build();
    return {t.Shape(), nullptr, say("loft", {double(kind), double(n)})};
  }
  if (kind == 2 || kind == 3) {  // A pipe along a spline or an arc and a line.
    Handle(TColgp_HArray1OfPnt) p = new TColgp_HArray1OfPnt(1, 4);
    p->SetValue(1, gp_Pnt());
    for (int i = 2; i <= 4; ++i) p->SetValue(i, gp_Pnt(real(-5, 5), real(-5, 5), 10. * (i - 1)));
    GeomAPI_Interpolate i(p, false, 1e-7);
    i.Load(gp_Vec(0, 0, 10), gp_Vec(0, 0, 10));
    i.Perform();
    const TopoDS_Wire spine = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(i.Curve()).Edge()).Wire();
    const TopoDS_Wire ring = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp::XOY(), real(0.5, 2))).Edge()).Wire();
    if (kind == 2) return {BRepOffsetAPI_MakePipe(spine, BRepBuilderAPI_MakeFace(ring).Face()).Shape(), nullptr, "(pipe)"};
    BRepOffsetAPI_MakePipeShell m(spine);
    m.SetMode(chance(0.5));
    m.Add(BRepBuilderAPI_MakePolygon(gp_Pnt(-1, -1, 0), gp_Pnt(1, -1, 0), gp_Pnt(1, 1, 0), gp_Pnt(-1, 1, 0), true).Wire());
    m.Build();
    m.MakeSolid();
    return {m.Shape(), nullptr, "(pipeshell)"};
  }
  // A thread: a triangle along a helix, joined to its core or cut out of it.
  const double r = real(2, 5), pitch = real(0.8, 1.6), turns = whole(1, 4);
  const occ::handle<Geom_CylindricalSurface> on = new Geom_CylindricalSurface(gp::XOY(), r);
  const gp_Dir2d d(2 * M_PI, pitch);
  const occ::handle<Geom2d_Line> line = new Geom2d_Line(gp_Pnt2d(0, 0), d);
  const double length = turns * std::hypot(2 * M_PI, pitch);
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(line, on, 0, length);
  extern void curves_3d(TopoDS_Edge&);
  curves_3d(e);
  BRepOffsetAPI_MakePipeShell m(BRepBuilderAPI_MakeWire(e).Wire());
  m.SetMode(gp_Dir(0, 0, 1));
  const double w = pitch * 0.4, in = 0.1;
  m.Add(BRepBuilderAPI_MakePolygon(gp_Pnt(r - in, 0, -w), gp_Pnt(r + w, 0, -w / 4), gp_Pnt(r + w, 0, w / 4), gp_Pnt(r - in, 0, w), true).Wire());
  m.Build();
  m.MakeSolid();
  Body b{m.Shape(), nullptr, say("thread", {r, pitch, turns})};
  if (kind == 5) b = join(at(plain_cylinder(r, pitch * turns + 2), 0, 0, -1), b, chance(0.5) ? 0 : 1);
  b.f = nullptr;
  return b;
}
static Body hollow() {
  Body b = chance(0.5) ? box() : cylinder();
  TopExp_Explorer f(b.s, TopAbs_FACE);
  TopTools_ListOfShape open;
  if (chance(0.7)) open.Append(f.Current());
  BRepOffsetAPI_MakeThickSolid m;
  m.MakeThickSolidByJoin(b.s, open, chance(0.5) ? -0.3 : 0.4, 1e-3, BRepOffset_Skin, false, false, chance(0.5) ? GeomAbs_Arc : GeomAbs_Intersection);
  return {m.Shape(), nullptr, "(hollow " + b.text + ")"};
}
static Body splines(const Body& b) {
  return {BRepBuilderAPI_NurbsConvert(b.s, true).Shape(), b.f, "(splines " + b.text + ")"};
}
static Body stretched() {  // Not alike in all directions: ellipsoids, elliptic cylinders and what booleans make of them.
  const Body b = chance(0.5) ? part(true) : boolean(2, false);
  const double x = real(0.5, 2), y = real(0.5, 2), z = real(0.5, 2);
  gp_GTrsf g;
  g.SetValue(1, 1, x);
  g.SetValue(2, 2, y);
  g.SetValue(3, 3, z);
  const Formula f = b.f;
  const double k = std::min({x, y, z});
  return {BRepBuilderAPI_GTransform(b.s, g, true).Shape(), [=](const gp_Pnt& p) {
            const Side s = f(gp_Pnt(p.X() / x, p.Y() / y, p.Z() / z));
            return Side{s.d * k, s.near * k};
          }, "(stretch " + b.text + ")"};
}
static Body odd() {  // Reversed, in compounds at places in places, shells, faces, wires, edges and vertices alone.
  const Body a = boolean(whole(1, 2), true), b = placed(part(true), 4);
  BRep_Builder B;
  TopoDS_Compound c, d;
  B.MakeCompound(c);
  B.MakeCompound(d);
  const int kind = whole(0, 9);
  Body out{c, nullptr, "(odd" + std::to_string(kind) + " " + a.text + " " + b.text + ")"};
  gp_Trsf far;
  far.SetTranslation(gp_Vec(40, 0, 0));
  const auto pick = [](const TopoDS_Shape& s, const TopAbs_ShapeEnum t) {
    TopTools_IndexedMapOfShape map;
    TopExp::MapShapes(s, t, map);
    return map.IsEmpty() ? s : map(whole(1, map.Extent()));
  };
  if (kind == 0) {  // The same body at three places, one in an assembly that lies somewhere, too.
    B.Add(d, a.s);
    B.Add(d, a.s.Moved(TopLoc_Location(far)));
    B.Add(c, d.Moved(TopLoc_Location(anywhere(5) * far * far)));
    B.Add(c, a.s);
  } else if (kind == 1) out.s = a.s.Reversed();
  else if (kind == 2) out.s = pick(a.s, TopAbs_SHELL);
  else if (kind == 3) out.s = pick(a.s, TopAbs_FACE);
  else if (kind == 4) out.s = pick(a.s, TopAbs_FACE).Reversed();
  else if (kind == 5) out.s = pick(a.s, TopAbs_WIRE);
  else if (kind == 6) out.s = pick(a.s, TopAbs_EDGE);
  else if (kind == 7) {
    B.Add(c, a.s);
    B.Add(c, pick(b.s, TopAbs_FACE).Moved(TopLoc_Location(far)));
    B.Add(c, pick(b.s, TopAbs_EDGE).Moved(TopLoc_Location(far * far)));
    B.Add(c, pick(b.s, TopAbs_VERTEX).Moved(TopLoc_Location(far * far * far)));
  } else if (kind == 8) {  // Mirrored in place, the shape kept.
    gp_Trsf m;
    m.SetMirror(gp_Ax2(gp_Pnt(1, 2, 3), gp_Dir(1, 1, 0.5)));
    B.Add(c, a.s);
    B.Add(c, BRepBuilderAPI_Transform(a.s, far * m, false).Shape());
  } else {
    TopoDS_Compound e;
    B.MakeCompound(e);
    B.Add(c, e);
    B.Add(d, a.s.Reversed());
    B.Add(d, b.s.Moved(TopLoc_Location(far)));
    B.Add(c, d);
  }
  return out;
}

// Bodies whose faces end at a pole of a ball, a cone or a turned spline: wedges about the axis down to a tenth of a degree,
// planes, cylinders and cones through the pole.
static Body at_a_pole() {
  Body b;
  double top = 0;
  switch (whole(0, 4)) {
    case 0: {
      const double r = size(3, 7);
      top = r;
      b = {BRepPrimAPI_MakeSphere(r).Shape(), of([=](const gp_Pnt& p) { return p.Distance(gp_Pnt()) - r; }), say("sphere", {r})};
      break;
    }
    case 1: {
      const double r = size(2, 6);
      top = size(3, 9);
      b = plain_cone(r, 0, top);
      break;
    }
    case 2: {  // Half of a circle or an ellipse turned, the axis from pole to pole.
      const double r = size(3, 6), h = real(0.4, 2);
      const Body ball{BRepPrimAPI_MakeSphere(r).Shape(), nullptr, ""};
      gp_GTrsf g;
      g.SetValue(3, 3, h);
      top = r * h;
      const double k = std::min(1., h);
      b = {BRepBuilderAPI_GTransform(ball.s, g, true).Shape(), of([=](const gp_Pnt& p) {
             return (gp_Pnt(p.X(), p.Y(), p.Z() / h).Distance(gp_Pnt()) - r) * k;
           }), say("ellipsoid", {r, h})};
      break;
    }
    case 3: {
      const double r = size(3, 6), h = real(1.05, 2);
      top = r * h;
      const TopoDS_Edge e = BRepBuilderAPI_MakeEdge(gp_Elips(gp_Ax2(gp_Pnt(), gp_Dir(0, -1, 0), gp_Dir(0, 0, 1)), r * h, r), -M_PI, 0.).Edge();
      const TopoDS_Edge a = BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, top), gp_Pnt(0, 0, -top)).Edge();
      const TopoDS_Shape s = BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(e, a).Wire()).Face(), gp::OZ()).Shape();
      b = {s, of([=](const gp_Pnt& p) { return gp_Pnt(p.X(), p.Y(), p.Z() / h).Distance(gp_Pnt()) - r; }), say("turned-ellipse", {r, h})};
      if (BRepClass3d_SolidClassifier(s, gp_Pnt(0.1, 0.1, 0.1), 1e-7).State() != TopAbs_IN) b.s.Reverse();
      break;
    }
    default: {
      Handle(TColgp_HArray1OfPnt) p = new TColgp_HArray1OfPnt(1, 4);
      top = size(4, 8);
      p->SetValue(1, gp_Pnt(0, 0, 0));
      p->SetValue(2, gp_Pnt(size(2, 5), 0, top / 3));
      p->SetValue(3, gp_Pnt(size(2, 5), 0, top * 2 / 3));
      p->SetValue(4, gp_Pnt(0, 0, top));
      GeomAPI_Interpolate i(p, false, 1e-7);
      i.Perform();
      const Outline o = outline_of({BRepBuilderAPI_MakeEdge(i.Curve()).Edge(), BRepBuilderAPI_MakeEdge(p->Value(4), p->Value(1)).Edge()});
      std::vector<gp_Pnt> poly;
      for (const gp_Pnt& q : o.poly) poly.push_back(gp_Pnt(q.X(), q.Z(), 0));
      b = {BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(gp_Pln(gp::ZOX()), o.w, true).Face(), gp::OZ()).Shape(),
           of([=](const gp_Pnt& q) { return from_outline(poly, std::hypot(q.X(), q.Y()), q.Z()); }), say("spindle", {top})};
      if (BRepClass3d_SolidClassifier(b.s, gp_Pnt(0.1, 0.1, top / 2), 1e-7).State() != TopAbs_IN) b.s.Reverse();
    }
  }
  const auto turned_by = [](const Body& x, const double a) {
    gp_Trsf t;
    t.SetRotation(gp::OZ(), a);
    return move(x, t, "turn" + std::to_string(a), true);
  };
  for (int n = whole(1, 2); n > 0; --n) {
    Body tool;
    const double turn = is_nice ? M_PI / 4 * whole(0, 7) : real(0, 6.2);
    switch (whole(0, 4)) {
      case 0: {
        static const double degrees[] = {0.1, 0.5, 1, 5, 45, 90, 180, 270, 355, 359.5};
        const double a = degrees[whole(0, 9)] * M_PI / 180, z = chance(0.5) ? -30 : top / 2;
        tool = {BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, z), gp::DZ(), gp::DX()), 20, 60, a).Shape(), of([=](const gp_Pnt& p) {
                  return std::max({std::hypot(p.X(), p.Y()) - 20, z - p.Z(), wedge(p, a)});
                }), say("sector", {a * 180 / M_PI, z})};
        break;
      }
      case 1: {  // Everything on one side of a plane through the pole.
        const double lean = is_nice ? M_PI / 12 * whole(1, 6) : real(0.1, 1.5);
        gp_Trsf t, m;
        t.SetRotation(gp::OY(), lean);
        m.SetTranslation(gp_Vec(0, 0, top));
        tool = move(plain_box(60, 60, 40), m * t, "through", true);
        break;
      }
      case 2: {
        const double r = size(1, 3);
        tool = at(plain_cylinder(r, 40), r, 0, -20);
        break;
      }
      case 3: tool = at(plain_box(20, 20, 60), 10, 10, chance(0.5) ? -30 : 1); break;
      default: tool = at(plain_cone(5, 0, 5), 0, 0, top - (chance(0.5) ? 5 : 4)); break;
    }
    b = join(b, turned_by(tool, turn), chance(0.7) ? 1 : 2);
  }
  switch (whole(0, 5)) {
    case 0: return splines(b);
    case 1: return placed(b, 9);
    case 2: {
      gp_Trsf t;
      t.SetMirror(gp_Ax2(gp_Pnt(1, 1, 1), gp_Dir(real(-1, 1), 1, 1)));
      return move(b, t, "mirror", true);
    }
    default: return b;
  }
}

// Many parts: what takes long if somebody goes through all of them for each of them.
static Body many(const int kind) {
  BRep_Builder B;
  TopoDS_Compound c;
  B.MakeCompound(c);
  const auto moved = [](const TopoDS_Shape& s, const double x, const double y, const double z) {
    gp_Trsf t;
    t.SetTranslation(gp_Vec(x, y, z));
    return s.Moved(TopLoc_Location(t));
  };
  if (kind == 0) {  // Bodies of their own.
    for (int i = 0; i < 4000; ++i) B.Add(c, BRepPrimAPI_MakeBox(gp_Pnt(3 * (i % 60), 3 * (i / 60), 0), 1, 2, 1 + i * 1e-3).Shape());
  } else if (kind == 1) {  // A plate with many holes.
    BRepBuilderAPI_MakeFace f(gp_Pln(), BRepBuilderAPI_MakePolygon(gp_Pnt(0, 0, 0), gp_Pnt(300, 0, 0), gp_Pnt(300, 300, 0), gp_Pnt(0, 300, 0), true).Wire());
    for (int i = 0; i < 3000; ++i) {
      const gp_Circ k(gp_Ax2(gp_Pnt(5 + 5 * (i % 58), 5 + 5 * (i / 58), 0), gp_Dir(0, 0, -1)), 1.5);
      f.Add(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(k).Edge()).Wire());
    }
    return {BRepPrimAPI_MakePrism(f.Face(), gp_Vec(0, 0, 5)).Shape(), nullptr, "(many holes)"};
  } else if (kind == 2) {  // One body at many places.
    const TopoDS_Shape s = BRepPrimAPI_MakeCylinder(1, 3).Shape();
    for (int i = 0; i < 6000; ++i) B.Add(c, moved(s, 3 * (i % 60), 3 * (i / 60), 0));
  } else {  // Compounds in compounds.
    TopoDS_Shape s = BRepPrimAPI_MakeBox(1, 2, 3).Shape();
    for (int i = 0; i < 120; ++i) {
      TopoDS_Compound d;
      B.MakeCompound(d);
      B.Add(d, moved(s, 1, 0, 0));
      B.Add(d, BRepPrimAPI_MakeBox(gp_Pnt(0, 5 + 3 * i, 0), 1, 2, 3).Shape());
      s = d;
    }
    return {s, nullptr, "(deep)"};
  }
  return {c, nullptr, "(many " + std::to_string(kind) + ")"};
}

static Body make(const int seed) {
  dice.seed(0x9e3779b97f4a7c15ull * (unsigned long)(seed + 77));
  is_nice = seed / 16 % 2 == 0;
  if (seed >= 2000000) return many(seed % 4);
  if (seed >= 1000000) return at_a_pole();
  switch (seed % 16) {
    case 0: return part(true);
    case 1: return boolean(2, false);
    case 2: return boolean(whole(2, 4), true);
    case 3: return plate();
    case 4: return move(plate(), (is_nice = false, anywhere(300)), "at", chance(0.5));
    case 5: return splines(part(true));
    case 6: return splines(boolean(2, false));
    case 7: {
      gp_Trsf t;
      const double k = std::pow(10, whole(-3, 3));
      t.SetScale(gp_Pnt(), k);
      return move(boolean(whole(1, 2), true), t, "scale", true);
    }
    case 8: {
      gp_Trsf t;
      if (chance(0.5)) t.SetMirror(gp_Ax2(gp_Pnt(shift(5), shift(5), 0), gp_Dir(real(-1, 1), real(-1, 1), 1)));
      else t.SetMirror(gp_Pnt(shift(5), 1, 2));
      return move(boolean(whole(1, 2), true), t, "mirror", true);
    }
    case 9: return rounded();
    case 10: return swept();
    case 11: return hollow();
    case 12: return stretched();
    case 13: return odd();
    case 14: return boolean(3, false);
    default: return splines(plate());
  }
}

// ---- what is done to a file

static void write_brep(const TopoDS_Shape& s, const std::string& path) {
  std::ofstream o(path);
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
}
static TopoDS_Shape read_brep(const std::string& path) {
  TopoDS_Shape s;
  BRep_Builder b;
  std::ifstream in(path);
  BRepTools::Read(s, in, b);
  return s;
}
static std::string stem(const std::string& path) { return path.substr(0, path.rfind('.')); }

static void keep(const int seed, const Body& b, const std::string& dir) {
  const std::string name = dir + "/" + std::to_string(seed);
  if (b.s.IsNull()) {
    std::printf("%d null %s\n", seed, b.text.c_str());
    return;
  }
  write_brep(b.s, name + ".brep");
  if (b.f) {
    Bnd_Box box;
    BRepBndLib::Add(b.s, box);
    if (!box.IsVoid()) {
      double x, y, z, X, Y, Z;
      box.Get(x, y, z, X, Y, Z);
      const double size = std::max({X - x, Y - y, Z - z});
      std::ofstream o(name + ".pts");
      o.precision(17);
      for (int i = 0, n = 0; i < 4000 && n < 120; ++i) {
        const gp_Pnt p(real(x - 0.05 * size, X + 0.05 * size), real(y - 0.05 * size, Y + 0.05 * size), real(z - 0.05 * size, Z + 0.05 * size));
        const Side s = b.f(p);
        if (s.near < 4e-3 * size) continue;
        o << p.X() << ' ' << p.Y() << ' ' << p.Z() << ' ' << (s.d < 0 ? 'i' : 'o') << '\n';
        ++n;
      }
    }
  }
  std::printf("%d made %s\n", seed, b.text.c_str());
}
static void generate(const int seed, const std::string& dir) { keep(seed, make(seed), dir); }
static void read_step(const std::string& file, const std::string& out) {
  STEPControl_Reader r;
  if (r.ReadFile(file.c_str()) != IFSelect_RetDone) {
    std::printf("%s not-read\n", file.c_str());
    return;
  }
  const int n = r.TransferRoots();
  const TopoDS_Shape s = r.OneShape();
  std::printf("%s roots %d%s\n", file.c_str(), n, s.IsNull() ? " null" : "");
  if (!s.IsNull()) write_brep(s, out);
}
static void back(const std::string& file) {
  const TopoDS_Shape s = read_brep(file);
  STEPControl_Writer w;
  const IFSelect_ReturnStatus done = w.Transfer(s, STEPControl_AsIs);
  APIHeaderSection_MakeHeader header(w.Model());
  header.SetTimeStamp(new TCollection_HAsciiString("1970-01-01T00:00:00"));
  const std::string step = stem(file) + ".occt.stp";
  if (done == IFSelect_RetDone) {
    w.Write(step.c_str());
    read_step(step, stem(file) + ".occt.brep");
  } else {
    std::printf("%s not-written %d\n", file.c_str(), int(done));
  }
}
static void measure(const std::string& file) {
  const TopoDS_Shape s = read_brep(file);
  if (s.IsNull()) {
    std::printf("%s null\n", file.c_str());
    return;
  }
  std::string out = file + " " + std::to_string(int(s.ShapeType()));
  for (const TopAbs_ShapeEnum t : {TopAbs_SOLID, TopAbs_SHELL, TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX}) {
    TopTools_IndexedMapOfShape all;
    TopExp::MapShapes(s, t, all);
    out += " " + std::to_string(all.Extent());
  }
  GProp_GProps v, a;
  BRepGProp::VolumeProperties(s, v);
  BRepGProp::SurfaceProperties(s, a);
  char b[200];
  std::snprintf(b, sizeof b, " %.12g %.12g", v.Mass(), a.Mass());
  out += b;
  bool valid = false;
  try {
    valid = BRepCheck_Analyzer(s).IsValid();
  } catch (const Standard_Failure&) {
  }
  out += valid ? " valid" : " invalid";
  std::string base = file.substr(0, file.find('.', file.rfind('/') + 1));
  std::ifstream pts(base + ".pts");
  int nb = 0, wrong = 0;
  double x, y, z;
  char side;
  std::vector<TopoDS_Shape> solids;
  for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) solids.push_back(e.Current());
  if (solids.empty()) solids.push_back(s);
  std::vector<std::unique_ptr<BRepClass3d_SolidClassifier>> classifiers;
  for (const TopoDS_Shape& t : solids) classifiers.push_back(std::make_unique<BRepClass3d_SolidClassifier>(t));
  while (pts >> x >> y >> z >> side) {
    bool in = false;
    for (auto& c : classifiers) {
      c->Perform(gp_Pnt(x, y, z), 1e-7);
      in |= c->State() == TopAbs_IN;
    }
    ++nb;
    wrong += in != (side == 'i');
  }
  std::printf("%s %d %d\n", out.c_str(), nb, wrong);
}

#include <BRepLib.hxx>
void curves_3d(TopoDS_Edge& e) { BRepLib::BuildCurves3d(e); }

// Runs a case in a process of its own, with 60 seconds of computing and 6 GB.
static void apart(const std::string& name, const std::function<void()>& what) {
  std::fflush(stdout);
  const pid_t child = fork();
  if (child == 0) {
    const rlimit cpu = {60, 65}, memory = {6ul << 30, 6ul << 30}, core = {0, 0};
    setrlimit(RLIMIT_CPU, &cpu);
    setrlimit(RLIMIT_AS, &memory);
    setrlimit(RLIMIT_CORE, &core);
    try {
      what();
    } catch (const Standard_Failure& e) {
      std::printf("%s raised %s\n", name.c_str(), e.what());
    } catch (const std::exception& e) {
      std::printf("%s raised %s\n", name.c_str(), e.what());
    }
    std::fflush(stdout);
    _exit(0);
  }
  int status = 0;
  waitpid(child, &status, 0);
  if (WIFSIGNALED(status)) std::printf("%s crashed %d\n", name.c_str(), WTERMSIG(status));
}

int main(int argc, char** argv) {
  if (argc < 3) return 2;
  Message::DefaultMessenger()->ChangePrinters().Clear();
  const std::string what = argv[1];
  {
    STEPControl_Writer first;  // The statics are set once, before the first fork.
  }
  if (what == "gen") {
    const std::string dir = argv[4];
    for (int i = std::atoi(argv[2]); i < std::atoi(argv[3]); ++i) apart(std::to_string(i), [&] { generate(i, dir); });
    return 0;
  }
  for (int i = 2; i < argc; ++i) {
    const std::string f = argv[i];
    if (what == "back") apart(f, [&] { back(f); });
    else if (what == "read") apart(f, [&] { read_step(f, stem(f) + ".occt.brep"); });
    else apart(f, [&] { measure(f); });
  }
}
