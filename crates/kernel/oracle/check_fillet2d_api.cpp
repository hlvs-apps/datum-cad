// ChFi2d_FilletAPI, AnaFilletAlgo, FilletAlgo and ChamferAPI between edges that fillet2d_api does not make: arcs of
// any length over their seam, ellipses, hyperbolas, parabolas, Bezier curves, pieces of periodic splines, offset
// curves, edges that cross, that share both ends or are moved, on planes of both hands far from the origin, of sizes
// from 1e-3 to 1e4. Case: as fillet2d_api.cpp says, but "e" may be any exception ("any" is
// added for that), and "fault" marks a case that shows a known fault, which has a test of its own.
// Arguments: number of cases (default 60), seed.
#include "check_fillet2d.hxx"
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRep_Builder.hxx>
#include <ChFi2d_AnaFilletAlgo.hxx>
#include <ChFi2d_ChamferAPI.hxx>
#include <ChFi2d_FilletAPI.hxx>
#include <ChFi2d_FilletAlgo.hxx>
#include <ElSLib.hxx>
#include <GeomAPI.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2d_Hyperbola.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_OffsetCurve.hxx>
#include <Geom2d_Parabola.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_Curve.hxx>
#include <GeomLib.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>
#include <cstdlib>
#include <gp_Circ2d.hxx>
#include <gp_Elips2d.hxx>
#include <gp_Hypr2d.hxx>
#include <gp_Parab2d.hxx>
#include <gp_Pln.hxx>

using oracle::Rng;
using V = std::vector<double>;
static int pick(Rng &r, int n) { return (int)(r.next() % n); }

/// A plane curve and its range; `kind`: 0 line, 1 arc, 2 ellipse, 3 hyperbola, 4 parabola, 5 Bezier, 6 periodic
/// spline, 7 offset of an ellipse or a Bezier curve.
struct Piece { occ::handle<Geom2d_Curve> c; double u, v; };
static Piece piece(Rng &r, int kind, double s) {
  gp_Ax22d ax(gp_Pnt2d(0, 0), gp_Dir2d(std::cos(r.uniform(-3, 3)), std::sin(r.uniform(-3, 3))), pick(r, 2));
  double R = s * r.uniform(1, 6), u = r.uniform(0, 6), len = r.uniform(0.3, 5.5);
  switch (kind) {
    case 0: return {new Geom2d_Line(gp_Pnt2d(0, 0), ax.XDirection()), 0, s * (pick(r, 2) ? 1 + pick(r, 8) : r.uniform(0.5, 9))};
    case 1: return {new Geom2d_Circle(gp_Circ2d(ax, R)), u, u + len};
    case 2: return {new Geom2d_Ellipse(gp_Elips2d(ax, R, R * r.uniform(0.2, 0.95))), u, u + len};
    case 3: return {new Geom2d_Hyperbola(gp_Hypr2d(ax, R, s * r.uniform(0.5, 4))), -r.uniform(0.2, 1.5), r.uniform(0.2, 1.5)};
    case 4: return {new Geom2d_Parabola(gp_Parab2d(ax, s * r.uniform(0.3, 3))), -s * r.uniform(0.5, 5), s * r.uniform(0.5, 5)};
    case 5: {
      int n = 3 + pick(r, 4);
      NCollection_Array1<gp_Pnt2d> p(1, n);
      NCollection_Array1<double> w(1, n);
      gp_Pnt2d q(0, 0);
      double a = r.uniform(-3, 3);
      for (int i = 1; i <= n; i++) {
        p(i) = q; w(i) = r.uniform(0.5, 2); a += r.uniform(-1, 1);
        double d = s * r.uniform(0.5, 3);
        q.SetCoord(q.X() + d * std::cos(a), q.Y() + d * std::sin(a));
      }
      if (pick(r, 3) == 0) return {new Geom2d_BezierCurve(p, w), 0, 1};
      return {new Geom2d_BezierCurve(p), 0, 1};
    }
    case 6: {
      int n = 5 + pick(r, 4);
      NCollection_Array1<gp_Pnt2d> p(1, n);
      NCollection_Array1<double> k(1, n + 1);
      NCollection_Array1<int> m(1, n + 1);
      for (int i = 1; i <= n; i++) { double a = 2 * M_PI * i / n, q = R * r.uniform(0.7, 1.3); p(i) = gp_Pnt2d(q * std::cos(a), q * std::sin(a)); }
      for (int i = 1; i <= n + 1; i++) { k(i) = i; m(i) = 1; }
      double a = 1 + r.uniform(0, n);
      return {new Geom2d_BSplineCurve(p, k, m, 2 + pick(r, 2), true), a, a + r.uniform(0.5, n - 0.5)};
    }
    default: {
      Piece b = piece(r, pick(r, 2) ? 2 : 5, s);
      return {new Geom2d_OffsetCurve(b.c, s * r.uniform(-0.4, 0.4)), b.u, b.v};
    }
  }
}
/// The edge of the piece turned and moved so that one end lies on the corner and it leaves at the angle `a`.
static TopoDS_Edge edge(Rng &r, const gp_Pln &pl, Piece p, gp_Pnt2d corner, double a) {
  gp_Pnt2d q;
  gp_Vec2d t;
  bool start = pick(r, 2);
  p.c->D1(start ? p.u : p.v, q, t);
  if (!start) t.Reverse();
  gp_Trsf2d turn, move;
  turn.SetRotation(q, a - std::atan2(t.Y(), t.X()));
  move.SetTranslation(q, corner);
  p.c->Transform(turn);
  p.c->Transform(move);
  occ::handle<Geom_Curve> c = GeomLib::To3d(pl.Position().Direct() ? pl.Position().Ax2() : gp_Ax2(), p.c);
  if (!pl.Position().Direct()) {
    gp_Trsf t3;
    gp_Ax3 to = pl.Position();
    t3.SetTransformation(gp_Ax3(), gp_Ax3());
    gp_Trsf mirror;
    mirror.SetMirror(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)));
    gp_Ax3 direct(to.Location(), to.Direction(), to.XDirection());
    gp_Trsf place;
    place.SetTransformation(direct, gp_Ax3());
    c->Transform(mirror);
    c->Transform(place);
  }
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(c, p.u, p.v);
  if (pick(r, 5) == 0) {
    gp_Trsf d;
    d.SetTranslation(gp_Vec(pl.Position().XDirection()) * 0.5 + gp_Vec(pl.Position().YDirection()));
    e.Move(TopLoc_Location(d.Inverted()));
    e = TopoDS::Edge(e.Moved(TopLoc_Location(d)));
  }
  return e;
}

static std::string one(int c, uint64_t seed) {
  Rng r(seed + 104729 * (uint64_t)c);
  static const double sizes[] = {1, 1, 1, 1, 1e-3, 0.03, 40, 1e4};
  double s = sizes[pick(r, 8)];
  gp_Ax3 ax;
  if (pick(r, 2)) ax = gp_Ax3(gp_Pnt(s * r.uniform(-50, 50), s * pick(r, 100), s * r.uniform(-50, 50)), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), pick(r, 2) ? 0.7 : -0.7));
  if (pick(r, 3) == 0) ax.YReverse();
  gp_Pln pl(ax);
  int algo = pick(r, 8);
  algo = algo < 3 ? 0 : algo < 5 ? 1 : algo < 7 ? 2 : 3;
  auto kind = [&] { return algo == 1 ? pick(r, 2) : algo == 3 && pick(r, 2) ? 0 : pick(r, 3) == 0 ? 0 : pick(r, 8); };
  gp_Pnt2d corner(s * pick(r, 9), s * r.uniform(-4, 4));
  static const double turns[] = {M_PI, M_PI / 2, 1e-9, 1e-5, 0.01, M_PI - 1e-6, M_PI - 0.01};
  double u = r.uniform(-3, 3), v = u + (pick(r, 4) ? r.uniform(0.2, 6) : turns[pick(r, 7)]);
  TopoDS_Edge a = edge(r, pl, piece(r, kind(), s), corner, u);
  gp_Pnt2d other = pick(r, 10) ? corner : corner.Translated(gp_Vec2d(s * r.uniform(-1, 1), s * r.uniform(-1, 1)));
  TopoDS_Edge b = edge(r, pl, piece(r, kind(), s), other, v);
  if (pick(r, 2)) std::swap(a, b);
  bool wire = pick(r, 2) && other.IsEqual(corner, 0.);
  TopoDS_Shape both;
  if (wire) {
    BRepBuilderAPI_MakeWire w(a, b);
    if (!w.IsDone()) return "";
    both = w.Wire();
  } else {
    TopoDS_Compound k;
    BRep_Builder().MakeCompound(k);
    BRep_Builder().Add(k, pick(r, 2) ? a : TopoDS::Edge(a.Reversed()));
    BRep_Builder().Add(k, pick(r, 2) ? b : TopoDS::Edge(b.Reversed()));
    both = k;
  }
  double radius = s * (pick(r, 2) ? 0.25 * (1 + pick(r, 12)) : pick(r, 5) ? r.uniform(0.02, 3) : 1e-4), length = s * r.uniform(0.1, 3);
  gp_Pnt p = ElSLib::Value(corner.X() + s * r.uniform(-1, 1), corner.Y() + s * r.uniform(-1, 1), pl);
  int n = pick(r, 6) - 1;

  std::string start = text(both);
  BRep_Builder B;
  std::istringstream is(start);
  BRepTools::Read(both, is, B);
  TopoDS_Iterator it(both);
  a = TopoDS::Edge(it.Value());
  it.Next();
  b = TopoDS::Edge(it.Value());
  std::string o = "{\"edges\":" + json_text(start) + ",\"plane\":"
    + oracle::arr({ax.Location().X(), ax.Location().Y(), ax.Location().Z(), ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z(),
                   ax.XDirection().X(), ax.XDirection().Y(), ax.XDirection().Z(), ax.YDirection().X(), ax.YDirection().Y(), ax.YDirection().Z()})
    + ",\"algo\":" + std::to_string(algo) + ",\"wire\":" + (wire ? "true" : "false") + ",\"r\":" + oracle::arr({radius, length})
    + ",\"p\":" + oracle::arr({p.X(), p.Y(), p.Z()}) + ",\"n\":" + std::to_string(n);
  try {
    bool ok;
    int nb = 1;
    TopoDS_Edge f, x, y;
    if (algo == 0) {
      ChFi2d_FilletAPI m = wire ? ChFi2d_FilletAPI(TopoDS::Wire(both), pl) : ChFi2d_FilletAPI(a, b, pl);
      ok = m.Perform(radius);
      if (ok) { nb = m.NbResults(p); f = m.Result(p, x, y, n); }
    } else if (algo == 1) {
      ChFi2d_AnaFilletAlgo m = wire ? ChFi2d_AnaFilletAlgo(TopoDS::Wire(both), pl) : ChFi2d_AnaFilletAlgo(a, b, pl);
      ok = m.Perform(radius);
      if (ok) f = m.Result(x, y);
    } else if (algo == 2) {
      ChFi2d_FilletAlgo m = wire ? ChFi2d_FilletAlgo(TopoDS::Wire(both), pl) : ChFi2d_FilletAlgo(a, b, pl);
      ok = m.Perform(radius);
      if (ok) { nb = m.NbResults(p); f = m.Result(p, x, y, n); }
    } else {
      ChFi2d_ChamferAPI m = wire ? ChFi2d_ChamferAPI(TopoDS::Wire(both)) : ChFi2d_ChamferAPI(a, b);
      ok = m.Perform();
      f = m.Result(x, y, radius, length);
    }
    o += std::string(",\"ok\":") + (ok ? "true" : "false") + ",\"nb\":" + std::to_string(nb) + ",\"out\":[" + json_text(text(f)) + ","
         + json_text(text(x)) + "," + json_text(text(y)) + "]";
  } catch (Standard_Failure &e) {
    o += ",\"e\":\"" + std::string(e.ExceptionType()) + "\"";
  }
  return o + "}";
}

int main(int argc, char **argv) {
  int cases = argc > 1 ? std::atoi(argv[1]) : 60;
  uint64_t seed = argc > 2 ? std::strtoull(argv[2], nullptr, 10) : 4711;
  oracle::Out out;
  out.begin("check_fillet2d_api");
  for (int c = 0; c < cases; c++) {
    std::string s = apart([&] { return one(c, seed); });
    if (!s.empty()) out.case_(s);
    else std::fprintf(stderr, "no case %d\n", c);
  }
  out.end();
}
