// ChFi2d_FilletAPI, ChFi2d_AnaFilletAlgo, ChFi2d_FilletAlgo and ChFi2d_ChamferAPI between two edges on a plane.
// Case: {"edges": text of a wire or a compound of the two edges, "plane": [origin, normal, x direction, y direction],
//        "algo": 0 FilletAPI, 1 AnaFilletAlgo, 2 FilletAlgo, 3 ChamferAPI, "wire": from the wire or from the edges,
//        "r": radius or the two lengths, "p": point, "n": number of the solution, "ok": what Perform says,
//        "nb": NbResults, "out": texts of the fillet or chamfer and of what is left of the edges ("" for null)}
//       or "e": 1 when OCCT throws.
// Argument: number of cases (default 60).
#include "oracle.hxx"
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <ChFi2d_AnaFilletAlgo.hxx>
#include <ChFi2d_ChamferAPI.hxx>
#include <ChFi2d_FilletAPI.hxx>
#include <ChFi2d_FilletAlgo.hxx>
#include <ElSLib.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>
#include <cstdlib>
#include <gp_Pln.hxx>
#include <sstream>

using oracle::Rng;
using V = std::vector<double>;

static std::string text(const TopoDS_Shape &s) {
  if (s.IsNull()) return "";
  std::ostringstream o;
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
  return o.str();
}
static std::string json_text(const std::string &s) {
  std::string o = "\"";
  for (char c : s) o += c == '\n' ? std::string("\\n") : std::string(1, c);
  return o + "\"";
}

static double number(Rng &r) { return r.next() % 3 ? (double)(r.next() % 13) - 6 : r.uniform(-6, 6); }

/// An edge from the point `a` in a direction near `u`.
static TopoDS_Edge edge(Rng &r, const gp_Pln &pl, gp_Pnt2d a, double u, int kind) {
  auto at = [&](const gp_Pnt2d &p) { return ElSLib::Value(p.X(), p.Y(), pl); };
  double L = r.next() % 2 ? 1. + (double)(r.next() % 6) : r.uniform(1, 7);
  gp_Vec2d t(L * std::cos(u), L * std::sin(u)), n(-t.Y(), t.X());
  gp_Pnt2d b = a.Translated(t);
  double h = r.uniform(0.05, 0.6) * (r.next() % 2 ? 1 : -1);
  switch (kind) {
    case 0: return BRepBuilderAPI_MakeEdge(at(a), at(b));
    case 1: return BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(at(a), at(a.Translated(0.5 * t + h * n)), at(b)).Value());
    case 2: {
      NCollection_Array1<gp_Pnt> q(1, 4);
      q(1) = at(a); q(2) = at(a.Translated(0.35 * t + h * n)); q(3) = at(a.Translated(0.7 * t + 0.4 * h * n)); q(4) = at(b);
      return BRepBuilderAPI_MakeEdge(GeomAPI_PointsToBSpline(q, 3, 3).Curve());
    }
    default: {
      gp_Ax2 ax(at(a.Translated(t)), pl.Axis().Direction(), gp_Dir(gp_Vec(at(a.Translated(t)), at(a))));
      return BRepBuilderAPI_MakeEdge(new Geom_Ellipse(ax, L, L * r.uniform(0.3, 0.9)), 0., r.uniform(0.5, 3));
    }
  }
}

int main(int argc, char **argv) {
  int cases = argc > 1 ? std::atoi(argv[1]) : 60;
  oracle::Out out;
  out.begin("fillet2d_api");
  Rng r(20261228);
  for (int c = 0; c < cases; c++) {
    gp_Ax3 ax;
    if (r.next() % 3 == 0) ax = gp_Ax3(gp_Pnt(number(r), number(r), number(r)), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), 0.7));
    if (r.next() % 4 == 0) ax.YReverse();
    gp_Pln pl(ax);
    int algo = (int)(r.next() % 8);
    algo = algo < 2 ? 0 : algo < 4 ? 1 : algo < 7 ? 2 : 3;
    auto kind = [&] { int k = (int)(r.next() % 8); return algo == 3 ? 0 : k < 3 ? 0 : k < 6 || algo == 1 ? 1 : k - 4; };
    gp_Pnt2d corner(number(r), number(r));
    double u = r.uniform(-3, 3), v = u + (r.next() % 8 ? r.uniform(0.3, 6) : M_PI);
    TopoDS_Edge e1 = edge(r, pl, corner, u, kind());
    // Now and then the edges do not meet.
    gp_Pnt2d other = r.next() % 12 ? corner : corner.Translated(gp_Vec2d(r.uniform(-1, 1), r.uniform(-1, 1)));
    TopoDS_Edge e2 = edge(r, pl, other, v, kind());
    if (r.next() % 3 == 0) std::swap(e1, e2);
    bool wire = r.next() % 2 && other.IsEqual(corner, 0.);
    TopoDS_Shape both;
    if (wire) {
      BRepBuilderAPI_MakeWire w(TopoDS::Edge(e1.Reversed()), e2);
      if (!w.IsDone()) continue;
      both = w.Wire();
    } else {
      TopoDS_Compound k;
      BRep_Builder().MakeCompound(k);
      BRep_Builder().Add(k, r.next() % 2 ? e1 : TopoDS::Edge(e1.Reversed()));
      BRep_Builder().Add(k, r.next() % 2 ? e2 : TopoDS::Edge(e2.Reversed()));
      both = k;
    }
    double radius = r.next() % 2 ? 0.25 * (1 + (double)(r.next() % 12)) : r.uniform(0.02, 3), length = r.uniform(0.1, 3);
    gp_Pnt p = ElSLib::Value(corner.X() + r.uniform(-1, 1), corner.Y() + r.uniform(-1, 1), pl);
    int n = (int)(r.next() % 4) - 1;
    if (n == 0) n = -1;

    std::string start = text(both);
    BRep_Builder B;
    std::istringstream is(start);
    BRepTools::Read(both, is, B);
    TopoDS_Iterator it(both);
    TopoDS_Edge a = TopoDS::Edge(it.Value());
    it.Next();
    TopoDS_Edge b = TopoDS::Edge(it.Value());
    std::string s = "{\"edges\":" + json_text(start) + ",\"plane\":"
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
      s += std::string(",\"ok\":") + (ok ? "true" : "false") + ",\"nb\":" + std::to_string(nb) + ",\"out\":[" + json_text(text(f)) + ","
           + json_text(text(x)) + "," + json_text(text(y)) + "]";
    } catch (Standard_Failure &e) {
      s += ",\"e\":\"" + std::string(e.ExceptionType()) + "\"";
    }
    out.case_(s + "}");
  }
  out.end();
}
