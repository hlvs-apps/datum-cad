// GeomLib::ExtendCurveToPoint, GeomLib::ExtendSurfByLength and GeomConvert_ApproxSurface on curves and surfaces of
// every kind. Inputs travel as an edge or a face in BRepTools' text ("in").
//   oracle/bin/approx2_extend [number of curves] [number of surfaces]
#include "approx2_common.hxx"
#include <GeomConvert_ApproxSurface.hxx>
#include <GeomLib.hxx>
#include <Geom_BoundedCurve.hxx>
#include <Geom_BoundedSurface.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <cstdlib>

static int nrec = 0;
static void emit(const ax2::Obj &o) { std::printf("%s%s", nrec++ ? ",\n" : "", o.done().c_str()); }

static void putSurface(ax2::Obj &o, const char *key, const occ::handle<Geom_Surface> &s) {
  ax2::Obj q;
  double b[4];
  s->Bounds(b[0], b[1], b[2], b[3]);
  q.str("t", s->DynamicType()->Name()).a("b", {b[0], b[1], b[2], b[3]});
  if (occ::handle<Geom_BSplineSurface> bs = occ::down_cast<Geom_BSplineSurface>(s); !bs.IsNull()) {
    q.ia("d", {bs->UDegree(), bs->VDegree(), bs->IsUPeriodic(), bs->IsVPeriodic(), bs->IsURational(), bs->IsVRational()});
    ax2::V ku, kv, p; ax2::I mu, mv;
    for (int i = 1; i <= bs->NbUKnots(); ++i) { ku.push_back(bs->UKnot(i)); mu.push_back(bs->UMultiplicity(i)); }
    for (int i = 1; i <= bs->NbVKnots(); ++i) { kv.push_back(bs->VKnot(i)); mv.push_back(bs->VMultiplicity(i)); }
    for (int i = 1; i <= bs->NbUPoles(); ++i)
      for (int j = 1; j <= bs->NbVPoles(); ++j) {
        gp_Pnt x = bs->Pole(i, j);
        p.insert(p.end(), {x.X(), x.Y(), x.Z(), bs->Weight(i, j)});
      }
    q.a("ku", ku).ia("mu", mu).a("kv", kv).ia("mv", mv).a("p", p);
  }
  o.raw(key, q.done());
}

static occ::handle<Geom_Surface> randomSurface(oracle::Rng &r, int kind, int form) {
  ax2::Box b;
  occ::handle<Geom_Surface> s = ax2::surface(r, kind, b);
  if (form == 2) s = new Geom_OffsetSurface(s, r.uniform(0.05, 0.4) * (r.next() % 2 ? 1 : -1));
  if (form >= 1 || kind != 5) {
    bool closedU = (kind == 1 || kind == 2 || kind == 3 || kind == 4 || kind == 7);
    double du = (closedU ? 2 * M_PI : b.u1 - b.u0), dv = b.v1 - b.v0;
    double u0 = b.u0 + du * r.uniform(0, 0.3), v0 = b.v0 + dv * r.uniform(0, 0.3);
    bool wholeU = r.next() % 4 == 0;
    if (wholeU) u0 = closedU ? 0 : b.u0;
    double u1 = wholeU ? u0 + du : u0 + du * r.uniform(0.2, 0.69), v1 = v0 + dv * r.uniform(0.2, 0.69);
    s = new Geom_RectangularTrimmedSurface(s, u0, u1, v0, v1);
  }
  return s;
}

int main(int argc, char **argv) {
  int nc = argc > 1 ? std::atoi(argv[1]) : 40, ns = argc > 2 ? std::atoi(argv[2]) : 40;
  oracle::Rng r(0xe87e4du);
  BRep_Builder B;
  std::printf("{\"cases\":[\n");
  for (int c = 0; c < nc; ++c) {
    ax2::EdgeCase ec = ax2::edgeCase(r, (int)(r.next() % 8), (int)(r.next() % 5), false);
    if (!ec.ok) continue;
    occ::handle<Geom_BoundedCurve> cv = new Geom_TrimmedCurve(ec.c3d, ec.a, ec.b);
    if (r.next() % 3 == 0) {
      occ::handle<Geom_Curve> x;
      double f = r.uniform(-3, 1), l = f + r.uniform(0.5, 5);
      switch (r.next() % 3) {
        case 0: x = new Geom_Line(ba::bax3(r).Ax2().Axis()); break;
        case 1: x = new Geom_Circle(ba::axes(r), r.uniform(0.5, 20)); break;
        default: x = new Geom_Ellipse(ba::axes(r), 9, r.uniform(0.5, 8)); break;
      }
      cv = new Geom_TrimmedCurve(x, f, l);
    }
    std::string text;
    TopoDS_Edge E;
    B.MakeEdge(E, cv, 1e-7);
    TopoDS_Edge E2 = TopoDS::Edge(ba::roundTrip(E, text));
    double f, l;
    cv = occ::down_cast<Geom_BoundedCurve>(BRep_Tool::Curve(E2, f, l));
    if (cv.IsNull()) continue;
    bool after = r.next() % 2;
    int cont = 1 + (int)(r.next() % 3);
    gp_Pnt end; gp_Vec t;
    cv->D1(after ? l : f, end, t);
    if (t.Magnitude() < 1e-9) continue;
    double len = std::pow(10.0, r.uniform(-2, 1.3));
    gp_Vec way = t.Normalized() * (after ? len : -len) + gp_Vec(ba::bdir(r)) * (len * r.uniform(0, 0.5));
    gp_Pnt to = end.Translated(way);
    ax2::Obj o;
    o.str("q", "curve").raw("in", ba::jstr(text)).a("a", {to.X(), to.Y(), to.Z()}).ia("prm", {cont, after});
    try {
      GeomLib::ExtendCurveToPoint(cv, to, cont, after);
      ax2::putC3d(o, "c", occ::down_cast<Geom_BSplineCurve>(cv));
    } catch (const Standard_Failure &) { o.i("x", 1); }
    emit(o);
  }
  for (int c = 0; c < ns; ++c) {
    int kind = (int)(r.next() % 8), form = (int)(r.next() % 3);
    std::string text;
    try {
      occ::handle<Geom_Surface> s = randomSurface(r, kind, form);
      TopoDS_Face F;
      B.MakeFace(F, s, 1e-7);
      TopoDS_Face F2 = TopoDS::Face(ba::roundTrip(F, text));
      occ::handle<Geom_BoundedSurface> bs = occ::down_cast<Geom_BoundedSurface>(BRep_Tool::Surface(F2));
      if (bs.IsNull()) continue;
      double b[4];
      bs->Bounds(b[0], b[1], b[2], b[3]);
      bool inU = r.next() % 2, after = r.next() % 2;
      int cont = c % 7 == 0 ? (int)(r.next() % 4) : 1;
      double len = std::pow(10.0, r.uniform(-1, 1));
      ax2::Obj o;
      o.str("q", "surf").raw("in", ba::jstr(text)).a("a", {len}).ia("prm", {cont, inU, after});
      try {
        GeomLib::ExtendSurfByLength(bs, len, cont, inU, after);
        putSurface(o, "s", bs);
      } catch (const Standard_Failure &) { o.i("x", 1); }
      emit(o);
      if (c % 5 == 0) {
        ax2::Obj a;
        a.str("q", "approx").raw("in", ba::jstr(text));
        F2 = TopoDS::Face(ba::roundTrip(F, text));
        try {
          GeomConvert_ApproxSurface ap(BRep_Tool::Surface(F2), 1e-4, GeomAbs_C1, GeomAbs_C1, 8, 8, 4, 0);
          a.ia("ok", {ap.IsDone(), ap.HasResult()}).a("err", {ap.MaxError()});
          putSurface(a, "s", ap.Surface());
        } catch (const Standard_Failure &) { a.i("x", 1); }
        emit(a);
      }
    } catch (const Standard_Failure &) { continue; }
  }
  std::printf("\n]}\n");
}
