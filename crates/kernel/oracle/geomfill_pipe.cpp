// GeomFill_Pipe: the arc round a path between two curves (lines, circles, B-splines, curves that are not quite
// parallel) and a circle along a path. "in" holds the curves as edges of a compound in BRepTools' text, "out" a face
// with the surface.
//   oracle/bin/geomfill_pipe [number of cases]
#include "approx2_common.hxx"
#include <GeomFill_Pipe.hxx>
#include <Geom_Circle.hxx>
#include <cstdlib>

static int nrec = 0;
static void emit(const ax2::Obj &o) { std::printf("%s%s", nrec++ ? ",\n" : "", o.done().c_str()); }

static occ::handle<Geom_BSplineCurve> spline(oracle::Rng &r) {
  int deg = 2 + (int)(r.next() % 4), n = deg + 1 + (int)(r.next() % 5);
  NCollection_Array1<gp_Pnt> p(1, n);
  double x = 0;
  for (int i = 1; i <= n; ++i) { p(i) = gp_Pnt(x, r.uniform(-2, 2), r.uniform(-2, 2)); x += r.uniform(1, 4); }
  int nk = n - deg + 1;
  NCollection_Array1<double> k(1, nk);
  NCollection_Array1<int> m(1, nk);
  double t = r.uniform(-2, 2);
  for (int i = 1; i <= nk; ++i) { k(i) = t; t += r.uniform(0.3, 2); m(i) = 1; }
  m(1) = m(nk) = deg + 1;
  return new Geom_BSplineCurve(p, k, m, deg);
}

static void result(ax2::Obj &o, const GeomFill_Pipe &pipe) {
  o.i("done", pipe.IsDone());
  if (!pipe.IsDone()) return;
  BRep_Builder B;
  TopoDS_Face F;
  B.MakeFace(F, pipe.Surface(), 1e-7);
  std::string text;
  ba::roundTrip(F, text);
  o.i("exch", pipe.ExchangeUV()).a("err", {pipe.ErrorOnSurf()}).raw("out", ba::jstr(text));
}

int main(int argc, char **argv) {
  int nc = argc > 1 ? std::atoi(argv[1]) : 40;
  oracle::Rng r(0x9193eu);
  BRep_Builder B;
  static const GeomAbs_Shape conts[] = {GeomAbs_C0, GeomAbs_C1, GeomAbs_C2, GeomAbs_G1};
  std::printf("{\"cases\":[\n");
  for (int c = 0; c < nc; ++c) {
    int kind = (int)(r.next() % 7);
    double R = r.uniform(0.2, 3), f = r.uniform(-2, 1), l = f + r.uniform(0.5, 4);
    occ::handle<Geom_Curve> path, c1, c2;
    double a1 = r.uniform(-3, 3), a2 = a1 + r.uniform(0.2, 2.9) * (r.next() % 2 ? 1 : -1);
    if (kind >= 5) {
      double df = f, dl = l;
      switch (r.next() % 3) {
        case 0: path = new Geom_Line(ba::axes(r).Axis()); break;
        case 1: path = new Geom_Circle(ba::axes(r), r.uniform(4, 20)); break;
        default: path = spline(r); df = path->FirstParameter(); dl = path->LastParameter(); break;
      }
      path = new Geom_TrimmedCurve(path, df, dl);
    } else if (kind == 0) {
      gp_Ax2 ax = ba::axes(r);
      auto line = [&](double a) {
        gp_Ax1 x = ax.Axis();
        x.SetLocation(ax.Location().Translated((gp_Vec(ax.XDirection()) * std::cos(a) + gp_Vec(ax.YDirection()) * std::sin(a)) * R));
        return new Geom_TrimmedCurve(new Geom_Line(x), f, l);
      };
      path = new Geom_TrimmedCurve(new Geom_Line(ax.Axis()), f, l);
      c1 = line(a1);
      c2 = line(a2);
    } else if (kind == 1) {
      gp_Ax2 ax = ba::axes(r);
      double big = R + r.uniform(1, 10);
      auto circle = [&](double a) {
        gp_Ax2 x = ax;
        x.SetLocation(ax.Location().Translated(gp_Vec(ax.Direction()) * (R * std::sin(a))));
        return new Geom_TrimmedCurve(new Geom_Circle(x, big + R * std::cos(a)), f, l);
      };
      path = new Geom_TrimmedCurve(new Geom_Circle(ax, big), f, l);
      c1 = circle(a1);
      c2 = circle(a2);
    } else {
      occ::handle<Geom_Curve> s;
      if (kind == 2) s = new Geom_Ellipse(ba::axes(r), 9, r.uniform(3, 8));
      else s = spline(r);
      double sf = kind == 2 ? f : s->FirstParameter(), sl = kind == 2 ? l : s->LastParameter();
      auto moved = [&](double a) {
        occ::handle<Geom_Curve> m = occ::down_cast<Geom_Curve>(s->Copy());
        gp_Vec t;
        gp_Pnt p;
        s->D1((sf + sl) / 2, p, t);
        gp_Ax2 x(p, t);
        m->Translate((gp_Vec(x.XDirection()) * std::cos(a) + gp_Vec(x.YDirection()) * std::sin(a)) * R);
        if (kind == 4) m->Rotate(gp_Ax1(p, x.XDirection()), r.uniform(-0.02, 0.02));
        return new Geom_TrimmedCurve(m, sf, sl);
      };
      path = new Geom_TrimmedCurve(s, sf, sl);
      c1 = moved(a1);
      c2 = moved(a2);
    }
    TopoDS_Compound in;
    B.MakeCompound(in);
    for (const auto &x : {path, c1, c2}) {
      if (x.IsNull()) continue;
      TopoDS_Edge E;
      B.MakeEdge(E, occ::down_cast<Geom_TrimmedCurve>(x)->BasisCurve(), 1e-7);
      B.Range(E, x->FirstParameter(), x->LastParameter());
      B.Add(in, E);
    }
    std::string text;
    TopoDS_Shape back = ba::roundTrip(in, text);
    std::vector<occ::handle<Geom_Curve>> cv;
    for (TopoDS_Iterator it(back); it.More(); it.Next()) {
      double a, b;
      occ::handle<Geom_Curve> x = BRep_Tool::Curve(TopoDS::Edge(it.Value()), a, b);
      cv.push_back(new Geom_TrimmedCurve(x, a, b));
    }
    ax2::Obj o;
    double tol = std::pow(10.0, r.uniform(-5, -2));
    bool poly = r.next() % 3 == 0;
    int ci = (int)(r.next() % 4);
    o.raw("in", ba::jstr(text)).a("a", {R, tol}).ia("prm", {kind, poly, ci});
    try {
      if (kind >= 5) {
        GeomFill_Pipe pipe(cv[0], R);
        pipe.Perform();
        result(o, pipe);
      } else {
        GeomFill_Pipe pipe(new GeomAdaptor_Curve(cv[0]), new GeomAdaptor_Curve(cv[1]), new GeomAdaptor_Curve(cv[2]), R);
        pipe.Perform(tol, poly, conts[ci]);
        result(o, pipe);
      }
    } catch (const Standard_Failure &) { o.i("x", 1); }
    emit(o);
  }
  std::printf("\n]}\n");
}
