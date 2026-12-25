// GeomFill_Pipe with given sections: one section with each kind of frame, on a surface, with a direction, with a
// guide, several sections, two sections; and the arcs between two curves made section by section.
// "in" holds the curves as edges of a compound, "out" a face with the surface.
#include "approx2_common.hxx"
#include <GeomFill_Pipe.hxx>
#include <GeomFill_Trihedron.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Circle.hxx>
#include <GeomLProp_CLProps.hxx>
#include <cstdlib>

static int nrec = 0;
static void emit(const ax2::Obj &o) { std::printf("%s%s", nrec++ ? ",\n" : "", o.done().c_str()); }

static occ::handle<Geom_BSplineCurve> spline(oracle::Rng &r, double wave) {
  int deg = 2 + (int)(r.next() % 3), n = deg + 1 + (int)(r.next() % 4);
  NCollection_Array1<gp_Pnt> p(1, n);
  double x = 0;
  for (int i = 1; i <= n; ++i) { p(i) = gp_Pnt(x, r.uniform(-wave, wave), r.uniform(-wave, wave)); x += r.uniform(4, 9); }
  int nk = n - deg + 1;
  NCollection_Array1<double> k(1, nk);
  NCollection_Array1<int> m(1, nk);
  double t = r.uniform(-2, 2);
  for (int i = 1; i <= nk; ++i) { k(i) = t; t += r.uniform(0.5, 2); m(i) = 1; }
  m(1) = m(nk) = deg + 1;
  return new Geom_BSplineCurve(p, k, m, deg);
}

static occ::handle<Geom_TrimmedCurve> path(oracle::Rng &r) {
  double f = r.uniform(-1, 1), l = f + r.uniform(0.6, 2.5);
  switch (r.next() % 4) {
    case 0: return new Geom_TrimmedCurve(new Geom_Line(ba::axes(r).Axis()), 3 * f, 6 * l);
    case 1: return new Geom_TrimmedCurve(new Geom_Circle(ba::axes(r), r.uniform(6, 20)), f, l);
    case 2: return new Geom_TrimmedCurve(new Geom_Ellipse(ba::axes(r), 14, r.uniform(8, 13)), f, l);
    default: {
      occ::handle<Geom_BSplineCurve> s = spline(r, 2);
      return new Geom_TrimmedCurve(s, s->FirstParameter(), s->LastParameter());
    }
  }
}

// A small curve in the plane across c at u
static occ::handle<Geom_TrimmedCurve> section(oracle::Rng &r, const occ::handle<Geom_Curve> &c, double u, int kind, double size, double tilt) {
  gp_Pnt p;
  gp_Vec t;
  c->D1(u, p, t);
  gp_Ax2 ax(p, t);
  ax.Rotate(gp_Ax1(p, ax.XDirection()), tilt);
  ax.Rotate(gp_Ax1(p, ax.Direction()), r.uniform(-3, 3));
  auto at = [&](double x, double y) { return p.Translated(gp_Vec(ax.XDirection()) * x + gp_Vec(ax.YDirection()) * y); };
  switch (kind) {
    case 0: return new Geom_TrimmedCurve(new Geom_Circle(ax, size), 0., 2 * M_PI);
    case 1: return new Geom_TrimmedCurve(new Geom_Ellipse(ax, size, 0.6 * size), 0.3, 4.);
    case 2: return new Geom_TrimmedCurve(new Geom_Line(at(0, 0), ax.YDirection()), -size, 1.5 * size);
    default: {
      int n = 5;
      NCollection_Array1<gp_Pnt> q(1, n);
      for (int i = 1; i <= n; ++i) q(i) = at(size * std::cos(i * 0.9), size * std::sin(i * 0.9) * (1 + 0.1 * (i % 2)));
      NCollection_Array1<double> k(1, 3);
      NCollection_Array1<int> m(1, 3);
      k(1) = 0; k(2) = 0.4; k(3) = 1;
      m(1) = m(3) = 4; m(2) = 1;
      return new Geom_TrimmedCurve(new Geom_BSplineCurve(q, k, m, 3), 0., 1.);
    }
  }
}

int main(int argc, char **argv) {
  int nc = argc > 1 ? std::atoi(argv[1]) : 240;
  oracle::Rng r(0x5eac7u);
  BRep_Builder B;
  std::printf("{\"cases\":[\n");
  for (int c = 0; c < nc; ++c) {
    // 0-4: the frames, 5: on a surface, 6: a direction, 7: some sections, 8: two sections, 9: a guide, 10: arcs
    const int kind = c % 11, shape = (int)(r.next() % 4);
    const double size = r.uniform(0.3, 1.2), tilt = r.next() % 3 ? 0 : r.uniform(-0.4, 0.4);
    double R = 0;
    int a = 0, b = 0;
    std::vector<occ::handle<Geom_TrimmedCurve>> in;
    std::vector<double> pole;
    occ::handle<Geom_Surface> support;
    occ::handle<Geom_Curve> along;
    if (kind == 5) {
      NCollection_Array2<gp_Pnt> q(1, 4, 1, 4);
      for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) q(i + 1, j + 1) = gp_Pnt(6 * i, 6 * j, r.uniform(-2, 2));
      if (r.next() % 2) support = new Geom_BezierSurface(q);
      else support = new Geom_CylindricalSurface(gp_Ax3(ba::axes(r)), 8);
      const double u = r.uniform(0.05, 0.3), v = r.uniform(0.05, 0.3);
      pole = {u, v, u + 0.2, v + r.uniform(-0.05, 0.2), u + 0.4, v + r.uniform(0, 0.3), u + 0.6, v + r.uniform(0.2, 0.5)};
      if (support->IsKind(STANDARD_TYPE(Geom_CylindricalSurface))) for (size_t i = 1; i < 8; i += 2) pole[i] *= 12;
      NCollection_Array1<gp_Pnt> p3(1, 4);
      for (int i = 0; i < 4; ++i) p3(i + 1) = support->Value(pole[2 * i], pole[2 * i + 1]);
      along = new Geom_BezierCurve(p3);
      gp_Pnt p;
      gp_Vec du, dv;
      support->D1(pole[0], pole[1], p, du, dv);
      const gp_Vec t = du * (pole[2] - pole[0]) + dv * (pole[3] - pole[1]);
      along = new Geom_Line(p, t);
      in.push_back(new Geom_TrimmedCurve(along, 0., 1.));
      in.push_back(section(r, along, 0, shape, size, tilt));
    } else {
      in.push_back(path(r));
      along = in[0];
      const double f = along->FirstParameter(), l = along->LastParameter();
      if (kind == 7) {
        const int n = 2 + (int)(r.next() % 3);
        for (int i = 0; i < n; ++i) in.push_back(section(r, along, f + (l - f) * i / (n - 1), shape, size * r.uniform(0.7, 1.4), 0));
        if (r.next() % 2) std::swap(in[1], in[2]);
      } else if (kind == 8) {
        for (int i = 0; i < 2; ++i) in.push_back(section(r, along, i ? l : f, shape == 2 ? 0 : shape, size * r.uniform(0.7, 1.4), 0));
      } else if (kind == 9) {
        gp_Pnt p;
        gp_Vec t;
        along->D1(f, p, t);
        const gp_Ax2 ax(p, t);
        occ::handle<Geom_TrimmedCurve> g = occ::down_cast<Geom_TrimmedCurve>(along->Copy());
        g->Translate(gp_Vec(ax.XDirection()) * (4 * size) + gp_Vec(ax.YDirection()) * r.uniform(-1, 1));
        in.push_back(g);
        in.push_back(section(r, along, f, shape, size, 0));
        a = (int)(r.next() % 2);
        b = (int)(r.next() % 3) == 0;
      } else if (kind == 10) {
        R = r.uniform(0.5, 2);
        const double a1 = r.uniform(-3, 3), a2 = a1 + r.uniform(0.3, 2.6);
        gp_Pnt p;
        gp_Vec t;
        along->D1((f + l) / 2, p, t);
        const gp_Ax2 ax(p, t);
        for (double g : {a1, a2}) {
          occ::handle<Geom_TrimmedCurve> m = occ::down_cast<Geom_TrimmedCurve>(along->Copy());
          m->Translate((gp_Vec(ax.XDirection()) * std::cos(g) + gp_Vec(ax.YDirection()) * std::sin(g)) * R);
          in.push_back(m);
        }
        a = (int)(r.next() % 2);
        b = (int)(r.next() % 2);
      } else {
        in.push_back(section(r, along, r.next() % 4 ? f : (f + l) / 2, shape, size, tilt));
      }
    }
    TopoDS_Compound all;
    B.MakeCompound(all);
    for (const auto &x : in) {
      TopoDS_Edge E;
      B.MakeEdge(E, x->BasisCurve(), 1e-7);
      B.Range(E, x->FirstParameter(), x->LastParameter());
      B.Add(all, E);
    }
    if (!support.IsNull()) {
      TopoDS_Face F;
      B.MakeFace(F, support, 1e-7);
      B.Add(all, F);
    }
    std::string text;
    TopoDS_Shape back = ba::roundTrip(all, text);
    std::vector<occ::handle<Geom_Curve>> cv;
    for (TopoDS_Iterator it(back); it.More(); it.Next()) {
      if (it.Value().ShapeType() == TopAbs_FACE) { support = BRep_Tool::Surface(TopoDS::Face(it.Value())); continue; }
      double f, l;
      occ::handle<Geom_Curve> x = BRep_Tool::Curve(TopoDS::Edge(it.Value()), f, l);
      cv.push_back(new Geom_TrimmedCurve(x, f, l));
    }
    const gp_Dir dir = kind == 6 ? gp_Dir(gp_Vec(gp_Ax2(along->Value(along->FirstParameter()), along->DN(along->FirstParameter(), 1)).XDirection())) : gp_Dir(0, 0, 1);
    ax2::Obj o;
    o.raw("in", ba::jstr(text)).a("a", {R, dir.X(), dir.Y(), dir.Z()}).a("pole", pole).ia("prm", {kind, a, b});
    try {
      GeomFill_Pipe pipe;
      static const GeomFill_Trihedron option[] = {GeomFill_IsCorrectedFrenet, GeomFill_IsFixed, GeomFill_IsFrenet, GeomFill_IsConstantNormal, GeomFill_IsDarboux};
      if (kind < 5) pipe.Init(cv[0], cv[1], option[kind]);
      else if (kind == 5) {
        NCollection_Array1<gp_Pnt2d> q(1, 4);
        for (int i = 0; i < 4; ++i) q(i + 1) = gp_Pnt2d(pole[2 * i], pole[2 * i + 1]);
        pipe.Init(occ::handle<Geom2d_Curve>(new Geom2d_BezierCurve(q)), support, cv[1]);
      } else if (kind == 6) pipe.Init(cv[0], cv[1], dir);
      else if (kind == 7) {
        NCollection_Sequence<occ::handle<Geom_Curve>> s;
        for (size_t i = 1; i < cv.size(); ++i) s.Append(cv[i]);
        pipe.Init(cv[0], s);
      } else if (kind == 8) pipe.Init(cv[0], cv[1], cv[2]);
      else if (kind == 9) pipe.Init(cv[0], new GeomAdaptor_Curve(cv[1]), cv[2], a, b);
      else pipe.Init(new GeomAdaptor_Curve(cv[0]), new GeomAdaptor_Curve(cv[1]), new GeomAdaptor_Curve(cv[2]), R);
      if (kind == 10) pipe.Perform(a != 0, b != 0);
      else pipe.Perform();
      o.i("done", pipe.IsDone());
      if (pipe.IsDone()) {
        TopoDS_Face F;
        B.MakeFace(F, pipe.Surface(), 1e-7);
        std::string s;
        ba::roundTrip(F, s);
        o.i("exch", pipe.ExchangeUV()).a("err", {pipe.ErrorOnSurf()}).raw("out", ba::jstr(s));
      }
    } catch (const Standard_Failure &e) { o.i("x", 1).raw("why", ba::jstr(e.what())); }
    emit(o);
  }
  std::printf("\n]}\n");
}
