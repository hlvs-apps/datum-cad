// ChFi3d_Builder::PerformSetOfSurf (ChFi3d_Builder_2.cxx) as Compute calls it: the surfaces of a fillet along the contour
// of every edge of every body, before the corners. Everything that a contour then holds is printed, and the geometry in the
// data structure. `chfi3d_stripe small` writes the golden of the repository.
#include "chfi3d_common.hxx"

#include <ChFi3d_FilBuilder.hxx>
#include <ChFiDS_CircSection.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BSplineSurface.hxx>
#include <TopOpeBRepDS_HDataStructure.hxx>
#include <csignal>
#include <sys/wait.h>
#include <unistd.h>

using namespace cf;

/// A surface: its bounds, nine points with their derivatives, and the size of a spline.
static void surface(L &l, const Surf &s) {
  if (s.IsNull()) { l.raw("null"); return; }
  L o;
  double a, b, c, d;
  s->Bounds(a, b, c, d);
  o.n(a).n(b).n(c).n(d);
  a = std::max(a, -20.), b = std::min(b, 20.), c = std::max(c, -20.), d = std::min(d, 20.);
  for (int i = 0; i <= 2; ++i)
    for (int j = 0; j <= 2; ++j) {
      gp_Pnt p;
      gp_Vec du, dv;
      s->D1(a + (b - a) * i / 2., c + (d - c) * j / 2., p, du, dv);
      o.p(p).v(du).v(dv);
    }
  if (auto z = occ::down_cast<Geom_BSplineSurface>(s))
    o.i(z->UDegree()).i(z->VDegree()).i(z->NbUPoles()).i(z->NbVPoles()).i(z->NbUKnots()).i(z->NbVKnots()).i(z->IsURational()).i(z->IsVRational());
  l.raw(o.str());
}

static void point(L &l, const Index &ix, const ChFiDS_CommonPoint &p) {
  L o;
  o.n(p.Tolerance()).p(p.Point()).n(p.Parameter()).i(p.IsOnArc()).i(p.IsVertex()).i(p.HasVector());
  if (p.IsOnArc()) o.i(ix.of(p.Arc())).n(p.ParameterOnArc()).i(p.TransitionOnArc());
  if (p.IsVertex()) o.i(ix.of(p.Vertex()));
  if (p.HasVector()) o.v(p.Vector());
  l.raw(o.str());
}
static void interference(L &l, const ChFiDS_FaceInterference &f) {
  L o;
  o.n(f.FirstParameter()).n(f.LastParameter()).i(f.LineIndex()).i(f.Transition());
  curve(o, f.PCurveOnFace());
  curve(o, f.PCurveOnSurf());
  l.raw(o.str());
}

static std::string stripe(const Index &ix, ChFi3d_FilBuilder &B, bool simul) {
  L r;
  occ::handle<ChFiDS_Stripe> st = B.myListStripe.First();
  ChFiDS_Spine &sp = *st->Spine();
  r.i(B.done).i(B.badstripes.Extent()).i(sp.ErrorStatus()).i(sp.FirstStatus()).i(sp.LastStatus()).n(sp.FirstParameter()).n(sp.LastParameter());
  for (auto &e : sp.ChangeElSpines()) {
    L o;
    o.n(e->FirstParameter()).n(e->LastParameter()).i(e->IsPeriodic());
    r.raw(o.str());
  }
  r.i(st->Choix()).i(st->OrientationOnFace1()).i(st->OrientationOnFace2()).i(st->SolidIndex());
  for (bool f : {true, false}) {
    double a, b;
    st->Parameters(f, a, b);
    // The C++ does not set them when it makes no curve.
    if (st->Curve(f) == 0) a = b = 0;
    r.i(st->Curve(f)).n(a).n(b).i(st->IndexPoint(f, 1)).i(st->IndexPoint(f, 2));
    curve(r, st->Curve(f) ? st->PCurve(f) : Curve2());
  }
  if (!st->SetOfSurfData().IsNull())
    for (auto &d : st->SetOfSurfData()->Sequence()) {
      L o;
      o.i(d->IndexOfS1()).i(d->IndexOfS2()).i(d->IsOnCurve1() ? d->IndexOfC1() : 0).i(d->IsOnCurve2() ? d->IndexOfC2() : 0).i(d->Surf()).i(d->Orientation());
      o.i(d->TwistOnS1()).i(d->TwistOnS2()).n(d->FirstSpineParam()).n(d->LastSpineParam()).n(d->FirstExtensionValue()).n(d->LastExtensionValue());
      interference(o, d->InterferenceOnS1());
      interference(o, d->InterferenceOnS2());
      for (bool f : {true, false})
        for (int s : {1, 2}) point(o, ix, d->Vertex(f, s));
      if (simul) {
        auto cs = occ::down_cast<NCollection_HArray1<ChFiDS_CircSection>>(d->Simul());
        o.i(cs.IsNull() ? -1 : cs->Length());
        if (!cs.IsNull())
          for (auto &c : cs->Array1()) {
            gp_Circ ci;
            double a, b;
            c.Get(ci, a, b);
            o.p(ci.Location()).n(ci.Radius()).n(a).n(b);
          }
      }
      r.raw(o.str());
    }
  const TopOpeBRepDS_DataStructure &ds = B.myDS->DS();
  r.i(ds.NbSurfaces()).i(ds.NbCurves()).i(ds.NbPoints()).i(ds.NbShapes());
  for (int i = 1; i <= ds.NbSurfaces(); ++i) { r.n(ds.Surface(i).Tolerance()); surface(r, ds.Surface(i).Surface()); }
  for (int i = 1; i <= ds.NbCurves(); ++i) { r.n(ds.Curve(i).Tolerance()); curve(r, ds.Curve(i).Curve()); }
  for (int i = 1; i <= ds.NbPoints(); ++i) r.n(ds.Point(i).Tolerance()).p(ds.Point(i).Point());
  for (int i = 1; i <= ds.NbShapes(); ++i) r.i(ix.of(ds.Shape(i)));
  for (int j = 1; j <= sp.NbEdges(); ++j)
    if (B.myEVIMap.IsBound(sp.Edges(j))) {
      L o;
      for (int i : B.myEVIMap.Find(sp.Edges(j))) o.i(i);
      r.raw(o.str());
    }
  return r.str();
}

static TopoDS_Wire section(double x, const std::vector<std::pair<double, double>> &yz) {
  BRepBuilderAPI_MakePolygon p;
  for (auto &q : yz) p.Add(gp_Pnt(x, q.first, q.second));
  p.Close();
  return p.Wire();
}
/// The part of `s` below a plane through (0, 0, z) that leans by `a` about an axis with the direction `d` in the plane XY.
static TopoDS_Shape below(const TopoDS_Shape &s, double z, double a, const gp_Dir &d) {
  gp_Trsf t;
  t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), d), a);
  gp_Trsf u;
  u.SetTranslation(gp_Vec(0, 0, z));
  return cut(s, box(-60, -60, 0, 120, 120, 90).Moved(TopLoc_Location(u * t)));
}
static TopoDS_Shape splinePrism(double h) {
  NCollection_HArray1<gp_Pnt> *q = new NCollection_HArray1<gp_Pnt>(1, 5);
  occ::handle<NCollection_HArray1<gp_Pnt>> h1(q);
  const double Y[5] = {8, 12, 7, 11, 9};
  for (int i = 0; i < 5; ++i) q->SetValue(i + 1, gp_Pnt(6. * i, Y[i], 0));
  GeomAPI_Interpolate in(h1, false, 1.e-7);
  in.Perform();
  BRepBuilderAPI_MakeWire w;
  w.Add(BRepBuilderAPI_MakeEdge(in.Curve()).Edge());
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(24, 9, 0), gp_Pnt(28, -3, 0)).Edge());
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(28, -3, 0), gp_Pnt(-5, 0, 0)).Edge());
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(-5, 0, 0), gp_Pnt(0, 8, 0)).Edge());
  return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w.Wire()).Face(), gp_Vec(0, 0, h)).Shape();
}

/// Bodies for the parts of the walk that those of `allBodies` do not reach: contours that end at a slanted face, faces that
/// touch at one end of their edge, faces narrower than the fillet, borders that the fillet has to follow.
static std::vector<Body> walkBodies() {
  auto wedgeCyl = [](double turn) {
    return cut(below(cyl(0, 0, 0, 10, 40), 25, 0.5, gp_Dir(1, 0, 0)), box(3, -30, -1, 30, 60, 90).Moved(TopLoc_Location([=] {
                 gp_Trsf t;
                 t.SetRotation(gp_Ax1(gp_Pnt(3, 0, 0), gp_Dir(0, 0, 1)), turn);
                 return t;
               }())));
  };
  auto taper = [](double r) { return fillet(loft({square(0, 14), square(20, 17)}, true, true), r, {1, 3, 5, 7}); };
  std::vector<std::pair<const char *, std::function<TopoDS_Shape()>>> ms = {
      {"skew_half", [=] { return wedgeCyl(0); }},
      {"skew_acute", [=] { return wedgeCyl(0.6); }},
      {"skew_obtuse", [=] { return wedgeCyl(-0.7); }},
      {"spline_skew", [] { return below(splinePrism(30), 14, 0.35, gp_Dir(0.3, 1, 0)); }},
      {"spline_flat", [] { return splinePrism(12); }},
      {"twist", [] { return loft({section(0, {{-5, -5}, {5, -5}, {5, 0}, {0, 0}, {-5, 0}}), section(12, {{-5, -5}, {5, -5}, {5, 5}, {0, 0}, {-5, 0}})}, true, true); }},
      {"twist_down", [] { return loft({section(0, {{-5, -5}, {5, -5}, {5, 0}, {0, 0}, {-5, 0}}), section(12, {{-5, -5}, {5, -5}, {5, -4}, {0, 0}, {-5, 0}})}, true, true); }},
      {"narrow_taper", [=] { return taper(8); }},
      {"narrow_box", [] { return fillet(below(box(-10, -8, 0, 20, 16, 30), 18, 0.3, gp_Dir(1, 0.4, 0)), 6.5, {1, 3, 5, 7}); }},
      {"cone_skew", [] { return below(cut(BRepPrimAPI_MakeCone(10, 4, 30).Shape(), box(2, -30, -1, 30, 60, 90)), 15, 0.4, gp_Dir(1, 0, 0)); }},
      {"ledge", [] { return fuse(below(cyl(0, 0, 0, 10, 40), 20, 0.3, gp_Dir(1, 0, 0)), box(-12, -12, 0, 24, 24, 15)); }},
      {"step_cyl", [] { return fuse(cyl(0, 0, 0, 10, 12), cyl(1.2, 0, 11, 8, 10)); }},
      {"thin_rib", [] { return below(fuse(box(-20, -15, 0, 40, 30, 5), box(-20, -1.2, 4, 40, 2.4, 20)), 17, 0.2, gp_Dir(0, 1, 0)); }},
      {"pipe_boss", [] { return fuse(cyl(-20, 0, 0, 8, 40, gp_Dir(1, 0, 0)), cyl(0, 2, 0, 5, 20)); }},
      {"pipe_equal", [] { return fuse(cyl(-20, 0, 0, 6, 40, gp_Dir(1, 0, 0)), cyl(0, 0, 0, 6, 20)); }},
      {"skew_hole", [] { return cut(box(-15, -15, 0, 30, 30, 8), cyl(0, -6, -10, 5, 40, gp_Dir(0, 0.4, 1))); }},
      {"skew_hole_edge", [] { return cut(box(-15, -15, 0, 30, 30, 8), cyl(0, -14, -10, 5, 40, gp_Dir(0, 0.4, 1))); }},
      {"spline_open", [] { return withoutFaces(below(splinePrism(30), 14, 0.35, gp_Dir(0.3, 1, 0)), {1, 3}); }},
  };
  std::vector<Body> r;
  for (auto &m : ms) {
    Body b;
    b.name = m.first;
    try {
      b.s = roundTrip(m.second(), b.text);
    } catch (const Standard_Failure &e) {
      std::fprintf(stderr, "%s: %s\n", m.first, e.what());
      std::exit(1);
    }
    r.push_back(b);
  }
  return r;
}

/// What `f` writes, from a process of its own: OCCT reads through null handles on some of the contours.
template <class F> static std::string apart(F &&f) {
  int fd[2];
  if (pipe(fd) != 0) std::abort();
  pid_t pid = fork();
  if (pid == 0) {
    close(fd[0]);
    alarm(60);
    L o;
    o.t(f);
    for (size_t i = 0; i < o.s.size();) {
      ssize_t n = write(fd[1], o.s.data() + i, o.s.size() - i);
      if (n <= 0) break;
      i += n;
    }
    _exit(0);
  }
  close(fd[1]);
  std::string r;
  char b[65536];
  for (ssize_t n; (n = read(fd[0], b, sizeof b)) > 0;) r.append(b, n);
  close(fd[0]);
  int status;
  waitpid(pid, &status, 0);
  return status == 0 ? r : WIFSIGNALED(status) && WTERMSIG(status) == SIGALRM ? "[\"hangs\"]" : "[\"crash\"]";
}

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  std::string only = argc > 1 && !small ? argv[1] : "";
  oracle::Out out;
  out.begin("chfi3d_stripe");
  std::fflush(stdout);
  std::vector<Body> bodies = allBodies(false);
  for (auto &b : walkBodies()) bodies.push_back(b);
  for (auto &b : bodies) {
    if (small && b.name != "box" && b.name != "cylinder") continue;
    if (!only.empty() && b.name != only) continue;
    Index ix(b.s);
    IMap es;
    TopExp::MapShapes(b.s, TopAbs_EDGE, es);
    L all;
    for (int i = 1; i <= es.Extent(); i += small ? 5 : 1)
      for (int k = 0; k < 6; ++k) {
        TopoDS_Edge E = TopoDS::Edge(es(i));
        if (BRep_Tool::Degenerated(E)) continue;
        all.raw(apart([&](L &o) {
          ChFi3d_FilletShape shape = k == 1 ? ChFi3d_QuasiAngular : k == 2 ? ChFi3d_Polynomial : ChFi3d_Rational;
          ChFi3d_FilBuilder B(b.s, shape, 1.e-2);
          bool simul = k == 3 || k == 4;
          // A small radius, a larger one, one that changes, the first two simulated, and a large one.
          B.Add(k == 5 ? 5 : k == 1 || k == 4 ? 2.5 : 0.5, E);
          o.i(B.NbElements());
          if (B.NbElements() == 0) return;
          if (k == 2) {
            B.SetRadius(gp_XY(0, 0.5), 1, 1);
            B.SetRadius(gp_XY(1, 1.5), 1, 1);
          }
          // What Compute does before the corners.
          B.Reset();
          B.myDS = new TopOpeBRepDS_HDataStructure();
          B.done = true;
          occ::handle<ChFiDS_Stripe> st = B.myListStripe.First();
          occ::handle<ChFiDS_Spine> sp = st->Spine();
          o.t([&](L &q) {
            if (sp->FirstStatus() <= ChFiDS_BreakPoint) B.myVDataMap.Add(sp->FirstVertex(), st);
            else if (sp->FirstStatus() == ChFiDS_FreeBoundary) B.ExtentOneCorner(sp->FirstVertex(), st);
            if (sp->LastStatus() <= ChFiDS_BreakPoint) B.myVDataMap.Add(sp->LastVertex(), st);
            else if (sp->LastStatus() == ChFiDS_FreeBoundary) B.ExtentOneCorner(sp->LastVertex(), st);
            B.ExtentAnalyse();
            q.n(sp->FirstParameter()).n(sp->LastParameter());
          });
          sp->SetErrorStatus(ChFiDS_Ok);
          try {
            B.PerformSetOfSurf(st, simul);
          } catch (const Standard_Failure &) {
            B.badstripes.Append(st);
            B.done = true;
            if (sp->ErrorStatus() == ChFiDS_Ok) sp->SetErrorStatus(ChFiDS_Error);
          }
          if (!B.done) B.badstripes.Append(st);
          B.done = B.badstripes.IsEmpty();
          o.raw(stripe(ix, B, simul));
        }));
      }
    out.case_("{\"name\":\"" + b.name + "\",\"brep\":" + jstr(b.text) + ",\"stripes\":" + all.str() + "}");
    std::fflush(stdout);
  }
  out.end();
}
