// ChFi3d_Builder::PerformSetOfSurf (ChFi3d_Builder_2.cxx) as Compute calls it: the surfaces of a fillet along the contour
// of every edge of every body, before the corners. Everything that a contour then holds is printed, and the geometry in the
// data structure. `chfi3d_stripe small` writes the golden of the repository.
#include "chfi3d_bodies.hxx"

#include <ChFi3d_FilBuilder.hxx>
#include <ChFiDS_CircSection.hxx>
#include <Geom_BSplineSurface.hxx>
#include <TopOpeBRepDS_HDataStructure.hxx>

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
    for (int i = 1; i <= es.Extent(); i += small ? 5 : es.Extent() > 100 ? 29 : 1)
      for (int k = 0; k < 7; ++k) {
        TopoDS_Edge E = TopoDS::Edge(es(i));
        if (BRep_Tool::Degenerated(E)) continue;
        all.raw(apart([&](L &o) {
          ChFi3d_FilletShape shape = k == 1 ? ChFi3d_QuasiAngular : k == 2 ? ChFi3d_Polynomial : ChFi3d_Rational;
          ChFi3d_FilBuilder B(b.s, shape, 1.e-2);
          bool simul = k == 3 || k == 4;
          // A small radius, a larger one, one that changes, the first two simulated, a large one, and the second one with a
          // surface in the middle that is said to be twisted, for the filling between its neighbors.
          B.Add(k == 5 ? 5 : k == 1 || k == 4 || k == 6 ? 2.5 : 0.5, E);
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
            if (k == 6) {
              NCollection_Sequence<occ::handle<ChFiDS_SurfData>> &seq = st->ChangeSetOfSurfData()->ChangeSequence();
              if (seq.Length() < 3) return;
              // The shortest one: OCCT fills no long gaps.
              auto length = [&](int j) { return seq.Value(j)->LastSpineParam() - seq.Value(j)->FirstSpineParam(); };
              int m = 2;
              for (int j = 3; j < seq.Length(); ++j)
                if (length(j) < length(m)) m = j;
              occ::handle<ChFiDS_SurfData> &sd = seq.ChangeValue(m);
              sd->TwistOnS1(i % 3 != 1);
              sd->TwistOnS2(i % 3 != 0);
              sp->ChangeElSpines().Clear();
              B.PerformSetOfKGen(st, false);
            }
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
