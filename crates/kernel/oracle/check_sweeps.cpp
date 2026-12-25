// Random sweeps and lofts, in the formats of brepfill_pipeshell, brepfill_thrusections, brepfill_pipe, brepfill_draft
// and brepfill_evolved, so that the tests of those programs read them.
//   check_sweeps pipeshell|corner|support|datum|loft|pipe|draft|evolved|volume <seed> <count> [first]
// Each case runs in a process of its own: OCCT crashes on some and does not end on others. The error of those is
// "crash" or "too slow".
#include "brepfill_common.hxx"

#include <BRepBuilderAPI_Copy.hxx>
#include <BRepFill_Pipe.hxx>
#include <BRepFill_TypeOfContact.hxx>
#include <BRepOffsetAPI_MakeDraft.hxx>
#include <BRepOffsetAPI_MakeEvolved.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomAbs_Shape.hxx>
#include <GeomFill_Trihedron.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <ElCLib.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Law_BSpFunc.hxx>
#include <Law_Interpol.hxx>
#include <Law_Linear.hxx>
#include <Law_S.hxx>
#include <TopExp_Explorer.hxx>
#include <gp_Parab.hxx>
#include <gp_Pln.hxx>
#include <cstring>
#include <fcntl.h>
#include <sys/resource.h>

namespace shells {
#include "brepfill_pipeshell.cpp"
}
namespace lofts {
#include "brepfill_thrusections.cpp"
}
namespace pipes {
#include "brepfill_pipe.cpp"
}
namespace drafts {
#include "brepfill_draft.cpp"
}
namespace evolved {
#include "brepfill_evolved.cpp"
}

struct Pick : oracle::Rng {
  using oracle::Rng::Rng;
  int below(int n) { return (int)(next() % (uint64_t)n); }
  bool chance(double p) { return uniform(0, 1) < p; }
  double u(double a, double b) { return uniform(a, b); }
  // Numbers as a designer types them: two digits, now and then more.
  double nice(double a, double b) { const double v = uniform(a, b); return chance(0.7) ? std::round(v * 4) / 4 : v; }
  template <class T> T of(std::initializer_list<T> l) { return l.begin()[below((int)l.size())]; }
};

static TopoDS_Edge seg(const gp_Pnt& a, const gp_Pnt& b) { return BRepBuilderAPI_MakeEdge(a, b).Edge(); }

static gp_Trsf displaced(const gp_Pnt& p, const gp_Dir& n, const gp_Dir& x) {
  gp_Trsf t;
  t.SetDisplacement(gp_Ax3(gp::XOY()), gp_Ax3(p, n, x));
  return t;
}

// ---- profiles in the plane z = 0, about the origin -------------------------------------------------------------

static TopoDS_Wire star(Pick& r, double k) {
  const int n = 3 + r.below(6);
  vector<gp_Pnt> p;
  for (int i = 0; i < 2 * n; ++i) {
    const double a = M_PI * i / n, q = k * (i % 2 ? r.u(0.35, 0.8) : r.u(0.85, 1.1));
    p.emplace_back(q * std::cos(a), q * std::sin(a), 0);
  }
  return polygon(p);
}

static TopoDS_Wire spline_outline(Pick& r, double k) {
  const int n = 5 + r.below(7);
  vector<gp_Pnt> p;
  for (int i = 0; i < n; ++i) {
    const double a = 2 * M_PI * i / n, q = k * r.u(0.7, 1.2);
    p.emplace_back(q * std::cos(a), q * std::sin(a), 0);
  }
  return outline(p);
}

// An outline as a font has it: lines and quadratic Bezier curves.
static TopoDS_Wire glyph(Pick& r, double k) {
  const int n = 4 + r.below(5);
  vector<gp_Pnt> p;
  for (int i = 0; i < n; ++i) {
    const double a = 2 * M_PI * i / n, q = k * r.u(0.75, 1.1);
    p.emplace_back(q * std::cos(a), q * std::sin(a), 0);
  }
  BRepBuilderAPI_MakeWire m;
  for (int i = 0; i < n; ++i) {
    const gp_Pnt &a = p[i], &b = p[(i + 1) % n];
    if (i % 2) { m.Add(seg(a, b)); continue; }
    NCollection_Array1<gp_Pnt> q(1, 3);
    q(1) = a;
    q(2) = gp_Pnt((a.XYZ() + b.XYZ()) * r.u(0.52, 0.62));
    q(3) = b;
    m.Add(BRepBuilderAPI_MakeEdge(occ::handle<Geom_Curve>(new Geom_BezierCurve(q))).Edge());
  }
  return m.Wire();
}

static TopoDS_Wire half_moon(Pick& r, double k) {
  const gp_Circ c(gp_Ax2(gp::Origin(), gp::DZ(), gp::DX()), k);
  const double a = r.u(0.5, 2.6);
  const TopoDS_Edge e = BRepBuilderAPI_MakeEdge(c, -a, a).Edge();
  return wire_of({e, seg(gp_Pnt(k * std::cos(a), k * std::sin(a), 0), gp_Pnt(k * std::cos(a), -k * std::sin(a), 0))});
}

static TopoDS_Wire profile_of(Pick& r, int kind, double k) {
  switch (kind) {
    case 0: return circle(k);
    case 1: return ellipse(k * 1.3, k * r.u(0.4, 1.2));
    case 2: return rect(2 * k, k * r.nice(0.5, 2));
    case 3: return ngon(3 + r.below(7), k, 0, r.chance(0.5) ? 0 : r.u(0, 1));
    case 4: return slot(2.5 * k, 1.5 * k, k * r.u(0.1, 0.6));
    case 5: return star(r, k);
    case 6: return spline_outline(r, k);
    case 7: return glyph(r, k);
    case 8: return half_moon(r, k);
    default: return blob(k * 0.6);
  }
}
static const int PROFILES = 10;

static TopoDS_Wire open_profile(Pick& r, double k) {
  if (r.chance(0.4)) return polygon({{-k, 0, 0}, {0, k * r.u(-1, 1), 0}, {k, 0, 0}}, false);
  if (r.chance(0.5)) return wire_of({BRepBuilderAPI_MakeEdge(gp_Circ(gp::XOY(), k), 0.1, r.u(1, 5)).Edge()});
  const vector<gp_Pnt> p{{-k, 0, 0}, {-0.4 * k, k * r.u(-1, 1), 0}, {0.4 * k, k * r.u(-1, 1), 0}, {k, 0, 0}};
  return wire_of({BRepBuilderAPI_MakeEdge(through(p, chords(p, false), false)).Edge()});
}

// Turned round, moved by a location instead of by its numbers, or mirrored.
static TopoDS_Shape worn(Pick& r, const TopoDS_Shape& s, const gp_Trsf& t) {
  TopoDS_Shape q = s;
  if (r.chance(0.15)) {
    gp_Trsf m;
    m.SetMirror(gp_Ax2(gp::Origin(), gp::DX()));
    q = moved(q, m);
  }
  if (r.chance(0.2)) q.Reverse();
  if (r.chance(0.3)) return q.Moved(TopLoc_Location(t));
  return moved(q, t);
}

// ---- spines ----------------------------------------------------------------------------------------------------

struct Spine {
  TopoDS_Wire wire;
  gp_Pnt p;      // where it starts, and how
  gp_Vec t;
  double tight;  // about the smallest radius, or length of an edge
  string kind;
};

static gp_Dir any_dir(Pick& r) {
  for (;;) {
    const gp_Vec v(r.u(-1, 1), r.u(-1, 1), r.u(-1, 1));
    if (v.Magnitude() > 0.2 && v.Magnitude() < 1) return gp_Dir(v);
  }
}
static gp_Dir across(const gp_Dir& t) { return std::fabs(t.Z()) < 0.9 ? gp::DZ().Crossed(t) : gp::DY().Crossed(t); }

static void begin_of(Spine& s) {
  BRepTools_WireExplorer w(s.wire);
  const TopoDS_Edge e = w.Current();
  double a, b;
  const occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, b);
  c->D1(e.Orientation() == TopAbs_REVERSED ? b : a, s.p, s.t);
  if (e.Orientation() == TopAbs_REVERSED) s.t.Reverse();
}

static Spine spine_of(Pick& r, int kind, double L) {
  Spine s;
  s.tight = L;
  auto at = [&](double x, double y, double z) { return gp_Pnt(L * x, L * y, L * z); };
  if (kind == 0) {
    s.kind = "line";
    s.wire = wire_of({seg(at(0, 0, 0), at(r.nice(-1, 1), r.nice(-1, 1), r.nice(1, 3)))});
  } else if (kind == 1 || kind == 2) {
    s.kind = kind == 1 ? "polyline" : "closed-polyline";
    const int n = kind == 1 ? 3 + r.below(9) : 3 + r.below(5);
    vector<gp_Pnt> p{at(0, 0, 0)};
    if (kind == 1) {
      gp_Vec d(0, 0, 1);
      for (int i = 1; i < n; ++i) {
        p.push_back(p.back().Translated(d * L));
        d = gp_Vec(d.XYZ() + any_dir(r).XYZ() * r.u(0.05, 1.1)).Normalized();
      }
    } else
      for (int i = 0; i < n; ++i) {
        const double a = 2 * M_PI * i / n;
        if (i) p.push_back(at(2 * std::cos(a) - 2, 2 * std::sin(a), r.chance(0.5) ? 0 : r.u(-0.5, 0.5)));
      }
    s.wire = polygon(p, kind == 2);
  } else if (kind == 3) {  // lines and arcs that touch each other, as a tube is bent
    s.kind = "tube";
    BRepBuilderAPI_MakeWire m;
    gp_Pnt p = gp::Origin();
    gp_Vec d(0, 0, 1);
    const int n = 1 + r.below(5);
    for (int i = 0; i < n; ++i) {
      const gp_Pnt q = p.Translated(d * L * r.nice(0.5, 2));
      m.Add(seg(p, q));
      const gp_Dir side = across(gp_Dir(d)).Rotated(gp_Ax1(gp::Origin(), gp_Dir(d)), r.chance(0.5) ? 0 : r.u(0, 6));
      const double rad = L * r.nice(0.5, 2), ang = r.chance(0.5) ? M_PI / 2 : r.u(0.2, 2.8);
      const gp_Pnt c = q.Translated(gp_Vec(side) * rad);
      const gp_Circ k(gp_Ax2(c, side.Crossed(gp_Dir(d)).Reversed(), side.Reversed()), rad);
      const bool ok = gp_Vec(gp_Dir(ElCLib::DN(0.0, k, 1))).Dot(d) > 0;
      const gp_Circ k2 = ok ? k : gp_Circ(gp_Ax2(c, side.Crossed(gp_Dir(d)), side.Reversed()), rad);
      gp_Pnt e;
      gp_Vec t;
      ElCLib::D1(ang, k2, e, t);
      m.Add(BRepBuilderAPI_MakeEdge(k2, 0, ang).Edge());
      p = e;
      d = t.Normalized();
      s.tight = std::min(s.tight, rad);
    }
    if (r.chance(0.6)) m.Add(seg(p, p.Translated(d * L)));
    s.wire = m.Wire();
  } else if (kind == 4) {
    s.kind = "arc";
    const double rad = L * r.nice(0.75, 2);
    const double a = r.u(0, 6), b = r.u(0.1, 6.2);
    s.wire = wire_of({BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp::Origin(), any_dir(r)), rad), a, a + b).Edge()});
    s.tight = rad;
  } else if (kind == 5) {
    s.kind = "ring";
    const double rad = L * r.nice(0.75, 2);
    const gp_Circ c(gp_Ax2(gp_Pnt(rad, 0, 0), gp::DY(), gp::DX().Reversed()), rad);
    if (r.chance(0.5)) s.wire = wire_of({BRepBuilderAPI_MakeEdge(c).Edge()});
    else {
      BRepBuilderAPI_MakeWire m;
      const int n = 2 + r.below(4);
      for (int i = 0; i < n; ++i) m.Add(BRepBuilderAPI_MakeEdge(c, 2 * M_PI * i / n, 2 * M_PI * (i + 1) / n).Edge());
      s.wire = m.Wire();
    }
    s.tight = rad;
  } else if (kind == 6 || kind == 7) {
    s.kind = kind == 6 ? "spline" : "closed-spline";
    vector<gp_Pnt> p;
    const int n = kind == 6 ? 3 + r.below(12) : 4 + r.below(6);
    const bool flat = r.chance(0.3);
    for (int i = 0; i < n; ++i)
      if (kind == 6) p.push_back(at(r.u(-0.4, 0.4), flat ? 0 : r.u(-0.4, 0.4), 1.2 * i));
      else {
        const double a = 2 * M_PI * i / n;
        p.push_back(at(2.5 * std::cos(a) + r.u(-0.3, 0.3), 2.5 * std::sin(a), flat ? 0 : r.u(-0.4, 0.4)));
      }
    s.wire = wire_of({BRepBuilderAPI_MakeEdge(through(p, chords(p, kind == 7), kind == 7)).Edge()});
    s.tight = 0.6 * L;
  } else if (kind == 8) {
    s.kind = "helix";
    const double rad = L * r.nice(0.75, 2), pitch = L * r.u(0.4, 2);
    const double turns = r.of({0.25, 0.5, 1.0, 1.5, 2.0, 3.7});
    s.wire = wire_of({shells::helix_edge(rad, pitch, 0, turns * std::hypot(2 * M_PI, pitch))});
    s.tight = std::min(rad, pitch / 2);
  } else if (kind == 9) {
    s.kind = "ellipse";
    const double a = r.u(0, 6), b = r.u(0.5, 6.2);
    s.wire = wire_of({BRepBuilderAPI_MakeEdge(gp_Elips(gp_Ax2(gp::Origin(), any_dir(r)), 2 * L, L * r.u(1, 1.9)), a, a + b).Edge()});
    s.tight = 0.5 * L;
  } else if (kind == 10) {
    s.kind = "parabola";
    s.wire = wire_of({BRepBuilderAPI_MakeEdge(gp_Parab(gp_Ax2(gp::Origin(), any_dir(r)), L), -L * r.u(0, 3), L * r.u(0.5, 3)).Edge()});
  } else {  // two splines that meet in a corner or run on
    s.kind = "two-splines";
    const vector<gp_Pnt> p{at(0, 0, 0), at(r.u(-0.3, 0.3), 0.2, 1), at(0.2, r.u(-0.3, 0.3), 2)}, q{p[2], at(0.6, r.u(-0.4, 0.4), 3), at(1.5, 0.3, 4)};
    s.wire = wire_of({BRepBuilderAPI_MakeEdge(through(p, chords(p, false), false)).Edge(), BRepBuilderAPI_MakeEdge(through(q, chords(q, false), false)).Edge()});
    s.tight = 0.5 * L;
  }
  if (r.chance(0.1)) { s.wire.Reverse(); s.kind += "-back"; }
  if (r.chance(0.2)) {
    const gp_Trsf t = displaced(at(r.u(-3, 3), r.u(-3, 3), r.u(-3, 3)), any_dir(r), any_dir(r));
    s.wire = r.chance(0.5) ? TopoDS::Wire(s.wire.Moved(TopLoc_Location(t))) : TopoDS::Wire(moved(s.wire, t));
    s.kind += "-moved";
  }
  begin_of(s);
  return s;
}
static const int SPINES = 12;

static double size_of(Pick& r) { return r.chance(0.75) ? 10 : r.of({0.05, 0.5, 200.0, 3000.0}); }

static void make_pipeshell(const string& name, Pick& r) {
  const double L = size_of(r);
  const Spine s = spine_of(r, r.below(SPINES), L);
  const double k = s.tight * (r.chance(0.85) ? r.u(0.05, 0.4) : r.u(0.4, 1.3));
  shells::Pipe c;
  c.name = name + "-" + s.kind;
  c.spine = s.wire;
  const gp_Dir t(s.t);
  gp_Dir x = across(t);
  if (r.chance(0.3)) x.Rotate(gp_Ax1(gp::Origin(), t), r.u(0, 6));
  if (r.chance(0.12)) x = gp_Dir(x.XYZ() + t.XYZ() * r.u(-0.4, 0.4));
  const gp_Dir n = x.IsNormal(t, 1e-9) ? t : gp_Dir(t.XYZ() - x.XYZ() * t.Dot(x));
  const gp_Trsf at = displaced(s.p, n, x);
  const int kind = r.below(PROFILES);
  const bool open = r.chance(0.12);
  auto section = [&](double f) { return open ? (TopoDS_Shape)open_profile(r, k * f) : (TopoDS_Shape)profile_of(r, kind, k * f); };
  c.sections.push_back({worn(r, section(1), at)});
  const int m = r.below(10);
  c.mode = m < 1 ? "none" : m < 3 ? "corrected" : m < 5 ? "frenet" : m < 6 ? "discrete" : m < 7 ? "fixed" : m < 8 ? "binormal" : "aux";
  c.ax = gp_Ax2(s.p, any_dir(r));
  c.dir = r.chance(0.5) ? gp::DZ() : any_dir(r);
  if (c.mode == "aux") {
    // The spine moved aside, or a guide of its own.
    gp_Trsf aside;
    aside.SetTranslation(gp_Vec(x) * L * r.u(0.05, 0.5));
    c.other = r.chance(0.7) ? (TopoDS_Shape)moved(s.wire, aside) : (TopoDS_Shape)spine_of(r, r.of({0, 1, 6, 8}), L).wire;
    c.equivalence = r.chance(0.5);
    c.contact = r.chance(0.6) ? 0 : 1 + r.below(2);
  }
  c.transition = r.chance(0.3) ? -1 : r.below(3);
  if (r.chance(0.15)) c.degree = r.of({3, 5, 8, 14});
  if (r.chance(0.25)) c.segments = r.of({1, 5, 60, 120});
  c.c1 = r.chance(0.08);
  if (r.chance(0.15)) c.tol = {L * 1e-6, L * 1e-6, r.of({1e-2, 1e-4})};
  if (r.chance(0.12)) {
    if (r.chance(0.4)) c.law = {0, 0, 1, r.u(0.5, 1.5), r.u(0.3, 2)};
    else if (r.chance(0.5)) c.law = {1, 0, 1, r.u(0.5, 1.5), r.u(0.3, 2)};
    else c.law = {2, 0, 0, 1, 0.3, r.u(0.5, 1.5), 0.7, r.u(0.5, 1.5), 1, 1};
  } else if (r.chance(0.3)) {
    // A second section at the end, sometimes another kind of outline or a point.
    BRepTools_WireExplorer w(TopoDS::Wire(c.spine));
    TopoDS_Edge last;
    for (; w.More(); w.Next()) last = w.Current();
    double a, b;
    const occ::handle<Geom_Curve> g = BRep_Tool::Curve(last, a, b);
    gp_Pnt p;
    gp_Vec d;
    const bool back = last.Orientation() == TopAbs_REVERSED;
    g->D1(back ? a : b, p, d);
    if (back) d.Reverse();
    TopoDS_Vertex v0, v1;
    TopExp::Vertices(TopoDS::Wire(c.spine), v0, v1);
    const bool pinned = r.chance(0.7);
    if (r.chance(0.1)) c.sections.push_back({BRepBuilderAPI_MakeVertex(p).Vertex()});
    else {
      const int q = r.chance(0.7) ? kind : r.below(PROFILES);
      const double f = r.u(0.5, 1.5);
      const TopoDS_Wire w2 = open ? open_profile(r, k * f) : profile_of(r, q, k * f);
      c.sections.push_back({worn(r, w2, displaced(p, gp_Dir(d), across(gp_Dir(d))))});
    }
    if (pinned && !v0.IsNull() && !v0.IsSame(v1)) {
      c.sections[0].vertex = vertex_index(c.spine, v0);
      c.sections[1].vertex = vertex_index(c.spine, v1);
    }
  }
  if (r.chance(0.12)) for (auto& q : c.sections) q.contact = true;
  if (r.chance(0.12)) for (auto& q : c.sections) q.correction = true;
  if (r.chance(0.1)) c.simulate = 2 + r.below(5);
  c.generated = r.chance(0.2);
  shells::run(c);
}

// One bend between two straight or round pieces, with a corner or a round one.
static void make_corner(const string& name, Pick& r) {
  const double a = r.u(0.05, 2.9), turn = r.chance(0.5) ? 0 : r.u(0, 6), k = r.u(0.5, 3);
  const gp_Vec d(std::sin(a) * std::cos(turn), std::sin(a) * std::sin(turn), std::cos(a));
  const gp_Pnt p(0, 0, 20), q = p.Translated(d * 20);
  shells::Pipe c;
  const int what = r.below(4);
  c.name = name + (what < 2 ? "-lines" : what == 2 ? "-line-arc" : "-three");
  if (what < 2) c.spine = polygon({{0, 0, 0}, p, q}, false);
  else if (what == 2) {
    const gp_Dir n = d.Crossed(gp_Vec(0.3, 1, 0.2));
    const double rad = r.u(12, 60);
    const gp_Circ round(gp_Ax2(q.Translated(gp_Vec(n) * 0).Translated(d * -20).Translated(gp_Vec(n.Crossed(gp_Dir(d))) * rad), n, n.Crossed(gp_Dir(d)).Reversed()), rad);
    c.spine = wire_of({seg({0, 0, 0}, p), BRepBuilderAPI_MakeEdge(round, 0, r.u(0.3, 1.5)).Edge()});
  } else c.spine = polygon({{0, 0, 0}, p, q, q.Translated(gp_Vec(any_dir(r)) * 20)}, false);
  const int kind = r.below(PROFILES);
  c.sections = {{worn(r, profile_of(r, kind, k), gp_Trsf())}};
  c.mode = r.chance(0.4) ? "none" : r.chance(0.5) ? "frenet" : "discrete";
  c.transition = r.chance(0.5) ? 1 : 2;
  shells::run(c);
}

// A path on a face, one or two pieces, and the section kept to the face.
static void make_support(const string& name, Pick& r) {
  const double R = r.nice(5, 20);
  occ::handle<Geom_Surface> on;
  double u0 = r.u(0, 1), u1 = u0 + r.u(0.5, 2.5), v0, v1;
  const int kind = r.below(5);
  const gp_Ax3 ax(gp_Pnt(r.nice(-5, 5), 0, 0), r.chance(0.5) ? gp::DZ() : any_dir(r));
  if (kind == 0) { on = new Geom_CylindricalSurface(ax, R); v0 = r.u(-5, 5); v1 = v0 + r.u(-20, 20); }
  else if (kind == 1) { on = new Geom_ConicalSurface(ax, r.u(0.1, 0.8), R); v0 = r.u(0, 5); v1 = v0 + r.u(0, 20); }
  else if (kind == 2) { on = new Geom_SphericalSurface(ax, R); v0 = r.u(-1.2, 0); v1 = v0 + r.u(0, 1.2); }
  else if (kind == 3) { on = new Geom_ToroidalSurface(ax, 2 * R, 0.7 * R); v0 = r.u(-1.2, 3); v1 = v0 + r.u(0, 1.2); }
  else { on = new Geom_Plane(gp_Pln(ax)); v0 = r.u(-5, 5); v1 = v0 + r.u(5, 20); u0 *= 10; u1 *= 10; }
  const TopoDS_Face face = BRepBuilderAPI_MakeFace(on, std::min(u0, u1) - 0.5, std::max(u0, u1) + 0.5 + (kind == 4 ? 20 : 0), std::min(v0, v1) - 0.1, std::max(v0, v1) + 0.1, 1e-7).Face();
  const gp_Pnt2d a(u0, v0), b(u1, v1);
  const gp_Dir2d d(b.XY() - a.XY());
  const double l = a.Distance(b), cut = r.chance(0.4) ? l * r.u(0.2, 0.8) : l;
  const occ::handle<Geom2d_Line> line = new Geom2d_Line(a, d);
  BRepBuilderAPI_MakeWire m;
  TopoDS_Edge first;
  for (int i = 0; i < (cut < l ? 2 : 1); ++i) {
    TopoDS_Edge e = BRepBuilderAPI_MakeEdge(line, on, i ? cut : 0, i ? l : cut).Edge();
    BRepLib::BuildCurves3d(e);
    if (!i) first = e;
    m.Add(e);
  }
  double f, g;
  gp_Pnt p;
  gp_Vec t, du, dv;
  BRep_Tool::Curve(first, f, g)->D1(f, p, t);
  on->D1(u0, v0, p, du, dv);
  TopoDS_Compound both;
  BRep_Builder().MakeCompound(both);
  BRep_Builder().Add(both, m.Wire());
  BRep_Builder().Add(both, face);
  shells::Pipe c;
  c.name = name + (cut < l ? "-two" : "-one");
  c.mode = "support";
  c.sections = {{moved(profile_of(r, r.below(PROFILES), R * r.u(0.03, 0.2)), displaced(p, gp_Dir(t), gp_Dir(du.Crossed(dv).Crossed(t))))}};
  const TopoDS_Shape again = reread(both);
  TopoDS_Iterator it(again);
  c.spine = it.Value();
  it.Next();
  c.other = it.Value();
  shells::run_support(c, again);
}

// What datum calls, with other numbers.
static void make_datum(const string& name, Pick& r) {
  const double k = r.nice(0.5, 4);
  const int kind = r.below(PROFILES);
  const uint64_t shape = r.next();
  auto prof = [&](double f) { Pick q(shape); return profile_of(q, kind, k * f); };
  const int what = r.below(5);
  const double grow = r.chance(0.5) ? 0 : r.u(-0.5, 0.5);
  auto growing = [&](double f) { return prof(1 + grow * f); };
  if (what == 0) shells::arc(name + "-arc", prof(1), k * r.nice(1.5, 20), r.u(0.05, 6.2));
  else if (what == 1) {
    const double turns = r.u(0.2, 12);
    const int n = std::max(1, (int)std::ceil(turns * 2));
    shells::helix(name + "-helix", growing, k * r.nice(1.5, 12), k * r.u(1.5, 4), turns, 2.0, {r.below(n)});
  } else if (what == 2) {
    const int n = 1 + r.below(4);
    vector<TopoDS_Wire> w;
    for (int i = 0; i <= n; ++i) w.push_back(prof(r.u(0.6, 1.4)));
    shells::ring(name + "-ring", {w[0], w[1]}, k * r.nice(2.5, 12), r.u(0.3, 6.1));
  } else {
    vector<gp_Pnt> p;
    const bool closed = what == 4;
    const int n = closed ? 5 + r.below(8) : 3 + r.below(16);
    for (int i = 0; i < n; ++i) {
      if (!closed) p.emplace_back(8 * k * i, k * r.u(-3, 3), k * (0.8 * i + r.u(-1, 1)));
      else { const double a = 2 * M_PI * i / n; p.emplace_back(k * n * 1.6 * std::cos(a), k * n * 1.6 * std::sin(a), k * r.u(-2, 2)); }
    }
    const int pieces = closed ? 4 + r.below(3) : 1 + r.below(5);
    const double tilt = r.chance(0.5) ? 0 : 0.4;
    const shells::Up up = [&](double u) { return gp_Vec(tilt * std::sin(u / 40), tilt * std::cos(u / 30), 1); };
    shells::guided(name + (closed ? "-loop" : "-rail"), p, closed, pieces, growing, up, closed || r.chance(0.6), nullptr, nullptr, {r.below(pieces)});
  }
}

static void make_loft(const string& name, Pick& r) {
  lofts::Loft c;
  const double L = size_of(r) / 10, step = L * r.nice(2, 12);
  const int n = 2 + r.below(r.chance(0.2) ? 12 : 4);
  const int kind = r.below(PROFILES), how = r.below(5);  // the same outline, other sizes; or a new outline each time
  const uint64_t shape = r.next();
  const double turn = r.chance(0.5) ? 0 : r.u(-0.4, 0.4), lean = r.chance(0.6) ? 0 : r.u(-0.3, 0.3);
  const bool open = r.chance(0.1);
  double z = 0;
  for (int i = 0; i < n; ++i) {
    Pick q(shape);
    const double k = L * r.nice(1, 6);
    const TopoDS_Wire w = open ? open_profile(r, k) : how < 3 ? profile_of(q, kind, k) : how == 3 ? profile_of(r, kind, k) : profile_of(r, r.below(PROFILES), k);
    const gp_Dir at(std::sin(lean * i), 0, std::cos(lean * i));
    gp_Trsf t = displaced(gp_Pnt(lean * z, r.chance(0.3) ? L * r.u(-2, 2) : 0, z), at, gp_Dir(at.Z() * std::cos(turn * i), std::sin(turn * i), -at.X() * std::cos(turn * i)));
    c.sections.push_back(worn(r, w, t));
    z += step * (r.chance(0.7) ? 1 : r.u(0.1, 3));
  }
  if (r.chance(0.12)) c.sections.insert(c.sections.begin(), lofts::apex(0, 0, -step));
  if (r.chance(0.12)) c.sections.push_back(lofts::apex(lean * z, 0, z));
  c.name = name + (open ? "-open" : how == 4 ? "-mixed" : "-same") + std::to_string(c.sections.size());
  c.ruled = r.chance(0.35);
  c.solid = r.chance(0.8);
  if (r.chance(0.3)) c.check = r.below(2);
  if (r.chance(0.3)) c.degree = r.of({2, 3, 5});
  if (r.chance(0.2)) c.smoothing = 1;
  if (r.chance(0.15)) c.par = r.below(3);
  if (r.chance(0.15)) c.cont = GeomAbs_C1;
  if (c.smoothing == 1 && r.chance(0.5)) c.weights = {r.u(0.05, 1), r.u(0.05, 1), r.u(0.05, 1)};
  if (r.chance(0.1)) c.pres = r.of({1e-3, 1e-5, 1e-8});
  c.mutable_input = r.chance(0.8);
  c.history = r.chance(0.3);
  lofts::run(c);
}

static void make_pipe(const string& name, Pick& r) {
  const double L = size_of(r);
  const Spine s = spine_of(r, r.below(SPINES), L);
  const double k = s.tight * r.u(0.05, 0.45);
  const gp_Dir t(s.t);
  const gp_Trsf at = displaced(s.p, t, r.chance(0.6) ? across(t) : across(t).Rotated(gp_Ax1(gp::Origin(), t), r.u(0, 6)));
  TopoDS_Shape q;
  const int what = r.below(10), kind = r.below(PROFILES);
  if (what < 3) q = profile_of(r, kind, k);
  else if (what == 3) q = open_profile(r, k);
  else if (what == 4) q = seg(gp_Pnt(0, 0, 0), gp_Pnt(k, k * r.u(-1, 1), 0));
  else if (what < 8) q = BRepBuilderAPI_MakeFace(profile_of(r, kind, k), true).Face();
  else {
    BRepBuilderAPI_MakeFace f(gp_Pln(gp::XOY()), rect(4 * k, 4 * k));
    const TopoDS_Wire hole = profile_of(r, r.below(4), k);
    f.Add(TopoDS::Wire(hole.Reversed()));
    q = f.Face();
  }
  pipes::run(name + "-" + s.kind, s.wire, worn(r, q, at), r.chance(0.5) ? -1 : r.of({(int)GeomFill_IsCorrectedFrenet, (int)GeomFill_IsFrenet, (int)GeomFill_IsDiscreteTrihedron}), r.chance(0.2), r.chance(0.3));
}

static void make_draft(const string& name, Pick& r) {
  const double k = r.nice(2, 12);
  const int kind = r.below(PROFILES);
  const bool face = r.chance(0.5), open = !face && r.chance(0.2);
  const TopoDS_Wire w = open ? open_profile(r, k) : profile_of(r, kind, k);
  TopoDS_Shape s = face ? (TopoDS_Shape)BRepBuilderAPI_MakeFace(w, true).Face() : (TopoDS_Shape)w;
  if (r.chance(0.2)) s.Reverse();
  if (r.chance(0.3)) s = s.Moved(TopLoc_Location(displaced(gp_Pnt(r.u(-9, 9), 2, 1), gp::DZ(), gp_Dir(1, r.u(-1, 1), 0))));
  const double angle = r.chance(0.1) ? 0 : r.u(-0.2, 0.7);
  const occ::handle<Geom_Surface> none;
  const int stop = r.below(3);
  const int style = r.below(2);
  const bool inner = r.chance(0.5);
  const string n = name + (stop == 0 ? "-length" : stop == 1 ? "-surface" : "-shape");
  if (stop == 0) drafts::run(n, s, angle, style, inner, k * r.nice(0.3, 2), none, TopoDS_Shape(), false);
  else if (stop == 1) {
    const occ::handle<Geom_Surface> p = new Geom_Plane(gp_Pln(gp_Pnt(0, 0, k * r.u(0.4, 2)), gp_Dir(r.u(-0.3, 0.3), r.u(-0.3, 0.3), 1)));
    drafts::run(n, s, angle, style, inner, 0, new Geom_RectangularTrimmedSurface(p, -20 * k, 20 * k, -20 * k, 20 * k), TopoDS_Shape(), r.chance(0.5));
  } else {
    const double z = k * r.u(1, 2);
    const TopoDS_Shape body = r.chance(0.5) ? (TopoDS_Shape)BRepPrimAPI_MakeBox(gp_Pnt(-9 * k, -9 * k, z), gp_Pnt(9 * k, 9 * k, 3 * z)).Solid()
                                            : (TopoDS_Shape)BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, z + 9 * k), 9 * k).Solid();
    drafts::run(n, s, angle, style, inner, 0, none, body, r.chance(0.5));
  }
}

static void make_evolve(const string& name, Pick& r) {
  const double k = r.nice(5, 20);
  const int kind = r.below(PROFILES);
  TopoDS_Shape s = profile_of(r, kind, k);
  if (r.chance(0.5)) s = BRepBuilderAPI_MakeFace(TopoDS::Wire(s), true).Face();
  vector<gp_Pnt> p{{0, 0, 0}};
  const int n = 1 + r.below(4);
  const double side = r.chance(0.5) ? 1 : -1;
  for (int i = 0; i < n; ++i) p.push_back(p.back().Translated(gp_Vec(0, side * k * r.u(0, 0.2), k * r.u(-0.05, 0.3))));
  const bool solid = r.chance(0.5);
  evolved::run(name + "-" + std::to_string(kind) + (solid ? "-solid" : ""), s, evolved::bent(p, r.chance(0.3) ? vector<int>{0} : vector<int>{}), true, solid);
}

// OCCT crashed or takes too long: the inputs go out, the answer says so.
static void lost(int sig) {
  const char* end = sig == SIGXCPU ? ",\"error\":\"too slow\"}" : ",\"error\":\"crash\"}";
  size_t at = 0;
  while (!started.empty() && at < started.size()) {
    const ssize_t n = write(1, started.data() + at, started.size() - at);
    if (n <= 0) _exit(1);
    at += n;
  }
  if (!started.empty() && write(1, end, std::strlen(end))) _exit(0);
  _exit(1);
}

// <what> <seed> <count> [first]: each case in a process of its own.
static int every(int argc, char** argv, void (*const make)(const string&, Pick&)) {
  if (argc < 4) return 2;
  const string what = argv[1];
  const uint64_t seed = std::strtoull(argv[2], nullptr, 10);
  const int count = std::atoi(argv[3]), first = argc > 4 ? std::atoi(argv[4]) : 0;
  const int limit = std::getenv("SECONDS_EACH") ? std::atoi(std::getenv("SECONDS_EACH")) : 20;
  bool any = false;
  std::printf("{\"oracle\":\"check_sweeps_%s\",\"occt\":\"8.0.2\",\"cases\":[\n", what.c_str());
  for (int i = first; i < first + count; ++i) {
    std::fflush(nullptr);
    int fd[2];
    if (pipe2(fd, 0)) return 3;
    const pid_t child = fork();
    if (child == 0) {
      const rlimit cpu = {(rlim_t)limit, (rlim_t)limit + 5}, room = {4ull << 30, 4ull << 30};
      setrlimit(RLIMIT_CPU, &cpu);
      setrlimit(RLIMIT_AS, &room);
      static char room_for_signals[65536];
      stack_t alt = {};
      alt.ss_sp = room_for_signals;
      alt.ss_size = sizeof room_for_signals;
      sigaltstack(&alt, nullptr);
      struct sigaction act = {};
      act.sa_handler = lost;
      act.sa_flags = SA_ONSTACK;
      for (int g : {SIGSEGV, SIGBUS, SIGABRT, SIGFPE, SIGXCPU}) sigaction(g, &act, nullptr);
      dup2(fd[1], 1);
      close(fd[0]);
      close(fd[1]);
      Pick r(seed * 1000003 + i);
      const string name = what + "-" + std::to_string(seed) + "-" + std::to_string(i);
      try { make(name, r); } catch (const Standard_Failure& e) { std::fprintf(stderr, "%s: no input, %s\n", name.c_str(), e.what()); }
      std::fflush(nullptr);
      _exit(0);
    }
    close(fd[1]);
    string text;
    char b[65536];
    for (ssize_t n; (n = read(fd[0], b, sizeof b)) > 0;) text.append(b, n);
    close(fd[0]);
    int status = 0;
    waitpid(child, &status, 0);
    if (WIFSIGNALED(status)) { std::fprintf(stderr, "%s-%d: OCCT ends with signal %d\n", what.c_str(), i, WTERMSIG(status)); continue; }
    if (text.empty()) continue;
    std::printf("%s%s", any ? ",\n" : "", text.c_str());
    any = true;
  }
  std::printf("\n]}\n");
  return 0;
}

#ifndef CHECK_SWEEPS_TAKEN_IN
int main(int argc, char** argv) {
  const string what = argc > 1 ? argv[1] : "";
  evolved::volume = what == "volume";
  return every(argc, argv, what == "pipeshell" ? make_pipeshell : what == "corner" ? make_corner : what == "support" ? make_support : what == "datum" ? make_datum : what == "loft" ? make_loft : what == "pipe" ? make_pipe : what == "draft" ? make_draft : make_evolve);
}
#endif
