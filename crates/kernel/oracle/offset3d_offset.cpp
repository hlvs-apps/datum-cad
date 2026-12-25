// BRepOffset_Offset, all its Init and Generated, and BRepOffset::Surface and CollapseSingularities.
//   oracle/bin/offset3d_offset [take every n-th case]
#include "offset3d_calls.hxx"
#include <BRepOffset.hxx>
#include <Geom_BSplineSurface.hxx>
#include <map>

using ShapeMap = NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher>;

/// The offset face, the images of all subshapes of the initial shape that can have one, and the status.
static void images(const BRepOffset_Offset &o, const TopoDS_Shape &of, bool status, Names &r, std::vector<double> &v) {
  r.push_back(o.Face());
  if (status) v.push_back(o.Status());
  IMap m;
  TopExp::MapShapes(of, of.ShapeType() == TopAbs_FACE ? TopAbs_EDGE : TopAbs_VERTEX, m);
  for (int i = 1; i <= m.Extent(); ++i) {
    TopoDS_Shape s = o.Generated(m(i));
    v.push_back(s.IsNull());
    if (!s.IsNull()) r.push_back(s);
  }
}

static const GeomAbs_Shape conts[] = {GeomAbs_C1, GeomAbs_C2, GeomAbs_C0};

static void faceCase(const std::string &name, const TopoDS_Face &f, double d, bool outside, int join) {
  run("face", name, {f}, {d}, {outside, join}, [&](const Names &s, std::vector<double> &v) {
    BRepOffset_Offset o(TopoDS::Face(s[0]), d, outside, GeomAbs_JoinType(join));
    Names r = {s[0]};
    images(o, s[0], true, r, v);
    return r;
  });
}

/// The face with edges and vertices of the offsets of its neighbours.
static void createdCase(const std::string &name, const TopoDS_Face &f, double d, const NCollection_IndexedDataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> &ef) {
  Names args = {f};
  std::vector<int> which;
  IMap es;
  TopExp::MapShapes(f, es);
  for (int k = 1; k <= es.Extent(); ++k) {
    if (es(k).ShapeType() != TopAbs_EDGE || !ef.Contains(es(k)) || rng.next() % 3 == 0) continue;
    const List &lf = ef.FindFromKey(es(k));
    if (lf.Extent() != 2) continue;
    const TopoDS_Shape &g = lf.First().IsSame(f) ? lf.Last() : lf.First();
    if (g.IsSame(f)) continue;
    try {
      BRepOffset_Offset o(TopoDS::Face(g), d);
      TopoDS_Shape e = o.Generated(es(k));
      if (e.IsNull()) continue;
      bool ends = rng.next() % 3 == 0;  // only the vertices
      if (!ends) {
        args.push_back(e);
        which.push_back(k);
      } else {
        TopoDS_Vertex a, b, c, h;
        TopExp::Vertices(TopoDS::Edge(es(k)), a, b);
        TopExp::Vertices(TopoDS::Edge(e), c, h);
        args.push_back(c);
        which.push_back(es.FindIndex(a));
      }
    } catch (const Standard_Failure &) { }
  }
  if (which.empty()) return;
  bool outside = rng.next() % 2;
  int join = rng.next() % 2 ? 0 : 2;
  std::vector<int> par = {outside, join};
  par.insert(par.end(), which.begin(), which.end());
  run("created", name, args, {d}, par, [&](const Names &s, std::vector<double> &v) {
    ShapeMap c;
    IMap m;
    TopExp::MapShapes(s[0], m);
    for (size_t k = 0; k < which.size(); ++k) c.Bind(m(which[k]), s[k + 1]);
    BRepOffset_Offset o(TopoDS::Face(s[0]), d, c, outside, GeomAbs_JoinType(join));
    Names r = s;
    images(o, s[0], true, r, v);
    return r;
  });
}

/// The pipe round s[0] between s[1] and s[2], with the edges at its ends s[3] and s[4] when they are there.
static BRepOffset_Offset pipeOf(const Names &s, double d, bool first, bool last, bool poly, double tol, int conti) {
  TopoDS_Edge none;
  if (!first && !last) return BRepOffset_Offset(TopoDS::Edge(s[0]), TopoDS::Edge(s[1]), TopoDS::Edge(s[2]), d, poly, tol, conts[conti]);
  return BRepOffset_Offset(TopoDS::Edge(s[0]), TopoDS::Edge(s[1]), TopoDS::Edge(s[2]), d, first ? TopoDS::Edge(s[3]) : none, last ? TopoDS::Edge(s[4]) : none, poly, tol, conts[conti]);
}
/// Whether OCCT gets through the call: it writes past the end of arrays in a few cases.
static bool survives(const std::function<void()> &f) {
  pid_t child = fork();
  if (child == 0) {
    try { f(); } catch (const Standard_Failure &) { _exit(2); }
    _exit(0);
  }
  int status = 0;
  waitpid(child, &status, 0);
  return status == 0;
}
/// `s`: path, two long edges, first and last edge, and what else is to be written (the faces the edges lie on).
static void pipeCase(const std::string &name, const Names &s, double d, bool first, bool last) {
  bool poly = rng.next() % 3 == 0;
  double tol = rng.next() % 3 == 0 ? 1e-3 : 1e-4;
  int conti = rng.next() % 4 == 0 ? int(rng.next() % 3) : 0;
  run("pipe", name, s, {d, tol}, {first, last, poly, conti}, [&](const Names &a, std::vector<double> &v) {
    BRepOffset_Offset o = pipeOf(a, d, first, last, poly, tol, conti);
    Names r = a;
    images(o, a[0], true, r, v);
    return r;
  });
}

static void surfaceCases(const std::string &name, const TopoDS_Face &f) {
  for (double d : {rng.uniform(0.2, 1.5), -rng.uniform(0.2, 1.5), rng.uniform(4, 12), -rng.uniform(4, 12), 0.}) {
    bool c0 = rng.next() % 2;
    run("surface", name, {f}, {d}, {c0}, [&](const Names &s, std::vector<double> &v) {
      BRepOffset_Status st;
      TopoDS_Face r;
      BRep_Builder().MakeFace(r, BRepOffset::Surface(BRep_Tool::Surface(TopoDS::Face(s[0])), d, st, c0), 1e-7);
      v.push_back(st);
      return Names{r};
    });
  }
}

/// The face on its B-spline surface with every pole of the four sides moved a little.
static TopoDS_Face shaken(const TopoDS_Face &f, double by) {
  TopLoc_Location l;
  occ::handle<Geom_BSplineSurface> b = occ::down_cast<Geom_BSplineSurface>(BRep_Tool::Surface(f, l)->Copy());
  for (int i = 1; i <= b->NbUPoles(); ++i)
    for (int j = 1; j <= b->NbVPoles(); ++j)
      if (i == 1 || j == 1 || i == b->NbUPoles() || j == b->NbVPoles()) {
        gp_Pnt p = b->Pole(i, j);
        b->SetPole(i, j, gp_Pnt(p.X() + rng.uniform(-by, by), p.Y() + rng.uniform(-by, by), p.Z() + rng.uniform(-by, by)));
      }
  TopoDS_Face r = TopoDS::Face(f.EmptyCopied());
  for (TopoDS_Iterator it(f, false, false); it.More(); it.Next()) BRep_Builder().Add(r, it.Value());
  BRep_Builder().UpdateFace(r, b, l, 1e-7);
  return r;
}
static void collapseCases(const std::string &name, const TopoDS_Face &f) {
  TopLoc_Location l;
  if (occ::down_cast<Geom_BSplineSurface>(BRep_Tool::Surface(f, l)).IsNull()) return;
  for (double by : {0., 1e-9, 1e-6})
    for (double prec : {1e-7, 1e-4}) {
      TopoDS_Face g = by > 0 ? shaken(f, by) : f;
      run("collapse", name, {g}, {prec}, {}, [&](const Names &s, std::vector<double> &) {
        TopLoc_Location l2;
        TopoDS_Face r;
        BRep_Builder().MakeFace(r, BRepOffset::CollapseSingularities(BRep_Tool::Surface(TopoDS::Face(s[0]), l2), TopoDS::Face(s[0]), prec), 1e-7);
        return Names{r};
      });
    }
}

static std::vector<Body> offsetBodies() {
  std::vector<Body> r = allBodies();
  auto add = [&](const char *name, const TopoDS_Shape &s) {
    Body b;
    b.name = name;
    b.s = roundTrip(s, b.text);
    r.push_back(b);
  };
  add("sphere_nurbs", nurbs(BRepPrimAPI_MakeSphere(7).Shape()));
  add("cone_apex_nurbs", nurbs(BRepPrimAPI_MakeCone(6, 0, 9).Shape()));
  add("cone_part", BRepPrimAPI_MakeCone(6, 0, 9, 2.).Shape());
  add("cone_down", BRepPrimAPI_MakeCone(0, 5, 4).Shape());
  add("cone_mirrored", [] { gp_Trsf t; t.SetMirror(gp_Ax2(gp_Pnt(1, 2, 3), gp_Dir(1, 1, 0))); return BRepBuilderAPI_Transform(BRepPrimAPI_MakeCone(6, 0, 9).Shape(), t, true).Shape(); }());
  add("sphere_part", BRepPrimAPI_MakeSphere(gp_Ax2(gp_Pnt(1, 2, 3), gp_Dir(1, 2, 2)), 5, -0.4, M_PI / 2, 2.).Shape());
  add("cylinder_mirrored", [] { gp_Trsf t; t.SetMirror(gp_Pnt(1, 2, 3)); return BRepBuilderAPI_Transform(cyl(0, 0, 0, 5, 12), t, true).Shape(); }());
  return r;
}

int main(int argc, char **argv) {
  if (argc > 1) every = std::atoi(argv[1]);
  out.begin("offset3d_offset");
  for (const Body &b : offsetBodies()) {
    IMap faces, edges;
    TopExp::MapShapes(b.s, TopAbs_FACE, faces);
    TopExp::MapShapes(b.s, TopAbs_EDGE, edges);
    NCollection_IndexedDataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> ef, ve;
    TopExp::MapShapesAndAncestors(b.s, TopAbs_EDGE, TopAbs_FACE, ef);
    TopExp::MapShapesAndAncestors(b.s, TopAbs_VERTEX, TopAbs_EDGE, ve);
    for (int i = 1; i <= faces.Extent(); ++i) {
      TopoDS_Face f = TopoDS::Face(faces(i));
      std::string name = b.name + " " + std::to_string(i);
      for (int k = 0; k < 6; ++k) {
        double d = k < 4 ? rng.uniform(0.2, 1.5) : rng.uniform(3, 12);
        TopoDS_Face g = k % 3 == 2 ? TopoDS::Face(moved(f, 1, 2, 3, 0.4)) : f;
        faceCase(name + (k % 3 == 2 ? " moved" : ""), g, k % 2 ? d : -d, (k / 2) % 2, k % 3 == 1 ? 0 : 2);
      }
      for (int k = 0; k < 2; ++k) createdCase(name, f, rng.uniform(0.2, 1.5) * (k ? 1 : -1), ef);
      surfaceCases(name, f);
      collapseCases(name, f);
    }

    // The faces of the body apart, with a pipe at every edge and a sphere at every vertex.
    double d = rng.uniform(0.2, 1.5);
    std::map<int, BRepOffset_Offset> ofFace;
    for (int i = 1; i <= faces.Extent(); ++i)
      try { ofFace.emplace(i, BRepOffset_Offset(TopoDS::Face(faces(i)), d)); } catch (const Standard_Failure &) { }
    for (int i = 1; i <= ef.Extent(); ++i) {
      const TopoDS_Edge e = TopoDS::Edge(ef.FindKey(i));
      const List &lf = ef(i);
      std::string name = b.name + " edge " + std::to_string(i);
      if (BRep_Tool::Degenerated(e)) continue;
      for (int k = 0; k < 2; ++k) {
        double r = k ? -rng.uniform(0.1, 2) : rng.uniform(0.1, 2);
        run("free", name, {e}, {r}, {}, [&](const Names &s, std::vector<double> &v) {
          BRepOffset_Offset o;
          o.Init(TopoDS::Edge(s[0]), r);
          Names n = {s[0]};
          images(o, s[0], false, n, v);
          return n;
        });
      }
      int i1 = faces.FindIndex(lf.First()), i2 = faces.FindIndex(lf.Last());
      if (lf.Extent() != 2 || i1 == i2 || !ofFace.count(i1) || !ofFace.count(i2)) continue;
      TopoDS_Shape e1 = ofFace[i1].Generated(e), e2 = ofFace[i2].Generated(e);
      if (e1.IsNull() || e2.IsNull()) continue;
      Names plain = {e, e1, e2, ofFace[i1].Face(), ofFace[i2].Face()};
      pipeCase(name, plain, d, false, false);
      pipeCase(name, plain, -d, false, false);
      try {
        std::string t;
        TopoDS_Shape c = roundTrip([&] { List l; for (auto &x : plain) l.Append(x); return compound(l); }(), t);
        Names back;
        for (TopoDS_Iterator it(c); it.More(); it.Next()) back.push_back(it.Value());
        if (!survives([&] { pipeOf(back, d, false, false, false, 1e-4, 0); })) continue;
        BRepOffset_Offset o = pipeOf(back, d, false, false, false, 1e-4, 0);
        TopoDS_Vertex v1, v2;
        TopExp::Vertices(TopoDS::Edge(back[0]), v1, v2);
        TopoDS_Shape g1 = o.Generated(v1), g2 = o.Generated(v2);
        if (g1.IsNull() || g2.IsNull()) continue;
        Names with = {back[0], back[1], back[2], g1, g2, back[3], back[4], o.Face()};
        Names other = {back[0], back[2], back[1], g1, g2, back[3], back[4], o.Face()};
        if (!BRep_Tool::Degenerated(TopoDS::Edge(g1)) && !BRep_Tool::Degenerated(TopoDS::Edge(g2))) {
          pipeCase(name + " ends", with, d, true, true);
          pipeCase(name + " other way", other, d, rng.next() % 3 != 0, true);
        }
      } catch (const Standard_Failure &) { }
    }
    for (int i = 1; i <= ve.Extent(); ++i) {
      TopoDS_Vertex v = TopoDS::Vertex(ve.FindKey(i));
      std::string name = b.name + " vertex " + std::to_string(i);
      Names args = {v};
      std::map<int, BRepOffset_Offset> own = ofFace;
      try {
        IMap seen;
        for (List::Iterator it(ve(i)); it.More(); it.Next()) {
          TopoDS_Edge e = TopoDS::Edge(it.Value());
          if (!seen.Add(e) || seen.FindIndex(e) != seen.Extent() || BRep_Tool::Degenerated(e)) continue;
          const List &lf = ef.FindFromKey(e);
          int i1 = faces.FindIndex(lf.First()), i2 = faces.FindIndex(lf.Last());
          if (lf.Extent() != 2 || i1 == i2 || !own.count(i1) || !own.count(i2)) continue;
          e.Orientation(TopAbs_FORWARD);
          auto pipe = [&] { return BRepOffset_Offset(e, TopoDS::Edge(own[i1].Generated(e)), TopoDS::Edge(own[i2].Generated(e)), d); };
          if (!survives(pipe)) continue;
          BRepOffset_Offset o = pipe();
          TopoDS_Shape a = o.Generated(v);
          if (!a.IsNull() && !BRep_Tool::Degenerated(TopoDS::Edge(a))) args.push_back(a);
        }
      } catch (const Standard_Failure &) { }
      if (args.size() < 3) continue;
      for (int k = 0; k < 3; ++k) {
        double r = k == 1 ? -d : d;
        double tol = rng.next() % 2 ? 1e-4 : 1e-3;
        run("sphere", name, args, {r, tol}, {k == 2}, [&](const Names &s, std::vector<double> &x) {
          List l;
          for (size_t j = 1; j < s.size(); ++j) l.Append(s[j]);
          BRepOffset_Offset o(TopoDS::Vertex(s[0]), l, r, k == 2, tol, GeomAbs_C1);
          Names n = s;
          n.push_back(o.Face());
          x.push_back(o.Status());
          return n;
        });
      }
    }
  }
  out.end();
}
