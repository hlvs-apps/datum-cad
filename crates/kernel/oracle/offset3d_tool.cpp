// BRepOffset_Tool: every function, those of the class and those of the file, which is compiled in here
// (-I$OCCT_SOURCE/src/ModelingAlgorithms/TKOffset/BRepOffset).
//   oracle/bin/offset3d_tool [take every n-th case]
// A case: "q" the function, "in" a compound with its arguments in BRepTools' text, "a" and "i" numbers, "out" a compound
// with the arguments again and the results, "v" what else comes out.
#include "offset3d_common.hxx"
#include <BRepOffset_Tool.cxx>
#include <BRepOffset_Offset.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <GeomConvert.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <cstdlib>

using namespace o3;
using Names = std::vector<TopoDS_Shape>;

static int every = 1, counter = 0;
static oracle::Out out;
static oracle::Rng rng(20261226);

/// Reads the arguments back from their text and calls `f` with them. `f` gives the shapes to write.
static void run(const std::string &q, const std::string &name, const Names &args, const std::vector<double> &a, const std::vector<int> &i,
                const std::function<Names(const Names &, std::vector<double> &)> &f) {
  if (counter++ % every != 0) return;
  List l;
  for (auto &s : args) l.Append(s);
  std::string in;
  TopoDS_Shape c = roundTrip(compound(l), in);
  Names back;
  for (TopoDS_Iterator it(c); it.More(); it.Next()) back.push_back(it.Value());
  std::vector<double> v;
  std::string res = "\"x\"";
  try {
    Names o = f(back, v);
    List lo;
    for (auto &s : o) lo.Append(s);
    res = jstr(text(compound(lo)));
  } catch (const Standard_Failure &) {
    v.clear();
  }
  out.case_("{\"q\":" + jstr(q) + ",\"name\":" + jstr(name) + ",\"in\":" + jstr(in) + ",\"a\":" + oracle::arr(a) + ",\"i\":" + iarr(i) + ",\"out\":" + res +
            ",\"v\":" + oracle::arr(v) + "}");
}

static TopoDS_Shape splinePrism(bool closed, const gp_Vec &v) {
  NCollection_Array1<gp_Pnt> p(1, 7);
  for (int i = 1; i <= 7; ++i) p(i) = gp_Pnt(4 * i, 3 * std::sin(1.3 * i), 0);
  occ::handle<Geom_BSplineCurve> c = GeomAPI_PointsToBSpline(p).Curve();
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(c).Edge();
  if (!closed) return BRepPrimAPI_MakePrism(e, v).Shape();
  BRepBuilderAPI_MakeWire w(e);
  TopoDS_Vertex a, b;
  TopExp::Vertices(e, a, b);
  TopoDS_Vertex q = BRepBuilderAPI_MakeVertex(gp_Pnt(14, 16, 0));
  w.Add(BRepBuilderAPI_MakeEdge(b, q).Edge());
  w.Add(BRepBuilderAPI_MakeEdge(q, a).Edge());
  return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w.Wire()).Face(), v).Shape();
}
static TopoDS_Shape splineRevol(bool apex, double angle) {
  NCollection_Array1<gp_Pnt> p(1, 5);
  for (int i = 1; i <= 5; ++i) p(i) = gp_Pnt(apex && i == 1 ? 0 : 3 + std::sin(1.0 * i), 0, 3 * i);
  occ::handle<Geom_BSplineCurve> c = GeomAPI_PointsToBSpline(p).Curve();
  return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeEdge(c).Edge(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), angle).Shape();
}
static TopoDS_Shape splineFace(int k) {
  Rng r(31 + k);
  return BRepBuilderAPI_MakeFace(bsurf(r), 1e-7).Face();
}

static std::vector<Body> allBodies() {
  std::vector<Body> r = bodies();
  auto add = [&](const char *name, const TopoDS_Shape &s) {
    Body b;
    b.name = name;
    b.s = roundTrip(s, b.text);
    r.push_back(b);
  };
  add("spline_prism", splinePrism(true, gp_Vec(0, 0, 9)));
  add("spline_prism_slanted", splinePrism(true, gp_Vec(2, 1, 9)));
  add("spline_wall", splinePrism(false, gp_Vec(0, 0, 9)));
  add("spline_revolved", splineRevol(false, 2 * M_PI));
  add("spline_revolved_part", splineRevol(false, 2.5));
  add("spline_revolved_apex", splineRevol(true, 2 * M_PI));
  add("spline_revolved_apex_part", splineRevol(true, 2));
  add("spline_face_1", splineFace(1));
  add("spline_face_2", splineFace(2));
  add("spline_face_3", splineFace(3));
  return r;
}

/// GeomLib::ExtendSurfByLength raises the degree of a B-spline surface of degree 1 in place, and with it the surface of
/// the argument. The port leaves the argument alone: such faces are not compared after the call.
static bool changedInPlace(const TopoDS_Face &f) {
  TopLoc_Location l;
  occ::handle<Geom_Surface> s = BRep_Tool::Surface(f, l);
  if (occ::handle<Geom_OffsetSurface> o = occ::down_cast<Geom_OffsetSurface>(s); !o.IsNull()) s = o->BasisSurface();
  occ::handle<Geom_BSplineSurface> b = occ::down_cast<Geom_BSplineSurface>(s);
  return !b.IsNull() && (b->UDegree() < 2 || b->VDegree() < 2);
}

static TopoDS_Face offsetFace(const TopoDS_Face &f, double d) { return BRepOffset_Offset(f, d).Face(); }

static Names listed(const Names &args, const List &l1, const List &l2) {
  Names r = args;
  r.push_back(compound(l1));
  r.push_back(compound(l2));
  return r;
}

static void enlarge(const std::string &name, const TopoDS_Face &f) {
  static const int flags[][6] = {{1, 0, 1, 1, 1, 1}, {1, 1, 1, 1, 1, 1}, {0, 0, 1, 1, 1, 1}, {1, 1, 0, 1, 1, 1}, {1, 1, 1, 0, 0, 1}, {1, 0, 1, 0, 1, 2}, {1, 1, 1, 1, 1, 2}};
  int k = int(rng.next() % 7);
  std::vector<int> i(flags[k], flags[k] + 6);
  std::vector<double> a = {-1, -1, -1, -1};
  if (rng.next() % 5 == 0)
    for (double &x : a) x = rng.next() % 3 == 0 ? 0 : rng.uniform(0.1, 3);
  run("enlarge", name, {f}, a, i, [&](const Names &s, std::vector<double> &v) {
    TopoDS_Face bf;
    v.push_back(BRepOffset_Tool::EnLargeFace(TopoDS::Face(s[0]), bf, i[0], i[1], i[2], i[3], i[4], i[5], a[0], a[1], a[2], a[3]));
    return changedInPlace(f) ? Names{bf} : Names{s[0], bf};
  });
}

/// A free edge with the curves of `e` between two parameters, with a vertex of its own at each end or a given one.
static TopoDS_Edge part(const TopoDS_Edge &e, double f, double l, const TopoDS_Vertex &vf, const TopoDS_Vertex &vl) {
  BRep_Builder B;
  TopoDS_Edge r = TopoDS::Edge(e.EmptyCopied());
  r.Orientation(TopAbs_FORWARD);
  B.Add(r, vf.Oriented(TopAbs_FORWARD));
  B.Add(r, vl.Oriented(TopAbs_REVERSED));
  B.Range(r, f, l);
  return r;
}

int main(int argc, char **argv) {
  if (argc > 1) every = std::atoi(argv[1]);
  out.begin("offset3d_tool");
  BRep_Builder B;
  for (const Body &b : allBodies()) {
    IMap faces, edges;
    TopExp::MapShapes(b.s, TopAbs_FACE, faces);
    TopExp::MapShapes(b.s, TopAbs_EDGE, edges);
    NCollection_IndexedDataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> ef;
    TopExp::MapShapesAndAncestors(b.s, TopAbs_EDGE, TopAbs_FACE, ef);

    run("bounds", b.name, {b.s}, {}, {}, [&](const Names &s, std::vector<double> &v) {
      BRepOffset_Analyse an(s[0], 0.01);
      IMap fs;
      TopExp::MapShapes(s[0], TopAbs_FACE, fs);
      for (int i = 1; i <= fs.Extent(); ++i) {
        bool u, v1, v2;
        BRepOffset_Tool::CheckBounds(TopoDS::Face(fs(i)), an, u, v1, v2);
        v.insert(v.end(), {double(u), double(v1), double(v2)});
      }
      return Names{};
    });
    for (int bound = 0; bound < 2; ++bound)
      run("deboucle", b.name, {b.s}, {}, {bound}, [&](const Names &s, std::vector<double> &) {
        NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> m;
        for (TopExp_Explorer x(s[0], TopAbs_EDGE); bound && x.More(); x.Next()) m.Add(x.Current());
        TopoDS_Shape r = BRepOffset_Tool::Deboucle3D(s[0], m);
        return r.IsNull() ? Names{} : Names{r};
      });

    double d = rng.uniform(0.2, 1.5) * (rng.next() % 2 ? 1 : -1);
    for (int i = 1; i <= faces.Extent(); ++i) {
      TopoDS_Face f = TopoDS::Face(faces(i));
      std::string name = b.name + " " + std::to_string(i);
      enlarge(name, f);
      enlarge(name, f);
      TopoDS_Face of;
      try { of = offsetFace(f, d); enlarge(name + " offset", of); enlarge(name + " offset", of); } catch (const Standard_Failure &) { }
      run("wires", name, {f}, {}, {}, [&](const Names &s, std::vector<double> &v) {
        Index ix(s[0]);
        for (TopExp_Explorer x(s[0], TopAbs_WIRE); x.More(); x.Next()) {
          NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher> n1, n2;
          NCollection_DataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> mev;
          BRepOffset_Tool::BuildNeighbour(TopoDS::Wire(x.Current()), TopoDS::Face(s[0]), n1, n2);
          BRepOffset_Tool::MapVertexEdges(x.Current(), mev);
          for (int k = 1; k <= ix.m.Extent(); ++k) {
            const TopoDS_Shape &y = ix.m(k);
            v.push_back(n1.IsBound(y) ? ix.of(n1(y)) : -9);
            v.push_back(n2.IsBound(y) ? ix.of(n2(y)) : -9);
            if (mev.IsBound(y))
              for (List::Iterator it(mev(y)); it.More(); it.Next()) v.push_back(ix.of(it.Value()));
          }
        }
        return Names{};
      });

      // The larger face, with its edges to be made again beside the offset neighbours.
      if (i <= 4 && !changedInPlace(f)) {
        Names args = {f};
        std::vector<int> which;
        IMap es;
        TopExp::MapShapes(f, TopAbs_EDGE, es);
        for (int k = 1; k <= es.Extent(); ++k) {
          if (!ef.Contains(es(k)) || BRep_Tool::Degenerated(TopoDS::Edge(es(k)))) continue;
          const List &lf = ef.FindFromKey(es(k));
          if (lf.Extent() != 2 || rng.next() % 4 == 0) continue;
          const TopoDS_Shape &g = lf.First().IsSame(f) ? lf.Last() : lf.First();
          try { args.push_back(offsetFace(TopoDS::Face(g), d)); which.push_back(k); } catch (const Standard_Failure &) { }
        }
        for (int side = 0; side < 2; ++side) {
          std::vector<int> par = which;
          par.push_back(side);
          run("extentface", name, args, {}, par, [&](const Names &s, std::vector<double> &) {
            NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher> con, build;
            IMap e2;
            TopExp::MapShapes(s[0], TopAbs_EDGE, e2);
            for (size_t k = 0; k < which.size(); ++k) build.Bind(e2(which[k]), s[k + 1]);
            TopoDS_Face nf;
            BRepOffset_Tool::ExtentFace(TopoDS::Face(s[0]), con, build, side ? TopAbs_OUT : TopAbs_IN, 1e-6, nf);
            Names r = {s[0], nf};
            for (int k = 1; k <= e2.Extent(); ++k)
              if (con.IsBound(e2(k))) r.push_back(con(e2(k)));
            return r;
          });
        }
      }
    }

    BRepOffset_Analyse an(b.s, 0.01);
    NCollection_DataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> sections;  // of a face: the edges that Inter3D made
    NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher> large;
    auto larger = [&](const TopoDS_Face &f) {
      if (!large.IsBound(f)) {
        bool u, v1, v2;
        TopoDS_Face of = offsetFace(f, d), nf;
        BRepOffset_Tool::CheckBounds(f, an, u, v1, v2);
        BRepOffset_Tool::EnLargeFace(of, nf, true, true, u, v1, v2);
        large.Bind(f, nf);
      }
      return TopoDS::Face(large(f));
    };
    for (int i = 1; i <= ef.Extent(); ++i) {
      const TopoDS_Edge e = TopoDS::Edge(ef.FindKey(i));
      const List &lf = ef(i);
      if (lf.Extent() != 2 || BRep_Tool::Degenerated(e)) continue;
      TopoDS_Face f1 = TopoDS::Face(lf.First()), f2 = TopoDS::Face(lf.Last()), n1, n2;
      std::string name = b.name + " edge " + std::to_string(i);
      List common, vertices;
      run("project", name, {f1, f2, e}, {}, {int(rng.next() % 2)}, [&](const Names &s, std::vector<double> &v) {
        List l1, l2, es;
        es.Append(s[2]);
        v.push_back(BRepOffset_Tool::TryProject(TopoDS::Face(s[0]), TopoDS::Face(s[1]), es, l1, l2, TopAbs_IN, 1e-5));
        return listed(s, l1, l2);
      });
      try { n1 = larger(f1); n2 = larger(f2); } catch (const Standard_Failure &) { continue; }
      int side = d > 0 ? 1 : 0;
      for (int with = 1; with >= 0; --with)
        run("inter3d", name, with ? Names{n1, n2, e, f1, f2} : Names{n1, n2}, {}, {side, with}, [&](const Names &s, std::vector<double> &) {
          List l1, l2;
          TopoDS_Edge ne;
          TopoDS_Face nf;
          BRepOffset_Tool::Inter3D(TopoDS::Face(s[0]), TopoDS::Face(s[1]), l1, l2, side ? TopAbs_OUT : TopAbs_IN, with ? TopoDS::Edge(s[2]) : ne,
                                   with ? TopoDS::Face(s[3]) : nf, with ? TopoDS::Face(s[4]) : nf);
          return listed({s[0], s[1]}, l1, l2);
        });
      run("pipeinter", name, {offsetFace(f1, d), offsetFace(f2, d)}, {}, {side}, [&](const Names &s, std::vector<double> &) {
        List l1, l2;
        BRepOffset_Tool::PipeInter(TopoDS::Face(s[0]), TopoDS::Face(s[1]), l1, l2, side ? TopAbs_OUT : TopAbs_IN);
        return listed(s, l1, l2);
      });
      run("interorextent", name, {offsetFace(f1, d), offsetFace(f2, d)}, {}, {side}, [&](const Names &s, std::vector<double> &) {
        List l1, l2;
        BRepOffset_Tool::InterOrExtent(TopoDS::Face(s[0]), TopoDS::Face(s[1]), l1, l2, side ? TopAbs_OUT : TopAbs_IN);
        return listed(s, l1, l2);
      });
      List l1, l2;
      try { BRepOffset_Tool::Inter3D(n1, n2, l1, l2, side ? TopAbs_OUT : TopAbs_IN, e, f1, f2); } catch (const Standard_Failure &) { continue; }
      if (!sections.IsBound(f1)) sections.Bind(f1, List());
      if (!sections.IsBound(f2)) sections.Bind(f2, List());
      for (List::Iterator it(l1); it.More(); it.Next()) sections(f1).Append(it.Value());
      for (List::Iterator it(l2); it.More(); it.Next()) sections(f2).Append(it.Value());

      // A section edge in two parts, and the two in one again.
      for (List::Iterator it(l1); it.More(); it.Next()) {
        TopoDS_Edge s = TopoDS::Edge(it.Value());
        double pf, pl;
        occ::handle<Geom_Curve> c = BRep_Tool::Curve(s, pf, pl);
        if (c.IsNull() || pl - pf < 1e-3) continue;
        double m = pf + (pl - pf) * rng.uniform(0.3, 0.7);
        TopoDS_Vertex v1 = BRepBuilderAPI_MakeVertex(c->Value(pf)), v2 = BRepBuilderAPI_MakeVertex(c->Value(m)), v3 = BRepBuilderAPI_MakeVertex(c->Value(pl));
        TopoDS_Edge e1 = part(s, pf, m, v1, v2), e2 = part(s, m, pl, v2, v3);
        int kind = int(rng.next() % 3);
        if (kind == 1) {  // a curve of its own, of the same kind
          occ::handle<Geom_Curve> c2 = occ::down_cast<Geom_Curve>(c->Copy());
          B.UpdateEdge(e2, c2, 1e-7);
          B.Range(e2, m, pl, true);
        } else if (kind == 2 && !c->IsPeriodic()) {  // B-splines
          occ::handle<Geom_BSplineCurve> b1 = GeomConvert::CurveToBSplineCurve(new Geom_TrimmedCurve(c, pf, m)), b2 = GeomConvert::CurveToBSplineCurve(new Geom_TrimmedCurve(c, m, pl));
          B.UpdateEdge(e1, b1, 1e-7);
          B.UpdateEdge(e2, b2, 1e-7);
        }
        bool after = rng.next() % 4 != 0;
        run("glue", name, {n1, n2, e1, e2, v1, v3}, {1e-7}, {after}, [&](const Names &s, std::vector<double> &) {
          TopoDS_Edge r = Glue(TopoDS::Edge(s[2]), TopoDS::Edge(s[3]), TopoDS::Vertex(s[4]), TopoDS::Vertex(s[5]), after, TopoDS::Face(s[0]), true, TopoDS::Face(s[1]), true, 1e-7);
          return r.IsNull() ? Names{} : Names{r, s[0], s[1]};
        });
      }
    }
    for (int i = 1; i <= faces.Extent(); ++i) {
      const TopoDS_Shape &f = faces(i);
      if (!sections.IsBound(f)) continue;
      const List &l = sections(f);
      std::string name = b.name + " " + std::to_string(i);
      std::vector<TopoDS_Shape> es;
      for (List::Iterator it(l); it.More(); it.Next()) es.push_back(it.Value());
      for (size_t k = 0; k < es.size() && k < 6; ++k)
        run("inter2d", name, {large(f), es[k], es[(k + 1) % es.size()]}, {}, {}, [&](const Names &s, std::vector<double> &) {
          List lv;
          BRepOffset_Tool::Inter2d(TopoDS::Face(s[0]), TopoDS::Edge(s[1]), TopoDS::Edge(s[2]), lv, 1e-6);
          return listed(s, lv, List());
        });
      for (size_t k = 0; k < es.size() && k < 4; ++k)
        run("select", name, {f, es[k], compound(l)}, {}, {}, [&](const Names &s, std::vector<double> &) {
          List li;
          for (TopoDS_Iterator it(s[2]); it.More(); it.Next()) li.Append(it.Value());
          SelectEdge(TopoDS::Face(s[0]), TopoDS::Face(s[0]), TopoDS::Edge(s[1]), li);
          return Names{li.First()};
        });
      IMap own;
      TopExp::MapShapes(f, TopAbs_EDGE, own);
      for (int k = 1; k <= own.Extent() && k < 6; ++k) {
        run("extentedge", name, {f, large(f), own(k)}, {}, {}, [&](const Names &s, std::vector<double> &) {
          TopoDS_Edge ne;
          ExtentEdge(TopoDS::Face(s[0]), TopoDS::Face(s[0]), TopoDS::Edge(s[2]), ne);
          return Names{ne, s[0]};
        });
        TopoDS_Vertex v = TopExp::FirstVertex(TopoDS::Edge(own(k)), true);
        if (!v.IsNull() && !BRep_Tool::Degenerated(TopoDS::Edge(own(k))) && !es.empty())
          for (int o = 0; o < 3; ++o)
            run("vertexonedge", name, {v.Oriented(o == 0 ? TopAbs_FORWARD : o == 1 ? TopAbs_REVERSED : TopAbs_INTERNAL), es[k % es.size()], own(k)}, {}, {}, [&](const Names &s, std::vector<double> &r) {
              TopoDS_Vertex x = TopoDS::Vertex(s[0]);
              r.push_back(ProjectVertexOnEdge(x, TopoDS::Edge(s[1]), 1e-6));
              r.push_back(TryParameter(TopoDS::Edge(s[2]), x, TopoDS::Edge(s[2]), 1e-6));
              return s;
            });
      }
    }
  }
  out.end();
}
