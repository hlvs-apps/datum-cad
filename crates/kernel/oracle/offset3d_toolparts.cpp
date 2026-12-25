// The functions of BRepOffset_Tool that offset3d_tool.cpp reaches only through others, or not at all.
//   oracle/bin/offset3d_toolparts [take every n-th case]
#include "offset3d_calls.hxx"
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepOffset_Tool.cxx>

static TopoDS_Wire wireOf(const std::vector<TopoDS_Shape> &es) {
  TopoDS_Wire w;
  BRep_Builder().MakeWire(w);
  for (auto &e : es) BRep_Builder().Add(w, e);
  return w;
}

int main(int argc, char **argv) {
  if (argc > 1) every = std::atoi(argv[1]);
  out.begin("offset3d_toolparts");
  BRep_Builder B;
  for (const Body &b : allBodies()) {
    IMap faces, edges;
    TopExp::MapShapes(b.s, TopAbs_FACE, faces);
    TopExp::MapShapes(b.s, TopAbs_EDGE, edges);
    NCollection_IndexedDataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> ef, ve;
    TopExp::MapShapesAndAncestors(b.s, TopAbs_EDGE, TopAbs_FACE, ef);
    TopExp::MapShapesAndAncestors(b.s, TopAbs_VERTEX, TopAbs_EDGE, ve);
    double d = rng.uniform(0.2, 1.5) * (rng.next() % 3 ? 1 : -1);

    for (int i = 1; i <= faces.Extent(); ++i) {
      TopoDS_Face f = TopoDS::Face(faces(i));
      std::string name = b.name + " " + std::to_string(i);
      for (int k = 0; k < 4; ++k) {
        TopoDS_Face g = TopoDS::Face(faces(1 + int(rng.next() % faces.Extent())));
        double tol = k % 2 ? 1e-8 : rng.uniform(0.01, 3);
        run("pair", name, {rng.next() % 4 ? f : TopoDS::Face(f.Reversed()), g}, {tol}, {}, [&](const Names &s, std::vector<double> &v) {
          v.push_back(BRepOffset_Tool::CheckPlanesNormals(TopoDS::Face(s[0]), TopoDS::Face(s[1]), tol));
          List le, lv;
          v.push_back(BRepOffset_Tool::FindCommonShapes(TopoDS::Face(s[0]), TopoDS::Face(s[1]), le, lv));
          return Names{compound(le), compound(lv)};
        });
      }
      run("faceuv", name, {f}, {}, {}, [&](const Names &s, std::vector<double> &v) {
        double a[8];
        FindPeriod(TopoDS::Face(s[0]), a[0], a[1], a[2], a[3]);
        CompactUVBounds(TopoDS::Face(s[0]), a[4], a[5], a[6], a[7]);
        v.assign(a, a + 8);
        return Names{};
      });
      // Vertices and edges that do not fit any more.
      TopoDS_Face moved = TopoDS::Face(BRepBuilderAPI_Copy(f).Shape());
      for (TopExp_Explorer x(moved, TopAbs_VERTEX); x.More(); x.Next()) {
        gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(x.Current()));
        double e = rng.next() % 2 ? 1e-3 : 1e-6;
        B.UpdateVertex(TopoDS::Vertex(x.Current()), gp_Pnt(p.X() + rng.uniform(-e, e), p.Y() + rng.uniform(-e, e), p.Z()), 1e-7);
      }
      run("vertextol", name, {moved}, {}, {}, [&](const Names &s, std::vector<double> &) {
        UpdateVertexTolerances(TopoDS::Face(s[0]));
        return s;
      });
    }

    for (int i = 1; i <= ef.Extent(); ++i) {
      const TopoDS_Edge e = TopoDS::Edge(ef.FindKey(i));
      const List &lf = ef(i);
      std::string name = b.name + " edge " + std::to_string(i);
      if (BRep_Tool::Degenerated(e)) continue;
      TopoDS_Face f1 = TopoDS::Face(lf.First()), f2 = TopoDS::Face(lf.Last());
      run("curve", name, {f1, f2, e}, {}, {}, [&](const Names &s, std::vector<double> &v) {
        double f, l, tol = 0;
        occ::handle<Geom_Curve> c = BRep_Tool::Curve(TopoDS::Edge(s[2]), f, l);
        c = new Geom_TrimmedCurve(c, f, l);
        v.push_back(BRepOffset_Tool::Gabarit(c));
        v.push_back(ToSmall(c));
        v.push_back(ToSmall(new Geom_TrimmedCurve(c, f, f + 1e-7)));
        for (int k = 0; k < 2; ++k) {
          occ::handle<Geom_Surface> x = BRep_Tool::Surface(TopoDS::Face(s[k]));
          v.push_back(IsOnSurface(c, x, 1e-5, tol));
          v.push_back(tol);
          c = occ::down_cast<Geom_Curve>(c->Translated(gp_Vec(1e-6, 2e-5, 0)));
        }
        return Names{};
      });
      run("reconstruct", name, {f1, f2, e}, {}, {}, [&](const Names &s, std::vector<double> &) {
        ReconstructPCurves(TopoDS::Edge(s[2]));
        return s;
      });
      if (lf.Extent() == 2)
        for (int side = 0; side < 2; ++side) {
          TopoDS_Face o1, o2;
          try { o1 = offsetFace(f1, d); o2 = offsetFace(f2, d); } catch (const Standard_Failure &) { break; }
          if (BRepAdaptor_Surface(o1).GetType() != GeomAbs_Plane || BRepAdaptor_Surface(o2).GetType() != GeomAbs_Plane) break;
          run("planes", name, {o1, o2}, {}, {side}, [&](const Names &s, std::vector<double> &) {
            List l1, l2;
            PerformPlanes(TopoDS::Face(s[0]), TopoDS::Face(s[1]), side ? TopAbs_OUT : TopAbs_IN, l1, l2);
            return Names{s[0], s[1], compound(l1), compound(l2)};
          });
        }
    }

    // Two edges at one vertex, as wires of one or two edges.
    for (int i = 1; i <= ve.Extent(); ++i) {
      std::vector<TopoDS_Shape> es;
      for (List::Iterator it(ve(i)); it.More(); it.Next())
        if (!BRep_Tool::Degenerated(TopoDS::Edge(it.Value()))) es.push_back(it.Value());
      if (es.size() < 2) continue;
      std::string name = b.name + " vertex " + std::to_string(i);
      const TopoDS_Shape &e1 = es[0], &e2 = es[1 + rng.next() % (es.size() - 1)], &e3 = edges(1 + int(rng.next() % edges.Extent()));
      if (e1.IsSame(e2)) continue;
      run("edges", name, {e1, e2, wireOf({e1}), wireOf({e2}), wireOf({e3}), wireOf({e3, e1})}, {}, {}, [&](const Names &s, std::vector<double> &v) {
        const TopoDS_Edge &a = TopoDS::Edge(s[0]), &c = TopoDS::Edge(s[1]);
        v.push_back(AreClosed(a, c));
        for (int p = 2; p < 5; ++p) v.push_back(AreConnex(TopoDS::Wire(s[p]), TopoDS::Wire(s[3])));
        for (int k = 0; k < 4; ++k) {
          double angle = 0;
          v.push_back(BSplineEdges(a, c, k / 2, k % 2, angle));
          v.push_back(angle);
        }
        // Without two B-splines the angle is not set.
        if (v[4] != 0) {
          v.push_back(AngleWireEdge(TopoDS::Wire(s[2]), c));
          v.push_back(AngleWireEdge(TopoDS::Wire(s[2]), TopoDS::Edge(s[1].Reversed())));
        }
        return Names{};
      });
    }

    // Section edges on offset faces: new ones that lie outside their face turn round.
    std::vector<TopoDS_Face> of(faces.Extent());
    try { for (int i = 1; i <= faces.Extent(); ++i) of[i - 1] = offsetFace(TopoDS::Face(faces(i)), d); } catch (const Standard_Failure &) { continue; }
    std::vector<List> sections(faces.Extent());
    for (int i = 1; i <= ef.Extent(); ++i) {
      const List &lf = ef(i);
      if (lf.Extent() != 2) continue;
      int i1 = faces.FindIndex(lf.First()), i2 = faces.FindIndex(lf.Last());
      if (i1 == i2) continue;
      List l1, l2;
      try { BRepOffset_Tool::PipeInter(of[i1 - 1], of[i2 - 1], l1, l2, TopAbs_IN); } catch (const Standard_Failure &) { continue; }
      sections[i1 - 1].Append(l1);
      sections[i2 - 1].Append(l2);
    }
    Names args = {b.s};
    for (auto &f : of) args.push_back(f);
    for (auto &l : sections) args.push_back(compound(l));
    for (double offset : {d, -d})
      run("orient", b.name, args, {offset}, {}, [&](const Names &s, std::vector<double> &) {
        size_t n = (s.size() - 1) / 2;
        IMap fs, news;
        TopExp::MapShapes(s[0], TopAbs_FACE, fs);
        occ::handle<BRepAlgo_AsDes> as = new BRepAlgo_AsDes;
        BRepAlgo_Image image;
        int k = 0;
        for (size_t i = 0; i < n; ++i) {
          image.Bind(fs(int(i) + 1), s[1 + i]);
          for (TopoDS_Iterator it(s[1 + n + i]); it.More(); it.Next()) {
            as->Add(s[1 + i], it.Value());
            if (k++ % 4 != 3) news.Add(it.Value());
          }
        }
        BRepOffset_Tool::CorrectOrientation(s[0], news, as, image, offset);
        Names r;
        for (size_t i = 0; i < n; ++i)
          r.push_back(as->HasDescendant(s[1 + i]) ? compound(as->Descendant(s[1 + i])) : compound(List()));
        return r;
      });
  }
  out.end();
}
