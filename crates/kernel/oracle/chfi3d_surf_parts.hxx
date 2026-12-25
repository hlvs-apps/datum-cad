// The functions below the fillets one by one, for chfi3d_surf.cpp. Each part is an array of calls, in the order of
// `PARTS` in the test.
#pragma once
#include <Geom2d_Circle.hxx>

/// A line, a circle or an edge of the face laid over its restrictions, and the pieces that lie inside.
static void hatchings(L &l, const Body &b, oracle::Rng &rng) {
  IMap fs;
  TopExp::MapShapes(b.s, TopAbs_FACE, fs);
  for (int i = 1; i <= std::min(fs.Extent(), 12); ++i) {
    HAS s = new BRepAdaptor_Surface(TopoDS::Face(fs(i)));
    HTT t = new BRepTopAdaptor_TopolTool(s);
    double u1 = s->FirstUParameter(), u2 = s->LastUParameter(), v1 = s->FirstVParameter(), v2 = s->LastVParameter();
    if (!(std::abs(u1) + std::abs(u2) + std::abs(v1) + std::abs(v2) < 1e4)) continue;
    std::vector<Curve2> cs;
    std::vector<std::vector<double>> in;
    for (int k = 0; k < 9; ++k) {
      double u = rng.uniform(u1, u2), v = rng.uniform(v1, v2), a = rng.uniform(0, 6.28);
      if (k == 0) { u = u1; v = v1; a = 0; }                       // along a bound
      if (k == 1) { u = u1; v = v1; a = std::atan2(v2 - v1, u2 - u1); } // through two corners
      if (k == 2) a = M_PI / 2;
      if (k == 3) a = 0;
      if (k >= 6) { // a circle in the middle, over the border, and round the face
        double r = std::min(u2 - u1, v2 - v1) * (k == 6 ? 0.3 : k == 7 ? 0.55 : 3);
        in.push_back({u, v, a, r});
        cs.push_back(new Geom2d_Circle(gp_Ax2d(gp_Pnt2d(u, v), gp_Dir2d(std::cos(a), std::sin(a))), r));
      } else {
        in.push_back({u, v, a});
        cs.push_back(new Geom2d_Line(gp_Pnt2d(u, v), gp_Dir2d(std::cos(a), std::sin(a))));
      }
    }
    for (size_t k = 0; k < cs.size(); ++k)
      for (int sorted = 0; sorted < 2; ++sorted) {
        L c;
        c.i(i).raw(oracle::arr(in[k])).i(sorted);
        c.t([&](L &o) {
          double pitol = Precision::PIntersection();
          Geom2dHatch_Intersector inter(pitol, pitol);
          Geom2dHatch_Hatcher H(inter, 1.e-5, 1.e-4);
          for (t->Init(); t->More(); t->Next()) {
            HAC bc = occ::down_cast<BRepAdaptor_Curve2d>(t->Value());
            H.AddElement(*bc, bc->Edge().Orientation());
          }
          Geom2dAdaptor_Curve ll(cs[k]);
          int ih = H.Trim(ll);
          H.ComputeDomains(ih);
          o.i(H.IsDone(ih));
          if (!H.IsDone(ih)) return;
          int nb = H.NbDomains(ih);
          o.i(nb);
          if (nb == 0) return;
          NCollection_Array1<int> ind(1, nb);
          for (int j = 1; j <= nb; ++j) ind(j) = j;
          double period = sorted && ll.IsPeriodic() ? ll.Period() : 0;
          if (sorted) o.i(Tri(H, ih, ind, 0., period, pitol, nb)).i(nb);
          for (int j = 1; j <= nb; ++j) {
            const HatchGen_Domain &d = H.Domain(ih, ind(j));
            o.i(ind(j)).i(d.HasFirstPoint()).i(d.HasSecondPoint());
            for (int e = 0; e < 2; ++e) {
              if (!(e ? d.HasSecondPoint() : d.HasFirstPoint())) continue;
              const HatchGen_PointOnHatching &p = e ? d.SecondPoint() : d.FirstPoint();
              o.n(p.Parameter()).i(p.Position()).i(p.StateBefore()).i(p.StateAfter()).i(p.NbPoints());
              for (int q = 1; q <= p.NbPoints(); ++q) {
                const HatchGen_PointOnElement &pe = p.Point(q);
                o.i(pe.Index()).n(pe.Parameter()).i(pe.Position()).i(pe.IntersectionType()).i(pe.StateBefore()).i(pe.StateAfter());
              }
            }
            double f, la;
            bool over = AdjustParam(d, f, la, 0., period, pitol);
            o.n(f).n(la).i(over);
          }
        });
        l.raw(c.str());
      }
  }
}

/// Where a pcurve meets a restriction, from a good and from a bad guess.
static void params(L &l, const Body &b, oracle::Rng &rng) {
  IMap es, fs;
  TopExp::MapShapes(b.s, TopAbs_EDGE, es);
  TopExp::MapShapes(b.s, TopAbs_FACE, fs);
  for (int i = 1; i <= std::min(fs.Extent(), 8); ++i) {
    TopoDS_Face F = TopoDS::Face(fs(i).Oriented(TopAbs_FORWARD));
    IMap fe;
    TopExp::MapShapes(F, TopAbs_EDGE, fe);
    for (int j = 1; j <= std::min(fe.Extent(), 5); ++j) {
      TopoDS_Edge E = TopoDS::Edge(fe(j));
      BRepAdaptor_Curve2d c(E, F);
      for (int k = 0; k < 5; ++k) {
        double w = c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * rng.uniform(-0.1, 1.1), a = rng.uniform(0, 6.28), x = rng.uniform(-2, 2);
        double off = k == 4 ? 0.01 : 0, dw = k == 1 ? 1e-3 : k == 2 ? 0.5 : 0, dt = k == 3 ? 0.4 : k == 2 ? -0.2 : 0, len = k == 4 ? 0.5 : 4;
        L r;
        r.i(i).i(es.FindIndex(E)).raw(oracle::arr({w, a, x, off, dw, dt, len}));
        r.t([&](L &o) {
          gp_Pnt2d p = c.Value(w);
          gp_Dir2d d(std::cos(a), std::sin(a));
          p.Translate(gp_Vec2d(-d.Y(), d.X()) * off - gp_Vec2d(d) * x);
          Curve2 g = new Geom2d_TrimmedCurve(new Geom2d_Line(p, d), x - len, x + len);
          double parc = -1, ptg = -2;
          CompParam(c, g, parc, ptg, w + dw, x + dt);
          o.n(parc).n(ptg);
        });
        l.raw(r.str());
      }
    }
  }
}

/// How far an edge is from a vertex, and the section where a fillet shrinks to a vertex.
static void vertices(L &l, const Body &b, const Index &ix) {
  IMap es, vs;
  TopExp::MapShapes(b.s, TopAbs_EDGE, es);
  TopExp::MapShapes(b.s, TopAbs_VERTEX, vs);
  ChFiDS_Map VE, EF;
  VE.Fill(b.s, TopAbs_VERTEX, TopAbs_EDGE);
  EF.Fill(b.s, TopAbs_EDGE, TopAbs_FACE);
  L near, conn;
  for (int j = 1; j <= vs.Extent(); ++j) conn.i(nbedconnex(VE(vs(j))));
  for (int i = 1; i <= es.Extent(); ++i)
    for (int j = 1; j <= vs.Extent(); ++j) {
      ChFiDS_CommonPoint cp;
      cp.SetArc(1e-5, TopoDS::Edge(es(i)), 0, TopAbs_FORWARD);
      L o;
      o.i(IsObst(cp, TopoDS::Vertex(vs(j)), VE));
      for (int p = 0; p < 3; ++p) {
        NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> done;
        o.i(IsVois(TopoDS::Edge(es(i)), TopoDS::Vertex(vs(j)), VE, done, 0, p));
      }
      near.raw(o.str());
    }
  l.raw(conn.str()).raw(near.str());
  for (int i = 1; i <= es.Extent(); ++i)
    l.t([&](L &o) {
      TopoDS_Edge E = TopoDS::Edge(es(i));
      TopoDS_Face F1, F2;
      ChFi3d_conexfaces(E, F1, F2, EF);
      if (F1.IsNull() || F2.IsNull()) return;
      for (auto v : {TopExp::FirstVertex(E), TopExp::LastVertex(E)}) {
        if (v.IsNull()) continue;
        Blend_Point bp;
        bool r = CompBlendPoint(v, E, 3.5, F1, F2, bp);
        o.i(r);
        if (!r) continue;
        double u1, v1, u2, v2;
        bp.ParametersOnS1(u1, v1);
        bp.ParametersOnS2(u2, v2);
        o.p(bp.PointOnS1()).p(bp.PointOnS2()).n(bp.Parameter()).n(u1).n(v1).n(u2).n(v2);
      }
    });
}

/// The spine at the ends of the fillets: an end of one contour, of two and of three. Then the surfaces along each edge at
/// their ends: the parameter on the spine, and the cut.
static void ends(L &l, const Body &b, const Index &ix) {
  IMap es, vs;
  TopExp::MapShapes(b.s, TopAbs_EDGE, es);
  TopExp::MapShapes(b.s, TopAbs_VERTEX, vs);
  ChFiDS_Map VE;
  VE.Fill(b.s, TopAbs_VERTEX, TopAbs_EDGE);
  for (int j = 1; j <= std::min(vs.Extent(), 12); ++j)
    for (int kind = 0; kind < 2; ++kind) {
      L c;
      c.i(j).i(kind);
      TopoDS_Vertex V = TopoDS::Vertex(vs(j));
      for (int n = 1; n <= 3; ++n)
        c.t([&](L &o) {
          Fil f(b.s, ChFi3d_Rational, 1.e-2);
          for (List::Iterator it(VE(V)); it.More(); it.Next()) {
            TopoDS_Edge E = TopoDS::Edge(it.Value());
            if (!BRep_Tool::Degenerated(E) && f.Contains(E) == 0) radii(f, E, kind, 0.7);
          }
          NCollection_List<HStripe> ls;
          for (NCollection_List<HStripe>::Iterator it(f.myListStripe); it.More(); it.Next()) {
            const HSp &sp = it.Value()->Spine();
            if (sp->FirstVertex().IsSame(V)) ls.Append(it.Value());
            if (sp->LastVertex().IsSame(V)) ls.Append(it.Value());
          }
          o.i(ls.Extent());
          if (ls.IsEmpty()) return;
          if (n == 1) f.ExtentOneCorner(V, ls.First());
          if (n == 2) f.ExtentTwoCorner(V, ls);
          if (n == 3) f.ExtentThreeCorner(V, ls);
          for (NCollection_List<HStripe>::Iterator it(f.myListStripe); it.More(); it.Next()) spine(o, it.Value()->Spine());
        });
      l.raw(c.str());
    }
}

static void cuts(L &l, const Body &b, const Index &ix) {
  IMap es;
  TopExp::MapShapes(b.s, TopAbs_EDGE, es);
  for (int i = 1; i <= std::min(es.Extent(), 10); ++i) {
    if (BRep_Tool::Degenerated(TopoDS::Edge(es(i)))) continue;
    L c;
    c.i(i);
    c.t([&](L &o) {
      Fil f(b.s, ChFi3d_Rational, 1.e-2);
      f.Add(0.6, TopoDS::Edge(es(i)));
      if (f.myListStripe.IsEmpty()) return;
      HStripe st = f.myListStripe.First();
      const HSp &sp = st->Spine();
      TopOpeBRepDS_DataStructure &ds = f.myDS->ChangeDS();
      f.PerformSetOfKPart(st, false);
      int n = st->SetOfSurfData()->Length();
      o.i(n);
      for (int k = 1; k <= std::min(n, 3); ++k) {
        HSD sd = st->SetOfSurfData()->Value(k);
        for (int e = 1; e <= std::min(sp->NbEdges(), 3); ++e) {
          double len = sp->LastParameter(e) - sp->FirstParameter(e);
          HAS s1, s2;
          f.ConexFaces(sp, e, s1, s2);
          for (double x : {-0.7, 0., 0.4, 1., 1.6})
            for (int flags = 0; flags < 4; ++flags)
              o.t([&](L &q) {
                bool ok = false;
                double r = ParamOnSpine(ds, x * len, sd, sp, e, flags & 1, flags & 2, 1.e-4, ok);
                q.n(r).i(ok);
              });
          for (int first = 0; first < 2; ++first) {
            int v = -5;
            bool r = YaUnVoisin(sp, e, v, first);
            o.i(r).i(r ? v : -5);
            for (int cntl = -1; cntl < 3; ++cntl)
              o.t([&](L &q) {
                HSD d = CpSD(ds, sd);
                if (cntl < 0) q.n(ResetProl(ds, d, sp, e, first));
                else f.Trunc(d, sp, s1, s2, e, first, cntl);
                data(q, ix, ds, d);
              });
          }
        }
      }
    });
    l.raw(c.str());
  }
}

/// A surface given by its poles between the two faces of an edge, as the filling of a corner gives it.
static void fillings(L &l, const Body &b, const Index &ix) {
  IMap es;
  TopExp::MapShapes(b.s, TopAbs_EDGE, es);
  int count = 0;
  for (int i = 1; i <= es.Extent() && count < 6; ++i) {
    if (BRep_Tool::Degenerated(TopoDS::Edge(es(i)))) continue;
    for (int flags = 0; flags < 6; ++flags) {
      L c;
      c.i(i).i(flags);
      c.t([&](L &o) {
        Fil f(b.s, ChFi3d_Rational, 1.e-2);
        f.Add(0.6, TopoDS::Edge(es(i)));
        if (f.myListStripe.IsEmpty()) return;
        HStripe st = f.myListStripe.First();
        f.PerformSetOfSurf(st, false);
        TopOpeBRepDS_DataStructure &ds = f.myDS->ChangeDS();
        if (st->SetOfSurfData()->IsEmpty()) return;
        HSD sd = st->SetOfSurfData()->Value(1);
        auto bs = occ::down_cast<Geom_BSplineSurface>(ds.Surface(sd->Surf()).Surface());
        if (bs.IsNull()) return;
        ++count;
        occ::handle<Geom_BSplineSurface> sc = occ::down_cast<Geom_BSplineSurface>(bs->Copy());
        sc->ExchangeUV();
        HAS s1 = new BRepAdaptor_Surface(TopoDS::Face(ds.Shape(sd->IndexOfS1())));
        HAS s2 = new BRepAdaptor_Surface(TopoDS::Face(ds.Shape(sd->IndexOfS2())));
        Curve2 p1 = sd->InterferenceOnS1().PCurveOnFace(), p2 = sd->InterferenceOnS2().PCurveOnFace();
        if (flags == 3) p1.Nullify();
        if (flags == 4) p2.Nullify();
        HSD r = new ChFiDS_SurfData();
        o.i(f.CompleteData(r, sc, s1, p1, s2, p2, flags & 1 ? TopAbs_FORWARD : TopAbs_REVERSED, flags & 2, flags & 1, flags & 2, flags & 4, flags == 5));
        data(o, ix, ds, r);
      });
      l.raw(c.str());
    }
  }
}

/// The radii of contours: what is given and what is read back, and the law on an edge.
static void contours(L &l, const Body &b, const Index &ix, oracle::Rng &rng) {
  IMap es;
  TopExp::MapShapes(b.s, TopAbs_EDGE, es);
  for (int n = 0; n < 6; ++n) {
    L c, in;
    std::vector<std::array<double, 4>> ops;
    for (int k = 0; k < 9; ++k) {
      std::array<double, 4> op = {std::floor(rng.uniform(0, 9)), 1 + std::floor(rng.uniform(0, es.Extent())), rng.uniform(0.2, 2), rng.uniform(0, 1)};
      if (k < 2) op[0] = k;
      ops.push_back(op);
      in.n(op[0]).n(op[1]).n(op[2]).n(op[3]);
    }
    c.raw(in.str());
    L o;
    Fil f(b.s, SHAPES[n % 3], 1.e-2);
    o.i(f.GetFilletShape());
    f.SetFilletShape(SHAPES[(n + 1) % 3]);
    o.i(f.GetFilletShape());
    for (auto &op : ops) {
      TopoDS_Edge E = TopoDS::Edge(es((int)op[1]));
      if (BRep_Tool::Degenerated(E)) continue;
      TopoDS_Vertex V = TopExp::FirstVertex(E);
      int ic = f.Contains(E);
      o.t([&](L &q) {
        switch ((int)op[0]) {
          case 0: f.Add(op[2], E); break;
          case 1: f.Add(E); break;
          case 2: if (ic) f.SetRadius(op[2], ic, V); break;
          case 3: if (ic) f.SetRadius(op[2], ic, E); break;
          case 4: if (ic) f.SetRadius(gp_XY(op[3], op[2]), ic, f.Value(ic)->Index(E)); break;
          case 5: if (ic) f.UnSet(ic, E); break;
          case 6: if (ic) f.UnSet(ic, V); break;
          case 7: if (ic && op[3] < .2) f.ResetContour(ic); break;
          default: if (ic && op[3] < .2) f.SetRadius(occ::handle<Law_Function>(), ic, 1); break;
        }
        q.i(1);
      });
      o.i(f.NbElements());
      for (int k = 1; k <= f.NbElements(); ++k) {
        o.i(f.IsConstant(k));
        o.t([&](L &q) { q.n(f.Radius(k)); });
        // For an edge of another contour OCCT reads in front of an array.
        if (f.Contains(E) != k) continue;
        o.t([&](L &q) { q.i(f.IsConstant(k, E)); });
        o.t([&](L &q) { q.n(f.Radius(k, E)); });
      }
      o.i(f.IsConstant(99)).n(f.Radius(99)).i(f.NbSurf(99)).i(f.Sect(99, 1).IsNull());
    }
    // The laws, once the spines are split.
    for (NCollection_List<HStripe>::Iterator it(f.myListStripe); it.More(); it.Next()) {
      HStripe st = it.Value();
      // OCCT reads the first radius of a contour without one.
      if (occ::down_cast<ChFiDS_FilSpine>(st->Spine())->parandrad.IsEmpty()) continue;
      int ic = 0;
      for (int k = 1; k <= es.Extent() && ic == 0; ++k)
        if (st->Spine()->Index(TopoDS::Edge(es(k)))) ic = f.Contains(TopoDS::Edge(es(k)));
      o.t([&](L &q) {
        f.PerformSetOfSurf(st, true);
        q.i(1);
      });
      for (int k = 1; k <= std::min(st->Spine()->NbEdges(), 3); ++k) {
        TopoDS_Edge E = st->Spine()->Edges(k);
        o.t([&](L &q) {
          double a = 0, z = 0;
          bool r = f.GetBounds(ic, E, a, z);
          q.i(r).n(a).n(z);
          occ::handle<Law_Function> law = f.GetLaw(ic, E);
          for (double t : {0., 0.3, 1.}) q.n(law->Value(a + (z - a) * t));
          occ::handle<Law_Constant> cst = new Law_Constant();
          cst->Set(1.25, a, z);
          f.SetLaw(ic, E, cst);
          q.n(f.GetLaw(ic, E)->Value(0.5 * (a + z)));
          q.n(MaxRad(occ::down_cast<ChFiDS_FilSpine>(st->Spine()), E));
        });
      }
    }
    c.raw(o.str());
    l.raw(c.str());
  }
}

/// Whole fillets, for what SetRegul writes on the edges of the result.
static void regularities(L &l, const Body &b) {
  IMap es;
  TopExp::MapShapes(b.s, TopAbs_EDGE, es);
  for (int i = 1; i <= std::min(es.Extent(), 8); ++i) {
    if (BRep_Tool::Degenerated(TopoDS::Edge(es(i)))) continue;
    L c;
    c.i(i);
    c.raw(o3::apart([&] {
      alarm(5);
      L q;
      q.t([&](L &o) {
        Fil f(b.s, ChFi3d_Rational, 1.e-2);
        f.Add(0.6, TopoDS::Edge(es(i)));
        f.Compute();
        o.i(f.IsDone());
        if (!f.IsDone()) return;
        o.i(f.myRegul.Extent());
        for (NCollection_List<ChFiDS_Regul>::Iterator it(f.myRegul); it.More(); it.Next())
          o.i(it.Value().Curve()).i(it.Value().S1()).i(it.Value().S2()).i(it.Value().IsSurface1()).i(it.Value().IsSurface2());
        IMap r;
        TopExp::MapShapes(f.Shape(), TopAbs_EDGE, r);
        o.i(r.Extent());
        for (int k = 1; k <= r.Extent(); ++k) o.i(BRep_Tool::MaxContinuity(TopoDS::Edge(r(k)))).n(BRep_Tool::Tolerance(TopoDS::Edge(r(k))));
        IMap v;
        TopExp::MapShapes(f.Shape(), TopAbs_VERTEX, v);
        for (int k = 1; k <= v.Extent(); ++k) o.p(BRep_Tool::Pnt(TopoDS::Vertex(v(k)))).n(BRep_Tool::Tolerance(TopoDS::Vertex(v(k))));
      });
      return q.s;
    }));
    l.raw(c.str());
  }
}

/// Lines of contacts whose ends are moved, and surfaces that shrink to a point.
static void lines(L &l, oracle::Rng &rng) {
  for (int n = 0; n < 40; ++n) {
    int nb = 3 + n % 9;
    std::vector<double> in;
    occ::handle<BRepBlend_Line> line = new BRepBlend_Line();
    double w = rng.uniform(-3, 3);
    for (int i = 0; i < nb; ++i) {
      w += rng.uniform(0.1, 1);
      double x[7];
      for (double &y : x) y = rng.uniform(-9, 9);
      Blend_Point p(gp_Pnt(x[0], x[1], x[2]), gp_Pnt(x[2], x[0], x[1]), w, x[3], x[4], x[5], x[6]);
      line->Append(p);
      in.push_back(w);
      in.insert(in.end(), x, x + 7);
    }
    double e[5];
    for (double &y : e) y = rng.uniform(line->Point(1).Parameter() - 1, line->Point(nb).Parameter() + 1);
    in.insert(in.end(), e, e + 5);
    BRepBlend_Extremity a(gp_Pnt(1, 2, 3), 4, 5, e[0], 1e-3), b(gp_Pnt(2, 2, 3), 4, 5, e[1], 1e-3), c(gp_Pnt(3, 2, 3), 4, 5, e[2], 1e-3), d(gp_Pnt(4, 2, 3), 4, 5, e[3], 1e-3);
    line->SetStartPoints(a, b);
    line->SetEndPoints(c, d);
    L o, r;
    o.i(SearchIndex(e[4], line));
    UpdateLine(line, n % 2);
    UpdateLine(line, n % 3);
    for (const BRepBlend_Extremity *x : {&line->StartPointOnFirst(), &line->StartPointOnSecond(), &line->EndPointOnFirst(), &line->EndPointOnSecond()}) {
      double u, v;
      x->Parameters(u, v);
      o.p(x->Value()).n(u).n(v).n(x->ParameterOnGuide()).n(x->Tolerance());
    }
    r.raw(oracle::arr(in)).raw(o.str());
    l.raw(r.str());
  }
}

static void shrunk(L &l, const Body &b, const Index &ix, oracle::Rng &rng) {
  for (int n = 0; n < 25; ++n) {
    // Two rows of poles that meet at some places.
    int np = 5 + n % 7, nb = 3 + n % 22, deg = 2 + n % 2;
    std::vector<double> in = {double(np), double(nb), double(deg)};
    NCollection_Array2<gp_Pnt> p(1, 2, 1, np);
    for (int j = 1; j <= np; ++j) {
      double y = 3. * j, z = rng.uniform(-1, 1), x = n % 4 == 0 ? std::pow(j - 0.5 * np, 2) : rng.uniform(n % 4 == 1 ? -1 : 0, 1);
      if (n % 5 == 0 && j > np / 2 && j < np / 2 + 3) x = 0;
      p(1, j) = gp_Pnt(0, y, z);
      p(2, j) = gp_Pnt(x, y, z + 0.2 * x);
      in.insert(in.end(), {x, y, z});
    }
    NCollection_Array1<double> ku(1, 2), kv(1, np - deg + 1);
    NCollection_Array1<int> mu(1, 2), mv(1, np - deg + 1);
    ku(1) = 0; ku(2) = 1; mu(1) = mu(2) = 2;
    for (int j = 1; j <= np - deg + 1; ++j) { kv(j) = 1.5 * j; mv(j) = 1; }
    mv(1) = mv(np - deg + 1) = deg + 1;
    Surf s = new Geom_BSplineSurface(p, ku, kv, mu, mv, 1, deg);
    double a = kv(1), z = kv(np - deg + 1), f = a + rng.uniform(0, 0.2) * (z - a), e = z - rng.uniform(0, 0.2) * (z - a);
    in.insert(in.end(), {f, e});
    L c;
    c.raw(oracle::arr(in));
    c.t([&](L &o) {
      Fil fil(b.s, ChFi3d_Rational, 1.e-2);
      TopOpeBRepDS_DataStructure &ds = fil.myDS->ChangeDS();
      HSD sd = new ChFiDS_SurfData();
      sd->ChangeSurf(ds.AddSurface(TopOpeBRepDS_Surface(s, 1e-4)));
      for (int i = 1; i <= 2; ++i) {
        ChFiDS_FaceInterference &fi = sd->ChangeInterference(i);
        fi.SetInterference(ds.AddCurve(TopOpeBRepDS_Curve(s->UIso(i - 1.), 1e-3 * i)), TopAbs_FORWARD, new Geom2d_Line(gp_Pnt2d(i, 0), gp_Dir2d(0, 1)), new Geom2d_Line(gp_Pnt2d(i - 1, 0), gp_Dir2d(0, 1)));
        fi.SetFirstParameter(f);
        fi.SetLastParameter(e);
      }
      occ::handle<BRepBlend_Line> line = new BRepBlend_Line();
      for (int i = 0; i < nb; ++i) {
        double t = a + (z - a) * i / (nb - 1);
        line->Append(Blend_Point(s->Value(0, t), s->Value(1, t), t, 0, 0, 0, 0));
      }
      NCollection_Sequence<HSD> seq;
      seq.Append(sd);
      fil.SplitSurf(seq, line);
      o.i(seq.Length());
      for (auto &x : seq) data(o, ix, ds, x);
    });
    l.raw(c.str());
  }
}

static void parts(L &l, const Body &b, const Index &ix, bool small) {
  oracle::Rng rng(20261225);
  auto part = [&](auto &&f) {
    auto run = [&] {
      alarm(60);
      L o;
      f(o);
      return o.str();
    };
    l.raw(getenv("NOFORK") ? run() : o3::apart(run));
  };
  if (small && b.name != "cylinder" && b.name != "box_hole") return;
  part([&](L &o) { hatchings(o, b, rng); });
  part([&](L &o) { params(o, b, rng); });
  part([&](L &o) { vertices(o, b, ix); });
  part([&](L &o) { ends(o, b, ix); });
  if (small) return;
  part([&](L &o) { cuts(o, b, ix); });
  part([&](L &o) { fillings(o, b, ix); });
  part([&](L &o) { contours(o, b, ix, rng); });
  part([&](L &o) { regularities(o, b); });
  if (b.name != "box") return;
  part([&](L &o) { lines(o, rng); });
  part([&](L &o) { shrunk(o, b, ix, rng); });
}
