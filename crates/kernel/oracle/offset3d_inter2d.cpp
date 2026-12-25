// BRepOffset_Inter2d and BRepAlgo_Loop, called as the offset algorithm calls them.
// "sides": the sides of random polygons in the parameters of a face, longer than the polygon. Compute intersects them,
// FuseVertices joins vertices, Loop builds the wires, FaceRestrictor the faces from the wires, some of them turned round.
// "extent": ExtentEdge on every edge of the bodies of offset3d_common.hxx and on edges with a pcurve or a 3D curve only.
#include "offset3d_common.hxx"

#include <BRepAlgo_AsDes.hxx>
#include <BRepAlgo_FaceRestrictor.hxx>
#include <BRepAlgo_Image.hxx>
#include <BRepAlgo_Loop.hxx>
#include <BRepLib.hxx>
#include <BRepLib_MakeEdge.hxx>
#include <BRepOffset_Inter2d.hxx>
#include <GeomConvert.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom2dConvert.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_TrimmedCurve.hxx>

using namespace o3;

static TopoDS_Shape with(const TopoDS_Shape &e, const List &l) {
  List all;
  all.Append(e);
  for (List::Iterator it(l); it.More(); it.Next()) all.Append(it.Value());
  return compound(all);
}

static std::string guarded(const std::function<std::string()> &f) {
  try {
    return f();
  } catch (const Standard_Failure &) {
    return "\"x\"";
  }
}

struct Surf {
  const char *name;
  occ::handle<Geom_Surface> s;
  double u1, u2, v1, v2;
};

static std::vector<Surf> surfaces() {
  gp_Ax3 a(gp_Pnt(1, 2, 3), gp_Dir(1, 2, 5), gp_Dir(1, 0, 0));
  std::vector<Surf> r;
  occ::handle<Geom_Surface> pl = new Geom_Plane(a);
  r.push_back({"plane", pl, -20, 20, -20, 20});
  r.push_back({"cylinder", new Geom_CylindricalSurface(a, 6), 0, 2 * M_PI, -10, 10});
  r.push_back({"cone", new Geom_ConicalSurface(a, 0.4, 6), 0, 2 * M_PI, -5, 8});
  r.push_back({"sphere", new Geom_SphericalSurface(a, 9), 0, 2 * M_PI, -1.2, 1.2});
  r.push_back({"torus", new Geom_ToroidalSurface(a, 12, 4), 0, 2 * M_PI, 0, 2 * M_PI});
  r.push_back({"plane_nurbs", GeomConvert::SurfaceToBSplineSurface(new Geom_RectangularTrimmedSurface(pl, -20., 20., -20., 20.)), -20, 20, -20, 20});
  Rng rng(77);
  occ::handle<Geom_BSplineSurface> b = bsurf(rng);
  double u1, u2, v1, v2;
  b->Bounds(u1, u2, v1, v2);
  r.push_back({"bspline", b, u1, u2, v1, v2});
  return r;
}

int main() {
  oracle::Out out;
  out.begin("offset3d_inter2d");
  oracle::Rng rng(20261225);
  auto pick = [&](int n) { return int(rng.next() % n); };

  std::vector<Surf> ss = surfaces();
  for (int n = 0; n < 210; ++n) {
    const Surf &su = ss[n % ss.size()];
    BRep_Builder B;
    TopoDS_Compound c;
    B.MakeCompound(c);
    TopoDS_Face f = BRepBuilderAPI_MakeFace(su.s, su.u1, su.u2, su.v1, su.v2, 1e-7).Face();
    if (pick(4) == 0) f.Reverse();
    B.Add(c, f);
    double du = su.u2 - su.u1, dv = su.v2 - su.v1;
    // One polygon, a second one somewhere, or a hole whose edges are not cut.
    int loops = 1 + pick(2), hole = pick(2);
    std::vector<int> given;
    for (int k = 0; k < loops; ++k) {
      int sides = 3 + pick(4);
      double cu = su.u1 + du * rng.uniform(0.35, 0.65), cv = su.v1 + dv * rng.uniform(0.35, 0.65);
      if (k == 1 && !hole) {
        cu = su.u1 + du * rng.uniform(0.15, 0.85);
        cv = su.v1 + dv * rng.uniform(0.15, 0.85);
      }
      double r = k == 0 ? rng.uniform(0.15, 0.3) : rng.uniform(0.03, 0.1);
      double t0 = rng.uniform(0, 6);
      std::vector<gp_Pnt2d> p;
      for (int i = 0; i < sides; ++i) {
        double t = t0 + (i + rng.uniform(-0.2, 0.2)) * 2 * M_PI / sides;
        if (k == 1 && hole) t = -t;
        double q = r * rng.uniform(0.7, 1.0);
        p.push_back(gp_Pnt2d(cu + du * q * std::cos(t), cv + dv * q * std::sin(t)));
      }
      for (int i = 0; i < sides; ++i) {
        gp_Pnt2d a = p[i], b = p[(i + 1) % sides];
        gp_Vec2d v(a, b);
        double over = pick(8) == 0 ? 0.0 : rng.uniform(0.02, 0.4), over2 = pick(8) == 0 ? 0.0 : rng.uniform(0.02, 0.4);
        if (k == 1 && hole) over = over2 = 0;
        given.push_back(k == 1 && hole);
        gp_Pnt2d a2 = a.Translated(v * -over), b2 = b.Translated(v * over2);
        occ::handle<Geom2d_Curve> pc;
        if (pick(3) == 0) {
          NCollection_Array1<gp_Pnt2d> poles(1, 3);
          poles(1) = a2;
          poles(2) = gp_Pnt2d((a2.X() + b2.X()) / 2 + du * rng.uniform(-0.02, 0.02), (a2.Y() + b2.Y()) / 2 + dv * rng.uniform(-0.02, 0.02));
          poles(3) = b2;
          pc = new Geom2d_BezierCurve(poles);
        } else {
          occ::handle<Geom2d_Line> l = new Geom2d_Line(a2, gp_Dir2d(gp_Vec2d(a2, b2)));
          pc = new Geom2d_TrimmedCurve(l, 0, a2.Distance(b2));
        }
        BRepLib_MakeEdge me(pc, su.s);
        TopoDS_Edge e = me.Edge();
        if (pick(5)) BRepLib::BuildCurve3d(e);
        B.Add(c, e);
      }
    }
    std::string in;
    TopoDS_Shape rb = roundTrip(c, in);
    std::vector<TopoDS_Edge> e;
    TopoDS_Face F;
    for (TopoDS_Iterator it(rb); it.More(); it.Next())
      if (it.Value().ShapeType() == TopAbs_FACE) F = TopoDS::Face(it.Value());
      else e.push_back(TopoDS::Edge(it.Value()));
    double tol = pick(3) == 0 ? 1e-3 : 1e-6;
    int turned = pick(8);
    std::string rec = "{\"kind\":\"sides\",\"surface\":" + oracle::str(su.name) + ",\"in\":" + jstr(in) + ",\"tol\":" + oracle::num(tol) + ",\"turned\":" + std::to_string(turned) + ",\"given\":" + iarr(given);
    rec += ",\"r\":" + guarded([&] {
      std::string o = "{";
      occ::handle<BRepAlgo_AsDes> d = new BRepAlgo_AsDes();
      IMap news;
      for (size_t i = 0; i < e.size(); ++i)
        if (!given[i]) {
          d->Add(F, e[i]);
          news.Add(e[i]);
        }
      NCollection_DataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> none;
      NCollection_IndexedDataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> dmvv;
      BRepOffset_Inter2d::Compute(d, F, news, tol, none, dmvv, Message_ProgressRange());
      auto dump = [&] {
        List l;
        for (auto &x : e) l.Append(with(x, d->Descendant(x)));
        return jstr(text(compound(l)));
      };
      o += "\"compute\":" + dump();
      std::vector<int> chain;
      for (int i = 1; i <= dmvv.Extent(); ++i) chain.push_back(dmvv(i).Extent());
      o += ",\"dmvv\":" + iarr(chain);
      BRepAlgo_Image vv;
      o += ",\"fused\":" + std::to_string(BRepOffset_Inter2d::FuseVertices(dmvv, d, vv)) + ",\"fuse\":" + dump();
      BRepAlgo_Loop loop;
      loop.Init(F);
      loop.SetImageVV(vv);
      for (size_t i = 0; i < e.size(); ++i)
        if (given[i]) loop.AddConstEdge(e[i]);
        else loop.AddEdge(e[i], d->Descendant(e[i]));
      loop.Perform();
      o += ",\"wires\":" + jstr(text(compound(loop.NewWires()))) + ",\"cut\":[";
      for (size_t i = 0; i < e.size(); ++i) o += (i ? "," : "") + std::to_string(given[i] ? -1 : loop.NewEdges(e[i]).Extent());
      o += "],\"faces\":" + guarded([&] {
        BRepAlgo_FaceRestrictor r;
        r.Init(TopoDS::Face(F.Oriented(TopAbs_FORWARD)), false, true);
        int i = 0;
        for (List::Iterator it(loop.NewWires()); it.More(); it.Next(), ++i) {
          TopoDS_Wire w = TopoDS::Wire((turned >> i & 1) ? it.Value().Reversed() : it.Value());
          r.Add(w);
        }
        r.Perform();
        List l;
        for (; r.More(); r.Next()) l.Append(r.Current());
        return jstr(text(compound(l)));
      });
      o += ",\"loop_faces\":" + guarded([&] {
        loop.WiresToFaces();
        return jstr(text(compound(loop.NewFaces())));
      });
      return o + "}";
    });
    out.case_(rec + "}");
  }

  // The faces of the bodies from their own edges.
  for (auto &b : bodies()) {
    std::string rec = "{\"kind\":\"own\",\"name\":" + oracle::str(b.name) + ",\"in\":" + jstr(b.text) + ",\"r\":[";
    IMap m;
    TopExp::MapShapes(b.s, TopAbs_FACE, m);
    for (int i = 1; i <= m.Extent(); ++i)
      rec += (i > 1 ? ",\n" : "") + guarded([&] {
        TopoDS_Face F = TopoDS::Face(m(i));
        BRepAlgo_Loop loop;
        loop.Init(F);
        for (TopExp_Explorer x(F.Oriented(TopAbs_FORWARD), TopAbs_EDGE); x.More(); x.Next()) loop.AddConstEdge(TopoDS::Edge(x.Current()));
        loop.Perform();
        std::string o = "{\"wires\":" + jstr(text(compound(loop.NewWires()))) + ",\"faces\":" + guarded([&] {
          BRepAlgo_FaceRestrictor r;
          r.Init(TopoDS::Face(F.Oriented(TopAbs_FORWARD)), false, true);
          for (List::Iterator it(loop.NewWires()); it.More(); it.Next()) {
            TopoDS_Wire w = TopoDS::Wire(it.Value());
            r.Add(w);
          }
          r.Perform();
          List l;
          for (; r.More(); r.Next()) l.Append(r.Current());
          return jstr(text(compound(l)));
        });
        return o + ",\"loop_faces\":" + guarded([&] {
          loop.WiresToFaces();
          return jstr(text(compound(loop.NewFaces())));
        }) + "}";
      });
    out.case_(rec + "]}");
  }

  auto extent = [&](const std::string &name, const TopoDS_Shape &s) {
    IMap m;
    std::string in;
    TopoDS_Shape rb = roundTrip(s, in);
    TopExp::MapShapes(rb, TopAbs_EDGE, m);
    std::string rec = "{\"kind\":\"extent\",\"name\":" + oracle::str(name) + ",\"in\":" + jstr(in) + ",\"r\":[";
    for (int i = 1; i <= m.Extent(); ++i) {
      double off = i % 3 == 0 ? -0.3 : i % 3 == 1 ? 1.5 : 7;
      rec += (i > 1 ? ",\n" : "") + std::string("[") + oracle::num(off) + "," + guarded([&] {
        TopoDS_Edge ne;
        bool ok = BRepOffset_Inter2d::ExtentEdge(TopoDS::Edge(m(i)), ne, off);
        return std::to_string(ok) + "," + jstr(text(ne));
      }) + "]";
    }
    out.case_(rec + "]}");
  };
  for (auto &b : bodies()) extent(b.name, b.s);
  // Edges with a pcurve only.
  for (int n = 0; n < 28; ++n) {
    const Surf &su = ss[n % ss.size()];
    double du = su.u2 - su.u1, dv = su.v2 - su.v1;
    gp_Pnt2d a(su.u1 + du * rng.uniform(0.2, 0.8), su.v1 + dv * rng.uniform(0.2, 0.8)), b(su.u1 + du * rng.uniform(0.2, 0.8), su.v1 + dv * rng.uniform(0.2, 0.8));
    if (n % 4 == 1) b.SetX(a.X());
    occ::handle<Geom2d_Curve> pc = new Geom2d_Line(a, gp_Dir2d(gp_Vec2d(a, b)));
    double l = a.Distance(b);
    if (n % 4 == 2) pc = new Geom2d_TrimmedCurve(pc, 0, l);
    if (n % 4 == 3) pc = Geom2dConvert::CurveToBSplineCurve(new Geom2d_TrimmedCurve(pc, 0, l));
    BRepLib_MakeEdge me(pc, su.s, 0, l);
    extent(std::string("pcurve_") + su.name, me.Edge());
  }
  // Edges with a 3D curve only.
  for (int n = 0; n < 16; ++n) {
    TopoDS_Edge e = curveEdge(rng, n % 8);
    if (!e.IsNull()) extent("curve", e);
  }
  out.end();
}
