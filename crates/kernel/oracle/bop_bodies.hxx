// Pairs of bodies for the booleans: plain ones on whole numbers, whose faces lie in each other, whose edges touch and
// whose seams meet; the same with several tools; and bodies with free-form faces, as designs have them.
#pragma once
#include "oracle.hxx"
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Elips.hxx>
#include <gp_GTrsf.hxx>

namespace bodies {
inline oracle::Rng r(777);
inline double real(double a, double b) { return r.uniform(a, b); }
inline int whole(int a, int b) { return a + int(r.next() % (b - a + 1)); }

/// A closed smooth outline round the origin, in the plane z.
inline TopoDS_Wire blob(double size, double z, bool one = true) {
  const int n = 6 + int(r.next() % 4);
  occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, n);
  for (int i = 0; i < n; ++i) {
    const double a = 2 * M_PI * i / n, d = size * real(0.75, 1.25);
    p->SetValue(i + 1, gp_Pnt(d * cos(a), d * sin(a), z));
  }
  GeomAPI_Interpolate in(p, true, 1e-7);
  in.Perform();
  const occ::handle<Geom_BSplineCurve> c = in.Curve();
  BRepBuilderAPI_MakeWire w;
  if (one) w.Add(BRepBuilderAPI_MakeEdge(c).Edge());
  else
    for (int i = c->FirstUKnotIndex(); i < c->LastUKnotIndex(); ++i) w.Add(BRepBuilderAPI_MakeEdge(c, c->Knot(i), c->Knot(i + 1)).Edge());
  return w.Wire();
}
inline TopoDS_Wire ellipse(double a, double b, double z) {
  return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Elips(gp_Ax2(gp_Pnt(0, 0, z), gp::DZ()), a, b)).Edge()).Wire();
}
inline TopoDS_Shape up(const TopoDS_Wire& w, double h) { return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w).Face(), gp_Vec(0, 0, h)).Shape(); }
inline TopoDS_Shape free_body(int k) {
  switch (k) {
    case 0: return up(blob(6, 0), 8);
    case 1: return up(blob(6, 0, false), 8);
    case 2: {  // The parallel of a free outline.
      BRepOffsetAPI_MakeOffset o(BRepBuilderAPI_MakeFace(blob(6, 0)).Face(), GeomAbs_Arc);
      o.Perform(real(0.3, 1.2));
      TopoDS_Shape s = o.Shape();
      TopExp_Explorer e(s, TopAbs_WIRE);
      return up(TopoDS::Wire(e.Current()), 8);
    }
    case 3: {
      BRepOffsetAPI_ThruSections t(true, false);
      t.AddWire(blob(6, 0)), t.AddWire(blob(4, 4)), t.AddWire(blob(5, 8));
      return t.Shape();
    }
    case 4: {
      BRepOffsetAPI_ThruSections t(true, true);
      t.AddWire(ellipse(6, 4, 0)), t.AddWire(ellipse(4, 3, 8));
      return t.Shape();
    }
    case 5: return up(ellipse(6, real(3, 5), 0), 8);
    case 6: return BRepBuilderAPI_NurbsConvert(BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 4), 5.5).Shape()).Shape();
    case 7: return BRepBuilderAPI_NurbsConvert(BRepPrimAPI_MakeCylinder(5.5, 8).Shape()).Shape();
    case 8: {
      gp_GTrsf g;
      g.SetValue(1, 1, 1.3), g.SetValue(2, 2, 0.8);
      return BRepBuilderAPI_GTransform(BRepPrimAPI_MakeCone(6, 3, 8).Shape(), g).Shape();
    }
    case 9: {  // An outline turned about an axis beside it.
      gp_Trsf t;
      t.SetRotation(gp_Ax1(gp::Origin(), gp::DX()), M_PI / 2);
      TopoDS_Shape f = BRepBuilderAPI_Transform(BRepBuilderAPI_MakeFace(blob(3, 0)).Face(), t).Shape();
      return BRepPrimAPI_MakeRevol(f, gp_Ax1(gp_Pnt(9, 0, 0), gp::DZ())).Shape();
    }
    case 10: {
      BRepOffsetAPI_MakePipeShell p(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(10, 0, 0), gp_Dir(0, -1, 0), gp_Dir(-1, 0, 0)), 10), 0, real(0.6, 1.4)).Edge()).Wire());
      p.SetMode(true);
      p.Add(blob(3, 0));
      p.Build();
      p.MakeSolid();
      return p.Shape();
    }
    default: {
      TopoDS_Shape s = up(blob(6, 0), 8);
      BRepFilletAPI_MakeFillet f(s);
      for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) {
        gp_Pnt a = BRep_Tool::Pnt(TopExp::FirstVertex(TopoDS::Edge(e.Current()))), b = BRep_Tool::Pnt(TopExp::LastVertex(TopoDS::Edge(e.Current())));
        if (a.Z() > 7.9 && b.Z() > 7.9) f.Add(0.8, TopoDS::Edge(e.Current()));
      }
      f.Build();
      return f.Shape();
    }
  }
}
inline TopoDS_Shape tool(int k) {
  gp_Trsf t, m;
  t.SetRotation(gp_Ax1(gp::Origin(), gp_Dir(real(-1, 1), real(-1, 1), real(-1, 1))), real(0, 3));
  m.SetTranslation(gp_Vec(real(-5, 5), real(-5, 5), real(1, 7)));
  TopoDS_Shape s;
  switch (k) {
    case 0: s = BRepPrimAPI_MakeBox(gp_Pnt(-3, -2, -4), gp_Pnt(3, 2, 4)).Shape(); break;
    case 1: s = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -9), gp::DZ()), real(1, 3), 18).Shape(); break;
    case 2: s = BRepPrimAPI_MakeSphere(real(2, 4)).Shape(); break;
    case 3: s = BRepPrimAPI_MakeTorus(4, 1.2).Shape(); break;
    case 4: s = up(blob(3, -5), 10); break;
    default: s = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, -5), gp::DZ()), 3, 1, 10).Shape(); break;
  }
  return BRepBuilderAPI_Transform(s, m * t).Shape();
}
inline TopoDS_Shape moved(const TopoDS_Shape& s, double x, double y, double z, int turn, int axis) {
  gp_Trsf t, m;
  t.SetRotation(gp_Ax1(gp::Origin(), axis == 0 ? gp::DX() : axis == 1 ? gp::DY() : gp::DZ()), turn * M_PI / 12);
  m.SetTranslation(gp_Vec(x, y, z));
  return BRepBuilderAPI_Transform(s, m * t).Shape();
}
inline TopoDS_Shape part(int k) {
  switch (k) {
    case 0: return BRepPrimAPI_MakeBox(whole(2, 8), whole(2, 8), whole(2, 8)).Shape();
    case 1: return BRepPrimAPI_MakeCylinder(whole(1, 4), whole(2, 9)).Shape();
    case 2: return BRepPrimAPI_MakeCone(whole(1, 4), whole(0, 3) + 0.5, whole(2, 8)).Shape();
    case 3: return BRepPrimAPI_MakeSphere(whole(1, 4)).Shape();
    case 4: return BRepPrimAPI_MakeTorus(whole(3, 5), whole(1, 2)).Shape();
    case 5: {  // A plate with a hole.
      const TopoDS_Shape b = BRepPrimAPI_MakeBox(8, 6, whole(1, 3)).Shape();
      return BRepAlgoAPI_Cut(b, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(whole(2, 6), 3, -1), gp::DZ()), whole(1, 2), 6).Shape()).Shape();
    }
    case 6: {
      BRepBuilderAPI_MakePolygon p(gp_Pnt(0, 0, 0), gp_Pnt(6, 0, 0), gp_Pnt(6, 2, 0), gp_Pnt(2, 2, 0));
      p.Add(gp_Pnt(2, 6, 0)), p.Add(gp_Pnt(0, 6, 0)), p.Close();
      return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(p.Wire()).Face(), gp_Vec(0, 0, whole(1, 5))).Shape();
    }
    case 7: {
      const TopoDS_Shape b = BRepPrimAPI_MakeBox(6, 5, 4).Shape();
      BRepFilletAPI_MakeFillet f(b);
      int i = 0;
      for (TopExp_Explorer e(b, TopAbs_EDGE); e.More(); e.Next(), ++i) if (i % 5 == 0) f.Add(1, TopoDS::Edge(e.Current()));
      return f.Shape();
    }
    case 8: {
      const TopoDS_Shape b = BRepPrimAPI_MakeCylinder(3, 6).Shape();
      BRepFilletAPI_MakeChamfer f(b);
      for (TopExp_Explorer e(b, TopAbs_EDGE); e.More(); e.Next())
        if (!BRep_Tool::Degenerated(TopoDS::Edge(e.Current())) && BRep_Tool::IsClosed(e.Current())) f.Add(1, TopoDS::Edge(e.Current()));
      f.Build();
      return f.IsDone() ? f.Shape() : b;
    }
    default: {
      BRepBuilderAPI_MakePolygon p(gp_Pnt(1, 0, 0), gp_Pnt(4, 0, 0), gp_Pnt(4, 0, 2), gp_Pnt(2, 0, 4));
      p.Close();
      return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(p.Wire()).Face(), gp_Ax1(gp::Origin(), gp::DZ()), whole(1, 4) * M_PI / 2).Shape();
    }
  }
}

struct Pair {
  std::string name;
  TopoDS_Shape a, b;
};

/// A part, and one or more others across it.
inline Pair plain(int i, bool several) {
  const int turns[] = {0, 0, 0, 6, 12, 3, 2};
  const auto across = [&](int k) { return moved(part(k), whole(-3, 6), whole(-3, 6), whole(-3, 5), turns[whole(0, 6)], whole(0, 2)); };
  const int k = whole(0, 9), j = whole(0, 9);
  Pair p = {std::string(several ? "several" : "plain") + std::to_string(i), part(k), across(j)};
  if (several) {
    TopoDS_Compound c;
    BRep_Builder().MakeCompound(c);
    BRep_Builder().Add(c, p.b);
    for (int n = whole(1, 4); n > 0; --n) BRep_Builder().Add(c, across(whole(0, 9)));
    p.b = c;
  }
  return p;
}

/// A body with free-form faces and a plain or a free one across it.
inline Pair free(int i) { return {"free" + std::to_string(i % 12) + "-" + std::to_string(i / 12), free_body(i % 12), tool(i / 12 % 6)}; }
}  // namespace bodies
