// Shapes for oracle/meshcheck.cpp: random bodies cut by random tools, mostly across seams, poles and tips; outlines with long
// teeth, spirals and holes on curved surfaces; plane faces of arcs, splines and lines with cusps, narrow webs and holes that
// touch each other.
//
//   meshcheck_cuts <folder> [seed] [rounds] [kind]     writes <folder>/<name>.brep, and <folder>/known.tsv: name, volume,
//                                                      surface, size. Only the shapes whose names begin with `kind`.
//
// Volume and surface are those of BRepGProp, -1 where the shape is no body that BRepCheck accepts. The folder
// goldens/meshcheck_cuts holds the shapes of seed 31337 with 400 rounds, meshcheck_cuts.json is `meshcheck golden` with 2 and
// 4242, meshcheck_cuts_small.json with 1, 99, 9000 and 12.
#include "oracle.hxx"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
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
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Line.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Plane.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <NCollection_HArray1.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>

#include <cmath>
#include <functional>

using oracle::Rng;

namespace {

const double PI = M_PI;
std::string folder, only;
FILE* known = nullptr;
int written = 0;

void with(const std::string& name, const std::function<TopoDS_Shape()>& make) {
  if (name.rfind(only, 0) != 0) return;
  if (oracle::tooSlow([&] { make(); }, 20)) { std::fprintf(stderr, "%s: slow\n", name.c_str()); return; }
  try {
    const TopoDS_Shape s = make();
    if (s.IsNull() || !TopExp_Explorer(s, TopAbs_FACE).More()) return;
    Bnd_Box box;
    BRepBndLib::Add(s, box, false);
    double volume = -1, surface = -1;
    if (TopExp_Explorer(s, TopAbs_SOLID).More() && BRepCheck_Analyzer(s).IsValid()) {
      GProp_GProps v, a;
      BRepGProp::VolumeProperties(s, v, 1e-7, true);
      BRepGProp::SurfaceProperties(s, a, 1e-7);
      volume = v.Mass(), surface = a.Mass();
    }
    BRepTools::Write(s, (folder + "/" + name + ".brep").c_str(), false, false, TopTools_FormatVersion_VERSION_3);
    std::fprintf(known, "%s\t%.17g\t%.17g\t%.4g\n", name.c_str(), volume, surface, std::sqrt(box.SquareExtent()));
    ++written;
  } catch (const Standard_Failure& e) {
    std::fprintf(stderr, "%s: %s\n", name.c_str(), e.what());
  }
}

/// A place in space, `scale` times as large; mirrored where that is negative.
gp_Trsf place(Rng& r, double far, double scale) {
  gp_Trsf turn, move, size, mirror;
  turn.SetRotation(gp_Ax1(gp::Origin(), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), 1.1)), r.uniform(-3, 3));
  move.SetTranslation(gp_Vec(r.uniform(-far, far), r.uniform(-far, far), r.uniform(-far, far)));
  size.SetScale(gp::Origin(), std::abs(scale));
  if (scale < 0) mirror.SetMirror(gp_Ax2(gp::Origin(), gp_Dir(r.uniform(-1, 1), .3, r.uniform(-1, 1))));
  return move * turn * size * mirror;
}

TopoDS_Edge blob(Rng& r, int n, double size, double rough, const gp_Ax2& at) {
  occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, n);
  for (int i = 1; i <= n; ++i) {
    const double a = 2 * PI * i / n, q = size * (1 + r.uniform(-rough, rough));
    p->SetValue(i, at.Location().Translated(gp_Vec(at.XDirection()) * q * std::cos(a) + gp_Vec(at.YDirection()) * q * std::sin(a)));
  }
  GeomAPI_Interpolate f(p, true, 1e-9);
  f.Perform();
  return BRepBuilderAPI_MakeEdge(f.Curve()).Edge();
}
TopoDS_Face flat(const TopoDS_Edge& e) { return BRepBuilderAPI_MakeFace(gp_Pln(gp::XOY()), BRepBuilderAPI_MakeWire(e).Wire()).Face(); }

/// A closed profile from the axis to the axis, lines and one spline, turned round it: with poles at its ends.
TopoDS_Shape vase(Rng& r, double size) {
  occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, 6);
  for (int i = 1; i <= 6; ++i) p->SetValue(i, gp_Pnt(i == 1 || i == 6 ? 0 : size * r.uniform(.4, 1), 0, size * (i - 3.5) * .6));
  GeomAPI_Interpolate f(p, false, 1e-9);
  f.Perform();
  const TopoDS_Edge side = BRepBuilderAPI_MakeEdge(f.Curve()).Edge(), axis = BRepBuilderAPI_MakeEdge(p->Value(6), p->Value(1)).Edge();
  return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(side, axis).Wire(), true).Face(), gp::OZ()).Shape();
}

TopoDS_Shape body(Rng& r, int kind, double q) {
  const gp_Ax2 at(gp_Pnt(0, 0, -q), gp::DZ());
  switch (kind % 11) {
    case 0: return BRepPrimAPI_MakeCylinder(at, q, 2 * q).Shape();
    case 1: return BRepPrimAPI_MakeCone(at, q, q * r.uniform(.1, .9), 2 * q).Shape();
    case 2: return BRepPrimAPI_MakeSphere(q).Shape();
    case 3: return BRepPrimAPI_MakeTorus(q, q * r.uniform(.1, .6)).Shape();
    case 4: return BRepPrimAPI_MakeCone(at, q, 0, 2 * q).Shape();
    case 5: return vase(r, q);
    case 6: return BRepPrimAPI_MakePrism(flat(BRepBuilderAPI_MakeEdge(gp_Elips(gp::XOY(), q, q * r.uniform(.2, .8)))), gp_Vec(0, 0, 2 * q)).Shape();
    case 7: return BRepPrimAPI_MakePrism(flat(blob(r, 7, q, .25, gp::XOY())), gp_Vec(.2 * q, 0, q)).Shape();
    case 8: {
      BRepOffsetAPI_ThruSections t(true);
      for (int i = 0; i < 3; ++i) t.AddWire(BRepBuilderAPI_MakeWire(blob(r, 6, q * r.uniform(.6, 1), .15, gp_Ax2(gp_Pnt(0, 0, q * (i - 1)), gp::DZ()))).Wire());
      return t.Shape();
    }
    case 9: return BRepPrimAPI_MakeCylinder(at, q, 2 * q, r.uniform(1, 6)).Shape();
    default: {
      const TopoDS_Shape s = BRepPrimAPI_MakeBox(gp_Pnt(-q, -q, -q), 2 * q, 2 * q * r.uniform(.5, 1), 2 * q).Shape();
      BRepFilletAPI_MakeFillet f(s);
      for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) f.Add(q * .2, TopoDS::Edge(e.Current()));
      return f.Shape();
    }
  }
}

/// A tool that goes through the body on its seam, its axis, its pole, or anywhere.
TopoDS_Shape tool(Rng& r, int kind, double q) {
  const double w = q * r.uniform(.05, .5);
  gp_Ax2 at(gp_Pnt(q * r.uniform(-1, 1), q * r.uniform(-1, 1), q * r.uniform(-1, 1)), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), .8));
  switch (int(r.uniform(0, 5))) {
    case 0: at = gp_Ax2(gp_Pnt(0, 0, q * r.uniform(-.7, .7)), gp::DX()); break;                    // across the seam
    case 1: at = gp_Ax2(gp_Pnt(q * r.uniform(-.3, .3), 0, 0), gp::DZ()); break;                    // along the axis
    case 2: at = gp_Ax2(gp_Pnt(w, 0, 0), gp::DZ()); break;                                         // touching the axis
    case 3: at = gp_Ax2(gp_Pnt(q, 0, q * r.uniform(-.7, .7)), gp_Dir(0, 1, r.uniform(-.5, .5))); break;  // over the seam
    default: break;
  }
  const gp_Ax2 from(at.Location().Translated(gp_Vec(at.Direction()) * (-3 * q)), at.Direction());
  switch (kind % 5) {
    case 0: return BRepPrimAPI_MakeCylinder(from, w, 6 * q).Shape();
    case 1: return BRepPrimAPI_MakeBox(gp_Ax2(at.Location().Translated(gp_Vec(at.Direction()) * -w), at.Direction()), w * 2, w, 3 * q).Shape();
    case 2: return BRepPrimAPI_MakeSphere(at, w * 1.5).Shape();
    case 3: return BRepPrimAPI_MakeCone(from, w * .3, w * 2, 6 * q).Shape();
    default: return BRepPrimAPI_MakeTorus(at, w * 2, w).Shape();
  }
}

/// Rows of corners in a square of side 1 round (.5, .5), the first one the outline.
std::vector<std::vector<gp_Pnt2d>> outline(Rng& r, int kind) {
  std::vector<std::vector<gp_Pnt2d>> rows;
  const auto star = [&](double u, double v, double size, int n, double least) {
    std::vector<gp_Pnt2d> p;
    for (int i = 0; i < n; ++i) {
      const double a = 2 * PI * (i + r.uniform(-.4, .4)) / n, q = size * r.uniform(least, 1);
      p.push_back(gp_Pnt2d(u + q * std::cos(a), v + q * std::sin(a)));
    }
    return p;
  };
  switch (kind % 5) {
    case 0: rows.push_back(star(.5, .5, .48, 5 + int(r.uniform(0, 80)), .1)); break;
    case 1: {  // a spiral strip
      std::vector<gp_Pnt2d> in, out;
      const int n = 30 + int(r.uniform(0, 100));
      const double turns = r.uniform(1, 4), wide = .1 / turns * r.uniform(.02, 1);
      for (int i = 0; i <= n; ++i) {
        const double a = 2 * PI * turns * i / n, q = .1 + .35 * i / n;
        in.push_back(gp_Pnt2d(.5 + q * std::cos(a), .5 + q * std::sin(a)));
        out.push_back(gp_Pnt2d(.5 + (q + wide) * std::cos(a), .5 + (q + wide) * std::sin(a)));
      }
      for (size_t i = in.size(); i-- > 0;) out.push_back(in[i]);
      rows.push_back(out);
      break;
    }
    case 2: {  // teeth that lean
      std::vector<gp_Pnt2d> p;
      const int n = 3 + int(r.uniform(0, 40));
      const double lean = r.uniform(-.2, .2);
      p.push_back(gp_Pnt2d(.25, .05));
      p.push_back(gp_Pnt2d(.75, .05));
      for (int i = n; i > 0; --i) {
        const double x = .25 + .5 * i / n, h = r.uniform(.5, .9), l = r.uniform(.1, .3);
        p.push_back(gp_Pnt2d(x + lean * h, h));
        p.push_back(gp_Pnt2d(x - .5 / n * .6 + lean * l, l));
      }
      rows.push_back(p);
      break;
    }
    case 3: {  // a net of holes with webs as thin as a hair
      rows.push_back({{0, 0}, {1, 0}, {1, 1}, {0, 1}});
      const int m = 1 + int(r.uniform(0, 5));
      for (int i = 0; i < m * m; ++i) {
        auto h = star((i % m + .5) / m, (i / m + .5) / m, .4999 / m, 3 + int(r.uniform(0, 30)), r.uniform(.1, 1));
        std::reverse(h.begin(), h.end());
        rows.push_back(h);
      }
      break;
    }
    default: {  // a ring, its walls close to each other
      const int n = 8 + int(r.uniform(0, 60));
      std::vector<gp_Pnt2d> a, b;
      const double thin = std::pow(10, r.uniform(-4, -1));
      for (int i = 0; i < n; ++i) a.push_back(gp_Pnt2d(.5 + .45 * std::cos(2 * PI * i / n), .5 + .45 * std::sin(2 * PI * i / n)));
      for (int i = n; i-- > 0;) b.push_back(gp_Pnt2d(.5 + .45 * (1 - thin) * std::cos(2 * PI * (i + .5) / n) * std::cos(PI / n), .5 + .45 * (1 - thin) * std::sin(2 * PI * (i + .5) / n) * std::cos(PI / n)));
      rows.push_back(a);
      rows.push_back(b);
    }
  }
  return rows;
}

/// The face of these rows in a part of a surface: straight sides in its parameters.
TopoDS_Face on_surface(const occ::handle<Geom_Surface>& s, const std::vector<std::vector<gp_Pnt2d>>& rows, double u0, double u1, double v0, double v1) {
  TopoDS_Face face;
  BRep_Builder build;
  build.MakeFace(face, s, 1e-7);
  for (const auto& row : rows) {
    TopoDS_Wire w;
    build.MakeWire(w);
    std::vector<TopoDS_Vertex> v(row.size());
    const auto at = [&](size_t i) { const gp_Pnt2d p = row[i % row.size()]; return gp_Pnt2d(u0 + (u1 - u0) * p.X(), v0 + (v1 - v0) * p.Y()); };
    for (size_t i = 0; i < row.size(); ++i) build.MakeVertex(v[i], s->Value(at(i).X(), at(i).Y()), 1e-7);
    for (size_t i = 0; i < row.size(); ++i) {
      const gp_Pnt2d a = at(i), b = at(i + 1);
      const double l = a.Distance(b);
      BRepBuilderAPI_MakeEdge e(new Geom2d_Line(a, gp_Dir2d(b.X() - a.X(), b.Y() - a.Y())), s, v[i], v[(i + 1) % row.size()], 0, l);
      build.Add(w, e.Edge());
    }
    w.Closed(true);
    build.Add(face, w);
  }
  BRepLib::BuildCurves3d(face);
  BRepLib::SameParameter(face, 1e-6, true);
  return face;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) return 2;
  folder = argv[1];
  known = std::fopen((folder + "/known.tsv").c_str(), "w");
  const uint64_t seed = argc > 2 ? std::atoi(argv[2]) : 90210;
  const int rounds = argc > 3 ? std::atoi(argv[3]) : 220;
  only = argc > 4 ? argv[4] : "";
  BRep_Builder build;

  for (int k = 0; k < rounds; ++k) {
    const std::string n = std::to_string(k);
    const double scales[8] = {1, -1, 1e-2, 40, -3, 1e3, .3, 2e-3};
    // A body with one to three cuts, or a union, or what two have in common.
    with("cut-" + n, [&, k] {
      Rng r(seed + 1000 * k);
      const double q = r.uniform(2, 9);
      TopoDS_Shape s = body(r, k, q);
      const int cuts = 1 + k / 11 % 3;
      for (int i = 0; i < cuts; ++i) {
        const TopoDS_Shape t = tool(r, k / 3 + i, q);
        const TopoDS_Shape next = k % 7 == 5 ? BRepAlgoAPI_Fuse(s, t).Shape() : k % 7 == 6 && i == 0 ? BRepAlgoAPI_Common(s, t).Shape() : BRepAlgoAPI_Cut(s, t).Shape();
        if (TopExp_Explorer(next, TopAbs_FACE).More()) s = next;
      }
      return BRepBuilderAPI_Transform(s, place(r, k % 4 ? 30 : 1500, scales[k % 8]), k % 2).Shape();
    });
    with("rows-" + n, [&, k] {
      Rng r(seed + 77 + 1000 * k);
      occ::handle<Geom_Surface> s;
      double u0 = r.uniform(-1, 1), u1 = u0 + r.uniform(.5, 5), v0 = r.uniform(-1, 1), v1 = v0 + r.uniform(1, 9);
      const double q = r.uniform(1, 8);
      switch (k % 9) {
        case 0: s = new Geom_CylindricalSurface(gp_Ax3(), q); break;
        case 1: s = new Geom_ConicalSurface(gp_Ax3(), r.uniform(-.7, .7), q); v0 = 0, v1 = q; break;
        case 2: s = new Geom_SphericalSurface(gp_Ax3(), q); v0 = r.uniform(-1.4, 0), v1 = r.uniform(.2, 1.4); break;
        case 3: s = new Geom_ToroidalSurface(gp_Ax3(), 2 * q, q); v1 = v0 + r.uniform(.5, 5); break;
        case 4: {
          NCollection_Array2<gp_Pnt> grid(1, 6, 1, 5);
          for (int i = 1; i <= 6; ++i) for (int j = 1; j <= 5; ++j) grid(i, j) = gp_Pnt(3 * i, 3 * j, r.uniform(-1.5, 1.5));
          const occ::handle<Geom_BSplineSurface> net = GeomAPI_PointsToBSplineSurface(grid, 3, 5, GeomAbs_C2, 1e-3).Surface();
          net->Bounds(u0, u1, v0, v1);
          s = net;
          break;
        }
        case 5: s = new Geom_SurfaceOfLinearExtrusion(new Geom_Ellipse(gp::XOY(), 2 * q, q * r.uniform(.2, 1.9)), gp_Dir(.2, .1, 1)); break;
        case 6: {
          occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, 5);
          for (int i = 1; i <= 5; ++i) p->SetValue(i, gp_Pnt(q * r.uniform(.7, 1.6), 0, 2 * i));
          GeomAPI_Interpolate f(p, false, 1e-9);
          f.Perform();
          s = new Geom_SurfaceOfRevolution(f.Curve(), gp::OZ());
          v0 = f.Curve()->FirstParameter(), v1 = f.Curve()->LastParameter();
          break;
        }
        case 7: {
          const double a = 2 * PI, h = r.uniform(.5, 2);  // seen from its side: far longer than wide
          s = new Geom_CylindricalSurface(gp_Ax3(), .1 * q);
          u0 = 0, u1 = a, v0 = 0, v1 = 200 * h;
          break;
        }
        default: s = new Geom_Plane(gp_Ax3(gp_Pnt(1, 2, 3), gp_Dir(1, -2, 3))); u1 = u0 + 10, v1 = v0 + 10;
      }
      const TopoDS_Face f = on_surface(s, outline(r, k / 9), u0, u1, v0, v1);
      const TopoDS_Shape t = BRepBuilderAPI_Transform(f, place(r, 30, scales[k % 7]), false).Shape();
      return k % 3 == 2 ? t.Reversed() : t;
    });
    if (k < rounds / 2) {
      with("web-" + n, [&, k] {
        // A plate with round, long and pointed holes, some of which touch each other or the border, or nearly so.
        Rng r(seed + 555 + 1000 * k);
        const double gap = k % 4 == 0 ? 0 : std::pow(10, r.uniform(-6, -1));
        TopoDS_Shape s = BRepPrimAPI_MakeBox(30, 20, 2).Shape();
        TopoDS_Compound tools;
        build.MakeCompound(tools);
        double x = 0;
        for (int i = 0; i < 2 + k % 4; ++i) {
          const double q = r.uniform(.5, 4);
          if (i == 0) x = q + gap; else x += q + gap;
          const gp_Ax2 at(gp_Pnt(x, k % 3 == 0 ? q + gap : 10, -1), gp::DZ());
          TopoDS_Shape t;
          if (i % 3 != 2) t = BRepPrimAPI_MakeCylinder(at, q, 4).Shape();
          else t = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Elips(at, q, q * .3)).Edge()).Wire(), true).Face(), gp_Vec(0, 0, 4)).Shape();
          s = BRepAlgoAPI_Cut(s, t).Shape();
          x += q;
        }
        return s;
      });
      with("moon-" + n, [&, k] {
        // A disk less a disk: a crescent with two cusps, or a ring with its hole out of the middle.
        Rng r(seed + 666 + 1000 * k);
        const double a = 5, b = k % 2 ? a * (1 - std::pow(10, r.uniform(-4, -.5))) : a * r.uniform(.3, 1.5), d = k % 2 ? (a - b) * r.uniform(.5, 1.5) : a * r.uniform(.1, 1.2);
        const TopoDS_Shape s = BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(a, 3).Shape(), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(d, 0, -1), gp::DZ()), b, 5).Shape()).Shape();
        return k % 5 == 3 ? BRepBuilderAPI_Transform(s, place(r, 10, 100), true).Shape() : s;
      });
      with("case-" + n, [&, k] {
        // A housing as a design has it: rounded, with bosses, ribs, bores through the rounded edges and a chamfer.
        Rng r(seed + 888 + 1000 * k);
        const double x = r.uniform(20, 60), y = r.uniform(15, 40), z = r.uniform(8, 25), q = r.uniform(.5, 3);
        TopoDS_Shape s = BRepPrimAPI_MakeBox(x, y, z).Shape();
        BRepFilletAPI_MakeFillet f(s);
        int i = 0;
        for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next(), ++i) if (i % 2 == 0 && (k >> (i / 2) % 6) % 2 == 0) f.Add(q, TopoDS::Edge(e.Current()));
        f.Build();
        if (f.IsDone()) s = f.Shape();
        s = BRepAlgoAPI_Cut(s, BRepPrimAPI_MakeBox(gp_Pnt(q + 1, q + 1, 2), x - 2 * q - 2, y - 2 * q - 2, z).Shape()).Shape();
        for (int j = 0; j < 3; ++j) {
          const gp_Ax2 at(gp_Pnt(r.uniform(.2, .8) * x, r.uniform(.2, .8) * y, 1.5), gp::DZ());
          s = BRepAlgoAPI_Fuse(s, BRepPrimAPI_MakeCylinder(at, 3, z - 3).Shape()).Shape();
          s = BRepAlgoAPI_Cut(s, BRepPrimAPI_MakeCylinder(at, 1.2, z).Shape()).Shape();
        }
        s = BRepAlgoAPI_Fuse(s, BRepPrimAPI_MakeBox(gp_Pnt(x / 2, .5, 1), 1.5, y - 1, z / 2).Shape()).Shape();
        const gp_Ax2 side(gp_Pnt(r.uniform(0, x), -1, r.uniform(0, z)), gp_Dir(r.uniform(-.3, .3), 1, r.uniform(-.3, .3)));
        return BRepAlgoAPI_Cut(s, BRepPrimAPI_MakeCylinder(side, r.uniform(.5, 2.5), 2 * y).Shape()).Shape();
      });
    }
    if (k < rounds / 8) {
      with("thread-" + n, [&, k] {
        // A groove along a helix in a bolt, with run-out through its end face.
        Rng r(seed + 999 + 1000 * k);
        const double q = r.uniform(3, 12), pitch = r.uniform(.8, 3), turns = r.uniform(1.5, 5);
        const occ::handle<Geom_CylindricalSurface> cyl = new Geom_CylindricalSurface(gp_Ax3(), q);
        const TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(2 * PI, pitch)), cyl, 0, turns * std::hypot(2 * PI, pitch)).Edge();
        BRepLib::BuildCurves3d(e);
        BRepBuilderAPI_MakePolygon p;
        const double w = .4 * pitch, d = .55 * pitch;
        p.Add(gp_Pnt(q + .1 * d, 0, -w));
        if (k % 2) { p.Add(gp_Pnt(q - d, 0, -.2 * w)); p.Add(gp_Pnt(q - d, 0, .2 * w)); } else p.Add(gp_Pnt(q - d, 0, 0));
        p.Add(gp_Pnt(q + .1 * d, 0, w));
        p.Close();
        BRepOffsetAPI_MakePipeShell sweep(BRepBuilderAPI_MakeWire(e).Wire());
        sweep.SetMode(gp_Dir(0, 0, 1));
        sweep.Add(p.Wire());
        sweep.Build();
        sweep.MakeSolid();
        return BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -2), gp::DZ()), q, turns * pitch + (k % 3 ? 4 : 1.5)).Shape(), sweep.Shape()).Shape();
      });
    }
  }
  std::fclose(known);
  std::printf("%d shapes\n", written);
  return 0;
}
