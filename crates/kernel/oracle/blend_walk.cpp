// The walkers of BRepBlend and the approximation of their lines, called directly on the faces beside the edges of a few
// solids: sections, ends and transitions, and the surface through the sections. With the argument `small` it prints
// only a few cases, for goldens/blend_walk.json; the whole set is blend_walk_all.json.
#include "blend_line.hxx"
#include <BRepBlend_AppFunc.hxx>
#include <BRepBlend_AppFuncRst.hxx>
#include <BRepBlend_AppFuncRstRst.hxx>
#include <BRepBlend_RstRstLineBuilder.hxx>
#include <BRepBlend_SurfRstLineBuilder.hxx>
#include <BRepBlend_Walking.hxx>
#include <math_FunctionSetRoot.hxx>

using namespace blend;

/// The arcs of every face and their vertices: ends, points and tangents, parameter and resolution of the vertices.
static std::string domains(const TopTools_IndexedMapOfShape& faces) {
  std::string s = "[";
  for (int i = 1; i <= faces.Extent(); i++) {
    occ::handle<BRepAdaptor_Surface> hs = new BRepAdaptor_Surface(TopoDS::Face(faces(i).Oriented(TopAbs_FORWARD)));
    occ::handle<BRepTopAdaptor_TopolTool> d = new BRepTopAdaptor_TopolTool(hs);
    std::vector<double> v;
    for (d->Init(); d->More(); d->Next()) {
      occ::handle<Adaptor2d_Curve2d> c = d->Value();
      double a = c->FirstParameter(), b = c->LastParameter();
      v.push_back(a);
      v.push_back(b);
      for (double w : {a, 0.3 * a + 0.7 * b, b}) {
        gp_Pnt2d p;
        gp_Vec2d t;
        c->D1(w, p, t);
        for (double x : {p.X(), p.Y(), t.X(), t.Y()}) v.push_back(x);
      }
      d->Initialize(c);
      for (d->InitVertexIterator(); d->MoreVertex(); d->NextVertex()) {
        v.push_back(d->Vertex()->Parameter(c));
        v.push_back(d->Vertex()->Resolution(c));
      }
    }
    if (i > 1) s += ",";
    s += arr(v);
  }
  return s + "]";
}

int main(int argc, char** argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  oracle::Out out;
  out.begin("blend_walk");

  int ncase = 0;
  auto want = [&](int every) { return ncase % (small ? every : thin()) == 0; };
  for (auto& [name, built] : solids()) {
    Written written = asWritten(built);
    const TopoDS_Shape& solid = written.shape;
    if (small && name != "box" && name != "plate" && name != "ridge" && name != "boss" && name != "cone") continue;
    TopTools_IndexedMapOfShape faces, edges;
    TopExp::MapShapes(solid, TopAbs_FACE, faces);
    TopExp::MapShapes(solid, TopAbs_EDGE, edges);
    out.case_("{\"kind\":\"solid\",\"name\":" + str(name) + ",\"brep\":" + brep(written) + ",\"domains\":" + domains(faces) + "}");
    TopTools_IndexedDataMapOfShapeListOfShape ef;
    TopExp::MapShapesAndAncestors(solid, TopAbs_EDGE, TopAbs_FACE, ef);
    std::vector<Beside> all = besides(faces, edges, ef);
    auto head = [&](const Beside& b, const std::string& kind, const Spine& sp) { return headOf(b, kind, name, sp); };
    // Between two surfaces.
    for (const Beside& b : all) {
      for (int longer = 0; longer < 2; longer++) {
        Spine sp = spineOf(b.e, longer != 0);
        if (longer && (sp.periodic || isSpline(b.e))) continue;
        double pdep = sp.first + 0.45 * (sp.last - sp.first);
        gp_Pnt p;
        gp_Vec t;
        sp.el->D1(pdep, p, t);
        for (int what = 0; what < 12; what++) {
          double r = what == 1 ? 1.3 : what == 9 ? 2.1 : what == 10 ? 2.9 : what == 11 ? 0.05 : 0.6;
          ncase++;
          if (!want(23)) continue;
          math_Vector sol(1, 4), start(1, 4);
          if (!beside(b.F1, b.s1, p, t, r, sol(1), sol(2)) || !beside(b.F2, b.s2, p, t, r, sol(3), sol(4))) continue;
          start = sol;
          Between w(b, sp, what, r);
          std::string s = head(b, "ss", sp) + ",\"fn\":" + str(w.name) + ",\"r\":" + num(r) + ",\"start\":" + arr({start(1), start(2), start(3), start(4)});
          occ::handle<BRepTopAdaptor_TopolTool> d1 = new BRepTopAdaptor_TopolTool(b.s1), d2 = new BRepTopAdaptor_TopolTool(b.s2);
          BRepBlend_Walking first(b.s1, b.s2, d1, d2, sp.el);
          double tolguide = sp.el->Resolution(TOL3D);
          try {
            TopAbs_State p1, p2;
            bool ok = first.PerformFirstSection(*w.f, pdep, sol, TOL3D, tolguide, p1, p2);
            s += ",\"first\":[" + std::to_string(ok) + "," + std::to_string((int)p1) + "," + std::to_string((int)p2) + "],\"sol\":" + arr({sol(1), sol(2), sol(3), sol(4)});
            if (ok) {
              BRepBlend_Walking w2(b.s1, b.s2, d1, d2, sp.el);
              w2.Perform(*w.f, *w.fi, pdep, sp.last, (sp.last - sp.first) / (what == 9 ? 20. : 8.), TOL3D, tolguide, sol, 0.02 * r, false);
              s += std::string(",\"done\":") + (w2.IsDone() ? "true" : "false");
              if (w2.IsDone()) {
                w2.Complete(*w.f, *w.fi, sp.first);
                s += "," + lineOf(w2.Line());
                occ::handle<BRepBlend_Line> l = w2.Line();
                s += approx(new BRepBlend_AppFunc(l, *w.f, TOL3D, TOL2D), l);
              }
            }
          } catch (Standard_Failure const&) { s += ",\"raised\":true"; }
          out.case_(s + "}");
        }
      }
    }
    // Between a surface and a restriction, and between two restrictions.
    if (name == "loft" || name == "cross" || name == "ring") continue;
    // Both orders of the two faces.
    std::vector<Beside> both = all;
    for (Beside b : all) {
      std::swap(b.f1, b.f2);
      std::swap(b.F1, b.F2);
      std::swap(b.s1, b.s2);
      b.choix = ChFi3d::ConcaveSide(*b.s1, *b.s2, b.e, b.or1, b.or2);
      both.push_back(b);
    }
    for (const Beside& b : both) {
      Spine sp = spineOf(b.e, false);
      double pdep = sp.first + 0.45 * (sp.last - sp.first), tolguide = sp.el->Resolution(TOL3D);
      gp_Pnt p;
      gp_Vec t;
      sp.el->D1(pdep, p, t);
      for (double r : {1.8, 3.0}) {
        for (int evol = 0; evol < 2; evol++) {
          occ::handle<Law_Linear> law = new Law_Linear();
          law->Set(sp.first, r, sp.last, 1.1 * r);
          for (auto& [k2, e2] : arcsOf(ef, b.F2, b.e)) {
            ncase++;
            if (!want(9)) continue;
            occ::handle<BRepTopAdaptor_TopolTool> d1 = new BRepTopAdaptor_TopolTool(b.s1), d2 = new BRepTopAdaptor_TopolTool(b.s2);
            occ::handle<Adaptor2d_Curve2d> pc2 = arcOf(d2, k2);
            TopoDS_Face Fr = otherFace(ef, e2, b.F2);
            occ::handle<BRepAdaptor_Surface> sr = new BRepAdaptor_Surface(Fr);
            occ::handle<BRepAdaptor_Curve2d> pcr = new BRepAdaptor_Curve2d(e2, Fr);
            math_Vector sol(1, 3), start(1, 3);
            bool begun = beside(b.F1, b.s1, p, t, r, sol(1), sol(2));
            sol(3) = nearest(b.s2, pc2, p);
            start = sol;
            OnRestriction q(b, b.s2, pc2, sr, pcr, sp, law, evol != 0, r);
            std::string s = head(b, "sr", sp) + ",\"evol\":" + (evol ? "true" : "false") + ",\"r\":" + num(r) + ",\"arc\":" + std::to_string(k2) +
                            ",\"ref\":[" + std::to_string(faces.FindIndex(Fr)) + "," + std::to_string(edges.FindIndex(e2)) + "],\"petit\":" + std::to_string(q.petit) +
                            ",\"start\":" + arr({start(1), start(2), start(3)});
            if (begun) try {
              q.f->Set(pdep);
              math_Vector tol(1, 3), inf(1, 3), sup(1, 3);
              q.f->GetTolerance(tol, TOL3D);
              q.f->GetBounds(inf, sup);
              math_FunctionSetRoot rs(*q.f, tol, 30);
              rs.Perform(*q.f, start, inf, sup);
              if (rs.IsDone()) rs.Root(sol);
              bool ok = rs.IsDone() && q.f->IsSolution(sol, TOL3D);
              s += ",\"sol\":" + arr({sol(1), sol(2), sol(3)}) + ",\"ok\":" + (ok ? "true" : "false");
              if (ok) {
              BRepBlend_SurfRstLineBuilder w(b.s1, d1, b.s2, pc2, d2);
              w.Perform(*q.f, *q.fi, *q.fp, *q.fc, pdep, sp.last, (sp.last - sp.first) / 8., TOL3D, TOL2D, tolguide, sol, 0.02 * r, true);
              s += std::string(",\"done\":") + (w.IsDone() ? "true" : "false");
              if (w.IsDone()) {
                w.Complete(*q.f, *q.fi, *q.fp, *q.fc, sp.first);
                s += "," + lineOf(w.Line()) + ",\"lost\":[" + std::to_string(w.DecrochStart()) + "," + std::to_string(w.DecrochEnd()) + "]";
                occ::handle<BRepBlend_Line> l = w.Line();
                s += approx(new BRepBlend_AppFuncRst(l, *q.f, TOL3D, TOL2D), l);
              }
              out.case_(s + "}");
              }
            } catch (Standard_Failure const&) { out.case_(s + ",\"raised\":true}"); }
            // Both contacts on restrictions.
            for (auto& [k1, e1] : arcsOf(ef, b.F1, b.e)) {
              if (e1.IsSame(e2)) continue;
              occ::handle<BRepTopAdaptor_TopolTool> g1 = new BRepTopAdaptor_TopolTool(b.s1), g2 = new BRepTopAdaptor_TopolTool(b.s2);
              occ::handle<Adaptor2d_Curve2d> pc1 = arcOf(g1, k1), qc2 = arcOf(g2, k2);
              TopoDS_Face Fr1 = otherFace(ef, e1, b.F1);
              occ::handle<BRepAdaptor_Surface> sr1 = new BRepAdaptor_Surface(Fr1);
              occ::handle<BRepAdaptor_Curve2d> pcr1 = new BRepAdaptor_Curve2d(e1, Fr1);
              OnRestrictions g(b, b.s1, b.s2, pc1, qc2, sr1, pcr1, sr, pcr, sp, law, evol != 0, r);
              math_Vector z(1, 2), z0(1, 2);
              z0(1) = nearest(b.s1, pc1, p);
              z0(2) = nearest(b.s2, qc2, p);
              std::string s = head(b, "rr", sp) + ",\"evol\":" + (evol ? "true" : "false") + ",\"r\":" + num(r) + ",\"arcs\":[" + std::to_string(k1) + "," + std::to_string(k2) +
                              "],\"refs\":[" + std::to_string(faces.FindIndex(Fr1)) + "," + std::to_string(edges.FindIndex(e1)) + "," + std::to_string(faces.FindIndex(Fr)) + "," +
                              std::to_string(edges.FindIndex(e2)) + "],\"ch\":[" + std::to_string(g.ch1) + "," + std::to_string(g.ch2) + "],\"start\":" + arr({z0(1), z0(2)});
              try {
                g.f->Set(pdep);
                math_Vector tol(1, 2), inf(1, 2), sup(1, 2);
                g.f->GetTolerance(tol, TOL3D);
                g.f->GetBounds(inf, sup);
                math_FunctionSetRoot rs(*g.f, tol, 30);
                rs.Perform(*g.f, z0, inf, sup);
                if (rs.IsDone()) rs.Root(z);
                bool ok = rs.IsDone() && g.f->IsSolution(z, TOL3D);
                s += ",\"sol\":" + arr({z(1), z(2)}) + ",\"ok\":" + (ok ? "true" : "false");
                if (!ok) continue;
                BRepBlend_RstRstLineBuilder w(b.s1, pc1, g1, b.s2, qc2, g2);
                w.Perform(*g.f, *g.v1, *g.x1, *g.v2, *g.x2, pdep, sp.last, (sp.last - sp.first) / 8., TOL3D, tolguide, z, 0.02 * r, true);
                s += std::string(",\"done\":") + (w.IsDone() ? "true" : "false");
                if (w.IsDone()) {
                  w.Complete(*g.f, *g.v1, *g.x1, *g.v2, *g.x2, sp.first);
                  s += "," + lineOf(w.Line()) + ",\"lost\":[" + std::to_string(w.Decroch1Start()) + "," + std::to_string(w.Decroch1End()) + "," +
                       std::to_string(w.Decroch2Start()) + "," + std::to_string(w.Decroch2End()) + "]";
                  occ::handle<BRepBlend_Line> l = w.Line();
                  s += approx(new BRepBlend_AppFuncRstRst(l, *g.f, TOL3D, TOL2D), l);
                }
              } catch (Standard_Failure const&) { s += ",\"raised\":true"; }
              out.case_(s + "}");
            }
          }
        }
      }
    }
  }
  out.end();
  return 0;
}
