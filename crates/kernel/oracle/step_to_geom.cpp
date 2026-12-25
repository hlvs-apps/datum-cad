// What StepToGeom makes of every point, curve, surface, placement and transformation of STEP files:
// {"input":TEXT,"factors":[LENGTH,ANGLE],"log":["12 c3 done",...],"brep":TEXT}. Everything that was made hangs in one
// compound: curves in edges, surfaces in faces, placements as planes and lines. "wrong": the numbers are none.
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <Geom2d_AxisPlacement.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_CartesianPoint.hxx>
#include <Geom2d_Direction.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_VectorWithMagnitude.hxx>
#include <Geom_Axis1Placement.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Axis2Placement.hxx>
#include <Geom_CartesianPoint.hxx>
#include <Geom_Direction.hxx>
#include <Geom_Line.hxx>
#include <Geom_Plane.hxx>
#include <Geom_VectorWithMagnitude.hxx>
#include <GeomTools.hxx>
#include <STEPControl_Reader.hxx>
#include <Standard_Failure.hxx>
#include <StepData_Factors.hxx>
#include <StepGeom_OffsetCurve3d.hxx>
#include <StepData_StepModel.hxx>
#include <StepGeom_Axis1Placement.hxx>
#include <StepGeom_Axis2Placement2d.hxx>
#include <StepGeom_Axis2Placement3d.hxx>
#include <StepGeom_CartesianPoint.hxx>
#include <StepGeom_CartesianTransformationOperator2d.hxx>
#include <StepGeom_CartesianTransformationOperator3d.hxx>
#include <StepGeom_Curve.hxx>
#include <StepGeom_Direction.hxx>
#include <StepGeom_SuParameters.hxx>
#include <StepGeom_Surface.hxx>
#include <StepGeom_Vector.hxx>
#include <StepToGeom.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Trsf2d.hxx>

#include "oracle.hxx"

static std::string json(const std::string& bytes) {
  std::string out = "\"";
  for (const char c : bytes) {
    if (c == '\n') out += "\\n";
    else if (c == '"' || c == '\\') (out += '\\') += c;
    else out += c;
  }
  return out + "\"";
}

struct Case {
  BRep_Builder b;
  TopoDS_Compound all;
  TopoDS_Face plane;
  std::string log;
  StepData_Factors factors;
  Case() {
    b.MakeCompound(all);
    b.MakeFace(plane, new Geom_Plane(gp_Ax3()), 1.e-7);
  }
  void say(int i, const char* kind, const std::string& what) {
    log += (log.empty() ? "\"" : ",\"") + std::to_string(i) + " " + kind + " " + what + "\"";
  }
  // Some of the numbers are none: OCCT divided by a length of zero.
  // Or a surface has a single knot, which is no surface.
  template <class Geometry> static bool isWrong(const Handle(Geometry)& g) {
    const Handle(Geom_BSplineSurface) b = Handle(Geom_BSplineSurface)::DownCast(g);
    if (!b.IsNull() && (b->NbUKnots() < 2 || b->NbVKnots() < 2)) return true;
    std::ostringstream s;
    GeomTools::Write(g, s);
    const std::string t = s.str();
    return t.find("nan") != std::string::npos || t.find("inf") != std::string::npos;
  }
  void add(const gp_Pnt& p) { TopoDS_Vertex v; b.MakeVertex(v, p, 1.e-7); b.Add(all, v); }
  void add(const Handle(Geom_Curve)& c) { TopoDS_Edge e; b.MakeEdge(e, c, 1.e-7); b.Add(all, e); }
  void add(const Handle(Geom2d_Curve)& c) {
    TopoDS_Edge e;
    b.MakeEdge(e);
    b.UpdateEdge(e, c, plane, 1.e-7);
    b.Add(all, e);
  }
  void add(const Handle(Geom_Surface)& s) { TopoDS_Face f; b.MakeFace(f, s, 1.e-7); b.Add(all, f); }
  template <class Make> void run(int i, const char* kind, Make make) {
    try {
      const auto made = make();
      const bool wrong = !made.IsNull() && isWrong(made);
      if (!made.IsNull() && !wrong) add(made);
      say(i, kind, made.IsNull() ? "none" : wrong ? "wrong" : "done");
    } catch (const Standard_Failure&) {
      say(i, kind, "raised");
    }
  }
};

static std::string number(double x) {
  char b[40];
  std::snprintf(b, sizeof b, "%.17g", x);
  return std::isnan(x) ? "nan" : b;
}

static std::string numbers(const gp_Trsf& t) {
  std::string s;
  for (int r = 1; r <= 3; ++r) for (int c = 1; c <= 4; ++c) s += number(t.Value(r, c)) + " ";
  s += number(t.ScaleFactor()) + " " + std::to_string(t.Form());
  return s.find("nan") != std::string::npos || s.find("inf") != std::string::npos ? "wrong" : s;
}

int main(int argc, char** argv) {
  std::printf("{\"oracle\":\"step_to_geom\",\"occt\":\"8.0.2\",\"cases\":[");
  for (int n = 1; n < argc; ++n) {
    std::ifstream in(argv[n]);
    std::stringstream text;
    text << in.rdbuf();
    std::istringstream again(text.str());
    STEPControl_Reader reader;
    reader.ReadStream("in", again);
    const Handle(StepData_StepModel) model = reader.StepModel();
    Case c;
    const double lengths[] = {1., 25.4, 1000., 0.1}, angles[] = {1., M_PI / 180.};
    c.factors.InitializeFactors(lengths[n % 4], angles[n / 4 % 2], 1.);
    const StepData_Factors& f = c.factors;
    // OCCT forgets the unit of length for the distance of an offset curve.
    for (int i = 1; i <= model->NbEntities(); ++i)
      if (Handle(StepGeom_OffsetCurve3d) o = Handle(StepGeom_OffsetCurve3d)::DownCast(model->Value(i))) o->SetDistance(o->Distance() * f.LengthFactor());
    for (int i = 1; i <= model->NbEntities(); ++i) {
      const Handle(Standard_Transient) e = model->Value(i);
      if (Handle(StepGeom_Curve) x = Handle(StepGeom_Curve)::DownCast(e)) {
        c.run(i, "c3", [&] { return StepToGeom::MakeCurve(x, f); });
        c.run(i, "c2", [&] { return StepToGeom::MakeCurve2d(x, f); });
      } else if (Handle(StepGeom_Surface) x = Handle(StepGeom_Surface)::DownCast(e)) {
        c.run(i, "s", [&] { return StepToGeom::MakeSurface(x, f); });
      } else if (Handle(StepGeom_CartesianPoint) x = Handle(StepGeom_CartesianPoint)::DownCast(e)) {
        const Handle(Geom_CartesianPoint) p = StepToGeom::MakeCartesianPoint(x, f);
        if (!p.IsNull()) c.add(p->Pnt());
        const Handle(Geom2d_CartesianPoint) q = StepToGeom::MakeCartesianPoint2d(x, f);
        if (!q.IsNull()) c.add(gp_Pnt(q->X(), q->Y(), 0.));
        c.say(i, "p", (p.IsNull() ? "none " : "done ") + std::string(q.IsNull() ? "none" : "done"));
      } else if (Handle(StepGeom_Direction) x = Handle(StepGeom_Direction)::DownCast(e)) {
        const Handle(Geom_Direction) d = StepToGeom::MakeDirection(x);
        if (!d.IsNull()) c.add(gp_Pnt(d->Dir().XYZ()));
        const Handle(Geom2d_Direction) q = StepToGeom::MakeDirection2d(x);
        if (!q.IsNull()) c.add(gp_Pnt(q->Dir2d().X(), q->Dir2d().Y(), 0.));
        c.say(i, "d", (d.IsNull() ? "none " : "done ") + std::string(q.IsNull() ? "none" : "done"));
      } else if (Handle(StepGeom_Vector) x = Handle(StepGeom_Vector)::DownCast(e)) {
        const Handle(Geom_VectorWithMagnitude) d = StepToGeom::MakeVectorWithMagnitude(x, f);
        if (!d.IsNull()) c.add(gp_Pnt(d->Vec().XYZ()));
        const Handle(Geom2d_VectorWithMagnitude) q = StepToGeom::MakeVectorWithMagnitude2d(x);
        if (!q.IsNull()) c.add(gp_Pnt(q->X(), q->Y(), 0.));
        c.say(i, "v", (d.IsNull() ? "none " : "done ") + std::string(q.IsNull() ? "none" : "done"));
      } else if (Handle(StepGeom_Axis1Placement) x = Handle(StepGeom_Axis1Placement)::DownCast(e)) {
        c.run(i, "a1", [&]() -> Handle(Geom_Curve) {
          const Handle(Geom_Axis1Placement) a = StepToGeom::MakeAxis1Placement(x, f);
          return a.IsNull() ? nullptr : new Geom_Line(a->Ax1());
        });
      } else if (Handle(StepGeom_Axis2Placement3d) x = Handle(StepGeom_Axis2Placement3d)::DownCast(e)) {
        c.run(i, "a3", [&]() -> Handle(Geom_Surface) {
          const Handle(Geom_Axis2Placement) a = StepToGeom::MakeAxis2Placement(x, f);
          return a.IsNull() ? nullptr : new Geom_Plane(gp_Ax3(a->Ax2()));
        });
      } else if (Handle(StepGeom_SuParameters) x = Handle(StepGeom_SuParameters)::DownCast(e)) {
        c.run(i, "su", [&]() -> Handle(Geom_Surface) { return new Geom_Plane(gp_Ax3(StepToGeom::MakeAxis2Placement(x)->Ax2())); });
      } else if (Handle(StepGeom_Axis2Placement2d) x = Handle(StepGeom_Axis2Placement2d)::DownCast(e)) {
        c.run(i, "a2", [&]() -> Handle(Geom2d_Curve) {
          const Handle(Geom2d_AxisPlacement) a = StepToGeom::MakeAxisPlacement(x, f);
          return a.IsNull() ? nullptr : new Geom2d_Line(a->Ax2d());
        });
      } else if (Handle(StepGeom_CartesianTransformationOperator3d) x = Handle(StepGeom_CartesianTransformationOperator3d)::DownCast(e)) {
        try {
          gp_Trsf t;
          const bool done = StepToGeom::MakeTransformation3d(x, t, f);
          c.say(i, "t3", done ? numbers(t) : "none");
        } catch (const Standard_Failure&) {
          c.say(i, "t3", "raised");
        }
      } else if (Handle(StepGeom_CartesianTransformationOperator2d) x = Handle(StepGeom_CartesianTransformationOperator2d)::DownCast(e)) {
        try {
          gp_Trsf2d t;
          const bool done = StepToGeom::MakeTransformation2d(x, t, f);
          c.say(i, "t2", done ? numbers(gp_Trsf(t)) : "none");
        } catch (const Standard_Failure&) {
          c.say(i, "t2", "raised");
        }
      }
    }
    std::ostringstream brep;
    BRepTools::Write(c.all, brep);
    std::printf("%s\n{\"input\":%s,\"factors\":%s,\"log\":[%s],\"brep\":%s}", n > 1 ? "," : "", json(text.str()).c_str(),
                oracle::arr({f.LengthFactor(), f.PlaneAngleFactor()}).c_str(), c.log.c_str(), json(brep.str()).c_str());
  }
  std::printf("\n]}\n");
}
