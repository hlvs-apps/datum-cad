// Contap_Contour on every face of the hlr bodies: the lines, their vertices and points.
#include "hlr_common.hxx"
#include <BRepAdaptor_Curve2d.hxx>
#include <BRepTopAdaptor_Tool.hxx>
#include <BRepTopAdaptor_TopolTool.hxx>
#include <Contap_Contour.hxx>
#include <Contap_Line.hxx>
#include <Contap_Point.hxx>
#include <IntSurf_LineOn2S.hxx>
#include <IntSurf_PntOn2S.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
using namespace oracle;

static std::string line(const Contap_Line& l) {
  std::vector<double> v{(double)l.TypeContour(), (double)l.TransitionOnS()};
  if (l.TypeContour() == Contap_Lin) {
    gp_Lin k = l.Line();
    for (double x : {k.Location().X(), k.Location().Y(), k.Location().Z(), k.Direction().X(), k.Direction().Y(), k.Direction().Z()}) v.push_back(x);
  } else if (l.TypeContour() == Contap_Circle) {
    gp_Circ k = l.Circle();
    for (double x : {k.Location().X(), k.Location().Y(), k.Location().Z(), k.Axis().Direction().X(), k.Axis().Direction().Y(), k.Axis().Direction().Z(), k.XAxis().Direction().X(), k.XAxis().Direction().Y(), k.XAxis().Direction().Z(), k.Radius()}) v.push_back(x);
  } else if (l.TypeContour() == Contap_Walking) {
    for (int i = 1; i <= l.NbPnts(); i++) {
      double a, b;
      l.Point(i).ParametersOnS2(a, b);
      for (double x : {l.Point(i).Value().X(), l.Point(i).Value().Y(), l.Point(i).Value().Z(), a, b}) v.push_back(x);
    }
  }
  std::string s = "{\"l\":" + arr(v) + ",\"v\":[";
  for (int i = 1; i <= l.NbVertex(); i++) {
    const Contap_Point& p = l.Vertex(i);
    double a, b;
    p.Parameters(a, b);
    if (i > 1) s += ",";
    s += arr({p.ParameterOnLine(), p.Value().X(), p.Value().Y(), p.Value().Z(), a, b, (double)p.IsOnArc(), (double)p.IsVertex(), (double)p.IsMultiple(), (double)p.IsInternal(),
              p.IsOnArc() ? p.ParameterOnArc() : 0.0, p.IsOnArc() ? (double)p.TransitionOnLine().TransitionType() : 0.0, p.IsOnArc() ? (double)p.TransitionOnArc().TransitionType() : 0.0});
  }
  return s + "]}";
}

// With an argument: where the normal has an angle to the direction, 0.3 or -0.2, instead of a right one.
int main(int argc, char**) {
  Out o;
  o.begin("hlr_contour");
  for (double draft : argc > 1 ? std::vector<double>{0.3, -0.2} : std::vector<double>{0.0})
  for (const hlr::Body& b : hlr::bodies()) {
    if (draft >= 0) o.case_("{\"body\":" + str(b.name) + ",\"text\":" + hlr::quoted(b.text) + "}");
    for (const hlr::View& w : hlr::views()) {
      if (draft != 0 && w.persp) continue;
      gp_Trsf tr = hlr::projector(w).Transformation();
      tr.Invert();
      gp_Vec z(0, 0, 1);
      z.Transform(tr);
      std::string s = "{\"on\":" + str(b.name) + ",\"view\":" + str(w.name) + ",\"persp\":" + (w.persp ? "true" : "false") + ",\"z\":" + arr({z.X(), z.Y(), z.Z()}) + ",\"focus\":" + num(w.focus) + (draft != 0 ? ",\"draft\":" + num(draft) : "") + ",\"faces\":[";
      bool first = true;
      for (TopExp_Explorer e(b.shape, TopAbs_FACE); e.More(); e.Next()) {
        TopoDS_Face f = TopoDS::Face(e.Current().Oriented(TopAbs_FORWARD));
        BRepTopAdaptor_Tool t(f, Precision::PConfusion());
        Contap_Contour c;
        if (w.persp) { gp_Pnt eye; eye.SetXYZ(w.focus * z.XYZ()); c.Init(eye); } else if (draft != 0) c.Init(gp_Dir(z), draft); else c.Init(gp_Dir(z));
        if (!first) s += ",";
        first = false;
        try {
          c.Perform(t.GetSurface(), t.GetTopolTool());
          s += "[";
          if (c.IsDone()) for (int i = 1; i <= c.NbLines(); i++) s += (i > 1 ? "," : "") + line(c.Line(i));
          else s += "\"not done\"";
          s += "]";
        } catch (const Standard_Failure&) { s += "[\"throws\"]"; }
      }
      o.case_(s + "]}");
    }
  }
  o.end();
}
