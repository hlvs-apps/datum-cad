// Regenerates examples/vendor/parameterized_box.step with OCCT 7.9+.
// A 10 mm cube whose top plane uses uneven cubic B-spline parameter spacing.
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <GProp_GProps.hxx>
#include <Geom_BSplineSurface.hxx>
#include <STEPControl_Writer.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Solid.hxx>
int main(int argc, char **argv) {
  if (argc != 2)
    return 2;
  TColgp_Array2OfPnt poles(1, 4, 1, 4);
  const double p[4] = {0., 10. / 12., 20. / 12., 10.};
  for (int i = 1; i <= 4; ++i)
    for (int j = 1; j <= 4; ++j)
      poles(i, j) = gp_Pnt(p[i - 1], p[j - 1], 10.);
  TColStd_Array1OfReal knots(1, 2);
  knots(1) = 0.;
  knots(2) = 1.;
  TColStd_Array1OfInteger mult(1, 2);
  mult(1) = 4;
  mult(2) = 4;
  Handle(Geom_BSplineSurface) surface =
      new Geom_BSplineSurface(poles, knots, knots, mult, mult, 3, 3);
  BRepBuilderAPI_Sewing sewing(1e-7);
  const auto box = BRepPrimAPI_MakeBox(10., 10., 10.).Shape();
  for (TopExp_Explorer ex(box, TopAbs_FACE); ex.More(); ex.Next()) {
    GProp_GProps properties;
    BRepGProp::SurfaceProperties(ex.Current(), properties);
    if (properties.CentreOfMass().Z() < 9.99)
      sewing.Add(ex.Current());
  }
  sewing.Add(BRepBuilderAPI_MakeFace(surface, 1e-7).Shape());
  sewing.Perform();
  auto solid =
      BRepBuilderAPI_MakeSolid(TopoDS::Shell(sewing.SewedShape())).Solid();
  if (!BRepLib::OrientClosedSolid(solid))
    return 1;
  BRepLib::SameParameter(solid, 1e-7, true);
  if (!BRepCheck_Analyzer(solid).IsValid())
    return 1;
  STEPControl_Writer writer;
  if (writer.Transfer(solid, STEPControl_AsIs) != IFSelect_RetDone)
    return 1;
  return writer.Write(argv[1]) == IFSelect_RetDone ? 0 : 1;
}
