// Turn indexed boundary triangles into ordinary OCCT solids. Shared mesh edges
// become shared topological edges directly; no quadratic sewing/Boolean pass.
#include "src/shim.h"
#include <BRepAdaptor_Surface.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepCheck_Result.hxx>
#include <BRepLib.hxx>
#include <BRep_Builder.hxx>
#include <Geom_Line.hxx>
#include <Geom_Plane.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <algorithm>
#include <cmath>
#include <gp_Pln.hxx>
#include <gp_Vec.hxx>
#include <map>
#include <sstream>
#include <stdexcept>

namespace datum_occt {
rust::Vec<std::size_t> OcctCtx::solid_members(std::size_t h) {
  try {
    const TopoDS_Shape shape = at(h);
    rust::Vec<std::size_t> result;
    for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next()) {
      shapes.push_back(ex.Current());
      result.push_back(shapes.size() - 1);
    }
    return result;
  } catch (const Standard_Failure &e) {
    throw std::runtime_error(std::string("OCCT solid members: ") +
                             e.GetMessageString());
  }
}

bool OcctCtx::planar_solid(std::size_t h) const {
  try {
    const auto &shape = at(h);
    int solids = 0;
    for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next())
      ++solids;
    if (solids != 1)
      return false;
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next())
      if (BRepAdaptor_Surface(TopoDS::Face(ex.Current())).GetType() !=
          GeomAbs_Plane)
        return false;
    return true;
  } catch (const Standard_Failure &e) {
    throw std::runtime_error(std::string("OCCT planar check: ") +
                             e.GetMessageString());
  }
}

std::size_t
OcctCtx::solid_from_mesh(rust::Slice<const double> positions,
                         rust::Slice<const std::uint32_t> indices,
                         rust::Slice<const std::uint32_t> shell_ends) {
  try {
    if (positions.size() % 3 || indices.size() % 3 || indices.empty() ||
        shell_ends.empty() || indices.size() / 3 > 2000000 ||
        shell_ends[shell_ends.size() - 1] != indices.size() / 3)
      throw std::runtime_error(
          "solid materialization: malformed boundary mesh");
    std::size_t previous_end = 0;
    for (const auto end : shell_ends) {
      if (end <= previous_end || end > indices.size() / 3)
        throw std::runtime_error("solid materialization: invalid shell ranges");
      previous_end = end;
    }
    BRep_Builder builder;
    std::vector<gp_Pnt> points;
    std::vector<TopoDS_Vertex> vertices;
    for (std::size_t i = 0; i < positions.size(); i += 3) {
      if (!std::isfinite(positions[i]) || !std::isfinite(positions[i + 1]) ||
          !std::isfinite(positions[i + 2]))
        throw std::runtime_error("solid materialization: non-finite vertex");
      points.emplace_back(positions[i], positions[i + 1], positions[i + 2]);
      TopoDS_Vertex vertex;
      builder.MakeVertex(vertex, points.back(), 1e-7);
      vertices.push_back(vertex);
    }
    using Key = std::pair<std::uint32_t, std::uint32_t>;
    std::map<Key, TopoDS_Edge> edges;
    auto edge = [&](std::uint32_t a, std::uint32_t b) {
      if (a >= points.size() || b >= points.size() || a == b)
        throw std::runtime_error("solid materialization: invalid edge");
      const Key key = std::minmax(a, b);
      auto found = edges.find(key);
      if (found == edges.end()) {
        const gp_Vec v(points[key.first], points[key.second]);
        const double length = v.Magnitude();
        if (!std::isfinite(length) || length <= 0.)
          throw std::runtime_error("solid materialization: zero edge");
        Handle(Geom_Line) line = new Geom_Line(points[key.first], gp_Dir(v));
        TopoDS_Edge e;
        builder.MakeEdge(e, line, 1e-7);
        builder.Add(e, vertices[key.first].Oriented(TopAbs_FORWARD));
        builder.Add(e, vertices[key.second].Oriented(TopAbs_REVERSED));
        builder.Range(e, 0., length);
        builder.UpdateVertex(vertices[key.first], 0., e, 1e-7);
        builder.UpdateVertex(vertices[key.second], length, e, 1e-7);
        found = edges.emplace(key, e).first;
      }
      TopoDS_Edge e = found->second;
      if (a > b)
        e.Reverse();
      return e;
    };
    TopoDS_Solid solid;
    builder.MakeSolid(solid);
    std::size_t begin = 0;
    for (const auto end : shell_ends) {
      if (end <= begin)
        throw std::runtime_error("solid materialization: invalid shell ranges");
      TopoDS_Shell shell;
      builder.MakeShell(shell);
      for (std::size_t i = begin; i < end; ++i) {
        const auto a = indices[3 * i], b = indices[3 * i + 1],
                   c = indices[3 * i + 2];
        const TopoDS_Edge e1 = edge(a, b), e2 = edge(b, c), e3 = edge(c, a);
        gp_Vec normal =
            gp_Vec(points[a], points[b]).Crossed(gp_Vec(points[a], points[c]));
        const double length = normal.Magnitude();
        if (!std::isfinite(length) || length <= 0.)
          throw std::runtime_error(
              "solid materialization: degenerate triangle");
        normal /= length;
        TopoDS_Wire wire;
        builder.MakeWire(wire);
        builder.Add(wire, e1);
        builder.Add(wire, e2);
        builder.Add(wire, e3);
        wire.Closed(true);
        Handle(Geom_Plane) plane =
            new Geom_Plane(gp_Pln(points[a], gp_Dir(normal)));
        TopoDS_Face face;
        builder.MakeFace(face, plane, TopLoc_Location(), 1e-7);
        builder.Add(face, wire);
        BRepLib::BuildPCurveForEdgeOnPlane(e1, face);
        BRepLib::BuildPCurveForEdgeOnPlane(e2, face);
        BRepLib::BuildPCurveForEdgeOnPlane(e3, face);
        builder.Add(shell, face);
      }
      shell.Closed(true);
      builder.Add(solid, shell);
      begin = end;
    }
    // Remove internal triangulation edges on genuinely coplanar patches. This
    // restores ordinary CAD faces for selection, fillets, and shell operations.
    ShapeUpgrade_UnifySameDomain unify(solid, true, true, false);
    unify.SetLinearTolerance(1e-9);
    unify.SetAngularTolerance(1e-12);
    unify.Build();
    auto result = unify.Shape();
    if (!BRepCheck_Analyzer(result).IsValid() &&
        BRepCheck_Analyzer(solid).IsValid())
      result = solid;
    if (result.IsNull() || !BRepCheck_Analyzer(result).IsValid()) {
      std::ostringstream detail;
      detail << "solid materialization: invalid OCCT solid";
      for (const auto &candidate : {TopoDS_Shape(solid), result}) {
        BRepCheck_Analyzer analyzer(candidate);
        std::map<int, int> counts;
        for (TopExp_Explorer ex(candidate, TopAbs_FACE); ex.More(); ex.Next()) {
          if (analyzer.IsValid(ex.Current()))
            continue;
          auto checked = analyzer.Result(ex.Current());
          for (const auto status : checked->Status())
            ++counts[int(status)];
          for (checked->InitContextIterator(); checked->MoreShapeInContext();
               checked->NextShapeInContext())
            for (const auto status : checked->StatusOnShape())
              if (status != BRepCheck_NoError)
                ++counts[int(status)];
        }
        detail << " [face statuses";
        for (const auto &entry : counts)
          detail << " " << entry.first << ":" << entry.second;
        detail << "]";
      }
      throw std::runtime_error(detail.str());
    }
    shapes.push_back(result);
    return shapes.size() - 1;
  } catch (const Standard_Failure &e) {
    throw std::runtime_error(std::string("OCCT solid materialization: ") +
                             e.GetMessageString());
  }
}
} // namespace datum_occt
