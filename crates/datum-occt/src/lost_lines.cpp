#include "src/lost_lines.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

#include <BOPAlgo_Builder.hxx>
#include <BRepAlgoAPI_BuilderAlgo.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Surface.hxx>
#include <NCollection_DataMap.hxx>
#include <ShapeAnalysis_Surface.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_DataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListIteratorOfListOfShape.hxx>
#include <TopTools_MapIteratorOfMapOfShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <gp_Vec.hxx>

#include "src/measure.h"

namespace datum_occt {

static constexpr double INF = std::numeric_limits<double>::infinity();

// What two faces hold between them beside a line that was lost counts from this thickness (mm): as
// much as either may be off (`BOOLEAN_SIDE_TOL`).
static constexpr double THIN = 2e-3;

// So many edges are drawn into an operand at a time, and so often. (Of 250 pairs of rings the kernel
// got wrong, most were right after one round, and all after eight.)
static constexpr std::size_t LINES = 4;
static constexpr int MOST_ROUNDS = 12;

namespace {

// How far `p` lies from `edge`, where that is no more than `most`.
double distance_to(const TopoDS_Edge& edge, const gp_Pnt& p, double most) {
  double from = 0.0, to = 0.0;
  const Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, from, to);
  if (curve.IsNull()) {
    return INF;
  }
  double near = std::min(curve->Value(from).Distance(p), curve->Value(to).Distance(p));
  if (near > most) {
    const GeomAPI_ProjectPointOnCurve foot(p, curve, from, to);
    if (foot.NbPoints() > 0) {
      near = std::min(near, foot.LowerDistance());
    }
  }
  return near;
}

}  // namespace

const Crossing* LineSearch::lost(BRepAlgoAPI_BuilderAlgo& op,
                                 const std::vector<TopoDS_Shape>& operands) {
  const TopTools_DataMapOfShapeListOfShape& images = op.Builder()->Images();
  struct Edge {
    TopoDS_Edge edge;
    Bnd_Box box;
  };
  // The edges that end the pieces the boolean cut a face into. An edge within a piece, or one that has
  // the same piece on either side, ends nothing: a line that is not closed, a part of it was lost. (The
  // seam of the face has.)
  NCollection_DataMap<TopoDS_Shape, std::vector<Edge>, TopTools_ShapeMapHasher> known;
  const auto edges_of = [&](const TopoDS_Face& face) -> const std::vector<Edge>& {
    if (const std::vector<Edge>* edges = known.Seek(face)) {
      return *edges;
    }
    TopTools_IndexedMapOfShape map, own;
    TopExp::MapShapes(face, TopAbs_EDGE, own);
    if (const TopTools_ListOfShape* pieces = images.Seek(face)) {
      for (int k = own.Extent(); k > 0; --k) {
        if (const TopTools_ListOfShape* parts = images.Seek(own(k))) {
          for (const TopoDS_Shape& part : *parts) {
            own.Add(part);
          }
        }
      }
      for (const TopoDS_Shape& piece : *pieces) {
        std::array<TopTools_MapOfShape, 2> ends;  // forward and reversed
        for (TopExp_Explorer ex(piece.Oriented(TopAbs_FORWARD), TopAbs_EDGE); ex.More(); ex.Next()) {
          if (ex.Current().Orientation() <= TopAbs_REVERSED) {
            ends[ex.Current().Orientation() == TopAbs_FORWARD ? 0 : 1].Add(ex.Current());
          }
        }
        for (const int side : {0, 1}) {
          for (TopTools_MapIteratorOfMapOfShape it(ends[side]); it.More(); it.Next()) {
            if (!ends[1 - side].Contains(it.Value()) || own.Contains(it.Value())) {
              map.Add(it.Value());
            }
          }
        }
      }
    } else {
      map = own;
    }
    std::vector<Edge>& edges = *known.Bound(face, std::vector<Edge>());
    for (int k = 1; k <= map.Extent(); ++k) {
      const TopoDS_Edge edge = TopoDS::Edge(map(k));
      if (!BRep_Tool::Degenerated(edge)) {
        edges.push_back({edge, Bnd_Box()});
        BRepBndLib::Add(edge, edges.back().box);
      }
    }
    return edges;
  };
  const auto ends_at = [&](const TopoDS_Face& face, const Crossing& c) {
    for (const Edge& e : edges_of(face)) {
      const double most = BRep_Tool::Tolerance(e.edge) + THIN / c.sine;
      Bnd_Box near(c.at, c.at);
      near.Enlarge(most);
      if (!near.IsOut(e.box) && distance_to(e.edge, c.at, most) <= most) {
        return true;
      }
    }
    return false;
  };
  operands_ = operands;
  all_.clear();
  lost_.clear();
  complete_ = true;
  for (std::size_t i = 0; i < operands.size(); ++i) {
    for (std::size_t j = i + 1; j < operands.size(); ++j) {
      const Crossings seen = crosser_.between(operands[i], operands[j], false);
      complete_ = complete_ && seen.complete;
      for (const Crossing& c : seen.found) {
        all_.push_back(c);
        if (!ends_at(c.a, c) || !ends_at(c.b, c)) {
          lost_.push_back(c);
        }
      }
    }
  }
  return lost_.empty() ? nullptr : &lost_.front();
}

// The line of the parameters of `face` through `at` that runs the most across `line`: from border to
// border of the rectangle the face lies in.
static TopoDS_Edge line_across(const TopoDS_Face& face, const gp_Pnt& at, const gp_Vec& line) {
  const Handle(Geom_Surface) surface = BRep_Tool::Surface(face);
  Handle(ShapeAnalysis_Surface) places = new ShapeAnalysis_Surface(surface);
  gp_Pnt2d uv = places->ValueOfUV(at, 1e-7);
  double u0, u1, v0, v1;
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  const auto turned = [](double x, double from, double to, bool periodic, double period) {
    return periodic ? x - period * std::round((x - 0.5 * (from + to)) / period) : x;
  };
  const double u = turned(uv.X(), u0, u1, surface->IsUPeriodic(), surface->IsUPeriodic() ? surface->UPeriod() : 0.0);
  const double v = turned(uv.Y(), v0, v1, surface->IsVPeriodic(), surface->IsVPeriodic() ? surface->VPeriod() : 0.0);
  gp_Pnt p;
  gp_Vec du, dv;
  surface->D1(u, v, p, du, dv);
  const auto across = [&](const gp_Vec& d) {
    const double size = d.Magnitude() * line.Magnitude();
    return size > 0.0 ? d.Crossed(line).Magnitude() / size : 0.0;
  };
  const bool along_v = across(dv) >= across(du);
  const Handle(Geom_Curve) curve = along_v ? surface->UIso(u) : surface->VIso(v);
  BRepBuilderAPI_MakeEdge edge(curve, along_v ? v0 : u0, along_v ? v1 : u1);
  return edge.IsDone() ? edge.Edge() : TopoDS_Edge();
}

// Adds what `op` made of the edges in `edges`.
static void add_images(BRepAlgoAPI_BuilderAlgo& op, TopTools_IndexedMapOfShape& edges) {
  for (int k = edges.Extent(); k > 0; --k) {
    const TopTools_ListOfShape pieces = op.Modified(edges(k));
    for (const TopoDS_Shape& piece : pieces) {
      edges.Add(piece);
    }
  }
}

// `most` of `places`, from all over them.
static std::vector<Crossing> spread(const std::vector<Crossing>& places, std::size_t most) {
  if (places.size() <= most) {
    return places;
  }
  std::vector<Crossing> out;
  for (std::size_t k = 0; k < most; ++k) {
    out.push_back(places[k * places.size() / most]);
  }
  return out;
}

std::vector<TopoDS_Shape> LineSearch::draw() {
  if (all_.empty() || rounds_ == MOST_ROUNDS) {
    return {};
  }
  ++rounds_;
  // (Where no line is missing, at other places each time.)
  const std::vector<Crossing> places =
      lost_.empty() ? spread(all_, LINES + rounds_) : spread(lost_, LINES);
  std::vector<TopoDS_Shape> out = operands_;
  for (TopoDS_Shape& operand : out) {
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(operand, TopAbs_FACE, faces);
    TopTools_ListOfShape lines;
    for (const Crossing& c : places) {
      for (const TopoDS_Face* face : {&c.a, &c.b}) {
        const TopoDS_Edge line =
            faces.Contains(*face) ? line_across(*face, c.at, c.along) : TopoDS_Edge();
        if (!line.IsNull()) {
          lines.Append(line);
        }
      }
    }
    if (lines.IsEmpty()) {
      continue;
    }
    BRepAlgoAPI_Splitter split;
    TopTools_ListOfShape arguments;
    arguments.Append(operand);
    split.SetArguments(arguments);
    split.SetTools(lines);
    split.SetNonDestructive(Standard_True);
    split.Build();
    if (!split.IsDone() || split.Shape().IsNull()) {
      continue;  // the boolean gets the operand without the lines, and is checked
    }
    TopTools_IndexedMapOfShape before, after;
    TopExp::MapShapes(operand, TopAbs_SOLID, before);
    TopExp::MapShapes(split.Shape(), TopAbs_SOLID, after);
    if (before.Extent() != after.Extent()) {
      continue;
    }
    for (const TopoDS_Shape& line : lines) {
      lines_.Add(line);
    }
    add_images(split, lines_);
    operand = split.Shape();
  }
  return out;
}

TopoDS_Shape LineSearch::without_lines(BRepAlgoAPI_BuilderAlgo& op,
                                       const TopoDS_Shape& result) const {
  TopTools_IndexedMapOfShape drawn = lines_;
  add_images(op, drawn);
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(result, TopAbs_EDGE, edges);
  TopTools_MapOfShape keep;
  for (int k = 1; k <= edges.Extent(); ++k) {
    if (!drawn.Contains(edges(k))) {
      keep.Add(edges(k));
    }
  }
  if (keep.Extent() == edges.Extent()) {
    return result;
  }
  try {
    ShapeUpgrade_UnifySameDomain unite(result, Standard_True, Standard_True, Standard_False);
    unite.SetSafeInputMode(Standard_True);
    unite.KeepShapes(keep);
    unite.Build();
    const TopoDS_Shape out = unite.Shape();
    if (out.IsNull() || !BRepCheck_Analyzer(out).IsValid()) {
      return result;
    }
    const Integral before = volume_integral(result), after = volume_integral(out);
    const Integral area_before = area_integral(result), area_after = area_integral(out);
    const auto same = [](const Integral& x, const Integral& y) {
      return std::fabs(x.value - y.value) <= x.error + y.error + 1e-6 * std::fabs(x.value);
    };
    return same(before, after) && same(area_before, area_after) ? out : result;
  } catch (const Standard_Failure&) {
    return result;
  }
}

}  // namespace datum_occt
