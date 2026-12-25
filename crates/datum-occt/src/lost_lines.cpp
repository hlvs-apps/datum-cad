// The lines a boolean of the kernel lost, and how it is made to find them.
//
// OCCT cuts every face along the lines in which it crosses the faces of the other operands, and puts
// each piece into the result or leaves it out. Where it loses such a line, or a part of it, the face
// stays whole there, and the result keeps or drops too much of it. It says nothing. So the places where
// two faces cross (`Crosser`, which does not ask the kernel) are looked up in what it made of the two:
// one line has to run through there that cuts both, and of the pieces of a face on either side of it
// one bounds the result and one does not.
//
// The kernel looks for a line from the edges of the faces, and from a coarse mesh of start points. It is
// the lines that meet no edge that it loses. So an edge is drawn across the faces at some of the places
// where a line is missing, and the boolean is made again. That may lose another part of the line: then
// more edges are drawn. They are taken out of the result again. The faces stay where they are, so the
// places are looked for once.
//
// A line that runs close by a pole of a ball is a case of its own: there no edge helps. A whole ball
// has no direction, so its poles are put where no line comes near.

#include "src/lost_lines.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

#include <BOPAlgo_Builder.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_BuilderAlgo.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepTools.hxx>
#include <BRepTools_ReShape.hxx>
#include <BRep_Builder.hxx>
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
#include <TopTools_DataMapOfShapeShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListIteratorOfListOfShape.hxx>
#include <TopTools_MapIteratorOfMapOfShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <gp_Vec.hxx>

#include "src/shape_box.h"
#include "src/measure.h"
#include "src/overlap.h"

namespace datum_occt {
namespace {

constexpr double INF = std::numeric_limits<double>::infinity();

// What two faces hold between them beside a line that was lost counts from this thickness (mm): as
// much as either may be off (`BOOLEAN_SIDE_TOL`).
constexpr double THIN = 2e-3;

// How inexact (mm) a line of the kernel may be.
constexpr double INEXACT = 1e-3;

// Of the places where two operands lost a line, one gets an edge first, in the one operand: every edge
// makes the next boolean longer. After that so many get one, in both, and so often. (With more at once no
// more pairs of rings, balls and pins come out right, and the faces fall into crumbs.)
constexpr std::size_t LINES = 3;
constexpr int MOST_ROUNDS = 7;

// After so many rounds that lost no less than one before, the kernel will not get it right.
constexpr int PATIENCE = 2;

using Images = TopTools_DataMapOfShapeListOfShape;

// What became of `shape`: its images, or itself.
void add_parts(const TopoDS_Shape& shape, const Images* images, TopTools_IndexedMapOfShape& out) {
  const TopTools_ListOfShape* parts = images != nullptr ? images->Seek(shape) : nullptr;
  if (parts == nullptr) {
    out.Add(shape);
    return;
  }
  for (const TopoDS_Shape& part : *parts) {
    out.Add(part);
  }
}

// The parts of `shapes`, first by the one, then by the other.
TopTools_IndexedMapOfShape parts_of(const TopTools_IndexedMapOfShape& shapes, const Images* first,
                                    const Images* then) {
  TopTools_IndexedMapOfShape between, out;
  for (int k = 1; k <= shapes.Extent(); ++k) {
    add_parts(shapes(k), first, between);
  }
  for (int k = 1; k <= between.Extent(); ++k) {
    add_parts(between(k), then, out);
  }
  return out;
}

TopTools_IndexedMapOfShape edges_of(const TopoDS_Shape& face) {
  TopTools_IndexedMapOfShape out;
  TopExp::MapShapes(face, TopAbs_EDGE, out);
  return out;
}

// Where pieces of a face end: at which edges, and which piece on either side of each. (One that lies
// within a piece ends nothing, and one that stands for a point, the pole of a ball, is made anew for
// every piece.)
struct Ends {
  TopTools_IndexedMapOfShape edges;
  std::vector<std::vector<int>> pieces;

  void add(const TopoDS_Shape& piece, int name) {
    for (TopExp_Explorer ex(piece, TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopAbs_Orientation side = ex.Current().Orientation();
      if ((side == TopAbs_FORWARD || side == TopAbs_REVERSED) &&
          !BRep_Tool::Degenerated(TopoDS::Edge(ex.Current()))) {
        const std::size_t k = static_cast<std::size_t>(edges.Add(ex.Current()));
        pieces.resize(std::max(pieces.size(), k));
        pieces[k - 1].push_back(name);
      }
    }
  }
};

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

struct Edge {
  TopoDS_Edge edge;
  Bnd_Box box;
  double off;  // how far the face may end beside it
  int at;      // in `Ends`

  // Whether it runs through the place `c`, or beside it by no more than `room`.
  bool meets(const Crossing& c, double room) const {
    const double most = std::max(off + THIN / c.sine, room);
    Bnd_Box near(c.at, c.at);
    near.Enlarge(most);
    return !near.IsOut(box) && distance_to(edge, c.at, most) <= most;
  }
};

// Where a face ends, and where the pieces do that a boolean cut it into.
struct Borders {
  std::vector<Edge> own, drawn;
  Ends ends;
  std::vector<char> kept;  // whether each piece bounds the result
};

// A line that meets another at this angle (its sine) or more cuts it well enough.
constexpr double ASKEW = 0.5;

// A line across a face that is so many times as long as the face is wide there is cut off: along the wall
// of a rail of 1 m the kernel takes seconds to draw it.
constexpr double LONG = 4.0;

// Adds the edges to `out` that cut `face` at the place `at` across `line`: one of the two lines of its
// parameters through there, from border to border of the rectangle the face lies in. It is the one that
// runs the most across, or where both run across it the shorter. A long one ends at two lines of the
// other kind, one on either side: a piece of the face about as long as wide is cut in two then.
void draw_across(const TopoDS_Face& face, const gp_Pnt& at, const gp_Vec& line,
                 TopTools_ListOfShape& out) {
  const Handle(Geom_Surface) surface = BRep_Tool::Surface(face);
  Handle(ShapeAnalysis_Surface) places = new ShapeAnalysis_Surface(surface);
  gp_Pnt2d uv = places->ValueOfUV(at, 1e-7);
  double u0, u1, v0, v1;
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  const auto turned = [](double x, double from, double to, double period) {
    return period > 0.0 ? x - period * std::round((x - 0.5 * (from + to)) / period) : x;
  };
  const double u = turned(uv.X(), u0, u1, surface->IsUPeriodic() ? surface->UPeriod() : 0.0);
  const double v = turned(uv.Y(), v0, v1, surface->IsVPeriodic() ? surface->VPeriod() : 0.0);
  gp_Pnt p;
  gp_Vec du, dv;
  surface->D1(u, v, p, du, dv);
  struct Way {
    bool along_u;
    double at, from, to;
    gp_Vec d;
    double across = 0.0, length = 0.0;
  };
  const auto curve = [&](bool along_u, double where) {
    return along_u ? surface->VIso(where) : surface->UIso(where);
  };
  const auto add = [&](bool along_u, double where, double from, double to) {
    BRepBuilderAPI_MakeEdge edge(curve(along_u, where), from, to);
    if (edge.IsDone()) {
      out.Append(edge.Edge());
    }
  };
  Way along_u{true, u, u0, u1, du}, along_v{false, v, v0, v1, dv};
  for (Way* way : {&along_u, &along_v}) {
    const double size = way->d.Magnitude() * line.Magnitude();
    way->across = size > 0.0 ? way->d.Crossed(line).Magnitude() / size : 0.0;
    const Handle(Geom_Curve) c = curve(way->along_u, way->along_u ? v : u);
    constexpr int N = 16;
    gp_Pnt last = c->Value(way->from);
    for (int k = 1; k <= N; ++k) {
      const gp_Pnt next = c->Value(way->from + (way->to - way->from) * k / N);
      way->length += next.Distance(last);
      last = next;
    }
  }
  const bool either = std::min(along_u.across, along_v.across) >= ASKEW;
  const bool take_v = either ? along_v.length <= along_u.length : along_v.across >= along_u.across;
  Way &best = take_v ? along_v : along_u, &other = take_v ? along_u : along_v;
  if (best.length > LONG * other.length && other.length > 0.0 && best.d.Magnitude() > 0.0) {
    const double reach = other.length / best.d.Magnitude();
    if (best.at - best.from > 1.5 * reach) {
      best.from = best.at - reach;
      add(other.along_u, best.from, other.from, other.to);
    }
    if (best.to - best.at > 1.5 * reach) {
      best.to = best.at + reach;
      add(other.along_u, best.to, other.from, other.to);
    }
  }
  add(best.along_u, other.at, best.from, best.to);
}

// Whether `face` is all of a ball: its edges are the seam and the poles.
bool whole_ball(const TopoDS_Face& face) {
  if (BRepAdaptor_Surface(face, Standard_False).GetType() != GeomAbs_Sphere) {
    return false;
  }
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(face, TopAbs_EDGE, edges);
  int real = 0;
  for (int k = 1; k <= edges.Extent(); ++k) {
    real += BRep_Tool::Degenerated(TopoDS::Edge(edges(k))) ? 0 : 1;
  }
  return edges.Extent() == 3 && real == 1;
}

// The ball of `face` with its poles as far as can be from the `places` where something crosses it.
TopoDS_Face turned_ball(const TopoDS_Face& face, const std::vector<LineSearch::Place>& places) {
  const gp_Sphere ball = BRepAdaptor_Surface(face, Standard_False).Sphere();
  gp_Dir best = ball.Position().Direction();
  double farthest = -1.0;
  for (int x = -2; x <= 2; ++x) {
    for (int y = -2; y <= 2; ++y) {
      for (int z = 0; z <= 2; ++z) {
        if (x == 0 && y == 0 && z == 0) {
          continue;
        }
        const gp_Dir axis(x, y, z);
        double near = 2.0;  // from a pole of a ball of radius 1
        for (const Crossing& c : places) {
          if (c.a.IsSame(face) || c.b.IsSame(face)) {
            const gp_Vec to(ball.Location(), c.at);
            near = std::min(near, 1.0 - std::fabs(to.Dot(gp_Vec(axis))) / to.Magnitude());
          }
        }
        if (near > farthest + 1e-9) {
          farthest = near;
          best = axis;
        }
      }
    }
  }
  const TopoDS_Shape made =
      BRepPrimAPI_MakeSphere(gp_Ax2(ball.Location(), best), ball.Radius()).Shape();
  TopoDS_Face out = TopoDS::Face(TopExp_Explorer(made, TopAbs_FACE).Current());
  // The outward side of the new one is that of the old: its surface may be drawn left-handed.
  const bool turned = ball.Direct() == (face.Orientation() == TopAbs_REVERSED);
  out.Orientation(turned ? TopAbs_REVERSED : TopAbs_FORWARD);
  BRep_Builder().UpdateFace(out, BRep_Tool::Tolerance(face));
  return out;
}

// Adds what `op` made of the edges in `edges`.
void add_images(BRepAlgoAPI_BuilderAlgo& op, TopTools_IndexedMapOfShape& edges) {
  for (int k = edges.Extent(); k > 0; --k) {
    const TopTools_ListOfShape pieces = op.Modified(edges(k));
    for (const TopoDS_Shape& piece : pieces) {
      edges.Add(piece);
    }
  }
}

}  // namespace

// One operand: as it is given, and with the edges drawn into it.
struct LineSearch::Operand {
  TopoDS_Shape given;
  TopTools_ListOfShape lines;
  std::unique_ptr<BRepAlgoAPI_Splitter> split;  // of `given` by the `lines`
  std::vector<std::pair<TopoDS_Shape, Bnd_Box>> solids;

  const Images* images() const { return split ? &split->Builder()->Images() : nullptr; }
};

LineSearch::LineSearch(const std::vector<TopoDS_Shape>& operands) : now_(operands) {
  for (const TopoDS_Shape& shape : operands) {
    Operand& operand = operands_.emplace_back();
    operand.given = shape;
  }
  for (int i = 0; i < static_cast<int>(operands.size()); ++i) {
    for (int j = i + 1; j < static_cast<int>(operands.size()); ++j) {
      const Crossings seen = crosser_.between(operands[i], operands[j], false);
      complete_ = complete_ && seen.complete;
      pairs_ += seen.pairs;
      for (const Crossing& c : seen.found) {
        places_.push_back({c, i, j, false});
      }
    }
  }
  if (places_.empty()) {
    return;
  }
  for (Operand& operand : operands_) {
    for (TopExp_Explorer ex(operand.given, TopAbs_SOLID); ex.More(); ex.Next()) {
      operand.solids.emplace_back(ex.Current(), Bnd_Box());
      add_box(ex.Current(), operand.solids.back().second);
    }
  }
}

LineSearch::~LineSearch() = default;

// Whether a solid that neither of the two faces belongs to reaches to the place `p`: then the pieces
// on both sides of the line may lie in that one.
bool LineSearch::covered(const Place& p) const {
  for (const Operand& operand : operands_) {
    for (const auto& [solid, box] : operand.solids) {
      if (box.IsOut(p.at)) {
        continue;
      }
      TopTools_IndexedMapOfShape faces;
      TopExp::MapShapes(solid, TopAbs_FACE, faces);
      if (!faces.Contains(p.a) && !faces.Contains(p.b)) {
        return true;
      }
    }
  }
  return false;
}

std::optional<LineSearch::Fault> LineSearch::fault(BRepAlgoAPI_BuilderAlgo& op, bool common) {
  const Images& images = op.Builder()->Images();
  const TopTools_DataMapOfShapeShape& twins = op.Builder()->ShapesSD();
  TopTools_MapOfShape in_result;
  for (TopExp_Explorer ex(op.Shape(), TopAbs_FACE); ex.More(); ex.Next()) {
    in_result.Add(ex.Current());
  }
  const auto kept = [&](const TopoDS_Shape& piece) {
    const TopoDS_Shape* twin = twins.Seek(piece);
    return in_result.Contains(piece) || (twin != nullptr && in_result.Contains(*twin));
  };
  // The faces as they were given: an edge that was drawn into one ends it nowhere.
  NCollection_DataMap<TopoDS_Shape, Borders, TopTools_ShapeMapHasher> known;
  const auto borders = [&](const TopoDS_Face& face, int operand) -> const Borders& {
    if (const Borders* found = known.Seek(face)) {
      return *found;
    }
    Borders& out = *known.Bound(face, Borders());
    const Images* drawn = operands_[operand].images();
    TopTools_IndexedMapOfShape whole;
    whole.Add(face);
    const TopTools_IndexedMapOfShape edges = edges_of(face);
    const TopTools_IndexedMapOfShape pieces = parts_of(whole, drawn, &images),
                                     own = parts_of(edges, drawn, &images);
    for (int k = 1; k <= pieces.Extent(); ++k) {
      out.ends.add(pieces(k), k - 1);
      out.kept.push_back(kept(pieces(k)) ? 1 : 0);
    }
    // (Where the kernel cannot end a piece at a line, it calls the line as inexact as that takes. One
    // it made is no more so than the face itself, or `INEXACT`.)
    double most = std::max(INEXACT, BRep_Tool::Tolerance(face));
    for (int k = 1; k <= edges.Extent(); ++k) {
      most = std::max(most, BRep_Tool::Tolerance(TopoDS::Edge(edges(k))));
    }
    const auto add = [&](const TopoDS_Edge& edge, int at, std::vector<Edge>& to) {
      if (!BRep_Tool::Degenerated(edge)) {
        to.push_back({edge, Bnd_Box(), std::min(most, BRep_Tool::Tolerance(edge)), at});
        add_box(edge, to.back().box);
      }
    };
    for (int k = 1; k <= own.Extent(); ++k) {
      add(TopoDS::Edge(own(k)), 0, out.own);
    }
    for (int k = 1; k <= out.ends.edges.Extent(); ++k) {
      if (!own.Contains(out.ends.edges(k))) {
        add(TopoDS::Edge(out.ends.edges(k)), k - 1, out.drawn);
      }
    }
    return out;
  };
  // Whether of the pieces of a face on either side of an edge one bounds the result.
  const auto parted = [](const Borders& b, int edge) {
    const std::vector<int>& sides = b.ends.pieces[static_cast<std::size_t>(edge)];
    return sides.size() == 2 && b.kept[sides[0]] != b.kept[sides[1]];
  };
  lost_.clear();
  untold_.clear();
  std::optional<Fault> first;
  for (std::size_t k = 0; k < places_.size(); ++k) {
    const Place& c = places_[k];
    const Borders &a = borders(c.a, c.i), &b = borders(c.b, c.j);
    const auto runs = [&](const Edge& edge) { return edge.meets(c, 0.0); };
    // (At the edge of the one the two may only touch.)
    if (std::any_of(a.own.begin(), a.own.end(), runs) ||
        std::any_of(b.own.begin(), b.own.end(), runs)) {
      untold_.push_back(k);
      continue;
    }
    const char* what = "it lost the line in which two faces cross";
    bool line = false;
    for (const Edge& edge : a.drawn) {
      const int twin = b.ends.edges.FindIndex(edge.edge);
      if (twin == 0 || !edge.meets(c, c.room)) {
        continue;
      }
      if ((parted(a, edge.at) && parted(b, twin - 1)) || (common && operands_.size() > 2) ||
          covered(c)) {
        what = nullptr;
        break;
      }
      // (Another line of these faces can be lost, so that the pieces on both sides go the same way.)
      line = true;
      what = "it took one side of a face for the other where two faces cross";
    }
    if (what == nullptr) {
      continue;
    }
    if (!line) {
      lost_.push_back(k);
    }
    if (!first) {
      first = Fault{what, c.at};
    }
  }
  return first ? first : torn(op, now_);
}

gp_XYZ LineSearch::facing() const {
  gp_XYZ best = Overlap::VIEW;
  double seen = -1.0;  // the worst sine of the angle to a face there
  for (int k = 0; k < 13; ++k) {
    // The usual one, and the axes and what lies between them, all turned a little the same way.
    static constexpr std::array<std::array<int, 3>, 12> WAYS{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1},
                                                              {1, 1, 0}, {1, -1, 0}, {1, 0, 1},
                                                              {1, 0, -1}, {0, 1, 1}, {0, 1, -1},
                                                              {1, 1, 1}, {1, -1, 1}, {-1, 1, 1}}};
    gp_XYZ way = Overlap::VIEW;
    if (k > 0) {
      const auto& [x, y, z] = WAYS[static_cast<std::size_t>(k - 1)];
      way = gp_XYZ(x + 0.071 * y - 0.053 * z, y - 0.071 * x + 0.037 * z, z + 0.053 * x - 0.037 * y);
      way.Normalize();
    }
    double worst = 1.0;
    for (const Place& c : places_) {
      worst = std::min({worst, std::fabs(c.normal_a.XYZ().Dot(way)), std::fabs(c.normal_b.XYZ().Dot(way))});
    }
    if (worst > seen + 0.1) {  // (the usual one unless another is clearly better)
      seen = worst;
      best = way;
    }
  }
  return best;
}

std::vector<gp_Pnt> LineSearch::beside_edges() const {
  // How far (mm) from both faces they lie, and from the line at most.
  constexpr double OFF = 3e-3, FAR = 0.5;
  std::vector<gp_Pnt> out;
  for (const std::size_t k : untold_) {
    const Place& c = places_[k];
    for (const gp_Vec& way : {c.normal_a + c.normal_b, c.normal_a - c.normal_b}) {
      // (Along the middle between the two faces the distance to them grows by half of `way`.)
      const double length = way.Magnitude(), far = length > 0.0 ? 2.0 * OFF / length : INF;
      if (far <= FAR) {
        out.push_back(c.at.Translated(way * (far / length)));
        out.push_back(c.at.Translated(way * (-far / length)));
      }
    }
  }
  return out;
}

// A face of `operands` that `op` cut into pieces and lost one of.
std::optional<LineSearch::Fault> LineSearch::torn(BRepAlgoAPI_BuilderAlgo& op,
                                                  const std::vector<TopoDS_Shape>& operands) {
  const Images& images = op.Builder()->Images();
  for (const TopoDS_Shape& operand : operands) {
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(operand, TopAbs_FACE, faces);
    for (int k = 1; k <= faces.Extent(); ++k) {
      const TopTools_ListOfShape* pieces = images.Seek(faces(k));
      if (pieces == nullptr) {
        continue;
      }
      // An edge that the boolean drew within the face has a piece on either side.
      Ends ends;
      for (const TopoDS_Shape& piece : *pieces) {
        ends.add(piece, 0);
      }
      const TopTools_IndexedMapOfShape own = parts_of(edges_of(faces(k)), nullptr, &images);
      for (int e = 1; e <= ends.edges.Extent(); ++e) {
        if (ends.pieces[static_cast<std::size_t>(e - 1)].size() == 1 &&
            !own.Contains(ends.edges(e))) {
          return Fault{"it lost a part of the face",
                       gp_Pnt(area_properties(TopoDS::Face(faces(k))).centre)};
        }
      }
    }
  }
  return std::nullopt;
}

bool LineSearch::draw(std::size_t most_pairs) {
  // (The less is lost, the nearer it is to being right. Where nothing is, it is wrong in another way.)
  if (!lost_.empty() && lost_.size() < least_) {
    least_ = lost_.size();
    tries_ = 0;
  }
  if (rounds_ == MOST_ROUNDS || tries_ == PATIENCE || pairs_ * rounds_ >= most_pairs) {
    return false;
  }
  ++rounds_;
  ++tries_;
  if (rounds_ == 1 && turn_balls()) {
    return true;
  }
  // The places to draw at, none of them twice, from all over the lines: where no line is missing, at a
  // few more each time.
  const bool first = !lost_.empty() && !drawn();
  const std::size_t most = first ? 1 : lost_.empty() ? 1 + rounds_ : LINES;
  std::vector<std::size_t> open;
  for (std::size_t k = 0; k < places_.size(); ++k) {
    const bool wanted = lost_.empty() || std::binary_search(lost_.begin(), lost_.end(), k);
    if (wanted && !places_[k].drawn) {
      open.push_back(k);
    }
  }
  bool drew = false;
  for (std::size_t from = 0, to = 0; from < open.size(); from = to) {
    const auto pair = [&](std::size_t at) {
      return std::pair{places_[open[at]].i, places_[open[at]].j};
    };
    while (to < open.size() && pair(to) == pair(from)) {
      ++to;
    }
    const std::size_t n = std::min(most, to - from);
    for (std::size_t k = 0; k < n; ++k) {
      // (From the middle of each part of them: they begin and end near the edges of the faces.)
      Place& c = places_[open[from + (2 * k + 1) * (to - from) / (2 * n)]];
      c.drawn = drew = true;
      draw_across(c.a, c.at, c.along, operands_[c.i].lines);
      if (!first) {
        draw_across(c.b, c.at, c.along, operands_[c.j].lines);
      }
    }
  }
  return drew && split();
}

// Draws the `lines` of every operand into it. False when that cannot be done for any.
bool LineSearch::split() {
  bool any = false;
  for (std::size_t k = 0; k < operands_.size(); ++k) {
    Operand& operand = operands_[k];
    if (operand.lines.IsEmpty()) {
      continue;
    }
    auto split = std::make_unique<BRepAlgoAPI_Splitter>();
    TopTools_ListOfShape arguments;
    arguments.Append(operand.given);
    split->SetArguments(arguments);
    split->SetTools(operand.lines);
    split->SetNonDestructive(Standard_True);
    split->Build();
    if (!split->IsDone() || split->Shape().IsNull()) {
      continue;  // the boolean gets the operand as it was, and is checked
    }
    TopTools_IndexedMapOfShape before, after;
    TopExp::MapShapes(operand.given, TopAbs_SOLID, before);
    TopExp::MapShapes(split->Shape(), TopAbs_SOLID, after);
    if (before.Extent() != after.Extent() || torn(*split, {operand.given})) {
      continue;
    }
    now_[k] = split->Shape();
    operand.split = std::move(split);
    any = true;
  }
  return any;
}

void LineSearch::undraw() {
  for (std::size_t k = 0; k < operands_.size(); ++k) {
    operands_[k].split.reset();
    now_[k] = operands_[k].given;
  }
}

bool LineSearch::drawn() const {
  return std::any_of(operands_.begin(), operands_.end(),
                     [](const Operand& operand) { return operand.split != nullptr; });
}

// Puts the poles of the whole balls among the faces that lost a line elsewhere. False when there is
// none.
bool LineSearch::turn_balls() {
  bool any = false;
  for (int i = 0; i < static_cast<int>(operands_.size()); ++i) {
    Operand& operand = operands_[i];
    TopTools_IndexedMapOfShape crossed, faces;
    const auto add = [&](const Place& c) {
      if (c.i == i || c.j == i) {
        crossed.Add(c.i == i ? c.a : c.b);
      }
    };
    if (lost_.empty()) {
      std::for_each(places_.begin(), places_.end(), add);
    }
    for (const std::size_t k : lost_) {
      add(places_[k]);
    }
    TopExp::MapShapes(operand.given, TopAbs_FACE, faces);
    BRepTools_ReShape change;
    bool here = false;
    for (int k = 1; k <= faces.Extent(); ++k) {
      const TopoDS_Face& face = TopoDS::Face(faces(k));
      if (!crossed.Contains(face) || !whole_ball(face)) {
        continue;
      }
      const TopoDS_Face turned = turned_ball(face, places_);
      change.Replace(face, turned);
      for (Place& c : places_) {
        c.a = c.a.IsSame(face) ? turned : c.a;
        c.b = c.b.IsSame(face) ? turned : c.b;
      }
      here = true;
    }
    if (here) {
      operand.given = now_[i] = change.Apply(operand.given);
      any = true;
    }
  }
  return any;
}

TopoDS_Shape LineSearch::without_lines(BRepAlgoAPI_BuilderAlgo& op,
                                       const TopoDS_Shape& result) const {
  TopTools_IndexedMapOfShape drawn;
  for (const Operand& operand : operands_) {
    if (operand.split) {
      for (const TopoDS_Shape& line : operand.lines) {
        drawn.Add(line);
      }
      add_images(*operand.split, drawn);
    }
  }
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
