// The lines a boolean of the kernel lost, and how it is made to find them.
//
// OCCT cuts every face along the lines in which it crosses the faces of the other operands, and puts
// each piece into the result or leaves it out. Where it loses such a line, or a part of it, the face
// stays whole there, and the result keeps or drops too much of it. It says nothing. So the places where
// two faces cross (`Crosser`, which does not ask the kernel) are looked up in what it made of the two:
// a piece of either has to end there.
//
// The kernel looks for a line from the edges of the faces, and from a coarse mesh of start points. It is
// the lines that meet no edge that it loses. So an edge is drawn across the faces at some of the places
// where a line is missing, and the boolean is made again. That may lose another part of the line, or
// show one that was hidden: then more edges are drawn. They are taken out of the result again.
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
#include <BRepBndLib.hxx>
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
namespace {

constexpr double INF = std::numeric_limits<double>::infinity();

// What two faces hold between them beside a line that was lost counts from this thickness (mm): as
// much as either may be off (`BOOLEAN_SIDE_TOL`).
constexpr double THIN = 2e-3;

// How inexact (mm) a line of the kernel may be.
constexpr double INEXACT = 1e-3;

// Of the places where two operands lost a line, one gets an edge first, in the one operand: every edge
// makes the next boolean longer. After that so many get one, in both, and so often. (Of 715 pairs of
// rings, balls and pins the kernel got wrong, 642 were right after one round and 708 after seven.)
constexpr std::size_t LINES = 4;
constexpr int MOST_ROUNDS = 7;

// After so many rounds that lost no less than one before, the kernel will not get it right.
constexpr int PATIENCE = 2;

using Images = TopTools_DataMapOfShapeListOfShape;

// The edges of `face` as the boolean left them: whole, or their parts.
TopTools_IndexedMapOfShape own_edges(const TopoDS_Shape& face, const Images& images) {
  TopTools_IndexedMapOfShape out;
  TopExp::MapShapes(face, TopAbs_EDGE, out);
  for (int k = out.Extent(); k > 0; --k) {
    if (const TopTools_ListOfShape* parts = images.Seek(out(k))) {
      for (const TopoDS_Shape& part : *parts) {
        out.Add(part);
      }
    }
  }
  return out;
}

// How often pieces of a face end at an edge. (One that lies within a piece ends nothing, and one that
// stands for a point, the pole of a ball, is made anew for every piece.)
struct Ends {
  TopTools_IndexedMapOfShape edges;
  std::vector<int> times;

  void add(const TopoDS_Shape& piece) {
    for (TopExp_Explorer ex(piece, TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopAbs_Orientation side = ex.Current().Orientation();
      if ((side == TopAbs_FORWARD || side == TopAbs_REVERSED) &&
          !BRep_Tool::Degenerated(TopoDS::Edge(ex.Current()))) {
        const std::size_t k = static_cast<std::size_t>(edges.Add(ex.Current()));
        times.resize(std::max(times.size(), k), 0);
        ++times[k - 1];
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
};

// Where a face ends, and where the pieces do that the boolean cut it into.
struct Borders {
  std::vector<Edge> own, drawn;
};

// (An edge that has the same piece on either side ends nothing, unless it is a seam of the face: the
// line is not closed, so a part of it was lost.)
Borders borders_of(const TopoDS_Face& face, const Images& images) {
  const TopTools_IndexedMapOfShape own = own_edges(face, images);
  TopTools_IndexedMapOfShape drawn;
  if (const TopTools_ListOfShape* pieces = images.Seek(face)) {
    for (const TopoDS_Shape& piece : *pieces) {
      Ends ends;
      ends.add(piece);
      for (int k = 1; k <= ends.edges.Extent(); ++k) {
        if (ends.times[static_cast<std::size_t>(k - 1)] == 1 && !own.Contains(ends.edges(k))) {
          drawn.Add(ends.edges(k));
        }
      }
    }
  }
  // (Where the kernel cannot end a piece at a line, it calls the line as inexact as that takes. One it
  // made is no more so than the face itself, or `INEXACT`.)
  double most = std::max(INEXACT, BRep_Tool::Tolerance(face));
  Borders out;
  const auto add = [&](const TopTools_IndexedMapOfShape& edges, std::vector<Edge>& to) {
    for (int k = 1; k <= edges.Extent(); ++k) {
      const TopoDS_Edge edge = TopoDS::Edge(edges(k));
      if (!BRep_Tool::Degenerated(edge)) {
        to.push_back({edge, Bnd_Box(), std::min(most, BRep_Tool::Tolerance(edge))});
        BRepBndLib::Add(edge, to.back().box);
      }
    }
  };
  for (int k = 1; k <= own.Extent(); ++k) {
    most = std::max(most, BRep_Tool::Tolerance(TopoDS::Edge(own(k))));
  }
  add(own, out.own);
  add(drawn, out.drawn);
  return out;
}

// Whether one of `edges` runs through the place `c`.
bool run_through(const std::vector<Edge>& edges, const Crossing& c) {
  return std::any_of(edges.begin(), edges.end(), [&](const Edge& e) {
    const double most = e.off + THIN / c.sine;
    Bnd_Box near(c.at, c.at);
    near.Enlarge(most);
    return !near.IsOut(e.box) && distance_to(e.edge, c.at, most) <= most;
  });
}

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

// `most` of `places` for every two operands (those stand next to each other), from all over them.
std::vector<Crossing> spread(const std::vector<LineSearch::Place>& places, std::size_t most) {
  std::vector<Crossing> out;
  for (std::size_t from = 0, to = 0; from < places.size(); from = to) {
    while (to < places.size() && places[to].pair == places[from].pair) {
      ++to;
    }
    const std::size_t n = std::min(most, to - from);
    for (std::size_t k = 0; k < n; ++k) {
      out.push_back(places[from + k * (to - from) / n]);
    }
  }
  return out;
}

}  // namespace

const Crossing* LineSearch::lost(BRepAlgoAPI_BuilderAlgo& op,
                                 const std::vector<TopoDS_Shape>& operands) {
  const Images& images = op.Builder()->Images();
  NCollection_DataMap<TopoDS_Shape, Borders, TopTools_ShapeMapHasher> known;
  const auto borders = [&](const TopoDS_Face& face) -> const Borders& {
    const Borders* found = known.Seek(face);
    return found != nullptr ? *found : *known.Bound(face, borders_of(face, images));
  };
  operands_ = operands;
  all_.clear();
  lost_.clear();
  complete_ = true;
  int pair = 0;
  for (std::size_t i = 0; i < operands.size(); ++i) {
    for (std::size_t j = i + 1; j < operands.size(); ++j, ++pair) {
      const Crossings seen = crosser_.between(operands[i], operands[j], false);
      complete_ = complete_ && seen.complete;
      for (const Crossing& c : seen.found) {
        all_.push_back({c, pair});
        // (At the edge of the one the two may only touch.)
        const Borders &a = borders(c.a), &b = borders(c.b);
        if (!run_through(a.own, c) && !run_through(b.own, c) &&
            !(run_through(a.drawn, c) && run_through(b.drawn, c))) {
          lost_.push_back({c, pair});
        }
      }
    }
  }
  return lost_.empty() ? nullptr : &lost_.front();
}

std::optional<TopoDS_Face> LineSearch::torn(BRepAlgoAPI_BuilderAlgo& op,
                                            const std::vector<TopoDS_Shape>& operands) const {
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
        ends.add(piece);
      }
      const TopTools_IndexedMapOfShape own = own_edges(faces(k), images);
      for (int e = 1; e <= ends.edges.Extent(); ++e) {
        if (ends.times[static_cast<std::size_t>(e - 1)] == 1 && !own.Contains(ends.edges(e))) {
          return TopoDS::Face(faces(k));
        }
      }
    }
  }
  return std::nullopt;
}

std::vector<TopoDS_Shape> LineSearch::draw() {
  // (The less is lost, the nearer it is to being right. Where nothing is, it is wrong in another way.)
  if (!lost_.empty() && lost_.size() < least_) {
    least_ = lost_.size();
    tries_ = 0;
  }
  if (all_.empty() || rounds_ == MOST_ROUNDS || tries_ == PATIENCE) {
    return {};
  }
  ++rounds_;
  ++tries_;
  if (rounds_ == 1) {
    std::vector<TopoDS_Shape> turned = turn_balls();
    if (!turned.empty()) {
      return turned;
    }
  }
  if (!lost_.empty() && !drawn()) {
    std::vector<TopoDS_Shape> out = drawn_across(spread(lost_, 1), false);
    if (!out.empty()) {
      return out;
    }
  }
  // (Where no line is missing, at a few other places each time.)
  return drawn_across(lost_.empty() ? spread(all_, 1 + rounds_) : spread(lost_, LINES), true);
}

// The operands with an edge at each of `places`, across the face of the first of the two that cross
// there, and with `both` across the other. Empty when none could be drawn.
std::vector<TopoDS_Shape> LineSearch::drawn_across(const std::vector<Crossing>& places, bool both) {
  std::vector<TopoDS_Shape> out = operands_;
  bool drew = false;
  for (TopoDS_Shape& operand : out) {
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(operand, TopAbs_FACE, faces);
    TopTools_ListOfShape lines;
    for (const Crossing& c : places) {
      if (faces.Contains(c.a)) {
        draw_across(c.a, c.at, c.along, lines);
      }
      if (both && faces.Contains(c.b)) {
        draw_across(c.b, c.at, c.along, lines);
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
    if (before.Extent() != after.Extent() || torn(split, {operand})) {
      continue;
    }
    for (const TopoDS_Shape& line : lines) {
      lines_.Add(line);
    }
    add_images(split, lines_);
    operand = split.Shape();
    drew = true;
  }
  return drew ? out : std::vector<TopoDS_Shape>();
}

// The operands with the poles of the whole balls among the faces that lost a line put elsewhere. Empty
// when there is none.
std::vector<TopoDS_Shape> LineSearch::turn_balls() const {
  std::vector<TopoDS_Shape> out = operands_;
  bool any = false;
  for (TopoDS_Shape& operand : out) {
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(operand, TopAbs_FACE, faces);
    BRepTools_ReShape change;
    bool here = false;
    for (int k = 1; k <= faces.Extent(); ++k) {
      const TopoDS_Face& face = TopoDS::Face(faces(k));
      const std::vector<Place>& of = lost_.empty() ? all_ : lost_;
      if (whole_ball(face) && std::any_of(of.begin(), of.end(), [&](const Crossing& c) {
            return c.a.IsSame(face) || c.b.IsSame(face);
          })) {
        change.Replace(face, turned_ball(face, all_));
        here = true;
      }
    }
    if (here) {
      operand = change.Apply(operand);
      any = true;
    }
  }
  return any ? out : std::vector<TopoDS_Shape>();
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
