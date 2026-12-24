// A face or an edge cut into pieces, each a Bezier patch or curve.
//
// A Bezier patch lies in the hull of its poles, so a piece is where its poles are, and never bulges out
// of what is said of it. Planes, cylinders, cones, spheres and tori are such patches exactly, up to a
// quarter turn at a time; every other surface is read as polynomials (`FreeFormFace` in rays.h).

#include "src/sheet.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <ElSLib.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomConvert.hxx>
#include <GeomConvert_BSplineCurveToBezierCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>
#include <gp_Pnt2d.hxx>

namespace datum_occt::sheet {
namespace {

// The most poles a patch has in one direction (`Geom_BSplineSurface::MaxDegree()` + 1).
constexpr int MOST_POLES = 26;

// A place this close to a part of the border, as it is drawn in the parameters, may lie on either side.
constexpr double ON_BORDER = 2e-9;

// The box of poles is this much larger (mm): an offset surface is followed to 1e-6 mm.
constexpr double ROOM = 1e-4;

// Into how many pieces a turn, or a way that is none, is cut.
int parts(double from, double to, bool round) {
  return round ? std::max(1, static_cast<int>(std::ceil((to - from) / (0.5 * M_PI) - 1e-9))) : 1;
}

// The Bernstein polynomials of `degree` at `x`, and their derivatives.
void bernstein(int degree, double x, double* out, double* slope) {
  out[0] = 1.0;
  for (int n = 1; n <= degree; ++n) {
    if (n == degree) {
      for (int i = 0; i <= degree; ++i) {
        slope[i] = degree * ((i > 0 ? out[i - 1] : 0.0) - (i < degree ? out[i] : 0.0));
      }
    }
    double carry = 0.0;
    for (int i = 0; i < n; ++i) {
      const double here = out[i];
      out[i] = carry + (1.0 - x) * here;
      carry = x * here;
    }
    out[n] = carry;
  }
  if (degree == 0) {
    slope[0] = 0.0;
  }
}

}  // namespace

bool Chord::meets(const Rect& r) const {
  if (std::max(a.X(), b.X()) + off < r.u0 || std::min(a.X(), b.X()) - off > r.u1 ||
      std::max(a.Y(), b.Y()) + off < r.v0 || std::min(a.Y(), b.Y()) - off > r.v1) {
    return false;
  }
  const gp_XY d = b - a, middle(0.5 * (r.u0 + r.u1), 0.5 * (r.v0 + r.v1));
  return std::fabs(d.Crossed(middle - a)) <= 0.5 * (r.u1 - r.u0) * std::fabs(d.Y()) +
                                                0.5 * (r.v1 - r.v0) * std::fabs(d.X()) +
                                                off * d.Modulus();
}

bool Chord::meets(const Chord& c) const {
  const double both = off + c.off;
  if (std::max(a.X(), b.X()) + both < std::min(c.a.X(), c.b.X()) ||
      std::min(a.X(), b.X()) - both > std::max(c.a.X(), c.b.X()) ||
      std::max(a.Y(), b.Y()) + both < std::min(c.a.Y(), c.b.Y()) ||
      std::min(a.Y(), b.Y()) - both > std::max(c.a.Y(), c.b.Y())) {
    return false;
  }
  // Both ends of the one on one side of the other: apart.
  const auto beside = [&](const Chord& x, const Chord& y) {
    const gp_XY d = x.b - x.a;
    const double s = d.Crossed(y.a - x.a), t = d.Crossed(y.b - x.a);
    return std::min(std::fabs(s), std::fabs(t)) > both * d.Modulus() && (s > 0.0) == (t > 0.0);
  };
  return !beside(*this, c) && !beside(c, *this);
}

bool Chord::near(double u, double v) const {
  if (u < std::min(a.X(), b.X()) - off || u > std::max(a.X(), b.X()) + off ||
      v < std::min(a.Y(), b.Y()) - off || v > std::max(a.Y(), b.Y()) + off) {
    return false;
  }
  const gp_XY d = b - a;
  return std::fabs(d.Crossed(gp_XY(u, v) - a)) <= off * d.Modulus();
}

Sheet::Sheet(const TopoDS_Face& face) : face_(face), surface_(face, Standard_False) {
  BRepTools::UVBounds(face, whole_.u0, whole_.u1, whole_.v0, whole_.v1);
  type_ = surface_.GetType();
  switch (type_) {
    case GeomAbs_Plane:
      frame_ = surface_.Plane().Position();
      break;
    case GeomAbs_Cylinder:
      frame_ = surface_.Cylinder().Position();
      break;
    case GeomAbs_Cone:
      frame_ = surface_.Cone().Position();
      break;
    case GeomAbs_Sphere:
      frame_ = surface_.Sphere().Position();
      break;
    case GeomAbs_Torus:
      frame_ = surface_.Torus().Position();
      break;
    default:
      free_ = std::make_unique<FreeFormFace>(face);
      for (const BezierPatch& patch : free_->patches()) {
        for (const std::array<double, 4>& p : patch.poles) {
          poles_.emplace_back(p[0], p[1], p[2]);
          weights_.push_back(p[3]);
        }
        add(patch.nu, patch.nv, {patch.u0, patch.u1, patch.v0, patch.v1});
      }
      drawn_ = free_->drawn();
      turns_ = free_->turns();
      find_roots();
      return;
  }
  const int us = parts(whole_.u0, whole_.u1, type_ != GeomAbs_Plane);
  const int vs = parts(whole_.v0, whole_.v1, type_ == GeomAbs_Sphere || type_ == GeomAbs_Torus);
  for (int i = 0; i < us; ++i) {
    for (int j = 0; j < vs; ++j) {
      const auto part = [](double a, double b, int k, int n) { return a + (b - a) * k / n; };
      draw({part(whole_.u0, whole_.u1, i, us), part(whole_.u0, whole_.u1, i + 1, us),
            part(whole_.v0, whole_.v1, j, vs), part(whole_.v0, whole_.v1, j + 1, vs)});
    }
  }
  drawn_ = true;
  find_roots();
}

Sheet::Sheet(const TopoDS_Edge& edge) : type_(GeomAbs_OtherSurface), is_edge_(true) {
  double from = 0.0, to = 0.0;
  Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, from, to);
  if (curve.IsNull()) {
    throw std::runtime_error("an edge without a curve of its own");
  }
  whole_ = {from, to, 0.0, 1.0};
  const GeomAdaptor_Curve read(curve, from, to);
  const auto arc = [&](const gp_Ax2& frame, double a, double b) {
    // An affine image of an arc of the circle of radius 1: no more than a quarter turn at a time.
    const int n = parts(from, to, true);
    for (int k = 0; k < n; ++k) {
      const double t0 = from + (to - from) * k / n, t1 = from + (to - from) * (k + 1) / n;
      const double middle = 0.5 * (t0 + t1), c = std::cos(0.5 * (t1 - t0));
      const auto at = [&](double t, double out) {
        return frame.Location().XYZ() + frame.XDirection().XYZ() * (a * out * std::cos(t)) +
               frame.YDirection().XYZ() * (b * out * std::sin(t));
      };
      add_curve({at(t0, 1.0), at(middle, 1.0 / c), at(t1, 1.0)}, {1.0, c, 1.0}, t0, t1);
    }
  };
  switch (read.GetType()) {
    case GeomAbs_Line:
      add_curve({read.Value(from).XYZ(), read.Value(to).XYZ()}, {1.0, 1.0}, from, to);
      break;
    case GeomAbs_Circle:
      arc(read.Circle().Position(), read.Circle().Radius(), read.Circle().Radius());
      break;
    case GeomAbs_Ellipse:
      arc(read.Ellipse().Position(), read.Ellipse().MajorRadius(), read.Ellipse().MinorRadius());
      break;
    case GeomAbs_Hyperbola:
    case GeomAbs_Parabola:
    case GeomAbs_BezierCurve:
    case GeomAbs_BSplineCurve: {
      // (Of a conic this is the curve itself, with weights.)
      GeomConvert_BSplineCurveToBezierCurve spans(
          GeomConvert::CurveToBSplineCurve(new Geom_TrimmedCurve(curve, from, to)));
      const int n = spans.NbArcs();
      TColStd_Array1OfReal knots(1, n + 1);
      spans.Knots(knots);
      // (Its parameters may begin elsewhere; only where the edge ends matters.)
      const double first = knots(1), scale = (to - from) / (knots(n + 1) - first);
      for (int k = 1; k <= n; ++k) {
        const Handle(Geom_BezierCurve) span = spans.Arc(k);
        std::vector<gp_XYZ> poles;
        std::vector<double> weights;
        for (int i = 1; i <= span->NbPoles(); ++i) {
          poles.push_back(span->Pole(i).XYZ());
          weights.push_back(span->Weight(i));
        }
        add_curve(poles, weights, k == 1 ? from : from + (knots(k) - first) * scale,
                  k == n ? to : from + (knots(k + 1) - first) * scale);
      }
      break;
    }
    default:
      throw std::runtime_error("an edge that is no polynomial");
  }
  for (std::size_t i = 0; i < pieces_.size(); ++i) {
    roots_.push_back(static_cast<int>(i));
  }
}

void Sheet::add_curve(const std::vector<gp_XYZ>& poles, const std::vector<double>& weights,
                      double from, double to) {
  poles_.insert(poles_.end(), poles.begin(), poles.end());
  weights_.insert(weights_.end(), weights.begin(), weights.end());
  add(static_cast<int>(poles.size()), 1, {from, to, 0.0, 1.0});
}

std::array<double, 6> Sheet::box() const {
  std::array<double, 6> out{INF, INF, INF, -INF, -INF, -INF};
  for (const int i : roots_) {
    const Piece& piece = pieces_[i];
    for (int k = 0; k < piece.nu * piece.nv; ++k) {
      for (int c = 0; c < 3; ++c) {
        const double x = poles_[piece.at + k].Coord(c + 1);
        out[c] = std::min(out[c], x - ROOM);
        out[c + 3] = std::max(out[c + 3], x + ROOM);
      }
    }
  }
  return out;
}

int Sheet::halve(int i, int along) {
  if (pieces_[i].halves[along] < 0) {
    const Piece whole = pieces_[i];
    Rect near = whole.over, far = whole.over;
    if (along == 0) {
      near.u1 = far.u0 = 0.5 * (whole.over.u0 + whole.over.u1);
    } else {
      near.v1 = far.v0 = 0.5 * (whole.over.v0 + whole.over.v1);
    }
    const int first = static_cast<int>(pieces_.size());
    if (free_ || is_edge_) {
      cut(whole, along, 0.5, near, far);
    } else {
      draw(near);
      draw(far);
    }
    if (whole.side == 1 || whole.side == 2) {
      pieces_[first].side = pieces_[first + 1].side = whole.side;
    }
    pieces_[i].halves[along] = first;
  }
  return pieces_[i].halves[along];
}

Local Sheet::local(const Piece& piece, double x, double y) const {
  double bu[MOST_POLES], su[MOST_POLES], bv[MOST_POLES], sv[MOST_POLES];
  bernstein(piece.nu - 1, x, bu, su);
  bernstein(piece.nv - 1, y, bv, sv);
  gp_XYZ p(0, 0, 0), pu(0, 0, 0), pv(0, 0, 0);
  double w = 0.0, wu = 0.0, wv = 0.0;
  const gp_XYZ* pole = poles_.data() + piece.at;
  const double* weight = weights_.data() + piece.at;
  for (int i = 0; i < piece.nu; ++i) {
    gp_XYZ row(0, 0, 0), slope(0, 0, 0);
    double row_w = 0.0, slope_w = 0.0;
    for (int j = 0; j < piece.nv; ++j, ++pole, ++weight) {
      const double k = *weight * bv[j], kv = *weight * sv[j];
      row += *pole * k;
      slope += *pole * kv;
      row_w += k;
      slope_w += kv;
    }
    p += row * bu[i];
    pu += row * su[i];
    pv += slope * bu[i];
    w += row_w * bu[i];
    wu += row_w * su[i];
    wv += slope_w * bu[i];
  }
  Local out;
  out.at = p / w;
  out.du = (pu - out.at * wu) / w;
  out.dv = (pv - out.at * wv) / w;
  return out;
}

gp_XY Sheet::place(const Piece& piece, const gp_XYZ& p, double x, double y) const {
  const Rect& r = piece.over;
  if (free_) {
    const double u = r.u0 + x * (r.u1 - r.u0), v = r.v0 + y * (r.v1 - r.v0);
    if (!drawn_ || free_->own_parameters()) {
      return {u, v};
    }
    const std::array<double, 2> own = free_->parameters(u, v);
    return {own[0], own[1]};
  }
  double u = 0.0, v = 0.0;
  switch (type_) {
    case GeomAbs_Plane: ElSLib::Parameters(surface_.Plane(), gp_Pnt(p), u, v); break;
    case GeomAbs_Cylinder: ElSLib::Parameters(surface_.Cylinder(), gp_Pnt(p), u, v); break;
    case GeomAbs_Cone: ElSLib::Parameters(surface_.Cone(), gp_Pnt(p), u, v); break;
    case GeomAbs_Sphere: ElSLib::Parameters(surface_.Sphere(), gp_Pnt(p), u, v); break;
    default: ElSLib::Parameters(surface_.Torus(), gp_Pnt(p), u, v);
  }
  const auto turned = [](double x, double from, double to) {
    const double middle = 0.5 * (from + to);
    return x - 2.0 * M_PI * std::round((x - middle) / (2.0 * M_PI));
  };
  return {type_ == GeomAbs_Plane ? u : turned(u, r.u0, r.u1),
          type_ == GeomAbs_Torus ? turned(v, r.v0, r.v1) : v};
}

bool Sheet::holds(const Piece& piece, const gp_XYZ& p, double x, double y) {
  const gp_XY at = place(piece, p, x, y);
  return drawn_ ? on(at.X(), at.Y()) : free_->holds(gp_Pnt(p), at.X(), at.Y());
}

bool Sheet::comes_near(const Piece& piece, const Local& at, double x, double y) {
  if (holds(piece, at.at, x, y)) {
    return true;
  }
  const double dx = TOUCH / std::max(at.du.Modulus(), TOUCH),
               dy = TOUCH / std::max(at.dv.Modulus(), TOUCH);
  for (const auto& [i, j] : {std::pair{1, 0}, std::pair{-1, 0}, std::pair{0, 1}, std::pair{0, -1}}) {
    const double u = x + i * dx, v = y + j * dy;
    if (holds(piece, local(piece, u, v).at, u, v)) {
      return true;
    }
  }
  return false;
}

// The edges as they are drawn there tell: how many of them a line along u crosses past the point. The
// kernel, which takes a hundred times as long, is asked only on an edge, and
// where the line passes between the ends of two edges that go on from each other, which are not quite in one
// place.
bool Sheet::on(double u, double v) {
  read_border();
  const auto home = [](double x, double from, double turn) {
    return turn > 0.0 ? x - turn * std::floor((x - from) / turn + 1e-9) : x;
  };
  u = home(u, whole_.u0, turns_[0]);
  v = home(v, whole_.v0, turns_[1]);
  bool inside = false, sure = true;
  for (std::size_t k = 0; k < whole_borders_ && sure; ++k) {
    sure = passes(static_cast<int>(k), u, v, inside);
  }
  sure = sure && std::none_of(ends_.begin(), ends_.end(), [&](const End& end) {
           return std::fabs(end.at.Y() - v) <= end.open && end.at.X() + end.open >= u;
         });
  if (sure) {
    return inside;
  }
  if (!inside_) {
    // (Of a face that stands elsewhere it would copy the surface for every point.)
    inside_ = std::make_unique<BRepTopAdaptor_FClass2d>(
        TopoDS::Face(face_.Located(TopLoc_Location())), 1e-7);
  }
  return inside_->Perform(gp_Pnt2d(u, v), Standard_False) != TopAbs_OUT;
}

// Turns `inside` over if the line along u from (u, v) crosses part `b` of the border. False on the border
// itself: that cannot be told.
bool Sheet::passes(int b, double u, double v, bool& inside) {
  const Chord c = border_[b];
  if (c.near(u, v)) {
    if (c.off <= ON_BORDER) {
      return false;
    }
    const int half = halve_border(b);
    return passes(half, u, v, inside) && passes(half + 1, u, v, inside);
  }
  if ((c.a.Y() > v) != (c.b.Y() > v) &&
      u < c.a.X() + (v - c.a.Y()) / (c.b.Y() - c.a.Y()) * (c.b.X() - c.a.X())) {
    inside = !inside;
  }
  return true;
}

bool Sheet::clear(const Chord& c) {
  const Rect r{std::min(c.a.X(), c.b.X()) - c.off, std::max(c.a.X(), c.b.X()) + c.off,
               std::min(c.a.Y(), c.b.Y()) - c.off, std::max(c.a.Y(), c.b.Y()) + c.off};
  return !in_turns(r, [&](double u, double v) {
    const gp_XY by(u, v);
    return bordered(Chord{c.a + by, c.b + by, c.off});
  });
}

// Whether `use` holds of (u, v), whole turns, for any that take `r` to where the edges are drawn.
template <class Use>
bool Sheet::in_turns(const Rect& r, const Use& use) const {
  const auto first = [](double hi, double from, double turn) {
    return turn > 0.0 ? std::ceil((from - hi) / turn) * turn : 0.0;
  };
  for (double u = first(r.u1, whole_.u0, turns_[0]); r.u0 + u <= whole_.u1; u += turns_[0]) {
    for (double v = first(r.v1, whole_.v0, turns_[1]); r.v0 + v <= whole_.v1; v += turns_[1]) {
      if (use(u, v)) {
        return true;
      }
      if (!(turns_[1] > 0.0)) {
        break;
      }
    }
    if (!(turns_[0] > 0.0)) {
      break;
    }
  }
  return false;
}

// Whether an edge of the face may run through `shape`, a `Rect` or a `Chord`.
template <class Shape>
bool Sheet::bordered(const Shape& shape) {
  read_border();
  for (std::size_t k = 0; k < whole_borders_; ++k) {
    if (borders(static_cast<int>(k), shape)) {
      return true;
    }
  }
  return false;
}

bool Sheet::beside(int i) {
  if (pieces_[i].side < 0) {
    pieces_[i].side = 0;
    if (drawn_) {
      const Rect r = drawn_over(pieces_[i].over);
      if (!in_turns(r, [&](double u, double v) {
            return bordered(Rect{r.u0 + u, r.u1 + u, r.v0 + v, r.v1 + v});
          })) {
        pieces_[i].side = on(0.5 * (r.u0 + r.u1), 0.5 * (r.v0 + r.v1)) ? 1 : 2;
      }
    }
  }
  return pieces_[i].side == 2;
}

// `over`, a part of the patches, in the parameters the edges are drawn in.
Rect Sheet::drawn_over(const Rect& over) const {
  if (!free_ || free_->own_parameters()) {
    return over;
  }
  const std::array<double, 2> from = free_->parameters(over.u0, over.v0),
                              to = free_->parameters(over.u1, over.v1);
  return {std::min(from[0], to[0]), std::max(from[0], to[0]), std::min(from[1], to[1]),
          std::max(from[1], to[1])};
}

// Whether part `b` of the border may run through `r` (or through `c`), told more closely the smaller that
// is: else all of a wide strip along a bent edge would count as its border.
bool Sheet::borders(int b, const Rect& r) {
  if (!border_[b].meets(r)) {
    return false;
  }
  if (border_[b].off <= 0.1 * std::min(r.u1 - r.u0, r.v1 - r.v0) || border_[b].off <= 1e-8) {
    return true;
  }
  const int half = halve_border(b);
  return borders(half, r) || borders(half + 1, r);
}

bool Sheet::borders(int b, const Chord& c) {
  if (!border_[b].meets(c)) {
    return false;
  }
  if (border_[b].off <= 0.1 * std::max(c.off, (c.b - c.a).Modulus()) || border_[b].off <= 1e-8) {
    return true;
  }
  const int half = halve_border(b);
  return borders(half, c) || borders(half + 1, c);
}

int Sheet::halve_border(int b) {
  if (border_[b].half < 0) {
    const Border whole = border_[b];
    const double middle = 0.5 * (whole.from + whole.to);
    border_[b].half = static_cast<int>(border_.size());
    border_.push_back(part_of(whole.of, whole.from, middle));
    border_.push_back(part_of(whole.of, middle, whole.to));
  }
  return border_[b].half;
}

// (Between its ends and the middle a smooth curve is no further from the line than twice that.)
Sheet::Border Sheet::part_of(int edge, double from, double to) const {
  const BRepAdaptor_Curve2d& curve = edges_[static_cast<std::size_t>(edge)];
  Border out;
  out.a = curve.Value(from).XY();
  out.b = curve.Value(to).XY();
  const gp_XY middle = curve.Value(0.5 * (from + to)).XY();
  out.off = 1e-9 + 2.0 * (middle - (out.a + out.b) * 0.5).Modulus();
  out.of = edge;
  out.from = from;
  out.to = to;
  return out;
}

double Sheet::spread(const Piece& piece, const gp_XYZ& d, int along) const {
  const int rows = along == 0 ? piece.nv : piece.nu, count = along == 0 ? piece.nu : piece.nv;
  const int step = along == 0 ? piece.nv : 1, next = along == 0 ? 1 : piece.nv;
  double most = 0.0;
  for (int r = 0; r < rows; ++r) {
    Range range;
    for (int k = 0; k < count; ++k) {
      range.add(d.Dot(poles_[piece.at + r * next + k * step]));
    }
    most = std::max(most, range.hi - range.lo);
  }
  return most;
}

// The edges of the face, in its parameters.
void Sheet::read_border() {
  if (border_read_) {
    return;
  }
  border_read_ = true;
  for (TopExp_Explorer ex(face_, TopAbs_EDGE); ex.More(); ex.Next()) {
    if (ex.Current().Orientation() > TopAbs_REVERSED) {
      continue;  // it runs within the face
    }
    edges_.emplace_back(TopoDS::Edge(ex.Current()), face_);
    const BRepAdaptor_Curve2d& curve = edges_.back();
    const double from = curve.FirstParameter(), to = curve.LastParameter();
    const int n = curve.GetType() == GeomAbs_Line ? 1 : 64;
    for (int k = 0; k < n; ++k) {
      border_.push_back(part_of(static_cast<int>(edges_.size()) - 1, from + (to - from) * k / n,
                                from + (to - from) * (k + 1) / n));
    }
    ends_.push_back({border_[border_.size() - static_cast<std::size_t>(n)].a, 0.0});
    ends_.push_back({border_.back().b, 0.0});
  }
  whole_borders_ = border_.size();
  std::sort(ends_.begin(), ends_.end(), [](const End& x, const End& y) {
    return std::pair(x.at.X(), x.at.Y()) < std::pair(y.at.X(), y.at.Y());
  });
  for (std::size_t k = 0; k < ends_.size(); ++k) {
    double near = INF;
    const auto look = [&](const End& other) {
      near = std::min(near, (other.at - ends_[k].at).Modulus());
      return std::fabs(other.at.X() - ends_[k].at.X()) <= near;
    };
    for (std::size_t l = k + 1; l < ends_.size() && look(ends_[l]); ++l) {
    }
    for (std::size_t l = k; l > 0 && look(ends_[l - 1]); --l) {
    }
    // (Where two of them are the same the count is right.)
    ends_[k].open = near > 0.0 ? 1.01 * near : 0.0;
  }
  ends_.erase(std::remove_if(ends_.begin(), ends_.end(),
                             [](const End& end) { return end.open == 0.0; }),
              ends_.end());
}

// Adds the piece of a plane, cylinder, cone, sphere or torus over `r`, no more than a quarter turn: an
// exact patch of its own.
void Sheet::draw(const Rect& r) {
  const gp_XYZ o = frame_.Location().XYZ(), x = frame_.XDirection().XYZ(),
               y = frame_.YDirection().XYZ(), z = frame_.Direction().XYZ();
  if (type_ == GeomAbs_Plane) {
    for (const double u : {r.u0, r.u1}) {
      for (const double v : {r.v0, r.v1}) {
        poles_.push_back(o + x * u + y * v);
        weights_.push_back(1.0);
      }
    }
    return add(2, 2, r);
  }
  struct Pole {
    double a, b, w;
  };
  // The poles of the arc of a circle of radius 1.
  const auto arc = [](double from, double to) {
    const double m = 0.5 * (from + to), c = std::cos(0.5 * (to - from));
    return std::array<Pole, 3>{{{std::cos(from), std::sin(from), 1.0},
                                {std::cos(m) / c, std::sin(m) / c, c},
                                {std::cos(to), std::sin(to), 1.0}}};
  };
  // What is turned about the axis: (distance from it, height, weight).
  std::vector<Pole> outline;
  if (type_ == GeomAbs_Cylinder) {
    const double radius = surface_.Cylinder().Radius();
    outline = {{radius, r.v0, 1.0}, {radius, r.v1, 1.0}};
  } else if (type_ == GeomAbs_Cone) {
    const gp_Cone cone = surface_.Cone();
    for (const double v : {r.v0, r.v1}) {
      outline.push_back({cone.RefRadius() + v * std::sin(cone.SemiAngle()),
                         v * std::cos(cone.SemiAngle()), 1.0});
    }
  } else {
    const bool torus = type_ == GeomAbs_Torus;
    const double major = torus ? surface_.Torus().MajorRadius() : 0.0;
    const double radius = torus ? surface_.Torus().MinorRadius() : surface_.Sphere().Radius();
    for (const Pole& p : arc(r.v0, r.v1)) {
      outline.push_back({major + radius * p.a, radius * p.b, p.w});
    }
  }
  for (const Pole& p : arc(r.u0, r.u1)) {
    for (const Pole& q : outline) {
      poles_.push_back(o + x * (q.a * p.a) + y * (q.a * p.b) + z * q.b);
      weights_.push_back(p.w * q.w);
    }
  }
  add(3, static_cast<int>(outline.size()), r);
}

// Finds the pieces of the surface that the face reaches into. (A patch of a surface may be far larger
// than a face on it.)
void Sheet::find_roots() {
  const int n = static_cast<int>(pieces_.size());
  Range u, v;
  for (const Piece& piece : pieces_) {
    u.add(piece.over.u0);
    u.add(piece.over.u1);
    v.add(piece.over.v0);
    v.add(piece.over.v1);
  }
  // (Not where the patches lie in another turn.)
  const bool same = free_ && free_->own_parameters() && u.lo <= whole_.u0 + 1e-7 &&
                    u.hi >= whole_.u1 - 1e-7 && v.lo <= whole_.v0 + 1e-7 &&
                    v.hi >= whole_.v1 - 1e-7;
  for (int i = 0; i < n; ++i) {
    int at = i;
    if (same) {
      const Rect& r = pieces_[i].over;
      if (r.u0 >= whole_.u1 || r.u1 <= whole_.u0 || r.v0 >= whole_.v1 || r.v1 <= whole_.v0) {
        continue;
      }
      at = trim(at, 0, whole_.u0, false);
      at = trim(at, 0, whole_.u1, true);
      at = trim(at, 1, whole_.v0, false);
      at = trim(at, 1, whole_.v1, true);
    }
    roots_.push_back(at);
  }
}

// The part of piece `i` before (or past) the parameter `end` along u (0) or v, where that is in it.
int Sheet::trim(int i, int along, double end, bool before) {
  const Piece whole = pieces_[i];
  const double from = along == 0 ? whole.over.u0 : whole.over.v0,
               to = along == 0 ? whole.over.u1 : whole.over.v1;
  const double t = (end - from) / (to - from);
  if (!(t > 1e-3 && t < 1.0 - 1e-3)) {
    return i;
  }
  Rect near = whole.over, far = whole.over;
  (along == 0 ? near.u1 : near.v1) = end;
  (along == 0 ? far.u0 : far.v0) = end;
  const int first = static_cast<int>(pieces_.size());
  cut(whole, along, t, near, far);
  return before ? first : first + 1;
}

// Adds the two parts of a free-form piece, before and past `t` of its way along u (0) or v.
void Sheet::cut(const Piece& whole, int along, double t, const Rect& near, const Rect& far) {
  const int rows = along == 0 ? whole.nv : whole.nu, count = along == 0 ? whole.nu : whole.nv;
  const int step = along == 0 ? whole.nv : 1, next = along == 0 ? 1 : whole.nv;
  const std::size_t n = static_cast<std::size_t>(whole.nu * whole.nv), a = poles_.size(),
                    b = a + n;
  poles_.resize(a + 2 * n);
  weights_.resize(a + 2 * n);
  std::array<gp_XYZ, MOST_POLES> p;
  std::array<double, MOST_POLES> w;
  for (int r = 0; r < rows; ++r) {
    for (int k = 0; k < count; ++k) {
      w[k] = weights_[whole.at + r * next + k * step];
      p[k] = poles_[whole.at + r * next + k * step] * w[k];
    }
    for (int level = 0; level < count; ++level) {
      poles_[a + r * next + level * step] = p[0] / w[0];
      weights_[a + r * next + level * step] = w[0];
      const int last = count - 1 - level;
      poles_[b + r * next + last * step] = p[last] / w[last];
      weights_[b + r * next + last * step] = w[last];
      for (int k = 0; k < last; ++k) {
        p[k] = p[k] * (1.0 - t) + p[k + 1] * t;
        w[k] = w[k] * (1.0 - t) + w[k + 1] * t;
      }
    }
  }
  measure(whole.nu, whole.nv, a, near);
  measure(whole.nu, whole.nv, b, far);
}

// Adds the piece of the last `nu` by `nv` poles.
void Sheet::add(int nu, int nv, const Rect& over) {
  measure(nu, nv, poles_.size() - static_cast<std::size_t>(nu * nv), over);
}

// How far a normal of the patch of these poles is from `axis` at most (rad).
//
// The derivative along u is a sum of the steps from pole to pole along u, none of them taken away, and so
// is the one along v. So every normal is a sum of products of a step along u and one along v, whichever
// two: not only of those that lie side by side, as a patch may twist. (That needs weights that are products
// of one per row and one per column, as those of the surfaces drawn here are. Where they are not, a step
// along u has a part of one along v in it, as large as they differ from that.)
double Sheet::cone_about(const gp_XYZ& axis, int nu, int nv, std::size_t at) {
  const gp_XYZ* p = poles_.data() + at;
  const double* w = weights_.data() + at;
  steps_[0].clear();
  steps_[1].clear();
  std::array<double, 2> longest{0.0, 0.0};
  double uneven = 0.0;
  for (int i = 0; i < nu; ++i) {
    for (int j = 0; j < nv; ++j) {
      const int k = i * nv + j;
      if (i + 1 < nu) {
        steps_[0].push_back(p[k + nv] - p[k]);
      }
      if (j + 1 < nv) {
        steps_[1].push_back(p[k + 1] - p[k]);
      }
      uneven = std::max(uneven, std::fabs(w[k] * w[0] / (w[i * nv] * w[j]) - 1.0));
    }
  }
  for (const int k : {0, 1}) {
    for (const gp_XYZ& step : steps_[k]) {
      longest[k] = std::max(longest[k], step.Modulus());
    }
  }
  const double most = longest[0] * longest[1];
  // A patch of many poles by the cones of either kind of steps.
  constexpr std::size_t FEW = 1024;
  double cone = 0.0;
  if (steps_[0].size() * steps_[1].size() <= FEW) {
    double least = 1.0;
    for (const gp_XYZ& x : steps_[0]) {
      for (const gp_XYZ& y : steps_[1]) {
        const gp_XYZ n = x.Crossed(y);
        const double one = n.Modulus();
        if (one > 1e-9 * most) {
          least = std::min(least, n.Dot(axis) / one);
        }
      }
    }
    cone = std::acos(std::clamp(least, -1.0, 1.0));
  } else {
    std::array<gp_XYZ, 2> mean;
    std::array<double, 2> wide{0.0, 0.0};
    for (const int k : {0, 1}) {
      for (const gp_XYZ& step : steps_[k]) {
        mean[k] += step;
      }
      const double length = mean[k].Modulus();
      if (!(length > 0.0)) {
        return M_PI;
      }
      mean[k] /= length;
      for (const gp_XYZ& step : steps_[k]) {
        const double one = step.Modulus();
        if (one > 1e-9 * longest[k]) {
          wide[k] = std::max(wide[k],
                             std::acos(std::clamp(step.Dot(mean[k]) / one, -1.0, 1.0)));
        }
      }
    }
    // (Sederberg, Meyers: Loop detection in surface patch intersections.)
    const gp_XYZ across = mean[0].Crossed(mean[1]);
    const double turn = std::acos(std::clamp(mean[0].Dot(mean[1]), -1.0, 1.0));
    const double a = std::sin(wide[0]), b = std::sin(wide[1]);
    if (!(wide[0] + wide[1] < std::min(turn, M_PI - turn))) {
      return M_PI;
    }
    const double s = std::sqrt(a * a + 2.0 * a * b * std::fabs(std::cos(turn)) + b * b) /
                     across.Modulus();
    if (!(s < 1.0)) {
      return M_PI;
    }
    cone = std::asin(s) +
           std::acos(std::clamp(axis.Dot(across) / across.Modulus(), -1.0, 1.0));
  }
  if (uneven > 1e-9) {
    const double shift = 4.0 * uneven * (longest[0] + longest[1]) /
                         std::max(std::min(longest[0], longest[1]), 1e-300);
    cone += shift < 1.0 ? std::asin(shift) : M_PI;
  }
  return std::min(cone, M_PI);
}

// The axes of the piece of an edge, and its poles along them.
void Sheet::lay_along(Piece& piece) const {
  const gp_XYZ* p = poles_.data() + piece.at;
  const int n = piece.nu;
  piece.side = 1;
  gp_XYZ chord = p[n - 1] - p[0];
  piece.cone = chord.Modulus() > 0.0 ? 0.0 : M_PI;
  chord = chord.Modulus() > 0.0 ? chord / chord.Modulus() : gp_XYZ(0, 0, 1);
  gp_XYZ bend;
  for (int k = 0; k < n; ++k) {
    const gp_XYZ off = p[k] - p[0], beside = off - chord * off.Dot(chord);
    bend = beside.SquareModulus() > bend.SquareModulus() ? beside : bend;
    if (k > 0 && (p[k] - p[k - 1]).Modulus() > 0.0) {
      const gp_XYZ step = p[k] - p[k - 1];
      piece.cone = std::max(
          piece.cone, std::acos(std::clamp(step.Dot(chord) / step.Modulus(), -1.0, 1.0)));
    }
  }
  if (!(bend.Modulus() > 1e-9 * piece.reach) || !(bend.Modulus() > 0.0)) {
    bend = chord.Crossed(std::fabs(chord.X()) < 0.6 ? gp_XYZ(1, 0, 0) : gp_XYZ(0, 1, 0));
  }
  piece.axes = {bend / bend.Modulus(), chord, (bend / bend.Modulus()).Crossed(chord)};
  for (int k = 0; k < n; ++k) {
    for (int c = 0; c < 3; ++c) {
      piece.along[c].add(p[k].Dot(piece.axes[c]));
    }
  }
}

void Sheet::measure(int nu, int nv, std::size_t at, const Rect& over) {
  Piece out;
  out.nu = nu;
  out.nv = nv;
  out.at = at;
  out.over = over;
  const gp_XYZ* p = poles_.data() + at;
  const int n = nu * nv;
  const auto pole = [&](int i, int j) -> const gp_XYZ& { return p[i * nv + j]; };
  out.middle = (pole(0, 0) + pole(nu - 1, 0) + pole(0, nv - 1) + pole(nu - 1, nv - 1)) * 0.25;
  double reach = 0.0;
  for (int k = 0; k < n; ++k) {
    reach = std::max(reach, (p[k] - out.middle).SquareModulus());
  }
  out.reach = std::sqrt(reach);
  if (nv == 1) {
    lay_along(out);
    pieces_.push_back(out);
    return;
  }
  // The mean normal, from the fields between the poles.
  gp_XYZ sum(0, 0, 0);
  for (int i = 0; i + 1 < nu; ++i) {
    for (int j = 0; j + 1 < nv; ++j) {
      sum += (pole(i + 1, j + 1) - pole(i, j)).Crossed(pole(i, j + 1) - pole(i + 1, j));
    }
  }
  const double size = sum.Modulus();
  gp_XYZ& normal = out.axes[0];
  normal = size > 0.0 ? sum / size : gp_XYZ(0, 0, 1);
  out.cone = size > 0.0 ? cone_about(normal, nu, nv, at) : M_PI;
  gp_XYZ across = pole(nu - 1, 0) + pole(nu - 1, nv - 1) - pole(0, 0) - pole(0, nv - 1);
  across -= normal * across.Dot(normal);
  if (!(across.Modulus() > 1e-9 * out.reach) || !(across.Modulus() > 0.0)) {
    across = normal.Crossed(std::fabs(normal.X()) < 0.6 ? gp_XYZ(1, 0, 0) : gp_XYZ(0, 1, 0));
  }
  out.axes[1] = across / across.Modulus();
  out.axes[2] = normal.Crossed(out.axes[1]);
  for (int k = 0; k < n; ++k) {
    for (int c = 0; c < 3; ++c) {
      out.along[c].add(p[k].Dot(out.axes[c]));
    }
  }
  pieces_.push_back(out);
}

}  // namespace datum_occt::sheet
