#include "src/crossings.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <optional>
#include <utility>

#include <BRepAdaptor_Curve2d.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Tool.hxx>
#include <ElSLib.hxx>
#include <NCollection_DataMap.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopLoc_Location.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <gp_Ax3.hxx>
#include <gp_Pnt2d.hxx>

#include "src/rays.h"

namespace datum_occt {

// The proven box of a vertex, an edge or a face (`kind` 0, 1, 2), in shim.cpp.
bool sound_atom_box(const TopoDS_Shape& x, int kind, std::array<double, 6>& r);
double box_distance(const std::array<double, 6>& a, const std::array<double, 6>& b);

namespace {

constexpr double INF = std::numeric_limits<double>::infinity();
constexpr double TOUCH = 1e-3;
constexpr double BESIDE = 1e-4;
// A distance is known when it is not off by more (mm).
constexpr double EXACT = 1e-3;
constexpr double SMALLEST = 0.02;
constexpr double SMALLEST_BESIDE = 0.25;
constexpr double NARROW = 0.6;
constexpr std::size_t MOST_LOOKS = 2000000;
constexpr int MOST_POLES = 26;

struct Range {
  double lo = INF, hi = -INF;
  void add(double x) {
    lo = std::min(lo, x);
    hi = std::max(hi, x);
  }
};

struct Rect {
  double u0, u1, v0, v1;
};

// A part of an edge in the parameters of its face: within `off` of the line from `a` to `b`.
struct Chord {
  gp_XY a, b;
  double off;

  bool meets(const Rect& r) const {
    if (std::max(a.X(), b.X()) + off < r.u0 || std::min(a.X(), b.X()) - off > r.u1 ||
        std::max(a.Y(), b.Y()) + off < r.v0 || std::min(a.Y(), b.Y()) - off > r.v1) {
      return false;
    }
    const gp_XY d = b - a, middle(0.5 * (r.u0 + r.u1), 0.5 * (r.v0 + r.v1));
    return std::fabs(d.Crossed(middle - a)) <= 0.5 * (r.u1 - r.u0) * std::fabs(d.Y()) +
                                                  0.5 * (r.v1 - r.v0) * std::fabs(d.X()) +
                                                  off * d.Modulus();
  }
  bool meets(const Chord& c) const {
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
  bool near(double u, double v) const {
    if (u < std::min(a.X(), b.X()) - off || u > std::max(a.X(), b.X()) + off ||
        v < std::min(a.Y(), b.Y()) - off || v > std::max(a.Y(), b.Y()) + off) {
      return false;
    }
    const gp_XY d = b - a;
    return std::fabs(d.Crossed(gp_XY(u, v) - a)) <= off * d.Modulus();
  }
};

// A piece of a face: a Bezier patch, which lies in the hull of its poles.
struct Piece {
  int nu, nv;
  std::size_t at;  // its poles, v running fastest
  Rect over;
  gp_XYZ middle;
  double reach;                 // all of it is this close to the middle
  std::array<gp_XYZ, 3> axes;   // the mean normal, and two along the piece
  std::array<Range, 3> along;   // its poles along them
  double cone;                  // no normal is further from the mean one (rad), about
  std::array<int, 2> halves{-1, -1};  // cut along u, along v: the first of the two
  signed char side = -1;        // 1 all of it on the face, 0 the face ends in it, 2 beside the face
};

struct Local {
  gp_XYZ at, du, dv;
};

class Sheet {
 public:
  explicit Sheet(const TopoDS_Face& face) : face_(face), surface_(face, Standard_False) {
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
        drawn_ = free_->own_parameters();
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

  const TopoDS_Face& face() const { return face_; }
  // A box that holds the face (xmin, ymin, zmin, xmax, ymax, zmax): that of its poles.
  std::array<double, 6> box() const {
    std::array<double, 6> out{INF, INF, INF, -INF, -INF, -INF};
    for (const int i : roots_) {
      const Piece& piece = pieces_[i];
      for (int k = 0; k < piece.nu * piece.nv; ++k) {
        for (int c = 0; c < 3; ++c) {
          const double x = poles_[piece.at + k].Coord(c + 1);
          out[c] = std::min(out[c], x - BESIDE);
          out[c + 3] = std::max(out[c + 3], x + BESIDE);
        }
      }
    }
    return out;
  }

  // The pieces that make up the face, before any is cut.
  const std::vector<int>& roots() const { return roots_; }
  const Piece& piece(int i) const { return pieces_[i]; }
  const gp_XYZ* poles(const Piece& p) const { return poles_.data() + p.at; }
  bool flat() const { return type_ == GeomAbs_Plane; }

  // The first of the two halves of piece `i`.
  int halve(int i, int along) {
    if (pieces_[i].halves[along] < 0) {
      const Piece whole = pieces_[i];
      Rect near = whole.over, far = whole.over;
      if (along == 0) {
        near.u1 = far.u0 = 0.5 * (whole.over.u0 + whole.over.u1);
      } else {
        near.v1 = far.v0 = 0.5 * (whole.over.v0 + whole.over.v1);
      }
      const int first = static_cast<int>(pieces_.size());
      if (free_) {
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

  Local local(const Piece& piece, double x, double y) const {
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

  // Whether the pieces have the parameters the edges of the face are drawn in.
  bool drawn() const { return drawn_; }

  // The parameters of the point `p` at (x, y) of a piece.
  gp_XY place(const Piece& piece, const gp_XYZ& p, double x, double y) const {
    const Rect& r = piece.over;
    if (free_) {
      return {r.u0 + x * (r.u1 - r.u0), r.v0 + y * (r.v1 - r.v0)};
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

  // Whether that point lies on the face.
  bool holds(const Piece& piece, const gp_XYZ& p, double x, double y) {
    const gp_XY at = place(piece, p, x, y);
    return drawn_ ? on(at.X(), at.Y()) : free_->holds(gp_Pnt(p), at.X(), at.Y());
  }

  // Whether no edge of the face runs through `c`.
  bool clear(const Chord& c) {
    const std::vector<Chord>& edges = border();
    return std::none_of(edges.begin(), edges.end(), [&](const Chord& e) { return e.meets(c); });
  }

  // Whether the face reaches within `TOUCH` of the place `at` of a piece.
  bool comes_near(const Piece& piece, const Local& at, double x, double y) {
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

  // Whether piece `i` lies beside the face: the surface goes on there, the face does not.
  bool beside(int i) {
    Piece& piece = pieces_[i];
    if (piece.side < 0) {
      piece.side = 0;
      if (drawn_) {
        const Rect& r = piece.over;
        bool ends = false;
        for (const Chord& c : border()) {
          if (c.meets(r)) {
            ends = true;
            break;
          }
        }
        if (!ends) {
          piece.side = on(0.5 * (r.u0 + r.u1), 0.5 * (r.v0 + r.v1)) ? 1 : 2;
        }
      }
    }
    return piece.side == 2;
  }

  // How far the poles of a piece range along `d`, at most over one row that runs along u (0) or v.
  double spread(const Piece& piece, const gp_XYZ& d, int along) const {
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

 private:
  TopoDS_Face face_;
  BRepAdaptor_Surface surface_;
  GeomAbs_SurfaceType type_;
  gp_Ax3 frame_;
  Rect whole_;
  std::unique_ptr<FreeFormFace> free_;
  std::vector<gp_XYZ> poles_;
  std::vector<double> weights_;
  std::vector<Piece> pieces_;
  std::vector<int> roots_;
  bool drawn_ = false;  // whether the pieces have the parameters the edges of the face are drawn in
  std::unique_ptr<BRepTopAdaptor_FClass2d> inside_;
  std::vector<Chord> border_;
  bool bordered_ = false;

  static int parts(double from, double to, bool round) {
    return round ? std::max(1, static_cast<int>(std::ceil((to - from) / (0.5 * M_PI) - 1e-9))) : 1;
  }

 public:
  // Whether the face lies at (u, v). Its edges as they are drawn there tell; the kernel, which takes
  // several times as long, is asked only near one that is no straight line there.
  bool on(double u, double v) {
    bool inside = false;
    for (const Chord& c : border()) {
      if (c.near(u, v)) {
        if (!inside_) {
          // (Of a face that stands elsewhere it would copy the surface for every point.)
          inside_ = std::make_unique<BRepTopAdaptor_FClass2d>(
              TopoDS::Face(face_.Located(TopLoc_Location())), 1e-7);
        }
        return inside_->Perform(gp_Pnt2d(u, v), Standard_False) != TopAbs_OUT;
      }
      if ((c.a.Y() > v) != (c.b.Y() > v) &&
          u < c.a.X() + (v - c.a.Y()) / (c.b.Y() - c.a.Y()) * (c.b.X() - c.a.X())) {
        inside = !inside;
      }
    }
    return inside;
  }

 private:
  // The edges of the face, in its parameters.
  const std::vector<Chord>& border() {
    if (!bordered_) {
      bordered_ = true;
      for (TopExp_Explorer ex(face_, TopAbs_EDGE); ex.More(); ex.Next()) {
        if (ex.Current().Orientation() > TopAbs_REVERSED) {
          continue;  // it runs within the face
        }
        const BRepAdaptor_Curve2d curve(TopoDS::Edge(ex.Current()), face_);
        const double from = curve.FirstParameter(), to = curve.LastParameter();
        const int n = curve.GetType() == GeomAbs_Line ? 1 : 64;
        gp_XY last = curve.Value(from).XY();
        for (int k = 1; k <= n; ++k) {
          const gp_XY next = curve.Value(from + (to - from) * k / n).XY();
          const gp_XY between = curve.Value(from + (to - from) * (k - 0.5) / n).XY();
          border_.push_back({last, next, 1e-9 + 2.0 * (between - (last + next) * 0.5).Modulus()});
          last = next;
        }
      }
    }
    return border_;
  }

  static void bernstein(int degree, double x, double* out, double* slope) {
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

  // The piece of a plane, cylinder, cone, sphere or torus over `r`, no more than a quarter turn: an
  // exact patch of its own.
  void draw(const Rect& r) {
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

  // The pieces of the surface that the face reaches into. (A patch of a surface may be far larger than
  // a face on it.)
  void find_roots() {
    const int n = static_cast<int>(pieces_.size());
    for (int i = 0; i < n; ++i) {
      int at = i;
      if (free_ && drawn_) {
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

  // The part of piece `i` before (or past) the parameter `end` along u (0) or v, where it is in it.
  int trim(int i, int along, double end, bool before) {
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

  // The two parts of a free-form piece, before and past `t` of its way along u (0) or v.
  void cut(const Piece& whole, int along, double t, const Rect& near, const Rect& far) {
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

  void add(int nu, int nv, const Rect& over) {
    measure(nu, nv, poles_.size() - static_cast<std::size_t>(nu * nv), over);
  }

  void measure(int nu, int nv, std::size_t at, const Rect& over) {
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
    // The mean normal, from the fields between the poles.
    std::array<gp_XYZ, (MOST_POLES - 1) * (MOST_POLES - 1)> fields;
    gp_XYZ sum(0, 0, 0);
    int count = 0;
    for (int i = 0; i + 1 < nu; ++i) {
      for (int j = 0; j + 1 < nv; ++j) {
        fields[count] = (pole(i + 1, j + 1) - pole(i, j)).Crossed(pole(i, j + 1) - pole(i + 1, j));
        sum += fields[count++];
      }
    }
    const double size = sum.Modulus();
    gp_XYZ& normal = out.axes[0];
    normal = size > 0.0 ? sum / size : gp_XYZ(0, 0, 1);
    double least = 1.0;
    for (int k = 0; k < count; ++k) {
      const double one = fields[k].Modulus();
      if (one > 1e-9 * size) {
        least = std::min(least, fields[k].Dot(normal) / one);
      }
    }
    out.cone = size > 0.0 ? std::acos(std::clamp(least, -1.0, 1.0)) : M_PI;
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
};

// The poles of a piece along `d`.
Range seen(const gp_XYZ* poles, int n, const gp_XYZ& d) {
  Range out;
  for (int k = 0; k < n; ++k) {
    out.add(poles[k].Dot(d));
  }
  return out;
}

// Where two pieces meet: `x`, `y` on the one and `s`, `t` on the other.
struct Meet {
  double x = 0.5, y = 0.5, s = 0.5, t = 0.5;
  Local p, q;
};

// Newton's steps to the nearest place where the surfaces of two pieces meet, past their borders too.
bool settle(const Sheet& a, const Piece& p, const Sheet& b, const Piece& q, Meet& m) {
  double before = INF;
  for (int step = 0; step < 12; ++step) {
    m.p = a.local(p, m.x, m.y);
    m.q = b.local(q, m.s, m.t);
    const gp_XYZ r = m.p.at - m.q.at;
    const double off = r.Modulus();
    if (off <= 1e-9) {
      return true;
    }
    if (step > 4 && off > 0.5 * before) {
      return false;
    }
    before = off;
    // The least step that closes the gap: J^T (J J^T)^-1 r.
    const std::array<gp_XYZ, 4> j{m.p.du, m.p.dv, m.q.du * -1.0, m.q.dv * -1.0};
    double c[3][3] = {};
    for (const gp_XYZ& col : j) {
      for (int u = 0; u < 3; ++u) {
        for (int v = 0; v < 3; ++v) {
          c[u][v] += col.Coord(u + 1) * col.Coord(v + 1);
        }
      }
    }
    const gp_XYZ r0(c[0][0], c[0][1], c[0][2]), r1(c[1][0], c[1][1], c[1][2]),
        r2(c[2][0], c[2][1], c[2][2]);
    const double det = r0.Dot(r1.Crossed(r2));
    const double scale = r0.Modulus() * r1.Modulus() * r2.Modulus();
    if (!(std::fabs(det) > 1e-14 * scale)) {
      return false;
    }
    const gp_XYZ k =
        (r1.Crossed(r2) * r.X() + r2.Crossed(r0) * r.Y() + r0.Crossed(r1) * r.Z()) / det;
    const auto within = [](double x) { return std::clamp(x, -1.0, 2.0); };
    m.x = within(m.x - j[0].Dot(k));
    m.y = within(m.y - j[1].Dot(k));
    m.s = within(m.s - j[2].Dot(k));
    m.t = within(m.t - j[3].Dot(k));
  }
  return false;
}

// The line in which two pieces cross at a place, in the parameters of either: straight on from there,
// it lies on both pieces from `from` to `to`.
struct Along {
  std::array<double, 4> slope{};  // of x, y, s and t
  double from = -INF, to = INF;

  Meet at(const Meet& m, double k) const {
    Meet out = m;
    out.x += k * slope[0];
    out.y += k * slope[1];
    out.s += k * slope[2];
    out.t += k * slope[3];
    return out;
  }
};

constexpr double ON_PIECE = 1e-9;

// (Empty, `from` > `to`: it misses one of them, or cannot be told.)
Along along(const Meet& m) {
  Along out;
  const gp_XYZ np = m.p.du.Crossed(m.p.dv), nq = m.q.du.Crossed(m.q.dv);
  const gp_XYZ line = np.Crossed(nq);
  const double length = line.Modulus();
  if (!(length > 1e-9 * np.Modulus() * nq.Modulus())) {
    out.to = -INF;
    out.from = INF;
    return out;
  }
  const gp_XYZ d = line / length;
  out.slope = {d.Crossed(m.p.dv).Dot(np) / np.Dot(np), m.p.du.Crossed(d).Dot(np) / np.Dot(np),
               d.Crossed(m.q.dv).Dot(nq) / nq.Dot(nq), m.q.du.Crossed(d).Dot(nq) / nq.Dot(nq)};
  const std::array<double, 4> at{m.x, m.y, m.s, m.t};
  for (int c = 0; c < 4; ++c) {
    if (std::fabs(out.slope[c]) < 1e-12) {
      if (at[c] < -ON_PIECE || at[c] > 1.0 + ON_PIECE) {
        out.to = -INF;
      }
      continue;
    }
    const double k0 = (0.0 - at[c]) / out.slope[c], k1 = (1.0 - at[c]) / out.slope[c];
    out.from = std::max(out.from, std::min(k0, k1));
    out.to = std::min(out.to, std::max(k0, k1));
  }
  return out;
}

// The place where two pieces cross that `settle` leads to, moved along the line until it lies on both.
// False: there is none.
bool meet(const Sheet& a, const Piece& p, const Sheet& b, const Piece& q, Meet& m) {
  for (int round = 0; round < 4; ++round) {
    if (!settle(a, p, b, q, m)) {
      return false;
    }
    const auto on = [](double x) { return x >= -ON_PIECE && x <= 1.0 + ON_PIECE; };
    if (on(m.x) && on(m.y) && on(m.s) && on(m.t)) {
      return true;
    }
    const Along line = along(m);
    if (!(line.from <= line.to)) {
      return false;
    }
    m = line.at(m, 0.5 * (line.from + line.to));
  }
  return false;
}

// What there is of the line in which two pieces cross at `m`, once.
enum class Seen { OnBoth, Beside, Unclear };

// Whether some place of the line lies on both faces (then `m` is one), or all of it beside one of them.
Seen follow(Sheet& a, const Piece& p, Sheet& b, const Piece& q, Meet& m) {
  const auto on_both = [&](const Meet& at) {
    return a.holds(p, at.p.at, at.x, at.y) && b.holds(q, at.q.at, at.s, at.t);
  };
  if (on_both(m)) {
    return Seen::OnBoth;
  }
  const Along line = along(m);
  if (!(line.from < line.to) || !std::isfinite(line.from) || !std::isfinite(line.to)) {
    return Seen::Unclear;
  }
  // (A little past the borders: the line bends.)
  constexpr int N = 5;
  std::array<Meet, N> places;
  for (int k = 0; k < N; ++k) {
    places[k] = line.at(m, line.from + (line.to - line.from) * (-0.05 + 1.1 * k / (N - 1)));
    if (!settle(a, p, b, q, places[k])) {
      return Seen::Unclear;
    }
  }
  for (int k = 1; k + 1 < N; ++k) {
    const Meet& at = places[k];
    if (std::min({at.x, at.y, at.s, at.t}) >= 0.0 && std::max({at.x, at.y, at.s, at.t}) <= 1.0 &&
        on_both(at)) {
      m = at;
      return Seen::OnBoth;
    }
  }
  for (const bool of_a : {true, false}) {
    Sheet& sheet = of_a ? a : b;
    if (!sheet.drawn()) {
      continue;
    }
    std::array<gp_XY, N> at;
    for (int k = 0; k < N; ++k) {
      const Meet& x = places[k];
      at[k] = of_a ? sheet.place(p, x.p.at, x.x, x.y) : sheet.place(q, x.q.at, x.s, x.t);
    }
    // (Between two places it bends a quarter as much as between every other.)
    double bend = 0.0;
    for (int k = 1; k + 1 < N; ++k) {
      bend = std::max(bend, (at[k] - (at[k - 1] + at[k + 1]) * 0.5).Modulus());
    }
    bool beside = !sheet.on(at[N / 2].X(), at[N / 2].Y());
    for (int k = 0; k + 1 < N && beside; ++k) {
      beside = sheet.clear({at[k], at[k + 1], bend + 1e-9});
    }
    if (beside) {
      return Seen::Beside;
    }
  }
  return Seen::Unclear;
}

// How far `at` lies above piece `q`, whose surface goes on past its borders. `s`, `t`: a place near
// below it, and then the one below it.
double height_over(const Sheet& b, const Piece& q, const gp_XYZ& at, double& s, double& t) {
  double height = 0.0;
  for (int step = 0; step < 4; ++step) {
    const Local l = b.local(q, s, t);
    const gp_XYZ n = l.du.Crossed(l.dv), r = at - l.at;
    const double nn = n.Dot(n);
    if (!(nn > 0.0)) {
      return 0.0;
    }
    const double ds = r.Crossed(l.dv).Dot(n) / nn, dt = l.du.Crossed(r).Dot(n) / nn;
    height = r.Dot(n) / std::sqrt(nn);
    if (std::fabs(ds) + std::fabs(dt) < 1e-4) {
      break;  // (so far beside the foot the height is off by the square of that)
    }
    s = std::clamp(s + ds, -1.0, 2.0);
    t = std::clamp(t + dt, -1.0, 2.0);
  }
  return height;
}

// How the heights of one piece above another it runs along are spread: evenly, as those of a plane
// above a plane, or not.
struct Heights {
  bool even = false;
  double lo = INF, hi = -INF;
  Meet at;  // where they are 0, about the middle of that line on the piece
};

Heights heights(const Sheet& a, const Piece& p, const Sheet& b, const Piece& q) {
  constexpr int N = 4;
  double h[N][N], s[N][N], t[N][N];
  Heights out;
  // First the middle, and whether it lies as high as the corners do on the average.
  double s0 = 0.5, t0 = 0.5, corners = 0.0;
  const double middle = height_over(b, q, a.local(p, 0.5, 0.5).at, s0, t0);
  for (const int i : {0, N - 1}) {
    for (const int j : {0, N - 1}) {
      s[i][j] = s0;
      t[i][j] = t0;
      h[i][j] = height_over(b, q, a.local(p, i / (N - 1), j / (N - 1)).at, s[i][j], t[i][j]);
      corners += 0.25 * h[i][j];
    }
  }
  if (std::fabs(middle - corners) > 0.5 * TOUCH) {
    return out;
  }
  double mean = 0.0, along_x = 0.0, along_y = 0.0, squares = 0.0;
  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < N; ++j) {
      const double x = i / (N - 1.0), y = j / (N - 1.0);
      if ((i % (N - 1) != 0) || (j % (N - 1) != 0)) {
        const int near_i = 2 * i < N ? 0 : N - 1, near_j = 2 * j < N ? 0 : N - 1;
        s[i][j] = s[near_i][near_j];
        t[i][j] = t[near_i][near_j];
        h[i][j] = height_over(b, q, a.local(p, x, y).at, s[i][j], t[i][j]);
      }
      mean += h[i][j] / (N * N);
      along_x += h[i][j] * (x - 0.5);
      along_y += h[i][j] * (y - 0.5);
      squares += (x - 0.5) * (x - 0.5);
      out.lo = std::min(out.lo, h[i][j]);
      out.hi = std::max(out.hi, h[i][j]);
    }
  }
  along_x /= squares;
  along_y /= squares;
  double off = 0.0;
  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < N; ++j) {
      const double x = i / (N - 1.0) - 0.5, y = j / (N - 1.0) - 0.5;
      off = std::max(off, std::fabs(h[i][j] - mean - along_x * x - along_y * y));
    }
  }
  out.even = off <= 0.5 * TOUCH;
  if (out.even && out.lo < 0.0 && out.hi > 0.0) {
    // The part of the line mean + along_x x + along_y y = 0 in the square.
    const double g = along_x * along_x + along_y * along_y;
    const double px = -mean * along_x / g, py = -mean * along_y / g;
    double from = -INF, to = INF;
    for (const auto& [at, slope] : {std::pair{px, -along_y}, std::pair{py, along_x}}) {
      if (slope != 0.0) {
        from = std::max(from, std::min((-0.5 - at) / slope, (0.5 - at) / slope));
        to = std::min(to, std::max((-0.5 - at) / slope, (0.5 - at) / slope));
      }
    }
    if (from < to) {
      const double k = 0.5 * (from + to);
      out.at.x = std::clamp(0.5 + px - k * along_y, 0.0, 1.0);
      out.at.y = std::clamp(0.5 + py + k * along_x, 0.0, 1.0);
      const int i = static_cast<int>(std::lround(out.at.x * (N - 1))),
                j = static_cast<int>(std::lround(out.at.y * (N - 1)));
      out.at.s = s[i][j];
      out.at.t = t[i][j];
    }
  }
  return out;
}

// Whether the two pass through each other at `m` by more than `TOUCH` to either side of the line.
bool passes(const Sheet& a, const Piece& p, const Sheet& b, const Piece& q, const Meet& m,
            double& sine) {
  gp_XYZ np = m.p.du.Crossed(m.p.dv), nq = m.q.du.Crossed(m.q.dv);
  const double sp = np.Modulus(), sq = nq.Modulus();
  if (!(sp > 0.0) || !(sq > 0.0)) {
    return false;
  }
  const gp_XYZ line = np.Crossed(nq) / (sp * sq);
  sine = line.Modulus();
  if (!(sine > 1e-6)) {
    return false;
  }
  const gp_XYZ across = (np / sp).Crossed(line / sine);  // along p, square to the line
  const double x = across.Crossed(m.p.dv).Dot(np) / (sp * sp),
               y = m.p.du.Crossed(across).Dot(np) / (sp * sp);
  // How far p lies from q at the distance `far` from the line.
  const auto height = [&](double far) {
    double s = m.s, t = m.t;
    return std::fabs(height_over(b, q, a.local(p, m.x + far * x, m.y + far * y).at, s, t));
  };
  for (const double way : {-1.0, 1.0}) {
    double most = 0.0;
    for (const double times : {1.2, 2.0, 4.0}) {
      most = std::max(most, height(way * times * TOUCH / sine));
      if (most > TOUCH) {
        break;
      }
    }
    if (!(most > TOUCH)) {
      return false;
    }
  }
  return true;
}

// The places where `a` and `b` cross, into `out`. False when only the first is wanted and found.
bool cross(Sheet& a, Sheet& b, bool first, std::size_t& looks, Crossings& out) {
  std::vector<std::pair<int, int>> open;
  for (const int i : a.roots()) {
    for (const int j : b.roots()) {
      const Piece &p = a.piece(i), &q = b.piece(j);
      const double far = p.reach + q.reach;
      if ((p.middle - q.middle).SquareModulus() <= far * far) {
        open.emplace_back(i, j);
      }
    }
  }
  const std::size_t before = out.found.size();
  while (!open.empty()) {
    const auto [i, j] = open.back();
    open.pop_back();
    if (++looks > MOST_LOOKS) {
      out.complete = false;
      return false;
    }
    const Piece p = a.piece(i), q = b.piece(j);
    const gp_XYZ between = p.middle - q.middle;
    const double far = p.reach + q.reach;
    if (between.SquareModulus() > far * far) {
      continue;
    }
    // Apart along one of their axes, or in one place but for less than `TOUCH`. Else, the axis along
    // which they are the closest to being apart.
    bool done = false;
    double closest = INF;
    gp_XYZ aim;
    for (int c = 0; c < 6 && !done; ++c) {
      const gp_XYZ& axis = c % 2 == 0 ? p.axes[c / 2] : q.axes[c / 2];
      const Range x = c % 2 == 0 ? p.along[c / 2] : seen(a.poles(p), p.nu * p.nv, axis);
      const Range y = c % 2 == 1 ? q.along[c / 2] : seen(b.poles(q), q.nu * q.nv, axis);
      const double both = std::min(x.hi - y.lo, y.hi - x.lo);
      done = both < BESIDE || (c < 2 && std::max(x.hi - y.lo, y.hi - x.lo) <= TOUCH);
      const double part = both / (x.hi - x.lo + y.hi - y.lo);
      if (part < closest) {
        closest = part;
        aim = axis;
      }
    }
    if (done || a.beside(i) || b.beside(j)) {
      continue;
    }
    const double angle = std::acos(std::min(1.0, std::fabs(p.axes[0].Dot(q.axes[0]))));
    const bool narrow = std::max(p.cone, q.cone) <= NARROW;
    const bool askew = narrow && angle > p.cone + q.cone;
    bool missed = false;  // they cross where one of the faces does not reach
    double smallest = SMALLEST;
    if (narrow) {
      Meet m;
      bool worth = askew;
      if (!askew) {
        // The heights of the smaller above the larger. Where they are spread evenly, what there is
        // to see is seen: they stay on one side, touch, or cross in one line.
        const bool p_first = p.reach <= q.reach;
        const Heights h = p_first ? heights(a, p, b, q) : heights(b, q, a, p);
        if (h.even && !(h.lo < -TOUCH && h.hi > TOUCH)) {
          continue;
        }
        worth = h.even;
        m = h.at;
        if (!p_first) {
          std::swap(m.x, m.s);
          std::swap(m.y, m.t);
        }
      }
      double sine = 0.0;
      if (worth && meet(a, p, b, q, m) && passes(a, p, b, q, m, sine)) {
        const Seen seen = follow(a, p, b, q, m);
        if (seen == Seen::Beside && askew) {
          continue;
        }
        missed = seen != Seen::OnBoth;
        if (missed && a.comes_near(p, m.p, m.x, m.y) && b.comes_near(q, m.q, m.s, m.t)) {
          smallest = SMALLEST_BESIDE;  // the line runs along the edge of a face
        }
        if (!missed) {
          const gp_Pnt at(m.p.at);
          const double room = 0.5 * std::min(p.reach, q.reach);
          const bool known =
              std::any_of(out.found.begin() + static_cast<std::ptrdiff_t>(before), out.found.end(),
                          [&](const Crossing& c) { return c.at.Distance(at) < room; });
          if (!known) {
            out.found.push_back({at, a.face(), b.face(), sine,
                                 gp_Vec(m.p.du.Crossed(m.p.dv).Crossed(m.q.du.Crossed(m.q.dv)))});
            if (first) {
              return false;
            }
          }
          continue;
        }
      }
    }
    // Cut the one that is the widest along that axis. But one that turns too far to be judged first,
    // or is far larger than the other and bent; and of two that run along each other the one that is
    // bent more: that is why their heights are uneven, not how they lie. Where the two cross beside a
    // face, the place has to be told from the face: cut along the line and across it.
    const auto bend = [](const Piece& x) { return x.along[0].hi - x.along[0].lo; };
    const auto first_to_cut = [&](const Piece& x, const Piece& than) {
      if (std::max(x.cone, than.cone) > NARROW) {
        return x.cone >= than.cone;
      }
      return askew ? x.reach > 4.0 * than.reach : bend(x) >= bend(than);
    };
    std::array<double, 4> spread{};
    if (missed) {
      const gp_XYZ line = p.axes[0].Crossed(q.axes[0]).Normalized();
      for (const int k : {0, 1}) {
        spread[k] = std::max(a.spread(p, line, k), a.spread(p, q.axes[0], k));
        spread[2 + k] = std::max(b.spread(q, line, k), b.spread(q, p.axes[0], k));
      }
    } else {
      const bool p_first = bend(p) > 0.25 * TOUCH && first_to_cut(p, q);
      const bool q_first = !p_first && bend(q) > 0.25 * TOUCH && first_to_cut(q, p);
      aim = p_first ? p.axes[0] : q_first ? q.axes[0] : aim;
      for (const int k : {0, 1}) {
        spread[k] = q_first ? 0.0 : a.spread(p, aim, k);
        spread[2 + k] = p_first ? 0.0 : b.spread(q, aim, k);
      }
    }
    const int widest =
        static_cast<int>(std::max_element(spread.begin(), spread.end()) - spread.begin());
    if (spread[widest] <= 0.25 * TOUCH || ((askew || missed) && spread[widest] <= smallest)) {
      continue;
    }
    if (widest < 2) {
      const int half = a.halve(i, widest);
      open.emplace_back(half, j);
      open.emplace_back(half + 1, j);
    } else {
      const int half = b.halve(j, widest - 2);
      open.emplace_back(i, half);
      open.emplace_back(i, half + 1);
    }
  }
  return true;
}

// How far piece `p` and piece `q` are apart at least, along the best of their axes.
double apart(const Sheet& a, const Piece& p, const Sheet& b, const Piece& q, gp_XYZ& aim) {
  double most = -INF;
  for (int c = 0; c < 7; ++c) {
    gp_XYZ axis = c < 3 ? p.axes[c] : c < 6 ? q.axes[c - 3] : p.middle - q.middle;
    if (c == 6) {
      const double length = axis.Modulus();
      if (!(length > 0.0)) {
        break;
      }
      axis /= length;
    }
    const Range x = c < 3 ? p.along[c] : seen(a.poles(p), p.nu * p.nv, axis);
    const Range y = c >= 3 && c < 6 ? q.along[c - 3] : seen(b.poles(q), q.nu * q.nv, axis);
    const double gap = std::max(x.lo - y.hi, y.lo - x.hi);
    if (gap > most) {
      most = gap;
      aim = axis;
    }
  }
  return most;
}

// The distance of `a` and `b`, where that is less than `gap` by more than `EXACT` and the nearest
// places lie within both; else `gap`. False: there was no time to look everywhere.
bool come_near(Sheet& a, Sheet& b, double& gap, std::size_t& looks) {
  std::vector<std::pair<int, int>> open;
  for (const int i : a.roots()) {
    for (const int j : b.roots()) {
      open.emplace_back(i, j);
    }
  }
  while (!open.empty()) {
    const auto [i, j] = open.back();
    open.pop_back();
    if (++looks > MOST_LOOKS) {
      return false;
    }
    const Piece p = a.piece(i), q = b.piece(j);
    const double wanted = gap - EXACT;
    if ((p.middle - q.middle).Modulus() - p.reach - q.reach >= wanted) {
      continue;
    }
    gp_XYZ aim;
    if (apart(a, p, b, q, aim) >= wanted || a.beside(i) || b.beside(j)) {
      continue;
    }
    const auto bend = [](const Piece& x) { return x.along[0].hi - x.along[0].lo; };
    // Where two faces are the nearest within both, their normals lie in the line between the places.
    const double angle = std::acos(std::min(1.0, std::fabs(p.axes[0].Dot(q.axes[0]))));
    const gp_XYZ between = q.middle - p.middle;
    const double length = between.Modulus();
    const double sway = std::asin(std::min(1.0, (p.reach + q.reach) / std::max(length, 1e-9)));
    const auto across = [&](const Piece& x) {
      return std::acos(std::min(1.0, std::fabs(x.axes[0].Dot(between)) / std::max(length, 1e-9))) >
             x.cone + sway;
    };
    if (angle > p.cone + q.cone || (length > 0.0 && (across(p) || across(q)))) {
      continue;
    }
    if (std::max(p.cone, q.cone) <= NARROW) {
      const bool p_first = p.reach <= q.reach;
      Sheet &c = p_first ? a : b, &d = p_first ? b : a;
      const Piece &small = p_first ? p : q, &large = p_first ? q : p;
      double x = 0.5, y = 0.5, s = 0.5, t = 0.5;
      // From one to the other and back, to where they are the nearest about here.
      for (int step = 0; step < 6; ++step) {
        const gp_XYZ from = c.local(small, x, y).at;
        height_over(d, large, from, s, t);
        s = std::clamp(s, 0.0, 1.0);
        t = std::clamp(t, 0.0, 1.0);
        const gp_XYZ to = d.local(large, s, t).at;
        const double here = (from - to).Modulus();
        if (here < gap - EXACT && c.holds(small, from, x, y) && d.holds(large, to, s, t)) {
          gap = here;
        }
        if (here > gap + 2.0 * small.reach) {
          break;
        }
        height_over(c, small, to, x, y);
        x = std::clamp(x, 0.0, 1.0);
        y = std::clamp(y, 0.0, 1.0);
      }
      const Heights h = heights(c, small, d, large);
      if (h.even && (h.lo >= gap - EXACT || h.hi <= EXACT - gap)) {
        continue;
      }
    }
    const double most = std::max({bend(p), bend(q)});
    const bool cut_p = most > 0.25 * EXACT ? bend(p) >= bend(q) : p.reach >= q.reach;
    std::array<double, 2> spread;
    for (const int k : {0, 1}) {
      const gp_XYZ& along = most > 0.25 * EXACT ? (cut_p ? p : q).axes[0] : aim;
      spread[k] = cut_p ? a.spread(p, along, k) : b.spread(q, along, k);
    }
    if (most <= 0.25 * EXACT) {
      for (const int k : {0, 1}) {
        const Piece& x = cut_p ? p : q;
        const Sheet& of = cut_p ? a : b;
        spread[k] = std::max(of.spread(x, x.axes[1], k), of.spread(x, x.axes[2], k));
      }
    }
    const int widest = spread[1] > spread[0] ? 1 : 0;
    if (spread[widest] <= 0.25 * EXACT) {
      continue;
    }
    if (cut_p) {
      const int half = a.halve(i, widest);
      open.emplace_back(half, j);
      open.emplace_back(half + 1, j);
    } else {
      const int half = b.halve(j, widest);
      open.emplace_back(i, half);
      open.emplace_back(i, half + 1);
    }
  }
  return true;
}

}  // namespace

struct Crosser::Faces {
  // A face as it stands, its geometry read once.
  struct Known {
    TopoDS_Face face;
    bool flat = false, ruled = false;
    std::array<double, 6> box;

    explicit Known(const TopoDS_Face& of) : face(of) {
      const GeomAbs_SurfaceType type = BRepAdaptor_Surface(face, Standard_False).GetType();
      flat = type == GeomAbs_Plane;
      ruled = flat || type == GeomAbs_Cylinder || type == GeomAbs_Cone;
      if (!(flat && box_of_edges()) && !sound_atom_box(face, 2, box)) {
        box = read() != nullptr ? read()->box()
                                : std::array<double, 6>{-INF, -INF, -INF, INF, INF, INF};
      }
    }
    // Null: its surface is none that can be read (`rays.cpp`).
    Sheet* read() {
      if (!asked_) {
        asked_ = true;
        try {
          sheet_ = std::make_unique<Sheet>(face);
        } catch (const std::exception&) {
        } catch (const Standard_Failure&) {
        }
      }
      return sheet_.get();
    }

   private:
    bool asked_ = false;
    std::unique_ptr<Sheet> sheet_;

    // A flat face lies between its edges.
    bool box_of_edges() {
      box = {INF, INF, INF, -INF, -INF, -INF};
      for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
        std::array<double, 6> edge;
        if (!sound_atom_box(ex.Current(), 1, edge)) {
          return false;
        }
        for (int c = 0; c < 3; ++c) {
          box[c] = std::min(box[c], edge[c]);
          box[c + 3] = std::max(box[c + 3], edge[c + 3]);
        }
      }
      return box[0] <= box[3];
    }
  };
  // The faces of a shape, the leftmost first.
  struct Body {
    std::vector<std::shared_ptr<Known>> faces;
    std::array<double, 6> box{INF, INF, INF, -INF, -INF, -INF};
    double widest = 0.0;  // of the faces, along x
  };
  NCollection_DataMap<TopoDS_Shape, std::shared_ptr<Known>, TopTools_ShapeMapHasher> known;
  NCollection_DataMap<TopoDS_Shape, std::shared_ptr<const Body>, TopTools_ShapeMapHasher> bodies;

  // A plane cuts a plane, a cylinder and a cone in lines that run from edge to edge, the seam among
  // them. OCCT has them in closed form, and what meets an edge it finds. So is it with their nearest
  // points.
  static bool told(const Known& x, const Known& y) {
    return (x.flat && y.ruled) || (x.ruled && y.flat);
  }

  std::shared_ptr<const Body> of(const TopoDS_Shape& s) {
    if (const std::shared_ptr<const Body>* body = bodies.Seek(s)) {
      return *body;
    }
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(s, TopAbs_FACE, faces);
    auto body = std::make_shared<Body>();
    for (int k = 1; k <= faces.Extent(); ++k) {
      if (!known.IsBound(faces(k))) {
        known.Bind(faces(k), std::make_shared<Known>(TopoDS::Face(faces(k))));
      }
      const std::shared_ptr<Known>& face = body->faces.emplace_back(known.Find(faces(k)));
      for (int c = 0; c < 3; ++c) {
        body->box[c] = std::min(body->box[c], face->box[c]);
        body->box[c + 3] = std::max(body->box[c + 3], face->box[c + 3]);
      }
      body->widest = std::max(body->widest, face->box[3] - face->box[0]);
    }
    std::stable_sort(body->faces.begin(), body->faces.end(),
                     [](const auto& x, const auto& y) { return x->box[0] < y->box[0]; });
    bodies.Bind(s, body);
    return body;
  }

  // The pairs of a face of `a` and one of `b` whose boxes come within `gap`, but for those the kernel
  // can be told by, and how near the boxes are. The nearest first.
  struct Pair {
    Known *x, *y;
    double far;
  };
  std::vector<Pair> near(const TopoDS_Shape& a, const TopoDS_Shape& b, double gap) {
    const std::shared_ptr<const Body> as = of(a), bs = of(b);
    std::vector<Pair> out;
    if (box_distance(as->box, bs->box) > gap) {
      return out;
    }
    for (const std::shared_ptr<Known>& x : as->faces) {
      if (box_distance(x->box, bs->box) > gap) {
        continue;
      }
      auto at = std::lower_bound(bs->faces.begin(), bs->faces.end(), x->box[0] - gap - bs->widest,
                                 [](const auto& y, double from) { return y->box[0] < from; });
      for (; at != bs->faces.end() && (*at)->box[0] <= x->box[3] + gap; ++at) {
        const double far = told(*x, **at) ? INF : box_distance(x->box, (*at)->box);
        if (far <= gap) {
          out.push_back({x.get(), at->get(), far});
        }
      }
    }
    std::stable_sort(out.begin(), out.end(),
                     [](const Pair& x, const Pair& y) { return x.far < y.far; });
    return out;
  }
};

Crosser::Crosser() : faces_(std::make_unique<Faces>()) {}

Crosser::~Crosser() = default;

Crossings Crosser::between(const TopoDS_Shape& a, const TopoDS_Shape& b, bool first) {
  Crossings out;
  std::size_t looks = 0;
  for (const Faces::Pair& pair : faces_->near(a, b, 0.0)) {
    Sheet *x = pair.x->read(), *y = pair.y->read();
    if (x == nullptr || y == nullptr) {
      out.complete = false;
    } else if (!cross(*x, *y, first, looks, out)) {
      break;
    }
  }
  return out;
}

std::optional<double> Crosser::nearer(const TopoDS_Shape& a, const TopoDS_Shape& b, double gap) {
  std::size_t looks = 0;
  for (const Faces::Pair& pair : faces_->near(a, b, gap - EXACT)) {
    if (pair.far >= gap - EXACT) {
      break;  // (a nearer place was found)
    }
    Sheet *x = pair.x->read(), *y = pair.y->read();
    if (x == nullptr || y == nullptr || !come_near(*x, *y, gap, looks)) {
      return std::nullopt;
    }
  }
  return gap;
}

bool Crosser::may_be_within(const TopoDS_Shape& a, const TopoDS_Shape& b, double gap) {
  const Crossings seen = between(a, b, true);
  if (!seen.found.empty() || !seen.complete) {
    return true;
  }
  // (Nearer than `EXACT` cannot be told from crossing or touching.)
  const std::optional<double> near = gap > EXACT ? nearer(a, b, gap + EXACT) : gap + EXACT;
  return !near || *near <= gap;
}

}  // namespace datum_occt
