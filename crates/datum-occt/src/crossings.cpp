// Where the faces of two shapes cross, and where they come nearest, without the kernel.
//
// OCCT looks for the line in which two faces cross from their edges and from a coarse mesh of start
// points, and for their nearest places from such a mesh too. Where two faces cross in a ring within
// both, it can miss it: a boolean then splits neither, and the extrema find no gap of 0.
//
// Here both faces are cut into pieces (sheet.h). Two pieces that meet along none of their axes are apart,
// for certain. The rest is cut on, the one that keeps the pair from being told first, until the two
//  - are apart, or in one place but for less than `TOUCH`;
//  - cross askew: no normal of the one is that of the other, so they cross in one line at most. Newton's
//    steps lead to it, and it is followed to where it leaves the pair: it lies on both faces somewhere,
//    or beside one of them all the way;
//  - run along each other, and the heights of the one above the other are spread as evenly as those of
//    two planes: then they are as easily told as planes. (Two pins nearly in one place are bent alike:
//    neither is flat until it is tiny, but their distance is even much sooner.)
// A crossing counts only where the two pass through each other by more than `TOUCH`, to either side.
//
// The nearest places are sought the same way: within both faces, where their normals lie in one line, which
// nearly all pairs of pieces cannot have; and on the edges, against the faces and the edges of the other.
// Two pieces are as far apart as the hulls of their poles (hulls.h).

#include "src/crossings.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <BRepAdaptor_Curve2d.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <Geom_Curve.hxx>
#include <NCollection_DataMap.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>

#include "src/carriers.h"
#include "src/bounds.h"
#include "src/hulls.h"
#include "src/shape_box.h"
#include "src/sheet.h"

namespace datum_occt {

namespace {

using namespace sheet;

// Pieces that are this far (mm) apart along some axis do not meet. (Two that end at one border both reach
// a face that lies exactly there, but for rounding. Neither may leave it to the other.)
constexpr double APART = 1e-9;

// Pieces lead aside to each other by this much more (mm) than the lean of their normals says.
constexpr double SLIVER = 1e-4;

// A distance is known when it is not off by more (mm), and one that is asked for whether it is larger
// than some gap by a tenth of that, no less than `FINEST`.
constexpr double EXACT = 1e-3;
constexpr double FINEST = 1e-6;

// A nearer place than the kernel's is looked for once more, this closely (mm) and no longer than that.
constexpr double CLOSEST = 1e-6;
constexpr std::size_t FEW_LOOKS = 20000;

// The way from a place on one piece to the nearest on the other and back is gone so often at most, while it
// still brings the two nearer.
constexpr int STEPS = 6;

// A line of the kernel may be this far (mm) beside where two faces cross: a ball on a ring 200 mm wide
// can leave one that is 0.05 mm off.
constexpr double LINE_OFF = 0.1;

// How small (mm) pieces are cut that cross askew where no line was found on both faces; and where one
// runs along the edge of a face, within `TOUCH`.
constexpr double SMALLEST = 0.02;
constexpr double SMALLEST_BESIDE = 0.25;

// A piece whose normals turn no further (rad) is flat enough to be judged.
constexpr double NARROW = 0.6;

// One whose normals turn so far (rad) faces no side: the wall round a drop has no mean normal, and how it
// lies along one says nothing.
constexpr double BLIND = 1.5;

// So many pairs of pieces are looked at for two shapes (some seconds): then nothing is told. (Two bodies
// that touch along a line take some thousand.)
constexpr std::size_t MOST_LOOKS = 2000000;
thread_local std::size_t t_most_looks = MOST_LOOKS;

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

// (No height is further from evenly than half of `exact`.)
Heights heights(const Sheet& a, const Piece& p, const Sheet& b, const Piece& q, double exact) {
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
  if (std::fabs(middle - corners) > 0.5 * exact) {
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
  out.even = off <= 0.5 * exact;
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

// Whether the two pass through each other at `m` by more than `TOUCH` to either side of the line; and
// `Crossing::sine` and `room`.
bool passes(const Sheet& a, const Piece& p, const Sheet& b, const Piece& q, const Meet& m,
            double& sine, double& room) {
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
    return height_over(b, q, a.local(p, m.x + far * x, m.y + far * y).at, s, t);
  };
  for (const double way : {-1.0, 1.0}) {
    double most = 0.0;
    for (const double times : {1.2, 2.0, 4.0}) {
      most = std::max(most, std::fabs(height(way * times * TOUCH / sine)));
      if (most > TOUCH) {
        break;
      }
    }
    if (!(most > TOUCH)) {
      return false;
    }
  }
  room = 0.0;
  double before = 0.0, behind = 0.0;
  for (double far = LINE_OFF / 8.0; far <= LINE_OFF; far *= 2.0) {
    const double ahead = height(far), back = height(-far);
    if (ahead * back >= 0.0 || std::fabs(ahead) <= before || std::fabs(back) <= behind) {
      break;
    }
    before = std::fabs(ahead);
    behind = std::fabs(back);
    room = far;
  }
  return true;
}

// The pairs of pieces that are still to be looked at: at first those of the roots of two faces that may
// come within some gap, those of one root of `a` after the other, the nearest first. (Most of two faces of
// many spans are nowhere near: a list of all pairs would be gigabytes.)
class RootPairs {
 public:
  RootPairs(const Sheet& a, const Sheet& b) : a_(a), b_(b) {
    for (const int j : b.roots()) {
      roots_.push_back({b.piece(j).middle.X(), j});
      widest_ = std::max(widest_, b.piece(j).reach);
    }
    std::sort(roots_.begin(), roots_.end());
  }

  // Whether there is one, of roots no further apart than `gap`.
  bool next(double gap) {
    for (; open_.empty() && at_ < a_.roots().size(); ++at_) {
      const int i = a_.roots()[at_];
      const Piece& p = a_.piece(i);
      const double far = p.reach + widest_ + gap;
      near_.clear();
      for (auto root = std::lower_bound(roots_.begin(), roots_.end(),
                                        std::pair(p.middle.X() - far, -1));
           root != roots_.end() && root->first <= p.middle.X() + far; ++root) {
        const Piece& q = b_.piece(root->second);
        const double apart = (p.middle - q.middle).Modulus() - p.reach - q.reach;
        if (apart <= gap) {
          near_.emplace_back(apart, root->second);
        }
      }
      std::sort(near_.rbegin(), near_.rend());
      for (const auto& [apart, j] : near_) {
        open_.emplace_back(i, j);
      }
    }
    return !open_.empty();
  }

  std::pair<int, int> take() {
    const std::pair<int, int> out = open_.back();
    open_.pop_back();
    return out;
  }
  void add(int i, int j) { open_.emplace_back(i, j); }

 private:
  const Sheet &a_, &b_;
  std::vector<std::pair<double, int>> roots_;  // of `b`: the middle along x, and which
  std::vector<std::pair<double, int>> near_;
  double widest_ = 0.0;  // of them
  std::size_t at_ = 0;   // of the roots of `a`
  std::vector<std::pair<int, int>> open_;
};

// Which of two pieces has to be cut before anything can be said of them, as it is `BLIND`, and where: along u
// or v of the one (0, 1) or of the other (2, 3), whichever way it turns more. -1: neither, or it is no larger
// than `least` (mm).
int blind(const Sheet& a, const Piece& p, const Sheet& b, const Piece& q, double least) {
  const bool of_p = p.cone >= q.cone;
  const Piece& x = of_p ? p : q;
  if (x.cone < BLIND || x.reach <= least) {
    return -1;
  }
  const Sheet& of = of_p ? a : b;
  const double u = of.turning(x, 0), v = of.turning(x, 1);
  return std::max(u, v) > 0.1 ? (of_p ? 0 : 2) + (v > u ? 1 : 0) : -1;
}

// The places where `a` and `b` cross, into `out`. False when only the first is wanted and found.
bool cross(Sheet& a, Sheet& b, bool first, std::size_t& looks, Crossings& out) {
  const std::size_t before = out.found.size();
  RootPairs open(a, b);
  while (open.next(0.0)) {
    const auto [i, j] = open.take();
    if (++looks > t_most_looks) {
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
      done = both < -APART || (c < 2 && std::max(x.hi - y.lo, y.hi - x.lo) <= TOUCH);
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
        const Heights h = p_first ? heights(a, p, b, q, TOUCH) : heights(b, q, a, p, TOUCH);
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
      double sine = 0.0, room = 0.0;
      if (worth && meet(a, p, b, q, m) && passes(a, p, b, q, m, sine, room)) {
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
          const double same = 0.5 * std::min(p.reach, q.reach);
          const bool known =
              std::any_of(out.found.begin() + static_cast<std::ptrdiff_t>(before), out.found.end(),
                          [&](const Crossing& c) { return c.at.Distance(at) < same; });
          if (!known) {
            const gp_Vec np = gp_Vec(m.p.du.Crossed(m.p.dv)).Normalized(),
                         nq = gp_Vec(m.q.du.Crossed(m.q.dv)).Normalized();
            out.found.push_back({at, a.face(), b.face(), sine, np.Crossed(nq), np, nq, room});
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
    int widest = blind(a, p, b, q, smallest);
    if (widest >= 0) {
      spread[widest] = INF;
    } else {
      widest = static_cast<int>(std::max_element(spread.begin(), spread.end()) - spread.begin());
    }
    if (spread[widest] <= 0.25 * TOUCH || ((askew || missed) && spread[widest] <= smallest)) {
      continue;
    }
    if (widest < 2) {
      const int half = a.halve(i, widest);
      open.add(half, j);
      open.add(half + 1, j);
    } else {
      const int half = b.halve(j, widest - 2);
      open.add(i, half);
      open.add(i, half + 1);
    }
  }
  return true;
}

// Whether some place within piece `p` can be the nearest to one of piece `q`, no further from it than `gap`.
// The way there runs along the normal of the face, or square to the edge: it leads aside no further than
// that leans.
bool faces_to(const Sheet& a, const Piece& p, const Sheet& b, const Piece& q, double gap) {
  const double aside = gap * std::sin(std::min(p.cone, 0.5 * M_PI)) + SLIVER;
  for (int k = 1; k <= (a.is_edge() ? 1 : 2); ++k) {
    const Range there = seen(b.poles(q), q.nu * q.nv, p.axes[k]);
    if (there.lo > p.along[k].hi + aside || there.hi < p.along[k].lo - aside) {
      return false;
    }
  }
  return true;
}

// The distance of `a` and `b`, where that is less than `gap` by more than `exact` and the nearest
// places lie within both; else `gap`. False: there was no time to look everywhere.
bool come_near(Sheet& a, Sheet& b, double& gap, double exact, std::size_t& looks) {
  RootPairs open(a, b);
  while (open.next(gap - exact)) {
    const auto [i, j] = open.take();
    if (++looks > t_most_looks) {
      return false;
    }
    const Piece p = a.piece(i), q = b.piece(j);
    const double wanted = gap - exact;
    if ((p.middle - q.middle).Modulus() - p.reach - q.reach >= wanted) {
      continue;
    }
    if (a.beside(i) || b.beside(j)) {
      continue;
    }
    const auto bend = [](const Piece& x) { return x.along[0].hi - x.along[0].lo; };
    // Where two faces are the nearest within both, their normals lie in the line between the places.
    const double angle = std::acos(std::min(1.0, std::fabs(p.axes[0].Dot(q.axes[0]))));
    if (angle > p.cone + q.cone || !faces_to(a, p, b, q, gap) || !faces_to(b, q, a, p, gap)) {
      continue;
    }
    const gp_XYZ between = q.middle - p.middle;
    gp_XYZ aim = between;
    if (hulls_apart(a.poles(p), p.nu * p.nv, b.poles(q), q.nu * q.nv, wanted, aim) >= wanted) {
      continue;
    }
    if (std::max(p.cone, q.cone) <= NARROW) {
      const bool p_first = p.reach <= q.reach;
      Sheet &c = p_first ? a : b, &d = p_first ? b : a;
      const Piece &small = p_first ? p : q, &large = p_first ? q : p;
      double x = 0.5, y = 0.5, s = 0.5, t = 0.5, last = INF;
      // From one to the other and back, to where they are the nearest about here.
      for (int step = 0; step < STEPS; ++step) {
        const gp_XYZ from = c.local(small, x, y).at;
        height_over(d, large, from, s, t);
        s = std::clamp(s, 0.0, 1.0);
        t = std::clamp(t, 0.0, 1.0);
        const gp_XYZ to = d.local(large, s, t).at;
        const double here = (from - to).Modulus();
        if (here < gap - exact && c.holds(small, from, x, y) && d.holds(large, to, s, t)) {
          gap = here;
        }
        if (here > gap + 2.0 * small.reach || here > last - 0.1 * exact) {
          break;
        }
        last = here;
        height_over(c, small, to, x, y);
        x = std::clamp(x, 0.0, 1.0);
        y = std::clamp(y, 0.0, 1.0);
      }
      const Heights h = heights(c, small, d, large, exact);
      if (h.even && (h.lo >= gap - exact || h.hi <= exact - gap)) {
        continue;
      }
    }
    const double most = std::max({bend(p), bend(q)});
    const int first = blind(a, p, b, q, exact);
    const bool cut_p = first >= 0             ? first < 2
                       : most > 0.25 * exact ? bend(p) >= bend(q)
                                             : p.reach >= q.reach;
    std::array<double, 2> spread;
    for (const int k : {0, 1}) {
      const gp_XYZ& along = most > 0.25 * exact ? (cut_p ? p : q).axes[0] : aim;
      spread[k] = cut_p ? a.spread(p, along, k) : b.spread(q, along, k);
    }
    if (most <= 0.25 * exact) {
      for (const int k : {0, 1}) {
        const Piece& x = cut_p ? p : q;
        const Sheet& of = cut_p ? a : b;
        spread[k] = std::max(of.spread(x, x.axes[1], k), of.spread(x, x.axes[2], k));
      }
    }
    const int widest = first >= 0 ? first % 2 : spread[1] > spread[0] ? 1 : 0;
    if (first < 0 && spread[widest] <= 0.25 * exact) {
      continue;
    }
    if (cut_p) {
      const int half = a.halve(i, widest);
      open.add(half, j);
      open.add(half + 1, j);
    } else {
      const int half = b.halve(j, widest);
      open.add(i, half);
      open.add(i, half + 1);
    }
  }
  return true;
}

// Moves `x` to the place of the edge `e` nearest to `to`, on piece `p`, from a place near it.
void foot_on(const Sheet& e, const Piece& p, const gp_XYZ& to, double& x) {
  for (int step = 0; step < 3; ++step) {
    const Local l = e.local(p, x, 0.0);
    const double speed = l.du.SquareModulus();
    if (!(speed > 0.0)) {
      return;
    }
    const double way = (to - l.at).Dot(l.du) / speed;
    x = std::clamp(x + way, 0.0, 1.0);
    if (std::fabs(way) < 1e-4) {
      return;
    }
  }
}

// The same for the edge `e` of one body and an edge or a face `o` of the other: where the nearest places lie
// on the one, and on the other or within it.
bool edge_comes_near(Sheet& e, Sheet& o, double& gap, double exact, std::size_t& looks) {
  RootPairs open(e, o);
  while (open.next(gap - exact)) {
    const auto [i, j] = open.take();
    if (++looks > t_most_looks) {
      return false;
    }
    const Piece p = e.piece(i), q = o.piece(j);
    const double wanted = gap - exact;
    const gp_XYZ between = q.middle - p.middle;
    const double length = between.Modulus();
    if (length - p.reach - q.reach >= wanted || o.beside(j)) {
      continue;
    }
    // The line between the nearest places stands square on the edge, unless that ends there, and on the
    // face.
    if ((!e.ends(p) && !faces_to(e, p, o, q, gap)) ||
        (!(o.is_edge() && o.ends(q)) && !faces_to(o, q, e, p, gap))) {
      continue;
    }
    gp_XYZ aim = between;
    double met = 0.0;
    if (hulls_apart(e.poles(p), p.nu * p.nv, o.poles(q), q.nu * q.nv, wanted, aim, &met) >= wanted) {
      continue;
    }
    if (std::max(p.cone, q.cone) <= NARROW) {
      double x = 0.5, s = 0.5, t = 0.5, last = INF;
      for (int step = 0; step < STEPS; ++step) {
        const gp_XYZ from = e.local(p, x, 0.0).at;
        if (o.is_edge()) {
          foot_on(o, q, from, s);
        } else {
          height_over(o, q, from, s, t);
          s = std::clamp(s, 0.0, 1.0);
          t = std::clamp(t, 0.0, 1.0);
        }
        const gp_XYZ to = o.local(q, s, t).at;
        const double here = (from - to).Modulus();
        if (here < gap - exact && (o.is_edge() || o.holds(q, to, s, t))) {
          gap = here;
        }
        if (here > last - 0.1 * exact) {
          break;
        }
        last = here;
        foot_on(e, p, to, x);
      }
    }
    // Cut the one that is bent more: that is what its hull reaches out by. But where that does not explain
    // how near they are, the larger one, across the longer way: they may be told apart beside each other, or
    // the face may end between. So where it ends in a piece that is far larger than the other.
    const auto bend = [](const Piece& x) { return x.along[0].hi - x.along[0].lo; };
    const double bent = bend(p) + bend(q);
    const int first = blind(e, p, o, q, exact);
    std::array<double, 3> spread{};
    if (first >= 0) {
      spread[first < 2 ? 0 : first - 1] = INF;
    } else if (bent <= 0.25 * exact || met + bent < wanted || (q.side == 0 && q.reach > 2.0 * p.reach)) {
      if (p.reach + q.reach <= 0.5 * exact) {
        continue;
      }
      spread[0] = e.spread(p, p.axes[1], 0);
      for (const int k : {0, 1}) {
        spread[1 + k] = std::max(o.spread(q, q.axes[1], k), o.spread(q, q.axes[2], k));
      }
    } else if (bend(p) >= bend(q)) {
      spread[0] = 1.0;
    } else {
      spread[1] = o.spread(q, q.axes[0], 0);
      spread[2] = o.spread(q, q.axes[0], 1);
    }
    const auto widest = std::max_element(spread.begin(), spread.end()) - spread.begin();
    if (widest == 0) {
      const int half = e.halve(i, 0);
      open.add(half, j);
      open.add(half + 1, j);
    } else {
      const int half = o.halve(j, static_cast<int>(widest) - 1);
      open.add(i, half);
      open.add(i, half + 1);
    }
  }
  return true;
}

}  // namespace

struct Crosser::Faces {
  // A face as it stands, its geometry read once.
  struct Known {
    TopoDS_Shape shape;  // a face or an edge
    bool is_edge;
    bool flat = false, ruled = false;  // of a face; and a straight edge is both
    std::array<double, 6> box;
    Carrier on;

    explicit Known(const TopoDS_Shape& of)
        : shape(of), is_edge(of.ShapeType() == TopAbs_EDGE), on(of) {
      if (is_edge) {
        double from = 0.0, to = 0.0;
        const Handle(Geom_Curve) curve = BRep_Tool::Curve(TopoDS::Edge(shape), from, to);
        flat = ruled = !curve.IsNull() && GeomAdaptor_Curve(curve).GetType() == GeomAbs_Line;
      } else {
        const GeomAbs_SurfaceType type =
            BRepAdaptor_Surface(TopoDS::Face(shape), Standard_False).GetType();
        flat = type == GeomAbs_Plane;
        ruled = flat || type == GeomAbs_Cylinder || type == GeomAbs_Cone;
      }
      if (!(flat && !is_edge && box_of_edges()) && !sound_atom_box(shape, is_edge ? 1 : 2, box)) {
        box = read() != nullptr ? read()->box() : box_of_kernel();
      }
    }
    // Null: it is none that can be read (`rays.cpp`).
    Sheet* read() {
      if (!asked_) {
        asked_ = true;
        try {
          sheet_ = is_edge ? std::make_unique<Sheet>(TopoDS::Edge(shape))
                           : std::make_unique<Sheet>(TopoDS::Face(shape));
        } catch (const std::exception&) {
        } catch (const Standard_Failure&) {
        }
      }
      return sheet_.get();
    }

   private:
    bool asked_ = false;
    std::unique_ptr<Sheet> sheet_;

    // Of what cannot be read, wider by a hundredth: nobody can say how good it is.
    std::array<double, 6> box_of_kernel() const {
      Bnd_Box all;
      add_box(shape, all);
      if (all.IsVoid() || all.IsOpen()) {
        return {-INF, -INF, -INF, INF, INF, INF};
      }
      all.Enlarge(0.01 * std::sqrt(all.SquareExtent()));
      std::array<double, 6> out;
      all.Get(out[0], out[1], out[2], out[3], out[4], out[5]);
      return out;
    }

    // A flat face lies between its edges.
    bool box_of_edges() {
      box = {INF, INF, INF, -INF, -INF, -INF};
      for (TopExp_Explorer ex(shape, TopAbs_EDGE); ex.More(); ex.Next()) {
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
  // The faces of a shape, or its edges, the leftmost first.
  struct Body {
    std::vector<std::shared_ptr<Known>> parts;
    std::array<double, 6> box{INF, INF, INF, -INF, -INF, -INF};
    double widest = 0.0;  // of them, along x
  };
  NCollection_DataMap<TopoDS_Shape, std::shared_ptr<Known>, TopTools_ShapeMapHasher> known;
  using Bodies =
      NCollection_DataMap<TopoDS_Shape, std::shared_ptr<const Body>, TopTools_ShapeMapHasher>;
  Bodies faces, edges;

  // A plane cuts a plane, a cylinder and a cone in lines that run from edge to edge, the seam among
  // them. OCCT has them in closed form, and what meets an edge it finds. So is it with their nearest
  // points.
  static bool told(const Known& x, const Known& y) {
    return x.is_edge || y.is_edge ? x.flat && y.flat
                                  : (x.flat && y.ruled) || (x.ruled && y.flat);
  }

  // Whether the two faces of `edge` go on into each other there: what is nearest on it is nearest within
  // either of them.
  static bool smooth(const TopoDS_Edge& edge, const TopTools_ListOfShape& faces) {
    if (faces.IsEmpty() || faces.Extent() > 2) {
      return false;
    }
    // (At a seam both sides are the one face, which is drawn up to it twice: there and back.)
    const TopoDS_Face first = TopoDS::Face(faces.First()), last = TopoDS::Face(faces.Last());
    const bool seam = first.IsSame(last);
    if (seam && !BRep_Tool::IsClosed(edge, first)) {
      return false;
    }
    const std::array<std::pair<TopoDS_Shape, TopoDS_Face>, 2> sides{
        {{edge.Oriented(TopAbs_FORWARD), first},
         {edge.Oriented(seam ? TopAbs_REVERSED : TopAbs_FORWARD), last}}};
    // (Where they meet at this angle, rad, a place beside the edge is not even 1e-5 of the way further.)
    constexpr double FLAT = 3e-3;
    constexpr int N = 6;
    std::array<std::array<gp_XYZ, N + 1>, 2> normals;
    for (const int side : {0, 1}) {
      const BRepAdaptor_Curve2d line(TopoDS::Edge(sides[side].first), sides[side].second);
      const BRepAdaptor_Surface surface(sides[side].second, Standard_False);
      for (int k = 0; k <= N; ++k) {
        const gp_Pnt2d at = line.Value(line.FirstParameter() +
                                       (line.LastParameter() - line.FirstParameter()) * k / N);
        gp_Pnt p;
        gp_Vec du, dv;
        surface.D1(at.X(), at.Y(), p, du, dv);
        const gp_Vec normal = du.Crossed(dv);
        if (!(normal.Magnitude() > 0.0)) {
          return false;
        }
        normals[side][k] = normal.XYZ() / normal.Magnitude();
      }
    }
    for (int k = 0; k <= N; ++k) {
      if (normals[0][k].Crossed(normals[1][k]).Modulus() > FLAT) {
        return false;
      }
    }
    return true;
  }

  // The faces of `s`, or those of its edges at which it can be nearest to something.
  std::shared_ptr<const Body> of(const TopoDS_Shape& s, bool of_edges) {
    Bodies& bodies = of_edges ? edges : faces;
    if (const std::shared_ptr<const Body>* body = bodies.Seek(s)) {
      return *body;
    }
    TopTools_IndexedMapOfShape parts;
    if (of_edges) {
      TopTools_IndexedDataMapOfShapeListOfShape sides;
      TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, sides);
      for (int k = 1; k <= sides.Extent(); ++k) {
        const TopoDS_Edge& edge = TopoDS::Edge(sides.FindKey(k));
        if (!BRep_Tool::Degenerated(edge) && !smooth(edge, sides(k))) {
          parts.Add(edge);
        }
      }
    } else {
      TopExp::MapShapes(s, TopAbs_FACE, parts);
    }
    auto body = std::make_shared<Body>();
    for (int k = 1; k <= parts.Extent(); ++k) {
      if (!known.IsBound(parts(k))) {
        known.Bind(parts(k), std::make_shared<Known>(parts(k)));
      }
      const std::shared_ptr<Known>& part = body->parts.emplace_back(known.Find(parts(k)));
      for (int c = 0; c < 3; ++c) {
        body->box[c] = std::min(body->box[c], part->box[c]);
        body->box[c + 3] = std::max(body->box[c + 3], part->box[c + 3]);
      }
      body->widest = std::max(body->widest, part->box[3] - part->box[0]);
    }
    std::stable_sort(body->parts.begin(), body->parts.end(),
                     [](const auto& x, const auto& y) { return x->box[0] < y->box[0]; });
    bodies.Bind(s, body);
    return body;
  }

  // The pairs of a part of `as` and one of `bs` whose boxes come within `gap`, but for those the kernel
  // can be told by, and how near the boxes are. `nearest_first` sorts them. False: there are more than may
  // be looked at (`t_most_looks`), and only so many of them are listed.
  struct Pair {
    Known *x, *y;
    double far;
  };
  static bool add_near(const Body& as, const Body& bs, double gap, std::vector<Pair>& out) {
    if (as.parts.empty() || bs.parts.empty() || box_distance(as.box, bs.box) > gap) {
      return true;
    }
    for (const std::shared_ptr<Known>& x : as.parts) {
      if (box_distance(x->box, bs.box) > gap) {
        continue;
      }
      auto at = std::lower_bound(bs.parts.begin(), bs.parts.end(), x->box[0] - gap - bs.widest,
                                 [](const auto& y, double from) { return y->box[0] < from; });
      for (; at != bs.parts.end() && (*at)->box[0] <= x->box[3] + gap; ++at) {
        const double far = told(*x, **at) ? INF : box_distance(x->box, (*at)->box);
        if (far <= gap) {
          if (out.size() >= t_most_looks) {
            return false;
          }
          out.push_back({x.get(), at->get(), far});
        }
      }
    }
    return true;
  }
  static void nearest_first(std::vector<Pair>& pairs) {
    std::stable_sort(pairs.begin(), pairs.end(),
                     [](const Pair& x, const Pair& y) { return x.far < y.far; });
  }
};

void set_most_looks(std::size_t most) { t_most_looks = most > 0 ? most : MOST_LOOKS; }

Crosser::Crosser() : faces_(std::make_unique<Faces>()) {}

Crosser::~Crosser() = default;

Crossings Crosser::between(const TopoDS_Shape& a, const TopoDS_Shape& b, bool first) {
  Crossings out;
  std::size_t looks = 0;
  std::vector<Faces::Pair> pairs;
  out.complete = Faces::add_near(*faces_->of(a, false), *faces_->of(b, false), 0.0, pairs);
  Faces::nearest_first(pairs);
  for (const Faces::Pair& pair : pairs) {
    ++out.pairs;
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
  const std::optional<double> near = nearer(a, b, gap, EXACT, t_most_looks);
  if (!near || !(*near < gap)) {
    return near;
  }
  const std::optional<double> closer =
      nearer(a, b, *near, CLOSEST, std::min(FEW_LOOKS, t_most_looks));
  return closer ? closer : near;
}

std::optional<double> Crosser::nearer(const TopoDS_Shape& a, const TopoDS_Shape& b, double gap,
                                      double exact, std::size_t most) {
  std::size_t looks = t_most_looks - most;
  std::vector<Faces::Pair> pairs;
  for (const bool edges_of_a : {false, true}) {
    for (const bool edges_of_b : {false, true}) {
      // (Of one face alone its edges are none of its own.)
      if (!(edges_of_a && a.ShapeType() == TopAbs_FACE) && !(edges_of_b && b.ShapeType() == TopAbs_FACE)) {
        if (!Faces::add_near(*faces_->of(a, edges_of_a), *faces_->of(b, edges_of_b), gap - exact,
                             pairs)) {
          return std::nullopt;
        }
      }
    }
  }
  Faces::nearest_first(pairs);
  for (const Faces::Pair& pair : pairs) {
    if (pair.far >= gap - exact) {
      break;  // (a nearer place was found)
    }
    // Two that run beside each other are as near everywhere: no piece of them could be left out. And a
    // circle in the plane of a face crosses its border, or is nearest to that (both are pairs of edges), or
    // lies in it with its ends, which the kernel tells.
    if (Carrier::apart(pair.x->on, pair.x->box, pair.y->on, pair.y->box) >= gap - exact ||
        Carrier::in_one_plane(pair.x->on, pair.y->on)) {
      continue;
    }
    Sheet *x = pair.x->read(), *y = pair.y->read();
    if (x == nullptr || y == nullptr ||
        !(pair.x->is_edge   ? edge_comes_near(*x, *y, gap, exact, looks)
          : pair.y->is_edge ? edge_comes_near(*y, *x, gap, exact, looks)
                            : come_near(*x, *y, gap, exact, looks))) {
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
  const double exact = std::clamp(0.1 * gap, FINEST, EXACT);
  const std::optional<double> near = nearer(a, b, gap + exact, exact, t_most_looks);
  return !near || *near <= gap;
}

}  // namespace datum_occt
