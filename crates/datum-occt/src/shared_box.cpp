// A box that holds what two bodies without a curved face share.
//
// The volume of a part is the sum of its solids less what they share, and where three of them meet
// what all three share is counted back. The boxes of the shared volumes bound that: three bars that
// overlap only in pairs share nothing at all three, and their boxes say so when they are tight.
//
// What two such bodies share has flat faces. Its outermost point along an axis is one of its corners:
// a corner of the one body inside the other, or a point where a triangle of the one meets a triangle
// of the other. So the box is that of all those points. Taking in too many of them only makes it
// larger, and it may be: a corner counts as inside when one of three directions says so.

#include "src/overlap.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>
#include <vector>

#include <TopoDS_Shape.hxx>
#include <gp_Trsf.hxx>

#include "src/skin.h"

namespace datum_occt {
namespace {

// So many pairs of triangles, or of a corner and a triangle, are looked at at most (some tenths of a
// second).
constexpr std::size_t MOST_PAIRS = 20000000;

struct Facet {
  std::array<gp_XYZ, 3> at;
  gp_XYZ normal;  // outward, of length 1
  double off;     // how far the body may be from it
  std::array<double, 6> box;
};

using Box = std::array<double, 6>;

constexpr Box NOTHING{HUGE_VAL, HUGE_VAL, HUGE_VAL, -HUGE_VAL, -HUGE_VAL, -HUGE_VAL};

void add(Box& box, const gp_XYZ& p, double off) {
  for (int k = 0; k < 3; ++k) {
    box[k] = std::min(box[k], p.Coord(k + 1) - off);
    box[k + 3] = std::max(box[k + 3], p.Coord(k + 1) + off);
  }
}

bool meet(const Box& a, const Box& b) {
  for (int k = 0; k < 3; ++k) {
    if (a[k] > b[k + 3] || b[k] > a[k + 3]) {
      return false;
    }
  }
  return true;
}

bool holds(const Box& box, const gp_XYZ& p) {
  for (int k = 0; k < 3; ++k) {
    if (p.Coord(k + 1) < box[k] || p.Coord(k + 1) > box[k + 3]) {
      return false;
    }
  }
  return true;
}

std::vector<Facet> facets(const TopoDS_Shape& body, const Skin& skin) {
  const gp_Trsf stand = body.Location().Transformation();
  std::vector<Facet> out;
  for (const Patch& p : skin.patches) {
    Facet f;
    f.at = p.at;
    for (gp_XYZ& x : f.at) {
      stand.Transforms(x);
    }
    f.normal = (f.at[1] - f.at[0]).Crossed(f.at[2] - f.at[0]);
    f.normal /= f.normal.Modulus();
    f.off = p.rest;
    f.box = NOTHING;
    for (const gp_XYZ& x : f.at) {
      add(f.box, x, f.off);
    }
    out.push_back(f);
  }
  return out;
}

// Adds the points of `a` that lie within `near` of `b`.
void add_meeting(const Facet& a, const Facet& b, double near, Box& box) {
  std::vector<gp_XYZ> piece(a.at.begin(), a.at.end());
  // Keeps what lies where n * x <= c.
  const auto cut = [&](const gp_XYZ& n, double c) {
    std::vector<gp_XYZ> kept;
    for (std::size_t k = 0; k < piece.size(); ++k) {
      const gp_XYZ &x = piece[k], &y = piece[(k + 1) % piece.size()];
      const double dx = n.Dot(x) - c, dy = n.Dot(y) - c;
      if (dx <= 0.0) {
        kept.push_back(x);
      }
      if ((dx < 0.0 && dy > 0.0) || (dx > 0.0 && dy < 0.0)) {
        kept.push_back(x + (y - x) * (dx / (dx - dy)));
      }
    }
    piece = std::move(kept);
  };
  const double height = b.normal.Dot(b.at[0]);
  cut(b.normal, height + near);
  cut(b.normal * -1.0, near - height);
  for (int k = 0; k < 3; ++k) {
    const gp_XYZ out = (b.at[(k + 1) % 3] - b.at[k]).Crossed(b.normal);
    const double length = out.Modulus();
    if (length > 0.0) {
      cut(out / length, out.Dot(b.at[k]) / length + near);
    }
  }
  for (const gp_XYZ& x : piece) {
    add(box, x, near);
  }
}

// Which bodies a point may lie in: how many facets lie above it, those that face up less those that face
// down, seen along three ways. The facets are sorted into the cells of a grid across each way, one that is
// no finer than that they fill `most_places` of it: a long triangle at an angle lies in many cells of its
// own box.
class Inside {
 public:
  explicit Inside(const std::vector<Facet>& skin) : skin_(skin) {
    static const std::array<gp_XYZ, 3> WAYS{gp_XYZ(0.8816, 0.2763, 0.3819),
                                            gp_XYZ(-0.3178, 0.9238, 0.2135),
                                            gp_XYZ(0.2459, -0.4142, 0.8763)};
    for (std::size_t w = 0; w < WAYS.size(); ++w) {
      View& view = views_[w];
      view.way = WAYS[w];
      view.along[0] = view.way.Crossed(gp_XYZ(0.0, 0.0, 1.0));
      view.along[0].Normalize();
      view.along[1] = view.way.Crossed(view.along[0]);
      view.along[1].Normalize();
      const auto reach = [&](const Facet& f, int c) {
        const auto [lo, hi] = std::minmax({f.at[0].Dot(view.along[c]), f.at[1].Dot(view.along[c]),
                                           f.at[2].Dot(view.along[c])});
        return std::pair<double, double>(lo, hi);
      };
      std::array<double, 2> most{-HUGE_VAL, -HUGE_VAL};
      for (const Facet& f : skin) {
        for (const int c : {0, 1}) {
          const auto [lo, hi] = reach(f, c);
          view.least[c] = std::min(view.least[c], lo);
          most[c] = std::max(most[c], hi);
        }
      }
      // The first and last cells that a facet's box reaches into, along either axis.
      const auto cells_of = [&](const Facet& f) {
        const auto [u0, u1] = reach(f, 0);
        const auto [v0, v1] = reach(f, 1);
        return std::array<int, 4>{view.cell(u0, 0), view.cell(u1, 0), view.cell(v0, 1), view.cell(v1, 1)};
      };
      const std::size_t most_places = 4000000 + 4 * skin.size();
      std::size_t places = 0;
      view.n = std::clamp(static_cast<int>(std::sqrt(static_cast<double>(skin.size()))), 1, 256);
      for (;; view.n /= 2) {
        for (const int c : {0, 1}) {
          view.size[c] = std::max((most[c] - view.least[c]) / view.n, 1e-9);
        }
        places = 0;
        for (const Facet& f : skin) {
          const auto [x0, x1, y0, y1] = cells_of(f);
          places += static_cast<std::size_t>(x1 - x0 + 1) * static_cast<std::size_t>(y1 - y0 + 1);
        }
        if (places <= most_places || view.n == 1) {
          break;
        }
      }
      view.cells.resize(static_cast<std::size_t>(view.n) * view.n);
      for (std::size_t k = 0; k < skin.size(); ++k) {
        const auto [x0, x1, y0, y1] = cells_of(skin[k]);
        for (int x = x0; x <= x1; ++x) {
          for (int y = y0; y <= y1; ++y) {
            view.cells[static_cast<std::size_t>(x) * view.n + y].push_back(static_cast<int>(k));
          }
        }
      }
    }
  }

  // Whether `p` may lie in it. `looks` grows by what that takes.
  bool may_hold(const gp_XYZ& p, std::size_t& looks) const {
    return std::any_of(views_.begin(), views_.end(), [&](const View& view) {
      const std::vector<int>& cell =
          view.cells[static_cast<std::size_t>(view.cell(p.Dot(view.along[0]), 0)) * view.n +
                     view.cell(p.Dot(view.along[1]), 1)];
      looks += cell.size();
      int in = 0;
      for (const int k : cell) {
        const Facet& f = skin_[static_cast<std::size_t>(k)];
        const double toward = f.normal.Dot(view.way);
        if (toward == 0.0 || f.normal.Dot(f.at[0] - p) / toward <= 0.0) {
          continue;
        }
        const auto side = [&](int e) {
          return (f.at[e] - p).Crossed(f.at[(e + 1) % 3] - p).Dot(view.way) *
                 (toward > 0.0 ? 1.0 : -1.0);
        };
        if (side(0) >= 0.0 && side(1) >= 0.0 && side(2) >= 0.0) {
          in += toward > 0.0 ? 1 : -1;
        }
      }
      return in != 0;
    });
  }

 private:
  struct View {
    gp_XYZ way;
    std::array<gp_XYZ, 2> along;
    std::array<double, 2> least{HUGE_VAL, HUGE_VAL}, size{};
    int n = 1;
    std::vector<std::vector<int>> cells;

    int cell(double x, int c) const {
      return static_cast<int>(std::clamp((x - least[c]) / size[c], 0.0, n - 1.0));
    }
  };
  const std::vector<Facet>& skin_;
  std::array<View, 3> views_;
};

}  // namespace

std::optional<std::array<double, 6>> shared_box(const TopoDS_Shape& a, const TopoDS_Shape& b,
                                                Skins& skins) {
  std::vector<Facet> as = facets(a, *skins.of(a)), bs = facets(b, *skins.of(b));
  Box all_a = NOTHING, all_b = NOTHING, out = NOTHING;
  const auto whole = [](const std::vector<Facet>& of, Box& all) {
    for (const Facet& f : of) {
      for (int k = 0; k < 3; ++k) {
        all[k] = std::min(all[k], f.box[k]);
        all[k + 3] = std::max(all[k + 3], f.box[k + 3]);
      }
    }
  };
  whole(as, all_a);
  whole(bs, all_b);
  const auto keep_near = [](std::vector<Facet> of, const Box& other) {
    of.erase(std::remove_if(of.begin(), of.end(),
                            [&](const Facet& f) { return !meet(f.box, other); }),
             of.end());
    std::sort(of.begin(), of.end(),
              [](const Facet& x, const Facet& y) { return x.box[0] < y.box[0]; });
    return of;
  };
  const std::vector<Facet> near_a = keep_near(as, all_b), near_b = keep_near(bs, all_a);
  std::size_t looks = 0, from = 0;
  double widest = 0.0;
  for (const Facet& f : near_b) {
    widest = std::max(widest, f.box[3] - f.box[0]);
  }
  for (const Facet& f : near_a) {
    while (from < near_b.size() && near_b[from].box[0] < f.box[0] - widest) {
      ++from;
    }
    for (std::size_t j = from; j < near_b.size() && near_b[j].box[0] <= f.box[3]; ++j) {
      if (++looks > MOST_PAIRS) {
        return std::nullopt;
      }
      if (meet(f.box, near_b[j].box)) {
        add_meeting(f, near_b[j], f.off + near_b[j].off + 1e-6, out);
      }
    }
  }
  // False when that would take too long.
  const auto add_corners = [&](const std::vector<Facet>& of, const std::vector<Facet>& in,
                               const Box& all) {
    std::optional<Inside> inside;
    for (const Facet& f : of) {
      for (const gp_XYZ& x : f.at) {
        if (!holds(all, x) || holds(out, x)) {
          continue;
        }
        if (!inside) {
          inside.emplace(in);
        }
        if (inside->may_hold(x, looks)) {
          add(out, x, f.off);
        }
        if (looks > MOST_PAIRS) {
          return false;
        }
      }
    }
    return true;
  };
  if (!add_corners(near_a, bs, all_b) || !add_corners(near_b, as, all_a)) {
    return std::nullopt;
  }
  if (!(out[0] <= out[3])) {
    return std::nullopt;
  }
  return out;
}

}  // namespace datum_occt
