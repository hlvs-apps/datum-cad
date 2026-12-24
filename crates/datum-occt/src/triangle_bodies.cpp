// What the kernel says about a body made from triangles, held against a measurement without a boolean.
//
// An STL and a tessellated STEP describe a round part by many small plane faces. Where two such bodies
// lie nearly in one place, their faces cross at small angles in many short lines, and the kernel's
// booleans lose them: two balls of triangles 0.0006 mm apart share 513 mm^3, and their common is empty.
// The nearest points of two bodies miss the place where a round face comes through the middle of a
// triangle: no edge is near.
//
// The volume that two bodies share can be summed up over their triangles without a boolean
// (overlap.cpp), and that is at its best where one of them is made of triangles. So where the kernel is
// asked about such a body, its answer has to be what is measured, within the error of the measurement.
// Where it is not, nobody knows, and that is the answer: never the smaller number.
//
// A body is known by its faces, not by where it comes from: it may have been cut since, or read back
// from the geometry cache. So a gear, whose flanks are as many plane faces, is looked at too.

#include "src/triangle_bodies.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <utility>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <NCollection_DataMap.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Dir.hxx>

#include "src/overlap.h"

namespace datum_occt {
namespace {

// Two plane faces that meet at less than this angle (rad) stand for one round face: programs turn
// by up to 30 degrees from one triangle to the next. A flat wall in several faces is none.
constexpr double SHALLOW = 0.6, FLAT = 1e-4;
// So many such edges make a body round. (A box with a few walls that lean a little has less.)
constexpr int ROUND = 8;

// So little (mm^3) is nothing in a volume.
constexpr double LEAST = 1e-4;

constexpr double INF = std::numeric_limits<double>::infinity();

// The bodies' surfaces, kept from one question to the next: a part is held against each of the parts
// around it, and at each step of a motion.
Skins& skins() {
  static Skins* const kept = new Skins();  // (never freed: threads may still run at the end)
  return *kept;
}

using Pairs = std::vector<std::pair<TopoDS_Shape, TopoDS_Shape>>;

// Each body of `a` with each of `b` whose boxes meet, or with `triangles` those where one is made of
// triangles.
Pairs pairs_of(const TopoDS_Shape& a, const TopoDS_Shape& b, bool triangles) {
  struct Body {
    TopoDS_Shape shape;
    Bnd_Box box;
    std::optional<bool> triangles;
    bool made_of_them() {
      if (!triangles) {
        triangles = of_triangles(shape);
      }
      return *triangles;
    }
  };
  const auto bodies = [](const TopoDS_Shape& s) {
    std::vector<Body> out;
    for (const TopoDS_Shape& body : bodies_of(s)) {
      out.push_back({body, Bnd_Box(), std::nullopt});
      BRepBndLib::Add(body, out.back().box);
    }
    return out;
  };
  std::vector<Body> as = bodies(a), bs = bodies(b);
  Pairs out;
  for (Body& x : as) {
    for (Body& y : bs) {
      if (!x.box.IsOut(y.box) && (!triangles || x.made_of_them() || y.made_of_them())) {
        out.emplace_back(x.shape, y.shape);
      }
    }
  }
  return out;
}

// The directions a measurement can take. One of them may be off by more than it says, where a curved
// face comes near and stands steep to it: only what all of them contradict is wrong.
constexpr Along ALL[] = {Along::First, Along::Second, Along::Third};

// What the bodies of `pairs` share, summed up, and how far that may be off (infinite: it cannot be
// measured). An open surface holds nothing, and shares nothing.
Integral shared_by(const Pairs& pairs, Along along) {
  Integral sum;
  for (const auto& [x, y] : pairs) {
    const Overlap seen(x, y, skins(), along);
    if (seen.open()) {
      continue;
    }
    sum.value += seen.measured().value;
    sum.error += seen.told() ? seen.measured().error + LEAST : INF;
  }
  return sum;
}

// The volume the faces of `s` bound; with an infinite error where that cannot be measured.
Integral volume_of(const TopoDS_Shape& s) {
  try {
    return volume_integral(s);
  } catch (...) {
    return {0.0, INF};
  }
}

std::string number(double x) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.6g", x);
  return buf;
}

std::string measured(const Integral& seen) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.2g", seen.error);
  return number(seen.value) + " mm^3, give or take " + buf;
}

constexpr const char* REMEDY =
    "One of them is made of triangles (an STL, or a STEP file that holds triangles only) or of plane "
    "faces as small, and the kernel's booleans lose parts of such a body: where it comes from a file, "
    "bring it as a STEP file with surfaces";

constexpr const char* NOT_KNOWN =
    "one of the two is made of triangles, where the kernel's answer has to be checked, and what they "
    "share cannot be measured on their faces either";

}  // namespace

bool of_triangles(const TopoDS_Shape& body) {
  // The outward direction of the first face at each edge.
  NCollection_DataMap<TopoDS_Shape, gp_Dir, TopTools_ShapeMapHasher> first;
  bool all = true;
  int faces = 0, shallow = 0;
  for (TopExp_Explorer ex(body, TopAbs_FACE); ex.More(); ex.Next(), ++faces) {
    const TopoDS_Face& face = TopoDS::Face(ex.Current());
    const BRepAdaptor_Surface surface(face, Standard_False);
    if (surface.GetType() != GeomAbs_Plane) {
      all = false;
      continue;
    }
    const gp_Ax3 plane = surface.Plane().Position();
    gp_Dir out = plane.XDirection().Crossed(plane.YDirection());
    if (face.Orientation() == TopAbs_REVERSED) {
      out.Reverse();
    }
    int edges = 0;
    for (TopExp_Explorer edge(face, TopAbs_EDGE); edge.More(); edge.Next(), ++edges) {
      if (BRep_Tool::Degenerated(TopoDS::Edge(edge.Current())) ||
          BRepAdaptor_Curve(TopoDS::Edge(edge.Current())).GetType() != GeomAbs_Line) {
        all = false;
        continue;
      }
      if (const gp_Dir* other = first.Seek(edge.Current())) {
        const double angle = other->Angle(out);
        shallow += angle > FLAT && angle < SHALLOW ? 1 : 0;
      } else {
        first.Bind(edge.Current(), out);
      }
    }
    if (shallow >= ROUND) {
      return true;
    }
    all = all && edges == 3;
  }
  return all && faces > 0;
}

bool TriangleCheck::allows(double volume) {
  if (!pairs_) {
    pairs_ = pairs_of(a_, b_, /*triangles=*/true);
  }
  if (pairs_->empty()) {
    return true;
  }
  for (std::size_t k = 0; k < std::size(ALL); ++k) {
    if (k == seen_.size()) {
      seen_.push_back(shared_by(*pairs_, ALL[k]));
    }
    if (std::isfinite(seen_[k].error) && std::fabs(volume - seen_[k].value) <= seen_[k].error) {
      return true;
    }
  }
  return false;
}

bool TriangleCheck::unknown() const {
  return !seen_.empty() && std::none_of(seen_.begin(), seen_.end(), [](const Integral& seen) {
    return std::isfinite(seen.error);
  });
}

std::string TriangleCheck::why(double volume) const {
  const auto known = std::find_if(seen_.begin(), seen_.end(), [](const Integral& seen) {
    return std::isfinite(seen.error);
  });
  if (known == seen_.end()) {
    return NOT_KNOWN;
  }
  return "the kernel finds " + number(volume) + " mm^3 that the two share, and their faces enclose " +
         measured(*known) + ". " + REMEDY;
}

void require_apart(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  TriangleCheck check(a, b);
  if (!check.allows(0.0)) {
    throw std::runtime_error(check.why(0.0));
  }
}

void require_shared(Makes makes, const char* name, const std::vector<TopoDS_Shape>& operands,
                    const TopoDS_Shape& result) {
  const bool any = std::any_of(operands.begin(), operands.end(), [](const TopoDS_Shape& s) {
    const std::vector<TopoDS_Shape> all = bodies_of(s);
    return std::any_of(all.begin(), all.end(), of_triangles);
  });
  if (!any) {
    return;
  }
  const Integral volume = volume_of(result);
  double whole = 0.0, first = 0.0, off = volume.error;
  for (std::size_t k = 0; k < operands.size(); ++k) {
    const Integral own = volume_of(operands[k]);
    if (!(own.value > 0.0) || !std::isfinite(own.error)) {
      return;  // inside out, or open: it holds nothing that could be compared
    }
    first = k == 0 ? own.value : first;
    whole += own.value;
    off += own.error;
    // Bodies in one operand that overlap count twice: the kernel does not take those.
    const std::vector<TopoDS_Shape> bodies = bodies_of(operands[k]);
    for (std::size_t i = 0; i < bodies.size(); ++i) {
      for (std::size_t j = i + 1; j < bodies.size(); ++j) {
        const Integral twice =
            shared_by(pairs_of(bodies[i], bodies[j], /*triangles=*/false), Along::First);
        if (twice.value > twice.error) {
          return;
        }
      }
    }
  }
  off += 1e-6 * whole;
  std::vector<std::vector<Pairs>> pairs(operands.size());  // of operand j with each before it
  for (std::size_t j = 1; j < operands.size(); ++j) {
    for (std::size_t i = 0; i < (makes == Makes::Difference ? 1 : j); ++i) {
      pairs[j].push_back(pairs_of(operands[i], operands[j], /*triangles=*/false));
    }
  }
  std::string wrong = std::string("the result could not be checked: ") + NOT_KNOWN;
  for (const Along along : ALL) {
    // What each operand shares with those before it is no less than with one of them, and no more
    // than with each. (Of two operands that is one number.)
    double least = 0.0, most = 0.0, fewest = INF, error = off;
    for (const std::vector<Pairs>& before : pairs) {
      double with_one = 0.0;
      for (const Pairs& both : before) {
        const Integral shared = shared_by(both, along);
        with_one = std::max(with_one, shared.value);
        most += shared.value;
        fewest = std::min(fewest, shared.value);
        error += shared.error;
      }
      least = makes == Makes::Difference ? std::max(least, with_one) : least + with_one;
    }
    if (!std::isfinite(error)) {
      continue;
    }
    const double low = makes == Makes::Difference     ? first - most
                       : makes == Makes::Union        ? whole - most
                       : operands.size() == 2         ? fewest
                                                      : 0.0;
    const double high = makes == Makes::Difference ? first - least
                        : makes == Makes::Union    ? whole - least
                                                   : fewest;
    if (volume.value >= low - error && volume.value <= high + error) {
      return;
    }
    wrong = "the geometry kernel returned a wrong solid: its volume is " + number(volume.value) +
            " mm^3, and with what the operands share it has to be " +
            (operands.size() > 2 ? number(low) + " to " : std::string()) + measured({high, error}) +
            ". " + REMEDY;
  }
  throw std::runtime_error(std::string("E0417: ") + name + ": " + wrong);
}

}  // namespace datum_occt
