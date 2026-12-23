// Boxes that are proven to hold a vertex, an edge, a face, or a piece of one (see bounds.cpp).
#pragma once

#include <array>
#include <vector>

#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <TopoDS_Shape.hxx>

namespace datum_occt {

// Whether `x`, a face or an edge, is none that OCCT intersects in closed form: a spline, or swept or
// turned from one.
bool free_form(const TopoDS_Shape& x);

using BoxEnds = std::array<double, 6>;  // xmin, ymin, zmin, xmax, ymax, zmax

// The proven box of `x` (`kind` 0 vertex, 1 edge, 2 face) grown by its tolerance, into `r`; `false`
// when its geometry has no proven bound.
bool sound_atom_box(const TopoDS_Shape& x, int kind, BoxEnds& r);

// The distance between two boxes (0 when they meet).
double box_distance(const BoxEnds& a, const BoxEnds& b);

// Whether the box `a` comes within `eps` of the box `b`, axis by axis (a necessary condition of
// `box_distance(a, b) <= eps`).
bool boxes_near(const BoxEnds& a, const BoxEnds& b, double eps);

// A vertex, edge or face, halved into pieces where somebody asks: each with its proven box, grown
// by `grown`. An atom without a proven bound has no piece.
class Pieces {
 public:
  Pieces(const TopoDS_Shape& atom, int kind, double grown);

  // Whether `a` and `b` are more than `gap` apart, proven on their boxes. `false` says nothing: they
  // may be nearer, or too near each other over too long a way to be told apart cheaply.
  static bool apart(Pieces& a, Pieces& b, double gap);

  // The box of the whole atom; null without one.
  const BoxEnds* box() const { return pieces_.empty() ? nullptr : &pieces_.front().box; }

 private:
  struct Piece {
    BoxEnds box;
    std::array<double, 2> lo{0.0, 0.0}, hi{0.0, 0.0};  // its parameters
    int half = -1;  // its halves are `half` and `half + 1`; -1: not halved yet, -2: cannot be
  };

  int dim_ = 0;  // how many parameters it has
  double grown_;
  GeomAdaptor_Curve curve_;
  GeomAdaptor_Surface surface_;
  std::array<std::vector<double>, 2> knots_;  // between two of them the geometry is ONE polynomial
  std::vector<Piece> pieces_;

  bool read(const TopoDS_Shape& atom, int kind, Piece& whole);
  void read_knots();
  bool bound(Piece& p) const;
  bool halve(int i);
  double size(int i) const;
};

}  // namespace datum_occt
