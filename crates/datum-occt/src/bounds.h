// Boxes that are proven to hold a vertex, an edge, a face, or a piece of one (see bounds.cpp).
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

#include <Bnd_Box.hxx>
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

// The same for a face, with a box that is hardly larger than it has to be to hold the surface over the
// parameters of the face.
bool tight_face_box(const TopoDS_Shape& face, BoxEnds& r);

// The distance between two boxes (0 when they meet).
double box_distance(const BoxEnds& a, const BoxEnds& b);

// Whether the box `a` comes within `eps` of the box `b`, axis by axis (a necessary condition of
// `box_distance(a, b) <= eps`).
bool boxes_near(const BoxEnds& a, const BoxEnds& b, double eps);

// The size of a box: the length of its diagonal.
double diagonal(const BoxEnds& b);

// A vertex, edge or face, halved into pieces where somebody asks, each with its proven box. An atom
// without a proven bound has no piece.
class Pieces {
 public:
  Pieces(const TopoDS_Shape& atom, int kind);

  // Whether `a` and `b` are more than `gap` apart, proven on the boxes of their pieces with no more than
  // `most` looks at a pair of them (`looks` receives how many). `false` says nothing.
  static bool apart(Pieces& a, Pieces& b, double gap, int most, int& looks);

  // Into `r` a box that holds the atom and is too large by no more than 0.01 % of its size (or 0.001 mm) on
  // any side, if no more than `most` cuts show it: else the best one found. `false` for an atom without a
  // proven bound.
  bool tight(int most, BoxEnds& r);

  // TESTS: how far (mm) samples of the atom lie outside the box of their piece: of the whole, and of
  // all it is halved into until there are `most` pieces. Infinite for an atom without pieces.
  double outside(int most);

 private:
  struct Piece {
    BoxEnds box;
    std::array<double, 2> lo{0.0, 0.0}, hi{0.0, 0.0};  // its parameters
    int half = -1;  // its halves are `half` and `half + 1`; -1: not halved yet, -2: cannot be
  };

  int dim_ = 0;    // how many parameters it has
  int only_ = -1;  // the one along which it is halved, if only one
  GeomAdaptor_Curve curve_;
  GeomAdaptor_Surface surface_;
  std::array<std::vector<double>, 2> knots_;  // between two of them the geometry is ONE polynomial
  std::vector<Piece> pieces_;  // the first is the whole

  bool read(const TopoDS_Shape& atom, int kind, Piece& whole);
  void read_knots();
  bool bound(Piece& p) const;
  void add_places(const Piece& p, Bnd_Box& out) const;
  bool halve(int i);
};

// Spares the kernel the pairs of one query (a boolean, a separation) that are proven apart on their
// pieces. That pays for a small shape in the box of a LONG free-form one: whatever stands on the floor
// of a curved track lies in the box around it, and the kernel follows each small face along the whole
// floor. So a pair is looked at only where the longer of the two is free-form.
//
// Where it finds nothing it costs next to nothing. A look takes 1 to 3 us and the kernel 0.4 ms or more
// for such a pair (between two faces several ms), so of n pairs that it leaves to the kernel it takes no
// more than 64 + 4 n looks: some 2 % of their time. A pair it spares the kernel takes 128 looks at most
// (512 between two faces), and what is left of them may be used for others.
class LongShapes {
 public:
  struct Atom {
    int id;  // that the caller knows it by
    const TopoDS_Shape& shape;
    int kind;     // 0 vertex, 1 edge, 2 face
    double size;  // of the box around it
  };

  // With `tolerances` every shape is as thick as the largest tolerance of it, its edges and corners.
  explicit LongShapes(bool tolerances) : tolerances_(tolerances) {}

  // Whether the two are proven to be more than `gap` apart. `false` says nothing.
  bool apart(const Atom& a, const Atom& b, double gap);

 private:
  struct Known {
    bool free_form = false;
    std::optional<Pieces> pieces;
    double tolerance = 0.0;
  };

  bool tolerances_;
  std::map<int, Known> known_;
  int left_ = 64;  // looks

  Known& known(const Atom& x);
  Known& cut(const Atom& x);  // with its pieces
};

// TESTS: how many looks at pairs of pieces were taken on this thread.
std::uint64_t piece_looks();

}  // namespace datum_occt
