// A face or an edge cut into pieces, each a Bezier patch or curve in the hull of its poles, for the
// searches of crossings.cpp.
#pragma once

#include <array>
#include <cstddef>
#include <limits>
#include <memory>
#include <vector>

#include <BRepAdaptor_Curve2d.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Ax3.hxx>
#include <gp_XY.hxx>
#include <gp_XYZ.hxx>

#include "src/chords.h"
#include "src/rays.h"

namespace datum_occt::sheet {

constexpr double INF = std::numeric_limits<double>::infinity();

// Two faces that pass through each other by less than this (mm) only touch: either may be off by as
// much (`BOOLEAN_SIDE_TOL`).
constexpr double TOUCH = 1e-3;

struct Range {
  double lo = INF, hi = -INF;
  void add(double x) {
    lo = x < lo ? x : lo;
    hi = x > hi ? x : hi;
  }
};

struct Rect {
  double u0, u1, v0, v1;
};

// A part of a curve in the parameters of a face: within `off` of the line from `a` to `b`.
struct Chord {
  gp_XY a, b;
  double off;

  // Whether it may run through the other, or through (u, v).
  bool meets(const Rect& r) const;
  bool meets(const Chord& c) const;
  bool near(double u, double v) const;
};

// A piece of a face, of its surface to be exact: the face may end in it. Of an edge: `nv` is 1, the first
// axis is the way it bends and the second runs along it, and no tangent is further than `cone` from that.
struct Piece {
  int nu, nv;      // its poles in either direction
  std::size_t at;  // where they begin, v running fastest
  Rect over;       // its parameters, on a free-form surface those of its patches
  gp_XYZ middle;
  double reach;                       // all of it is this close to the middle
  std::array<gp_XYZ, 3> axes;         // the mean normal, and two along the piece
  std::array<Range, 3> along;         // its poles along them
  double cone;                        // no normal is further from the mean one (rad)
  std::array<int, 2> halves{-1, -1};  // cut along u, along v: the first of the two
  signed char side = -1;  // 1: all of it on the face, 0: the face ends in it, 2: beside the face
};

// A place on a piece and the derivatives there, in parameters x and y that run from 0 to 1 over it.
struct Local {
  gp_XYZ at, du, dv;
};

class Sheet {
 public:
  // Throws where the surface cannot be read exactly enough (`FreeFormFace`).
  explicit Sheet(const TopoDS_Face& face);
  explicit Sheet(const TopoDS_Edge& edge);

  const TopoDS_Face& face() const { return face_; }
  bool is_edge() const { return is_edge_; }

  // Whether the edge ends at one end of the piece.
  bool ends(const Piece& piece) const {
    return piece.over.u0 <= whole_.u0 || piece.over.u1 >= whole_.u1;
  }

  // A box that holds the face (xmin, ymin, zmin, xmax, ymax, zmax): that of its poles.
  std::array<double, 6> box() const;

  // The pieces that make up the face, before any is cut.
  const std::vector<int>& roots() const { return roots_; }
  const Piece& piece(int i) const { return pieces_[static_cast<std::size_t>(i)]; }
  const gp_XYZ* poles(const Piece& p) const { return poles_.data() + p.at; }

  // The first of the two halves of piece `i` along u (0) or v (1).
  int halve(int i, int along);

  // The surface at (x, y) of a piece, past its borders too.
  Local local(const Piece& piece, double x, double y) const;

  // Whether the edges of the face, as they are drawn in the parameters of its surface, tell where it ends.
  bool drawn() const { return drawn_; }

  // The parameters of the point `p` at (x, y) of a piece: with `drawn` those the edges are drawn in.
  gp_XY place(const Piece& piece, const gp_XYZ& p, double x, double y) const;

  // Whether that point lies on the face, and whether the face comes within `TOUCH` of the place `at`.
  bool holds(const Piece& piece, const gp_XYZ& p, double x, double y);
  bool comes_near(const Piece& piece, const Local& at, double x, double y);

  // Whether the face lies at (u, v). (`drawn`)
  bool on(double u, double v);

  // Whether no edge of the face runs through `c`. (`drawn`)
  bool clear(const Chord& c);

  // Whether piece `i` lies beside the face: the surface goes on there, the face does not.
  bool beside(int i);

  // How far the poles of a piece range along `d`, at most over one row that runs along u (0) or v.
  double spread(const Piece& piece, const gp_XYZ& d, int along) const;

  // How far (rad) the steps from pole to pole turn over one such row, at most.
  double turning(const Piece& piece, int along) const;

 private:
  TopoDS_Face face_;
  BRepAdaptor_Surface surface_;
  GeomAbs_SurfaceType type_;
  gp_Ax3 frame_;  // of a surface that is no free form
  Rect whole_;    // the parameters of the face
  bool is_edge_ = false;
  std::unique_ptr<FreeFormFace> free_;
  std::vector<gp_XYZ> poles_;
  std::vector<double> weights_;
  std::vector<Piece> pieces_;
  std::array<std::vector<gp_XYZ>, 2> steps_;  // of `cone_about`, kept so that they need not grow
  std::vector<int> roots_;
  bool drawn_ = false;
  std::array<double, 2> turns_{0.0, 0.0};  // `FreeFormFace::turns`
  std::unique_ptr<BRepTopAdaptor_FClass2d> inside_;

  // A part of an edge of the face: the curve `of` from one parameter to the other. `half`: the first of
  // the two it is cut into, once somebody looks closer.
  struct Border : Chord {
    int of;
    double from, to;
    int half = -1;
  };
  // Where an edge ends, and how far from there the next one goes on.
  struct End {
    gp_XY at;
    double open;
  };
  // An edge as it is drawn in the parameters.
  struct Outline {
    BRepAdaptor_Curve2d curve;
    Chords chords;
  };
  std::vector<Outline> edges_;
  std::vector<Border> border_;
  std::size_t whole_borders_ = 0;  // those that make up the edges; their halves come after them
  std::vector<End> ends_;
  bool border_read_ = false;

  void read_border();
  Border part_of(int edge, double from, double to) const;
  bool finest(const Border& b, double off) const;
  Rect drawn_over(const Rect& over) const;
  template <class Use>
  bool in_turns(const Rect& r, const Use& use) const;
  template <class Shape>
  bool bordered(const Shape& shape);
  bool borders(int b, const Rect& r);
  bool borders(int b, const Chord& c);
  int halve_border(int b);
  bool passes(int b, double u, double v, bool& inside);
  void draw(const Rect& r);
  void find_roots();
  int trim(int i, int along, double end, bool before);
  void cut(const Piece& whole, int along, double t, const Rect& near, const Rect& far);
  void add(int nu, int nv, const Rect& over);
  double cone_about(const gp_XYZ& axis, int nu, int nv, std::size_t at);
  void add_curve(const std::vector<gp_XYZ>& poles, const std::vector<double>& weights, double from,
                 double to);
  void lay_along(Piece& piece) const;
  void measure(int nu, int nv, std::size_t at, const Rect& over);
};

}  // namespace datum_occt::sheet
