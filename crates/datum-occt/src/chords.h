// A curve as Bezier spans, and how far it lies beside its chords (see chords.cpp).
#pragma once

#include <array>
#include <vector>

#include <Geom2d_Curve.hxx>
#include <Geom_Curve.hxx>
#include <Standard_Handle.hxx>
#include <gp_XYZ.hxx>

namespace datum_occt {

// The part of a curve between two of its parameters, a Bezier curve.
struct BezierSpan {
  double from, to;
  std::vector<gp_XYZ> poles;
  std::vector<double> weights;
};

// `curve` between two parameters as such spans, one after the other, and how far (mm) it may lie beside
// them: 0 but for an offset curve. (Between the two ends of a span a conic has other parameters than the
// span.) Throws where no spline follows the curve.
struct Spans {
  std::vector<BezierSpan> all;
  double off = 0.0;
};
Spans bezier_spans(const Handle(Geom_Curve)& curve, double from, double to);

// How far a curve lies beside the chord between two of its places, at most.
class Chords {
 public:
  Chords(const Handle(Geom_Curve)& curve, double from, double to);
  Chords(const Handle(Geom2d_Curve)& curve, double from, double to);

  // No place of the curve between the parameters `t0` and `t1` is further from the point at the same part
  // of the way along the chord.
  double off(double t0, double t1) const;

  // However short a chord is, `off` says no less than this: 0 but for an offset curve, and `UNKNOWN` for
  // a curve of which nothing can be said.
  double rest() const { return rest_; }
  static constexpr double UNKNOWN = 1e100;

  // The parameters between which the chords are no further than `within` from the curve, the ends of the
  // curve among them. Empty where no chords are found that are.
  std::vector<double> ends(double within) const;

 private:
  // A pole times its weight, and the weight.
  using Pole = std::array<double, 4>;
  struct Span {
    double from, to;
    std::vector<Pole> poles;
  };

  double from_, to_;
  double rest_ = 0.0;
  double bend_ = 0.0;         // of a line or a conic: its largest second derivative
  std::vector<Span> spans_;  // of any other curve

  void read(Handle(Geom_Curve) curve);
  bool add_ends(double t0, double t1, double within, int depth, std::vector<double>& out) const;
};

}  // namespace datum_occt
