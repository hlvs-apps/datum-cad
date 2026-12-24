// A curve as Bezier spans, and how far it lies beside its chords.
//
// A place or two between the ends of a chord prove nothing: a curve that winds can meet the chord there and
// leave it in between. So a curve is taken as what it is. Between two of its knots a spline is one
// polynomial, and how far that is from the chord, place by place of the parameter, is a Bezier curve too,
// which lies in the hull of its poles. A conic leaves the chord by no more than its largest second
// derivative takes it: an eighth of that times the square of the parameter's way. Any other curve is an
// offset, and followed by a spline (`spline_of`).

#include "src/chords.h"

#include <algorithm>
#include <cmath>
#include <exception>

#include <GeomAdaptor_Curve.hxx>
#include <GeomConvert.hxx>
#include <GeomConvert_BSplineCurveToBezierCurve.hxx>
#include <GeomLib.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Conic.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Standard_Failure.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <gp.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>
#include <gp_Hypr.hxx>
#include <gp_Parab.hxx>

#include "src/step_file.h"

namespace datum_occt {

Spans bezier_spans(const Handle(Geom_Curve)& curve, double from, double to) {
  Handle(Geom_Curve) whole = curve;
  while (const auto trimmed = Handle(Geom_TrimmedCurve)::DownCast(whole)) {
    whole = trimmed->BasisCurve();
  }
  Spans out;
  Handle(Geom_BSplineCurve) spline;
  if (whole->IsKind(STANDARD_TYPE(Geom_BSplineCurve)) ||
      whole->IsKind(STANDARD_TYPE(Geom_BezierCurve)) || whole->IsKind(STANDARD_TYPE(Geom_Conic))) {
    // (Of a conic this is the curve itself, with weights.)
    spline = GeomConvert::CurveToBSplineCurve(new Geom_TrimmedCurve(whole, from, to));
  } else {
    const Splined made = spline_of(whole, from, to);
    spline = made.curve;
    out.off = made.off;
  }
  GeomConvert_BSplineCurveToBezierCurve spans(spline);
  const int n = spans.NbArcs();
  TColStd_Array1OfReal knots(1, n + 1);
  spans.Knots(knots);
  // (Its parameters may begin elsewhere; only where the curve ends matters.)
  const double first = knots(1), scale = (to - from) / (knots(n + 1) - first);
  for (int k = 1; k <= n; ++k) {
    const Handle(Geom_BezierCurve) arc = spans.Arc(k);
    BezierSpan& span = out.all.emplace_back();
    span.from = k == 1 ? from : from + (knots(k) - first) * scale;
    span.to = k == n ? to : from + (knots(k + 1) - first) * scale;
    for (int i = 1; i <= arc->NbPoles(); ++i) {
      span.poles.push_back(arc->Pole(i).XYZ());
      span.weights.push_back(arc->Weight(i));
    }
  }
  return out;
}

Chords::Chords(const Handle(Geom_Curve)& curve, double from, double to) : from_(from), to_(to) {
  read(curve);
}

Chords::Chords(const Handle(Geom2d_Curve)& curve, double from, double to) : from_(from), to_(to) {
  read(curve.IsNull() ? nullptr : GeomLib::To3d(gp_Ax2(gp::Origin(), gp::DZ(), gp::DX()), curve));
}

void Chords::read(Handle(Geom_Curve) curve) {
  rest_ = UNKNOWN;
  if (curve.IsNull() || !std::isfinite(from_) || !std::isfinite(to_)) {
    return;
  }
  try {
    const GeomAdaptor_Curve read(curve, from_, to_);
    switch (read.GetType()) {
      case GeomAbs_Line: break;
      case GeomAbs_Circle: bend_ = read.Circle().Radius(); break;
      case GeomAbs_Ellipse: bend_ = read.Ellipse().MajorRadius(); break;
      case GeomAbs_Parabola: bend_ = 0.5 / read.Parabola().Focal(); break;
      case GeomAbs_Hyperbola: {
        const double end = std::max(std::fabs(from_), std::fabs(to_));
        bend_ = std::hypot(read.Hyperbola().MajorRadius() * std::cosh(end),
                           read.Hyperbola().MinorRadius() * std::sinh(end));
        break;
      }
      default: {
        const Spans spans = bezier_spans(curve, from_, to_);
        for (const BezierSpan& of : spans.all) {
          Span& span = spans_.emplace_back(Span{of.from, of.to, {}});
          for (std::size_t k = 0; k < of.poles.size(); ++k) {
            const double w = of.weights[k];
            if (!(w > 0.0)) {
              return;
            }
            span.poles.push_back({of.poles[k].X() * w, of.poles[k].Y() * w, of.poles[k].Z() * w, w});
          }
        }
        // (Both the place on the curve and that on the chord may be that far beside those of the spline.)
        rest_ = 2.0 * spans.off;
        return;
      }
    }
    rest_ = std::isfinite(bend_) ? 0.0 : UNKNOWN;
  } catch (const std::exception&) {
  } catch (const Standard_Failure&) {
  }
}

double Chords::off(double t0, double t1) const {
  if (rest_ >= UNKNOWN || !(t0 < t1)) {
    return rest_;
  }
  if (spans_.empty()) {
    return 0.125 * (t1 - t0) * (t1 - t0) * bend_;
  }
  const auto part = [](const Pole& a, const Pole& b, double t) {
    Pole out;
    for (int c = 0; c < 4; ++c) {
      out[c] = a[c] * (1.0 - t) + b[c] * t;
    }
    return out;
  };
  // The poles of the parts of the spans between the two.
  std::vector<Span> parts;
  auto span = std::partition_point(spans_.begin(), spans_.end() - 1,
                                   [&](const Span& s) { return s.to <= t0; });
  for (; span != spans_.end() && (parts.empty() || span->from < t1); ++span) {
    const bool last = span + 1 == spans_.end();
    Span& here = parts.emplace_back(*span);
    here.from = parts.size() == 1 ? t0 : span->from;
    here.to = last ? t1 : std::min(t1, span->to);
    // Without what comes after its end, then without what comes before its start.
    const double end = (here.to - span->from) / (span->to - span->from);
    const double start = (here.from - span->from) / (here.to - span->from);
    const int n = static_cast<int>(here.poles.size());
    if (end != 1.0) {
      for (int level = 1; level < n; ++level) {
        for (int k = n - 1; k >= level; --k) {
          here.poles[k] = part(here.poles[k - 1], here.poles[k], end);
        }
      }
    }
    if (start != 0.0) {
      for (int level = 1; level < n; ++level) {
        for (int k = 0; k < n - level; ++k) {
          here.poles[k] = part(here.poles[k], here.poles[k + 1], start);
        }
      }
    }
  }
  const auto place = [](const Pole& p) { return gp_XYZ(p[0], p[1], p[2]) / p[3]; };
  const gp_XYZ from = place(parts.front().poles.front()), to = place(parts.back().poles.back());
  const auto on_chord = [&](double t) { return from + (to - from) * ((t - t0) / (t1 - t0)); };
  double most = 0.0;
  for (const Span& s : parts) {
    const gp_XYZ a = on_chord(s.from), b = on_chord(s.to);
    // The curve less the chord, which is a (1 - x) + b x there: a curve of one degree more.
    const int n = static_cast<int>(s.poles.size());
    for (int k = 0; k <= n; ++k) {
      gp_XYZ sum(0, 0, 0);
      double weight = 0.0;
      const auto add = [&](const Pole& p, const gp_XYZ& less, double times) {
        sum += (gp_XYZ(p[0], p[1], p[2]) - less * p[3]) * times;
        weight += p[3] * times;
      };
      if (k < n) {
        add(s.poles[k], a, static_cast<double>(n - k) / n);
      }
      if (k > 0) {
        add(s.poles[k - 1], b, static_cast<double>(k) / n);
      }
      most = std::max(most, (sum / weight).Modulus());
    }
  }
  return most + rest_;
}

std::vector<double> Chords::ends(double within) const {
  std::vector<double> out{from_};
  return add_ends(from_, to_, within, 24, out) ? out : std::vector<double>();
}

bool Chords::add_ends(double t0, double t1, double within, int depth, std::vector<double>& out) const {
  if (off(t0, t1) <= within) {
    out.push_back(t1);
    return true;
  }
  const double middle = 0.5 * (t0 + t1);
  return depth > 0 && add_ends(t0, middle, within, depth - 1, out) &&
         add_ends(middle, t1, within, depth - 1, out);
}

}  // namespace datum_occt
