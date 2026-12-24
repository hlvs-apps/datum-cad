// A solid grown by a distance on every side: what a swept volume with clearance is swept from.
//
// The kernel's own offset does not get through a scan of many thousand faces, so this moves the
// part face by face. A plane, a cylinder and their like have one of their own kind beside them. On
// a spline face every point goes out along its normal, and the new face is the spline through the
// moved points, with the same parameters, so its borders stay where they were on it. Faces that go
// on smoothly still meet. Along a sharp outer edge they part, and a rounding goes between them: the
// arcs from one normal to the other, all along the edge.
//
// In a crease tighter than the distance the grown faces run through each other. That is left as it
// is: the sweep takes only what is seen from outside, and `sweep_volume` checks that it did.
//
// Along a sharp inner edge they run through each other everywhere, and what is seen from outside
// changes over at a new edge. So there the faces are cut where they cross, and of the pieces those
// stay that lie at the distance from the part. Where that does not close, all faces are cut: that
// leaves cells, and the grown part is made of those that are no further from the part than the
// distance.
#pragma once

#include <BOPAlgo_Builder.hxx>
#include <BOPAlgo_MakerVolume.hxx>
#include <BOPAlgo_PaveFiller.hxx>
#include <BOPDS_DS.hxx>
#include <BOPDS_Iterator.hxx>
#include <BOPDS_Pair.hxx>
#include <BOPDS_ShapeInfo.hxx>
#include <BOPDS_Tools.hxx>
#include <BOPTools_AlgoTools.hxx>
#include <BOPTools_AlgoTools3D.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <IntTools_Context.hxx>
#include <ShapeFix_Edge.hxx>
#include <TopoDS_Iterator.hxx>

#include "src/sweep_fit.h"

namespace datum_occt::sweep {

// The crossings of faces that partly hang together, without looking for one where two of them share
// an edge. There they run on into each other, smoothly at a rounding, and the kernel follows that
// for seconds to find the edge they have anyway. (The pattern is that of near_filler.cpp.)
class NeighbourFiller : public BOPAlgo_PaveFiller {
 public:
  explicit NeighbourFiller(const std::vector<TopoDS_Shape>& faces) {
    TopTools_ListOfShape all;
    for (const TopoDS_Shape& f : faces) {
      all.Append(f);
      const int k = faces_.Add(f);
      for (TopExp_Explorer e(f, TopAbs_EDGE); e.More(); e.Next()) {
        const int i = edges_.Add(e.Current());
        if (i > (int)of_.size()) of_.emplace_back();
        of_[i - 1].insert(k);
      }
    }
    for (auto& f : of_)
      for (int a : f)
        for (int b : f) beside_.insert({a, b});
    SetArguments(all);
  }

 protected:
  void Init(const Message_ProgressRange& range) override {
    BOPAlgo_PaveFiller::Init(range);
    if (HasErrors()) return;
    struct Given : BOPDS_Iterator {
      using BOPDS_Iterator::BOPDS_Iterator;
      void add(int list, const BOPDS_Pair& pair) { myLists.ChangeValue(list).Append(pair); }
    };
    auto facesOf = [&](int i) {
      const TopoDS_Shape& x = myDS->ShapeInfo(i).Shape();
      if (x.ShapeType() == TopAbs_FACE) return std::set<int>{faces_.FindIndex(x)};
      const int e = x.ShapeType() == TopAbs_EDGE ? edges_.FindIndex(x) : 0;
      return e ? of_[e - 1] : std::set<int>{};
    };
    Given* given = new Given(myAllocator);
    given->SetRunParallel(myRunParallel);
    given->SetDS(myDS);
    const TopAbs_ShapeEnum types[4] = {TopAbs_VERTEX, TopAbs_EDGE, TopAbs_FACE, TopAbs_SOLID};
    for (int one = 0; one < 4; one++)
      for (int other = one; other < 4; other++) {
        const int list = BOPDS_Tools::TypeToInteger(types[one], types[other]);
        for (myIterator->Initialize(types[one], types[other]); myIterator->More();
             myIterator->Next()) {
          int i = 0, j = 0;
          myIterator->Value(i, j);
          if (one > 0 && other < 3) {
            const auto a = facesOf(i), b = facesOf(j);
            if (!a.empty() && !b.empty() && std::all_of(a.begin(), a.end(), [&](int x) {
                  return std::all_of(b.begin(), b.end(),
                                     [&](int y) { return beside_.count({x, y}) > 0; });
                }))
              continue;
          }
          given->add(list, BOPDS_Pair(std::min(i, j), std::max(i, j)));
        }
      }
    delete myIterator;
    myIterator = given;  // which the filler owns
  }

 private:
  TopTools_IndexedMapOfShape faces_, edges_;
  std::vector<std::set<int>> of_;         // edge -> its faces
  std::set<std::pair<int, int>> beside_;  // faces that share an edge, and each with itself
};

class Grower {
 public:
  // `splines`: no cylinders and tori for the roundings.
  Grower(const TopoDS_Shape& solid, double by, int threads, bool splines = false)
      : solid_(solid), by_(by), threads_(threads), splines_(splines) {
    read(solid);
    close_ = faces_.size() <= 1000 ? 1e-8 : 1e-6;
  }

  TopoDS_Shape grow() {
    parallel(edges_.size(), threads_, [&](size_t i, int) { compare(edges_[i]); });
    bool tangled = false;
    for (auto& e : edges_) tangled |= e.inner;
    // Every pair of faces is held against each other for that: not for a scan.
    if (tangled && faces_.size() > 1000)
      throw Unusable("it has a sharp inner edge, and too many faces to cut them all along it");
    corners();
    if (close_ >= 1e-6) findSides();  // the patches of a scan are told apart from other faces
    parallel(faces_.size(), threads_, [&](size_t i, int) { choose(faces_[i]); });
    for (auto& f : faces_)
      for (int k = 0; k < 4; k++)
        if (f.side[k] >= 0) edges_[f.side[k]].parts = std::max(edges_[f.side[k]].parts, f.parts);
    parallel(edges_.size(), threads_, [&](size_t i, int) { moveEdge(edges_[i]); });
    parallel(faces_.size(), threads_, [&](size_t i, int) { moveFace(faces_[i]); });
    parallel(edges_.size(), threads_, [&](size_t i, int) { measure(edges_[i]); });
    const TopoDS_Shape r = build();
    return tangled ? untangle(r) : r;
  }

 private:
  struct Use {
    int face = -1;
    bool reversed = false;  // against the edge, seen from outside
    Handle(Geom2d_Curve) at;
  };
  struct Edge {
    TopoDS_Edge was;
    Handle(Geom_Curve) curve;
    double from = 0, to = 0;
    int start = -1, end = -1;  // vertices
    std::vector<Use> uses;
    bool sharp = false;  // an outer edge the faces part along
    bool inner = false;  // an inner edge they run through each other along
    bool apart() const { return sharp || inner; }
    Handle(Geom_Curve) moved[2];  // one for both faces, or one for each
    double loose[2] = {0, 0};
    Handle(Geom_Surface) round;  // from the first face's side to the second's
    // Where on it a place along the edge and between the two sides (0 to 1) lies: a cylinder and a
    // torus have parameters of their own.
    gp_Pnt2d zero{0, 0};
    gp_Vec2d along{1, 0}, across{0, 1};
    // A rounding that is a rational spline goes round its arcs at a pace of its own. Where on the
    // way from 0 to 1 it has gone round by `w` of the angle `turn`:
    bool rational = false;
    double pace(double w, double turn) const {
      if (!rational || turn < 1e-9) return w;
      const double a = std::sin(w * turn / 2), b = std::sin((1 - w) * turn / 2);
      return a / (a + b);
    }
    gp_Pnt2d on(double t, double s) const { return zero.Translated(along * t + across * s); }
    gp_Pnt rounded(double t, double s) const {
      const gp_Pnt2d q = on(t, s);
      return round->Value(q.X(), q.Y());
    }
    TopoDS_Edge is[2];
    int parts = 0;  // the fit has this many even parts, where whole patches lie along it
  };
  struct Face {
    TopoDS_Face was;
    Handle(Geom_Surface) surface, moved;
    double sign = 1, u0 = 0, u1 = 0, v0 = 0, v1 = 0;
    std::vector<std::vector<std::pair<int, int>>> wires;  // edge, use
    std::array<int, 4> side{-1, -1, -1,
                            -1};   // of a whole patch: its edges at either end in u, in v
    std::array<bool, 4> turned{};  // and whether they run against the parameter
    int parts = 8;
  };

  const TopoDS_Shape solid_;
  double by_;
  int threads_;
  bool splines_;
  std::vector<Face> faces_;
  std::vector<Edge> edges_;
  std::vector<gp_Pnt> points_;
  // Where a side of a face is a single point: the pole of a ball, which stays one, or the tip of a
  // cone, which opens to a circle with a cap on it.
  struct Tip {
    int face = -1, vertex = -1;
    bool reversed = false, open = false;
    double from = 0, to = 0;
    Handle(Geom2d_Curve) at;
    TopoDS_Edge is;
  };
  std::vector<Tip> tips_;

  // Per vertex: the faces round it that go on smoothly into each other move it to one place.
  std::vector<std::map<int, int>> group_;  // face -> group
  std::vector<std::vector<gp_Vec>> away_;  // group -> normal

  void read(const TopoDS_Shape& solid) {
    TopTools_IndexedMapOfShape fm, em, vm;
    TopExp::MapShapes(solid, TopAbs_FACE, fm);
    faces_.resize(fm.Extent());
    for (int i = 0; i < fm.Extent(); i++) {
      Face& f = faces_[i];
      f.was = TopoDS::Face(fm(i + 1));
      f.surface = BRep_Tool::Surface(f.was);
      if (auto t = Handle(Geom_RectangularTrimmedSurface)::DownCast(f.surface); !t.IsNull())
        f.surface = t->BasisSurface();
      if (auto t = Handle(Geom_BSplineSurface)::DownCast(f.surface);
          !t.IsNull() && (t->IsUPeriodic() || t->IsVPeriodic())) {
        t = Handle(Geom_BSplineSurface)::DownCast(t->Copy());
        if (t->IsUPeriodic()) t->SetUNotPeriodic();
        if (t->IsVPeriodic()) t->SetVNotPeriodic();
        f.surface = t;
      }
      f.sign = f.was.Orientation() == TopAbs_REVERSED ? -1 : 1;
      BRepTools::UVBounds(f.was, f.u0, f.u1, f.v0, f.v1);
      for (TopExp_Explorer w(f.was, TopAbs_WIRE); w.More(); w.Next()) {
        f.wires.emplace_back();
        for (TopExp_Explorer q(w.Current(), TopAbs_EDGE); q.More(); q.Next()) {
          const TopoDS_Edge e = TopoDS::Edge(q.Current());
          if (BRep_Tool::Degenerated(e)) {
            readPoint(i, e, vm);
            f.wires.back().push_back({-1, (int)tips_.size() - 1});
            continue;
          }
          int k = em.FindIndex(e);
          if (!k) {
            k = em.Add(e);
            Edge n;
            n.was = TopoDS::Edge(e.Oriented(TopAbs_FORWARD));
            n.curve = BRep_Tool::Curve(n.was, n.from, n.to);
            if (n.curve.IsNull()) throw Unusable("an edge has no curve");
            TopoDS_Vertex a, b;
            TopExp::Vertices(n.was, a, b);
            if (a.IsNull() || b.IsNull()) throw Unusable("an edge has no end points");
            for (int s = 0; s < 2; s++) {
              int v = vm.FindIndex(s ? b : a);
              if (!v) {
                v = vm.Add(s ? b : a);
                points_.push_back(BRep_Tool::Pnt(s ? b : a));
              }
              (s ? n.end : n.start) = v - 1;
            }
            edges_.push_back(n);
          }
          Use u;
          u.face = i;
          u.reversed = e.Orientation() == TopAbs_REVERSED;
          double a, b;
          u.at = BRep_Tool::CurveOnSurface(e, f.was, a, b);
          if (u.at.IsNull()) throw Unusable("an edge has no parameter curve");
          f.wires.back().push_back({k - 1, (int)edges_[k - 1].uses.size()});
          edges_[k - 1].uses.push_back(u);
        }
      }
    }
    for (auto& e : edges_)
      if (e.uses.size() != 2) throw Unusable("the part is not a closed manifold solid");
  }

  void readPoint(int face, const TopoDS_Edge& e, TopTools_IndexedMapOfShape& vm) {
    Tip t;
    t.face = face;
    t.reversed = e.Orientation() == TopAbs_REVERSED;
    t.at = BRep_Tool::CurveOnSurface(e, faces_[face].was, t.from, t.to);
    const TopoDS_Vertex v = TopExp::FirstVertex(e);
    if (t.at.IsNull() || v.IsNull()) throw Unusable("a face ends in a point that lies nowhere");
    t.vertex = vm.FindIndex(v);
    if (!t.vertex) {
      t.vertex = vm.Add(v);
      points_.push_back(BRep_Tool::Pnt(v));
    }
    t.vertex--;
    const auto a = t.at->Value(t.from);
    for (int i = 1; i <= 8 && !t.open; i++) {
      const auto b = t.at->Value(t.from + (t.to - t.from) * i / 8);
      t.open = normal(faces_[face], a.X(), a.Y()).Angle(normal(faces_[face], b.X(), b.Y())) > 1e-3;
    }
    tips_.push_back(t);
  }

  gp_Vec normal(const Face& f, double u, double v) const {
    auto at = [&](double in, gp_Vec& n) {
      gp_Pnt p;
      gp_Vec a, b;
      f.surface->D1(u + ((f.u0 + f.u1) / 2 - u) * in, v + ((f.v0 + f.v1) / 2 - v) * in, p, a, b);
      n = a.Crossed(b);
      const double m = n.Magnitude();
      if (m <= 1e-9 * (a.Magnitude() + b.Magnitude())) return false;
      n *= f.sign / m;
      return true;
    };
    gp_Vec n, further;
    if (at(0, n)) return n;
    // A pole, or a corner where two sides of a patch run on in one line, has no direction of its
    // own: go on in a line from two places beside it.
    for (double in = 1e-6; in < 1e-2; in *= 10)
      if (at(in, n) && at(2 * in, further)) return (n * 2 - further).Normalized();
    throw Unusable("a face has a place without a direction");
  }
  gp_Pnt away(const Face& f, double u, double v) const {
    return f.surface->Value(u, v).Translated(normal(f, u, v) * by_);
  }
  gp_Vec normal(const Edge& e, int use, double t) const {
    const auto q = e.uses[use].at->Value(t);
    return normal(faces_[e.uses[use].face], q.X(), q.Y());
  }

  // How many parts of every span to begin with: at least eight in all, and between two kinks as
  // many as a spline of degree five needs. A scan needs four of each, and is not worth trying with
  // fewer.
  int firstCount(const std::vector<double>& knots, const std::vector<double>& kinks) const {
    const int spans = (int)knots.size() - 1;
    if (close_ >= 1e-6) return spans > 2 ? 4 : 8;
    int least = spans, run = 0;  // spans between two kinks
    for (int i = 1; i <= spans; i++) {
      run++;
      if (i < spans &&
          std::none_of(
              kinks.begin(), kinks.end(), [&](double k) { return std::abs(knots[i] - k) < 1e-9; }))
        continue;
      least = std::min(least, run);
      run = 0;
    }
    return std::max((5 + least - 1) / least, (8 + spans - 1) / spans);
  }
  // `count` parts of every span between two knots, so that the spline can follow what the surface
  // does
  static std::vector<double> divide(const std::vector<double>& knots, int count) {
    std::vector<double> r{knots[0]};
    for (size_t i = 0; i + 1 < knots.size(); i++)
      for (int j = 1; j <= count; j++)
        r.push_back(knots[i] + (knots[i + 1] - knots[i]) * j / count);
    return r;
  }

  // The cubic spline through the rows of `d`, one per place of `p`, as its poles in `d`. Where what
  // it follows changes its pace all at once, at a `kink`, two splines meet.
  struct Knots {
    std::vector<double> at;
    std::vector<int> times;
    TColStd_Array1OfReal reals() const {
      TColStd_Array1OfReal r(1, (int)at.size());
      for (size_t i = 0; i < at.size(); i++) r((int)i + 1) = at[i];
      return r;
    }
    TColStd_Array1OfInteger counts() const {
      TColStd_Array1OfInteger r(1, (int)times.size());
      for (size_t i = 0; i < times.size(); i++) r((int)i + 1) = times[i];
      return r;
    }
  };
  static Knots spline(const std::vector<double>& p, const std::vector<double>& kinks, int dim,
                      std::vector<double>& d, int degree = 3) {
    std::vector<size_t> cut{0};
    for (size_t i = 1; i + 1 < p.size(); i++)
      for (double k : kinks)
        if (std::abs(p[i] - k) < 1e-9) {
          cut.push_back(i);
          break;
        }
    cut.push_back(p.size() - 1);
    Knots r;
    for (size_t c = 0; c + 1 < cut.size(); c++) {
      const int n = (int)(cut[c + 1] - cut[c]) + 1;
      const std::vector<double> q(p.begin() + cut[c], p.begin() + cut[c + 1] + 1);
      std::vector<double> x(d.begin() + cut[c] * dim, d.begin() + (cut[c + 1] + 1) * dim);
      if (n <= degree) fail("a grown curve could not be fitted");
      TColStd_Array1OfReal kn(1, n + 1 - degree);
      TColStd_Array1OfInteger mu(1, n + 1 - degree);
      if (!Fitter::interp(q, dim, x, kn, mu, degree)) fail("a grown curve could not be fitted");
      std::copy(x.begin(), x.end(), d.begin() + cut[c] * dim);
      if (c) r.times.back() = degree;
      for (int i = c ? 2 : 1; i <= kn.Length(); i++) {
        r.at.push_back(kn(i));
        r.times.push_back(mu(i));
      }
    }
    return r;
  }

  // The spline surface through at(u, v) for every u and v of the two lists.
  template <class At>
  static Handle(Geom_BSplineSurface)
      through(const std::vector<double>& u, const std::vector<double>& v, At at,
              const std::vector<double>& kinksU = {}, const std::vector<double>& kinksV = {},
              int degree = 3) {
    const int n = (int)u.size(), m = (int)v.size();
    std::vector<double> d(3 * n * m), x(3 * n * m);
    for (int i = 0; i < n; i++)
      for (int j = 0; j < m; j++) {
        const gp_Pnt p = at(u[i], v[j]);
        for (int k = 0; k < 3; k++) d[3 * (i * m + j) + k] = p.Coord(k + 1);
      }
    const Knots ku = spline(u, kinksU, 3 * m, d, degree);
    for (int i = 0; i < n; i++)
      for (int j = 0; j < m; j++)
        for (int k = 0; k < 3; k++) x[3 * (j * n + i) + k] = d[3 * (i * m + j) + k];
    const Knots kv = spline(v, kinksV, 3 * n, x, degree);
    TColgp_Array2OfPnt poles(1, n, 1, m);
    for (int i = 0; i < n; i++)
      for (int j = 0; j < m; j++) {
        const double* p = &x[3 * (j * n + i)];
        poles(i + 1, j + 1) = gp_Pnt(p[0], p[1], p[2]);
      }
    return new Geom_BSplineSurface(poles, ku.reals(), kv.reals(), ku.counts(), kv.counts(), degree,
                                   degree);
  }
  // The knots at which a spline is not smooth to the second derivative.
  static std::vector<double> kinksOf(const Geom_BSplineCurve& c) {
    std::vector<double> r;
    for (int i = 2; i < c.NbKnots(); i++)
      if (c.Degree() - c.Multiplicity(i) < 2 && c.Degree() > 1) r.push_back(c.Knot(i));
    return r;
  }
  static std::vector<double> kinksOf(const Geom_BSplineSurface& s, bool alongU) {
    std::vector<double> r;
    const int n = alongU ? s.NbUKnots() : s.NbVKnots(), g = alongU ? s.UDegree() : s.VDegree();
    for (int i = 2; i < n; i++)
      if (g - (alongU ? s.UMultiplicity(i) : s.VMultiplicity(i)) < 2)
        r.push_back(alongU ? s.UKnot(i) : s.VKnot(i));
    return r;
  }

  static std::vector<double> knotsOf(const Geom_BSplineSurface& s, bool alongU) {
    std::vector<double> k;
    const int a = alongU ? s.FirstUKnotIndex() : s.FirstVKnotIndex(),
              b = alongU ? s.LastUKnotIndex() : s.LastVKnotIndex();
    for (int i = a; i <= b; i++) k.push_back(alongU ? s.UKnot(i) : s.VKnot(i));
    return k;
  }
  // The side of the whole patch `f` that the edge runs along, evenly: 0, 1 at its ends in u, 2, 3
  // in v.
  int sideOf(const Face& f, const Edge& e, const Use& u) const {
    const auto a = u.at->Value(e.from), b = u.at->Value(e.to);
    const double tu = 1e-7 * (f.u1 - f.u0), tv = 1e-7 * (f.v1 - f.v0);
    for (int i = 1; i < 8; i++) {
      const auto q = u.at->Value(e.from + (e.to - e.from) * i / 8);
      if (std::abs(q.X() - (a.X() * (8 - i) + b.X() * i) / 8) > tu ||
          std::abs(q.Y() - (a.Y() * (8 - i) + b.Y() * i) / 8) > tv)
        return -1;
    }
    const bool allV = std::abs(std::abs(a.Y() - b.Y()) - (f.v1 - f.v0)) < tv,
               allU = std::abs(std::abs(a.X() - b.X()) - (f.u1 - f.u0)) < tu;
    if (allV && std::abs(a.X() - b.X()) < tu)
      return std::abs(a.X() - f.u0) < tu ? 0 : std::abs(a.X() - f.u1) < tu ? 1 : -1;
    if (allU && std::abs(a.Y() - b.Y()) < tv)
      return std::abs(a.Y() - f.v0) < tv ? 2 : std::abs(a.Y() - f.v1) < tv ? 3 : -1;
    return -1;
  }
  void findSides() {
    for (auto& f : faces_) {
      auto s = Handle(Geom_BSplineSurface)::DownCast(f.surface);
      if (s.IsNull() || !kinksOf(*s, true).empty() || !kinksOf(*s, false).empty() ||
          f.wires.size() != 1 || f.wires[0].size() != 4)
        continue;
      double u0, u1, v0, v1;
      s->Bounds(u0, u1, v0, v1);
      if (std::abs(u0 - f.u0) + std::abs(u1 - f.u1) > 1e-7 * (u1 - u0) ||
          std::abs(v0 - f.v0) + std::abs(v1 - f.v1) > 1e-7 * (v1 - v0))
        continue;
      auto r = f.side;
      for (auto& q : f.wires[0]) {
        const Edge& e = edges_[q.first];
        const Use& u = e.uses[q.second];
        const int k = sideOf(f, e, u);
        if (k < 0) continue;
        r[k] = q.first;
        const auto a = u.at->Value(e.from), b = u.at->Value(e.to);
        f.turned[k] = k < 2 ? a.Y() > b.Y() : a.X() > b.X();
      }
      if (*std::min_element(r.begin(), r.end()) >= 0) f.side = r;
    }
  }
  static std::vector<double> even(double a, double b, int parts) {
    std::vector<double> r;
    for (int i = 0; i <= parts; i++) r.push_back(a + (b - a) * i / parts);
    r.back() = b;
    return r;
  }
  // How many parts a whole patch needs. Powers of two: the finer of two neighbours can then follow
  // the curve between them exactly.
  void choose(Face& f) const {
    if (f.side[0] < 0) return;
    for (f.parts = 8; f.parts < 32; f.parts *= 2) {
      const auto u = even(f.u0, f.u1, f.parts), v = even(f.v0, f.v1, f.parts);
      const auto r = through(u, v, [&](double a, double b) { return away(f, a, b); });
      double off = 0;
      for (int i = 0; i < f.parts && off <= close_; i++)
        for (int j = 0; j < f.parts; j++) {
          const double a = (u[i] + u[i + 1]) / 2, b = (v[j] + v[j + 1]) / 2;
          off = std::max(off, r->Value(a, b).Distance(away(f, a, b)));
        }
      if (off <= close_) return;
    }
  }
  // A place on the border of a whole patch, from the curve of the edge there.
  gp_Pnt border(const Face& f, int k, double w) const {
    const Edge& e = edges_[f.side[k]];
    const int me = (int)(&f - faces_.data());
    const auto& c = e.moved[e.apart() && e.uses[0].face != me ? 1 : 0];
    if (f.turned[k]) w = 1 - w;
    return c->Value(w == 1 ? e.to : e.from + (e.to - e.from) * w);
  }

  // How far a grown face may be from where its points belong. Seen along a flat side, an edge and
  // the outline beside it can be a billionth of a mm apart, and what the fit strays by puts them in
  // the wrong order. A scan has too many faces for more than what it needs.
  double close_ = 1e-6;

  // The spline through the moved places of a face, with as many of them each way as that way needs:
  // one may go round a tip while the other is all but straight. Cutting faces against each other
  // takes the kernel time by their number.
  template <class At>
  Handle(Geom_BSplineSurface) beside(const Geom_BSplineSurface& s, const At& at) const {
    const std::vector<double> knots[2] = {knotsOf(s, true), knotsOf(s, false)},
                              kinks[2] = {kinksOf(s, true), kinksOf(s, false)};
    // Degree five follows a smooth surface with far fewer places than a cubic.
    int count[2];
    for (int k = 0; k < 2; k++) count[k] = firstCount(knots[k], kinks[k]);
    Handle(Geom_BSplineSurface) best;
    double before = 1e300;
    for (;;) {
      const std::vector<double> p[2] = {divide(knots[0], count[0]), divide(knots[1], count[1])};
      const auto r = through(p[0], p[1], at, kinks[0], kinks[1], 5);
      double off[2] = {0, 0};  // half way between its places one way and at them the other
      for (int k = 0; k < 2; k++)
        for (size_t i = 0; i + 1 < p[k].size(); i++)
          for (size_t j = 0; j < p[1 - k].size(); j++) {
            const double x = (p[k][i] + p[k][i + 1]) / 2, y = p[1 - k][j];
            off[k] = std::max(
                off[k], k ? r->Value(y, x).Distance(at(y, x)) : r->Value(x, y).Distance(at(x, y)));
          }
      const double most = std::max(off[0], off[1]);
      // What the kernel itself fitted has noise of its own: more places only follow that.
      if (before < 1e-6 && most > before / 1.5) return best;
      if (most < before) best = r;
      before = std::min(before, most);
      bool more = false;
      for (int k = 0; k < 2; k++) {
        const int spans = (int)knots[k].size() - 1;
        if (off[k] <= close_ || count[k] * spans >= 128) continue;
        count[k] += (count[k] + 1) / 2;
        more = true;
      }
      if (!more) return best;  // in a tight crease it stays a little rounder
    }
  }
  template <class At>
  Handle(Geom_BSplineSurface) besideScan(const Geom_BSplineSurface& s, const At& at) const {
    const auto ku = knotsOf(s, true), kv = knotsOf(s, false);
    const int spans = (int)std::max(ku.size(), kv.size()) - 1;
    for (int count = spans > 2 ? 4 : 8;; count *= 2) {
      const auto u = divide(ku, count), v = divide(kv, count);
      const auto r = through(u, v, at, kinksOf(s, true), kinksOf(s, false));
      double off = 0;
      for (size_t i = 0; i + 1 < u.size() && off <= close_; i++)
        for (size_t j = 0; j + 1 < v.size(); j++) {
          const double a = (u[i] + u[i + 1]) / 2, b = (v[j] + v[j + 1]) / 2;
          off = std::max(off, r->Value(a, b).Distance(at(a, b)));
        }
      if (off <= close_ || count * spans >= 64) return r;
    }
  }
  void moveFace(Face& f) const {
    if (auto s = Handle(Geom_BSplineSurface)::DownCast(f.surface); !s.IsNull()) {
      auto moved = [&](double a, double b) { return away(f, a, b); };
      if (f.side[0] >= 0) {
        const int nu = std::max(edges_[f.side[2]].parts, edges_[f.side[3]].parts),
                  nv = std::max(edges_[f.side[0]].parts, edges_[f.side[1]].parts);
        const auto u = even(f.u0, f.u1, nu), v = even(f.v0, f.v1, nv);
        f.moved = through(u, v, [&](double a, double b) {
          if (a == u.front() || a == u.back())
            return border(f, a == u.back(), (b - f.v0) / (f.v1 - f.v0));
          if (b == v.front() || b == v.back())
            return border(f, b == v.back() ? 3 : 2, (a - f.u0) / (f.u1 - f.u0));
          return away(f, a, b);
        });
        return;
      }
      if (close_ < 1e-6)
        f.moved = beside(*s, moved);
      else
        f.moved = besideScan(*s, moved);
      return;
    }
    // A plane, a cylinder and their like have one of their own kind beside them.
    Handle(Geom_OffsetSurface) beside = new Geom_OffsetSurface(f.surface, by_ * f.sign);
    f.moved = beside;
    if (auto same = beside->Surface(); !same.IsNull()) {
      const double u = f.u0 + (f.u1 - f.u0) * .37, v = f.v0 + (f.v1 - f.v0) * .61;
      if (same->Value(u, v).Distance(away(f, u, v)) < 1e-9) f.moved = same;
    }
  }

  void compare(Edge& e) const {
    double most = 0;
    bool outer = false;
    for (int i = 0; i <= 12; i++) {
      const double t = e.from + (e.to - e.from) * (i + .02) / 12.04;
      const gp_Vec a = normal(e, 0, t), b = normal(e, 1, t);
      const double turn = std::atan2(a.Crossed(b).Magnitude(), a.Dot(b)) * 180 / M_PI;
      if (turn <= most) continue;
      most = turn;
      gp_Pnt p;
      gp_Vec d;
      e.curve->D1(t, p, d);
      // into the first face, square to the edge
      outer = b.Dot(a.Crossed(e.uses[0].reversed ? -d : d)) < 0;
    }
    // A rounding narrower than 5e-3 mm is none: the two faces meet half way.
    e.sharp = outer && most * M_PI / 180 * by_ > 5e-3;
    e.inner = !outer && most > 2.0;
  }

  void corners() {
    group_.resize(points_.size());
    away_.resize(points_.size());
    std::vector<std::vector<std::pair<int, int>>> at(points_.size());  // vertex -> edge, end
    for (size_t i = 0; i < edges_.size(); i++) {
      at[edges_[i].start].push_back({(int)i, 0});
      at[edges_[i].end].push_back({(int)i, 1});
    }
    for (size_t v = 0; v < points_.size(); v++) {
      std::map<int, int> to;
      std::function<int(int)> root = [&](int f) { return to[f] == f ? f : to[f] = root(to[f]); };
      std::map<int, std::vector<gp_Vec>> normals;
      for (auto& q : at[v]) {
        const Edge& e = edges_[q.first];
        for (int s = 0; s < 2; s++) {
          const int f = e.uses[s].face;
          if (!to.count(f)) to[f] = f;
          normals[f].push_back(normal(e, s, q.second ? e.to : e.from));
        }
        if (e.apart()) continue;
        const int a = root(e.uses[0].face), b = root(e.uses[1].face);
        if (a != b) to[std::max(a, b)] = std::min(a, b);
      }
      std::map<int, int> number;
      for (auto& f : to) {
        const int r = root(f.first);
        if (!number.count(r)) {
          number[r] = (int)away_[v].size();
          away_[v].push_back(gp_Vec(0, 0, 0));
        }
        group_[v][f.first] = number[r];
        for (auto& n : normals[f.first]) away_[v][number[r]] += n;
      }
      for (auto& n : away_[v]) n.Normalize();
      // A sharp edge can run out smoothly into its end: what is left of its rounding there is
      // narrower than anything, and the faces go on into each other after all.
      for (size_t a = 0; a < away_[v].size(); a++)
        for (size_t b = away_[v].size(); b-- > a + 1;) {
          if ((away_[v][a] - away_[v][b]).Magnitude() * by_ > 1e-4) continue;
          away_[v][a] = (away_[v][a] + away_[v][b]).Normalized();
          away_[v].erase(away_[v].begin() + b);
          for (auto& g : group_[v]) {
            if (g.second == (int)b)
              g.second = (int)a;
            else if (g.second > (int)b)
              g.second--;
          }
        }
    }
  }

  static gp_Vec between(const gp_Vec& a, const gp_Vec& b, double s) {  // on the arc from a to b
    const double turn = std::atan2(a.Crossed(b).Magnitude(), a.Dot(b));
    if (turn < 1e-9) return a;
    return (a * std::sin((1 - s) * turn) + b * std::sin(s * turn)) / std::sin(turn);
  }

  static bool agree(const Edge& e, const std::function<double(double)>& off) {
    for (int i = 0; i <= 32; i++)
      if (!(off(e.from + (e.to - e.from) * i / 32) < 1e-8)) return false;
    return true;
  }
  // Beside a straight edge there is mostly a straight one, and beside a round one a round one.
  static Handle(Geom_Curve) exactly(const Edge& e, const std::function<gp_Pnt(double)>& at) {
    Handle(Geom_Curve) r;
    const gp_Pnt a = at(e.from);
    if (e.curve->IsKind(STANDARD_TYPE(Geom_Line))) {
      r = Handle(Geom_Curve)::DownCast(e.curve->Translated(gp_Vec(e.curve->Value(e.from), a)));
    } else if (auto c = Handle(Geom_Circle)::DownCast(e.curve); !c.IsNull()) {
      const gp_Dir axis = c->Axis().Direction();
      const gp_Pnt middle =
          c->Location().Translated(gp_Vec(axis) * gp_Vec(c->Location(), a).Dot(gp_Vec(axis)));
      if (middle.Distance(a) < 1e-6) return {};
      r = new Geom_Circle(gp_Ax2(middle, axis, c->XAxis().Direction()), middle.Distance(a));
    }
    if (r.IsNull() || !agree(e, [&](double t) { return r->Value(t).Distance(at(t)); })) return {};
    return r;
  }
  // The rounding along a straight edge is a cylinder, along a round one a torus.
  template <class Normal>
  bool roundExactly(Edge& e, const Normal& n) const {
    const gp_Vec a = n(0, e.from), b = n(1, e.from);
    const double turn = std::atan2(a.Crossed(b).Magnitude(), a.Dot(b));
    if (turn < 1e-6) return false;
    if (auto l = Handle(Geom_Line)::DownCast(e.curve); !l.IsNull()) {
      const gp_Dir up(a.Crossed(b));
      const bool with = gp_Vec(up).Dot(gp_Vec(l->Lin().Direction())) > 0;
      e.round = new Geom_CylindricalSurface(gp_Ax3(l->Lin().Location(), up, gp_Dir(a)), by_);
      e.zero = {0, 0};
      e.along = {0, with ? 1. : -1.};
      e.across = {turn, 0};
    } else if (auto c = Handle(Geom_Circle)::DownCast(e.curve); !c.IsNull()) {
      if (c->Radius() < by_ * 1.01) return false;
      const gp_Vec up(c->Axis().Direction()), out(c->Location(), c->Value(e.from));
      auto angle = [&](const gp_Vec& v) {
        return std::atan2(v.Dot(up), v.Dot(out) / out.Magnitude());
      };
      const double from = angle(a);
      double to = angle(b);
      to -= 2 * M_PI * std::round((to - from) / (2 * M_PI));
      e.round = new Geom_ToroidalSurface(gp_Ax3(c->Position()), c->Radius(), by_);
      e.zero = {0, from};
      e.along = {1, 0};
      e.across = {0, to - from};
      if (from < 0 && from + e.across.Y() < 0) e.zero.SetY(from + 2 * M_PI);
    } else {
      return false;
    }
    if (agree(e, [&](double t) {
          double off = 0;
          for (double s : {0., .3, .7, 1.})
            off = std::max(off, e.rounded(t, s).Distance(e.curve->Value(t).Translated(
                                    between(n(0, t), n(1, t), s) * by_)));
          return off;
        }))
      return true;
    e.zero = {0, 0};
    e.along = {1, 0};
    e.across = {0, 1};
    return false;
  }

  void moveEdge(Edge& e) const {
    std::vector<double> knots{e.from}, kinks;
    if (auto s = Handle(Geom_BSplineCurve)::DownCast(e.curve); !s.IsNull())
      for (int i = 1; i <= s->NbKnots(); i++)
        if (s->Knot(i) > e.from + 1e-9 && s->Knot(i) < e.to - 1e-9) knots.push_back(s->Knot(i));
    if (auto s = Handle(Geom_BSplineCurve)::DownCast(e.curve); !s.IsNull()) kinks = kinksOf(*s);
    knots.push_back(e.to);
    const int spans = (int)knots.size() - 1;
    auto plain = [&](int side, double t) {
      if (e.apart()) return normal(e, side, t);
      gp_Vec m = normal(e, 0, t) + normal(e, 1, t);
      m.Normalize();
      return m;
    };
    // The faces round a corner agree on where it goes. The edge gets there: it leaves its own way
    // over the last quarter.
    std::vector<double> along;  // the places the finer of its curves is fitted through
    // (the roundings are fitted the same way: their borders are these curves)
    const int degree = close_ < 1e-6 ? 5 : 3;
    gp_Vec change[2][2];
    for (int side = 0; side < 2; side++)
      for (int k = 0; k < 2; k++) {
        const int v = k ? e.end : e.start;
        change[side][k] =
            away_[v][group_[v].at(e.uses[side].face)] - plain(side, k ? e.to : e.from);
      }
    auto n = [&](int side, double t) {
      gp_Vec m = plain(side, t);
      const double w = (t - e.from) / (e.to - e.from);
      for (int k = 0; k < 2; k++)
        if (const double x = 1 - 4 * (k ? 1 - w : w); x > 0)
          m += change[side][k] * (x * x * (3 - 2 * x));
      m.Normalize();
      return m;
    };
    for (int side = 0; side < (e.apart() ? 2 : 1); side++) {
      double before = 1e300;
      for (int count = firstCount(knots, kinks);;
           count += close_ < 1e-6 ? (count + 1) / 2 : count) {
        const auto p = e.parts ? even(e.from, e.to, e.parts) : divide(knots, count);
        const int k = (int)p.size();
        std::vector<double> d;
        for (double t : p) {
          const gp_Pnt x = e.curve->Value(t).Translated(n(side, t) * by_);
          for (int c = 1; c <= 3; c++) d.push_back(x.Coord(c));
        }
        const Knots kn = spline(p, kinks, 3, d, degree);
        TColgp_Array1OfPnt poles(1, k);
        for (int i = 0; i < k; i++) poles(i + 1) = gp_Pnt(d[3 * i], d[3 * i + 1], d[3 * i + 2]);
        const Handle(Geom_BSplineCurve) c =
            new Geom_BSplineCurve(poles, kn.reals(), kn.counts(), degree);
        double off = 0;

        for (int i = 0; i <= 2 * (k - 1); i++) {
          const double t = i % 2 ? (p[i / 2] + p[i / 2 + 1]) / 2 : p[i / 2];
          const gp_Pnt x = c->Value(t);
          off = std::max(off, x.Distance(e.curve->Value(t).Translated(n(side, t) * by_)));
        }
        // What the kernel itself fitted has noise of its own: more places only follow that.
        if (before < 1e-6 && off > before / (degree == 5 ? 1.5 : 4)) {
          if (off < before) {
            e.moved[side] = c;
            along = p.size() > along.size() ? p : along;
          }
          break;
        }
        before = off;
        e.moved[side] = c;
        if (p.size() > along.size()) along = p;
        if (off <= close_ || count * spans >= (close_ < 1e-6 ? 512 : 256) || e.parts) break;
      }
    }
    for (int side = 0; side < (e.apart() ? 2 : 1) && !splines_; side++)
      if (const auto c =
              exactly(e, [&](double t) { return e.curve->Value(t).Translated(n(side, t) * by_); });
          !c.IsNull())
        e.moved[side] = c;
    if (!e.sharp || (!splines_ && roundExactly(e, n))) return;
    double turn = 0;
    for (int i = 0; i <= 8; i++) {
      const double t = e.from + (e.to - e.from) * i / 8;
      turn = std::max(turn, normal(e, 0, t).Angle(normal(e, 1, t)));
    }
    const auto& u = along;
    // Across the edge a rounding is an arc, and a rational spline of degree two is that exactly.
    if (turn < 2.6) {
      std::vector<double> d;
      for (double t : u) {
        const gp_Vec a = n(0, t), b = n(1, t);
        const double w = std::sqrt((1 + std::clamp(a.Dot(b), -1., 1.)) / 2);
        const gp_XYZ c = e.curve->Value(t).XYZ();
        const gp_XYZ x[3] = {c + a.XYZ() * by_, c * w + (a + b).XYZ() * (by_ / (2 * w)),
                             c + b.XYZ() * by_};
        for (const gp_XYZ& q : x)
          for (int k = 1; k <= 3; k++) d.push_back(q.Coord(k));
        d.push_back(w);
      }
      const Knots kn = spline(u, kinks, 10, d, degree);
      const int m = (int)u.size();
      TColgp_Array2OfPnt poles(1, m, 1, 3);
      TColStd_Array2OfReal weights(1, m, 1, 3);
      bool sound = true;
      for (int i = 0; i < m; i++) {
        const double* q = &d[10 * i];
        const double w[3] = {1, q[9], 1};
        sound &= w[1] > 1e-3;
        for (int k = 0; k < 3; k++) {
          weights(i + 1, k + 1) = std::max(w[k], 1e-3);
          poles(i + 1, k + 1) = gp_Pnt(q[3 * k] / w[k], q[3 * k + 1] / w[k], q[3 * k + 2] / w[k]);
        }
      }
      if (sound) {
        TColStd_Array1OfReal across(1, 2);
        across(1) = 0;
        across(2) = 1;
        TColStd_Array1OfInteger times(1, 2);
        times.Init(3);
        e.round = new Geom_BSplineSurface(poles, weights, kn.reals(), across, kn.counts(), times,
                                          degree, 2);
        e.rational = true;
        return;
      }
    }
    const auto v = divide({0, 1}, std::max(4, (int)std::ceil(turn / M_PI * 64)));
    e.round = through(
        u, v,
        [&](double t, double s) {
          return e.curve->Value(t).Translated(between(n(0, t), n(1, t), s) * by_);
        },
        kinks);
  }

  // How far the edges are from the faces they lie on.
  void measure(Edge& e) const {
    for (int side = 0; side < (e.apart() ? 2 : 1); side++)
      for (int i = 0; i <= 64; i++) {
        const double t = e.from + (e.to - e.from) * i / 64;
        const gp_Pnt x = e.moved[side]->Value(t);
        double& off = e.loose[side];
        for (int s = 0; s < 2; s++) {
          if (e.apart() && s != side) continue;
          const auto q = e.uses[s].at->Value(t);
          off = std::max(off, x.Distance(faces_[e.uses[s].face].moved->Value(q.X(), q.Y())));
        }
        if (e.sharp) off = std::max(off, x.Distance(e.rounded(t, side)));
      }
  }

  // The piece of the ball round corner `v` inside a border of edges on it.
  void piece(BRep_Builder& B, TopoDS_Shell& shell, int v,
             const std::vector<std::pair<TopoDS_Edge, bool>>& loop, const gp_Vec& middle) const {
    // The poles and the seam of the ball lie far from the piece.
    const gp_Dir x(-middle);
    const gp_Dir z(std::abs(x.Z()) < .9 ? gp_Vec(0, 0, 1).Crossed(gp_Vec(x))
                                        : gp_Vec(1, 0, 0).Crossed(gp_Vec(x)));
    const gp_Ax3 axes(points_[v], z, x);
    Handle(Geom_SphericalSurface) sphere = new Geom_SphericalSurface(axes, by_);
    const TopLoc_Location here;
    TopoDS_Face n;
    B.MakeFace(n, sphere, 1e-6);
    TopoDS_Wire wire;
    B.MakeWire(wire);
    for (auto& q : loop) {
      const TopoDS_Edge& e = q.first;
      double a, b;
      const auto c = BRep_Tool::Curve(e, a, b);
      const int m = 33;
      std::vector<double> t, d;
      for (int i = 0; i < m; i++) {
        t.push_back(a + (b - a) * i / (m - 1));
        double u, w;
        ElSLib::Parameters(sphere->Sphere(), c->Value(t.back()), u, w);
        if (std::abs(w) > 1.45 || u < .1 || u > 6.18)
          throw Unusable("a corner is too wide to be rounded");
        d.push_back(u);
        d.push_back(w);
      }
      TColStd_Array1OfReal kn(1, m - 2);
      TColStd_Array1OfInteger mu(1, m - 2);
      if (!Fitter::interp(t, 2, d, kn, mu)) fail("a grown corner could not be fitted");
      TColgp_Array1OfPnt2d poles(1, m);
      for (int i = 0; i < m; i++) poles(i + 1) = gp_Pnt2d(d[2 * i], d[2 * i + 1]);
      Handle(Geom2d_BSplineCurve) pc = new Geom2d_BSplineCurve(poles, kn, mu, 3);
      double off = 0;
      for (int i = 0; i <= 40; i++) {
        const double w = a + (b - a) * i / 40;
        const auto x2 = pc->Value(w);
        off = std::max(off, sphere->Value(x2.X(), x2.Y()).Distance(c->Value(w)));
      }
      B.UpdateEdge(e, pc, sphere, here, std::max(BRep_Tool::Tolerance(e), off * 1.05));
      B.Add(wire, e.Oriented(q.second ? TopAbs_FORWARD : TopAbs_REVERSED));
    }
    wire.Closed(true);
    B.Add(n, wire);
    B.Add(shell, n);
  }
  void ball(BRep_Builder& B, TopoDS_Shell& shell, int v, std::vector<std::array<int, 3>> left,
            const std::map<std::array<int, 3>, TopoDS_Edge>& arcs,
            const std::map<std::array<int, 3>, std::vector<bool>>& runs) const {
    while (!left.empty()) {
      std::vector<std::pair<std::array<int, 3>, bool>> loop;  // arc, forward
      std::array<int, 3> k = left.back();
      left.pop_back();
      bool forward = !runs.at(k)[0];
      const int first = forward ? k[1] : k[2];
      gp_Vec middle(0, 0, 0);
      for (;;) {
        loop.push_back({k, forward});
        middle += away_[v][k[1]] + away_[v][k[2]];
        const int to = forward ? k[2] : k[1];
        if (to == first) break;
        size_t i = 0;
        for (; i < left.size(); i++) {
          forward = !runs.at(left[i])[0];
          if ((forward ? left[i][1] : left[i][2]) == to) break;
        }
        if (i == left.size()) throw Unusable("the roundings round a corner do not close");
        k = left[i];
        left.erase(left.begin() + i);
      }
      if (loop.size() < 3 || middle.Magnitude() < 1e-6)
        throw Unusable("the roundings round a corner do not close");
      std::vector<std::pair<TopoDS_Edge, bool>> border;
      for (auto& q : loop) border.push_back({arcs.at(q.first), q.second});
      piece(B, shell, v, border, middle);
    }
  }

  void tip(BRep_Builder& B, Tip& t, const Face& f, TopoDS_Wire& wire,
           const std::vector<std::vector<TopoDS_Vertex>>& corner) const {
    const TopLoc_Location here;
    if (corner[t.vertex].size() != 1) throw Unusable("several faces end in one point");
    const TopoDS_Vertex& v = corner[t.vertex][0];
    if (t.open) {
      const auto p = even(t.from, t.to, 32);
      std::vector<double> d;
      for (double x : p) {
        const auto q = t.at->Value(x);
        const gp_Pnt w = f.moved->Value(q.X(), q.Y());
        for (int c = 1; c <= 3; c++) d.push_back(w.Coord(c));
      }
      const Knots kn = spline(p, {}, 3, d);
      TColgp_Array1OfPnt poles(1, (int)p.size());
      for (size_t i = 0; i < p.size(); i++)
        poles((int)i + 1) = gp_Pnt(d[3 * i], d[3 * i + 1], d[3 * i + 2]);
      Handle(Geom_BSplineCurve) c = new Geom_BSplineCurve(poles, kn.reals(), kn.counts(), 3);
      double off = 0;
      for (int i = 0; i <= 100; i++) {
        const double x = t.from + (t.to - t.from) * i / 100;
        const auto q = t.at->Value(x);
        off = std::max(off, c->Value(x).Distance(f.moved->Value(q.X(), q.Y())));
      }
      B.MakeEdge(t.is, c, std::max(1e-7, off * 1.05));
      const double far = std::max(c->StartPoint().Distance(BRep_Tool::Pnt(v)),
                                  c->EndPoint().Distance(BRep_Tool::Pnt(v)));
      if (far * 1.01 > BRep_Tool::Tolerance(v)) B.UpdateVertex(v, far * 1.01 + 1e-9);
    } else {
      B.MakeEdge(t.is);
      B.Degenerated(t.is, true);
    }
    B.UpdateEdge(t.is, t.at, f.moved, here, std::max(1e-7, BRep_Tool::Tolerance(t.is)));
    B.Add(t.is, v.Oriented(TopAbs_FORWARD));
    B.Add(t.is, v.Oriented(TopAbs_REVERSED));
    B.Range(t.is, t.from, t.to);
    B.Add(wire, t.is.Oriented(t.reversed != (f.sign < 0) ? TopAbs_REVERSED : TopAbs_FORWARD));
  }

  TopoDS_Shape build() {
    BRep_Builder B;
    const TopLoc_Location here;
    std::vector<std::vector<TopoDS_Vertex>> corner(points_.size());
    for (size_t v = 0; v < points_.size(); v++)
      for (auto& n : away_[v]) {
        TopoDS_Vertex x;
        B.MakeVertex(x, points_[v].Translated(n * by_), 1e-7);
        corner[v].push_back(x);
      }
    auto widen = [&](const TopoDS_Vertex& v, const gp_Pnt& p) {
      const double d = BRep_Tool::Pnt(v).Distance(p) * 1.01 + 1e-9;
      if (d > BRep_Tool::Tolerance(v)) B.UpdateVertex(v, d);
    };
    for (auto& e : edges_)
      for (int side = 0; side < (e.apart() ? 2 : 1); side++) {
        const int f = e.uses[side].face;
        const TopoDS_Vertex a = corner[e.start][group_[e.start][f]],
                            b = corner[e.end][group_[e.end][f]];
        TopoDS_Edge& x = e.is[side];
        B.MakeEdge(x, e.moved[side], std::max(1e-7, e.loose[side] * 1.05));
        B.Add(x, a.Oriented(TopAbs_FORWARD));
        B.Add(x, b.Oriented(TopAbs_REVERSED));
        B.Range(x, e.from, e.to);
        widen(a, e.moved[side]->Value(e.from));
        widen(b, e.moved[side]->Value(e.to));
      }
    TopoDS_Shell shell;
    B.MakeShell(shell);
    for (size_t i = 0; i < faces_.size(); i++) {
      Face& f = faces_[i];
      TopoDS_Face n;
      B.MakeFace(n, f.moved, 1e-6);
      for (auto& w : f.wires) {
        TopoDS_Wire wire;
        B.MakeWire(wire);
        for (auto& q : w) {
          if (q.first < 0) {
            tip(B, tips_[q.second], f, wire, corner);
            continue;
          }
          Edge& e = edges_[q.first];
          const Use& u = e.uses[q.second];
          TopoDS_Edge& x = e.is[e.apart() ? q.second : 0];
          const double tol = BRep_Tool::Tolerance(x);
          if (e.uses[0].face == e.uses[1].face) {  // a seam: its own curve on either side
            const int fwd = e.uses[0].reversed != (f.sign < 0) ? 1 : 0;
            B.UpdateEdge(x, e.uses[fwd].at, e.uses[1 - fwd].at, f.moved, here, tol);
          } else {
            B.UpdateEdge(x, u.at, f.moved, here, tol);
          }
          const bool back = u.reversed != (f.sign < 0);
          B.Add(wire, x.Oriented(back ? TopAbs_REVERSED : TopAbs_FORWARD));
        }
        wire.Closed(true);
        B.Add(n, wire);
      }
      if (f.sign < 0) n.Orientation(TopAbs_REVERSED);
      B.Add(shell, n);
    }
    for (auto& t : tips_) {
      if (!t.open) continue;
      gp_Vec middle(0, 0, 0);
      for (int i = 0; i < 16; i++) {
        const auto q = t.at->Value(t.from + (t.to - t.from) * i / 16);
        middle += normal(faces_[t.face], q.X(), q.Y());
      }
      const Face& f = faces_[t.face];
      // Seen from the tip the face must fall away: an inner tip has no cap.
      const gp_Vec in(points_[t.vertex], f.surface->Value((f.u0 + f.u1) / 2, (f.v0 + f.v1) / 2));
      if (middle.Magnitude() < 1e-6 || middle.Dot(in) > 0)
        throw Unusable("an inner tip cannot be moved");
      piece(B, shell, t.vertex, {{t.is, t.reversed != (f.sign < 0)}}, middle);
    }
    // The roundings, and between two that follow each other the arc they share.
    std::map<std::array<int, 3>, TopoDS_Edge> arcs;        // vertex, group, group
    std::map<std::array<int, 3>, std::vector<bool>> runs;  // how the roundings run along it
    for (auto& e : edges_) {
      if (!e.sharp) continue;
      TopoDS_Edge end[2];
      Handle(Geom2d_Curve) across[2];
      bool there[2] = {false, false}, turned[2] = {false, false};
      const bool mirrored = e.along.Crossed(e.across) < 0;  // on it, seen from outside
      for (int s = 0; s < 2; s++) {
        const int v = s ? e.end : e.start;
        const int g = group_[v][e.uses[0].face], h = group_[v][e.uses[1].face];
        if (g == h) continue;  // the edge ends there: its two sides meet again
        const std::array<int, 3> key{v, std::min(g, h), std::max(g, h)};
        auto it = arcs.find(key);
        const gp_Vec a = away_[v][key[1]], b = away_[v][key[2]];
        const double turn = std::atan2(a.Crossed(b).Magnitude(), a.Dot(b));
        if (it == arcs.end()) {
          const gp_Ax2 plane(points_[v], gp_Dir(a.Crossed(b)), gp_Dir(a));
          TopoDS_Edge x;
          B.MakeEdge(x, new Geom_Circle(plane, by_), 2e-6);
          B.Add(x, corner[v][key[1]].Oriented(TopAbs_FORWARD));
          B.Add(x, corner[v][key[2]].Oriented(TopAbs_REVERSED));
          B.Range(x, 0, turn);
          it = arcs.insert({key, x}).first;
        }
        there[s] = true;
        turned[s] = g != key[1];
        end[s] = it->second;
        // on the rounding the arc is the straight line across its end
        const double t = s ? e.to : e.from;
        auto place = [&](double w) {
          const double x = e.pace(w, turn);
          return e.on(t, turned[s] ? 1 - x : x);
        };
        Handle(Geom2d_Curve) line;
        if (e.rational) {
          const auto p = even(0, turn, 32);
          std::vector<double> d;
          for (double x : p) {
            const gp_Pnt2d q = place(x / turn);
            d.push_back(q.X());
            d.push_back(q.Y());
          }
          const Knots kn = spline(p, {}, 2, d);
          TColgp_Array1OfPnt2d poles(1, (int)p.size());
          for (size_t i = 0; i < p.size(); i++)
            poles((int)i + 1) = gp_Pnt2d(d[2 * i], d[2 * i + 1]);
          line = new Geom2d_BSplineCurve(poles, kn.reals(), kn.counts(), 3);
        } else {
          TColgp_Array1OfPnt2d ends(1, 2);
          ends(1) = place(0);
          ends(2) = place(1);
          TColStd_Array1OfReal kn(1, 2);
          kn(1) = 0;
          kn(2) = turn;
          TColStd_Array1OfInteger mu(1, 2);
          mu.Init(2);
          line = new Geom2d_BSplineCurve(ends, kn, mu, 1);
        }
        double off = 0;
        for (int i = 0; i <= 100; i++) {
          const double w = i / 100.;
          const gp_Pnt x = points_[v].Translated(between(a, b, w) * by_);
          const gp_Pnt2d q = line->Value(turn * w);
          off = std::max(off, x.Distance(e.round->Value(q.X(), q.Y())));
        }
        across[s] = line;
        const double tol = std::max(BRep_Tool::Tolerance(end[s]), off * 1.05);
        if (s && there[0] && end[0].IsSame(end[1])) {
          // The edge is a ring: the rounding meets itself, on either side of the one arc.
          const bool first = turned[1] == mirrored;
          B.UpdateEdge(end[1], across[first], across[!first], e.round, here, tol);
        } else {
          B.UpdateEdge(end[s], across[s], e.round, here, tol);
        }
        for (int k : {key[1], key[2]})
          if (BRep_Tool::Tolerance(corner[v][k]) < off * 1.05)
            B.UpdateVertex(corner[v][k], off * 1.05);
      }
      for (int side = 0; side < 2; side++) {
        const gp_Lin2d l(e.on(0, side), gp_Dir2d(e.along));
        B.UpdateEdge(e.is[side], new Geom2d_Line(l), e.round, here,
                     BRep_Tool::Tolerance(e.is[side]));
      }
      TopoDS_Face n;
      B.MakeFace(n, e.round, 1e-6);
      TopoDS_Wire wire;
      B.MakeWire(wire);
      B.Add(wire, e.is[0].Oriented(TopAbs_FORWARD));
      for (int s = 1; s >= 0; s--) {
        if (there[s]) {
          B.Add(wire, end[s].Oriented((s == 1) != turned[s] ? TopAbs_FORWARD : TopAbs_REVERSED));
        } else {
          const int v = s ? e.end : e.start;
          const TopoDS_Vertex p = corner[v][group_[v][e.uses[0].face]];
          TopoDS_Edge point;
          B.MakeEdge(point);
          const gp_Lin2d l(e.on(s ? e.to : e.from, 0), gp_Dir2d(e.across));
          B.UpdateEdge(point, new Geom2d_Line(l), e.round, here, 1e-7);
          B.Add(point, p.Oriented(TopAbs_FORWARD));
          B.Add(point, p.Oriented(TopAbs_REVERSED));
          B.Range(point, 0, e.across.Magnitude());
          B.Degenerated(point, true);
          B.Add(wire, point.Oriented(s ? TopAbs_FORWARD : TopAbs_REVERSED));
        }
        if (s == 1) B.Add(wire, e.is[1].Oriented(TopAbs_REVERSED));
      }
      wire.Closed(true);
      // Its first side borders the first face, so it runs against that one's border.
      const bool back = !e.uses[0].reversed;
      B.Add(n, mirrored ? wire.Reversed() : wire);
      if (back != mirrored) n.Orientation(TopAbs_REVERSED);
      B.Add(shell, n);
      for (int s = 0; s < 2; s++)
        if (there[s]) {
          const int v = s ? e.end : e.start;
          const int g = group_[v][e.uses[0].face], h = group_[v][e.uses[1].face];
          runs[{v, std::min(g, h), std::max(g, h)}].push_back(((s == 1) != turned[s]) != back);
        }
    }
    // Where three or more roundings meet, a piece of a ball closes the corner.
    std::map<int, std::vector<std::array<int, 3>>> open;
    for (auto& r : runs)
      if (r.second.size() == 1) open[r.first[0]].push_back(r.first);
    std::vector<bool> inner(points_.size());
    for (auto& e : edges_)
      if (e.inner) inner[e.start] = inner[e.end] = true;
    for (auto& v : open) {
      try {
        ball(B, shell, v.first, v.second, arcs, runs);
      } catch (const Unusable&) {
        if (!inner[v.first]) throw;  // at an inner edge they end inside the grown part
      }
    }
    shell.Closed(true);
    TopoDS_Solid r;
    B.MakeSolid(r);
    B.Add(r, shell);
    return r;
  }

  // Whether the cell lies within the distance of the part.
  bool belongs(const TopoDS_Solid& cell) const {
    BRepClass3d_SolidClassifier in(cell);
    Handle(IntTools_Context) context = new IntTools_Context;
    for (TopExp_Explorer f(cell, TopAbs_FACE); f.More(); f.Next()) {
      const TopoDS_Face face = TopoDS::Face(f.Current());
      gp_Pnt p;
      gp_Pnt2d q;
      if (BOPTools_AlgoTools3D::PointInFace(face, p, q, context)) continue;
      gp_Dir n;
      if (!BOPTools_AlgoTools3D::GetNormalToSurface(BRep_Tool::Surface(face), q.X(), q.Y(), n))
        continue;
      for (const double step : {1e-3, -1e-3, 1e-4, -1e-4}) {
        const gp_Pnt x = p.Translated(gp_Vec(n) * step);
        in.Perform(x, 1e-6);
        if (in.State() != TopAbs_IN) continue;
        BRepExtrema_DistShapeShape far(BRepBuilderAPI_MakeVertex(x).Vertex(), solid_);
        if (!far.IsDone() || std::abs(far.Value() - by_) < 5e-6) continue;
        return far.Value() < by_;
      }
    }
    throw Unusable("a crease beside a sharp inner edge is too narrow");
  }

  // The two edges of a face that is all length and no width, which cutting can leave behind.
  static std::vector<TopoDS_Edge> lens(const TopoDS_Shape& face) {
    std::vector<TopoDS_Edge> e;
    for (TopExp_Explorer x(face, TopAbs_EDGE); x.More(); x.Next())
      e.push_back(TopoDS::Edge(x.Current()));
    if (e.size() != 2 || e[0].IsSame(e[1])) return {};
    double from[2], to[2];
    Handle(Geom_Curve) c[2];
    for (int k = 0; k < 2; k++) {
      if (BRep_Tool::Degenerated(e[k])) return {};
      c[k] = BRep_Tool::Curve(e[k], from[k], to[k]);
      if (c[k].IsNull()) return {};
    }
    for (int i = 1; i < 16; i++) {
      const gp_Pnt p = c[0]->Value(from[0] + (to[0] - from[0]) * i / 16);
      double near = 1e300;
      for (int j = 0; j <= 256; j++)
        near = std::min(near, p.Distance(c[1]->Value(from[1] + (to[1] - from[1]) * j / 256)));
      const double step = c[1]->Value(from[1]).Distance(c[1]->Value(to[1])) / 256;
      if (near > 1e-6 + step) return {};
    }
    return e;
  }
  // Without such faces: their neighbours on either side meet in one of the two edges.
  static std::vector<TopoDS_Shape> withoutLenses(std::vector<TopoDS_Shape> faces) {
    BRep_Builder B;
    for (size_t i = 0; i < faces.size(); i++) {
      const auto e = lens(faces[i]);
      if (e.empty()) continue;
      TopoDS_Vertex a[2], b[2];
      TopExp::Vertices(e[0], a[0], a[1]);
      TopExp::Vertices(e[1], b[0], b[1]);
      const bool with = a[0].IsSame(b[0]) && a[1].IsSame(b[1]);
      if (!with && !(a[0].IsSame(b[1]) && a[1].IsSame(b[0]))) continue;
      faces.erase(faces.begin() + i--);
      for (auto& f : faces) {
        TopExp_Explorer x(f, TopAbs_EDGE);
        while (x.More() && !x.Current().IsSame(e[1])) x.Next();
        if (!x.More()) continue;
        TopoDS_Face n = TopoDS::Face(f.Oriented(TopAbs_FORWARD).EmptyCopied());
        for (TopExp_Explorer w(f.Oriented(TopAbs_FORWARD), TopAbs_WIRE); w.More(); w.Next()) {
          TopoDS_Shape wire = w.Current().Oriented(TopAbs_FORWARD).EmptyCopied();
          int edges = 0, same = 0;
          for (TopoDS_Iterator q(w.Current().Oriented(TopAbs_FORWARD)); q.More(); q.Next()) {
            TopoDS_Shape edge = q.Value();
            if (edge.IsSame(e[1]))
              edge = e[0].Oriented(with ? edge.Orientation() : TopAbs::Reverse(edge.Orientation()));
            edges++;
            same += edge.IsSame(e[0]);
            B.Add(wire, edge);
          }
          if (edges == 2 && same == 2) continue;  // it was a hole of the same shape
          wire.Closed(true);
          B.Add(n, wire.Oriented(w.Current().Orientation()));
        }
        ShapeFix_Edge().FixAddPCurve(TopoDS::Edge(e[0].Oriented(TopAbs_FORWARD)), n, false, 1e-6);
        B.UpdateEdge(e[0], 1.1e-6);
        for (auto& v : a)
          if (BRep_Tool::Tolerance(v) < 1.1e-6) B.UpdateVertex(v, 1.1e-6);
        f = n.Oriented(f.Orientation());
      }
    }
    return faces;
  }

  // What closes to a solid: every edge between two faces.
  static TopoDS_Shape closed(const std::vector<TopoDS_Shape>& pieces) {
    const std::vector<TopoDS_Shape> faces = withoutLenses(pieces);
    BRep_Builder B;
    TopoDS_Compound all;
    B.MakeCompound(all);
    TopTools_IndexedMapOfShape edges;
    std::vector<int> sides;
    for (auto& f : faces) {
      B.Add(all, f);
      for (TopExp_Explorer e(f, TopAbs_EDGE); e.More(); e.Next()) {
        if (BRep_Tool::Degenerated(TopoDS::Edge(e.Current()))) continue;
        const int k = edges.Add(e.Current());
        if (k > (int)sides.size()) sides.push_back(0);
        sides[k - 1]++;
      }
    }
    if (sides.empty() || std::any_of(sides.begin(), sides.end(), [](int n) { return n != 2; }))
      throw Unusable("its faces do not close beside a sharp inner edge");
    TopTools_ListOfShape blocks;
    BOPTools_AlgoTools::MakeConnexityBlocks(all, TopAbs_EDGE, TopAbs_FACE, blocks);
    TopoDS_Solid r;
    B.MakeSolid(r);
    for (const TopoDS_Shape& b : blocks) {
      TopoDS_Shell shell;
      B.MakeShell(shell);
      for (TopExp_Explorer f(b, TopAbs_FACE); f.More(); f.Next()) B.Add(shell, f.Current());
      shell.Closed(true);
      B.Add(r, shell);
    }
    return r;
  }

  // A place well inside a face, and the direction of its surface there. For a splinter the kernel
  // may not find one: then the middle of its largest triangle.
  static bool within(const TopoDS_Face& face, const Handle(IntTools_Context) & context, gp_Pnt& p,
                     gp_Dir& n) {
    const auto surface = BRep_Tool::Surface(face);
    gp_Pnt2d q;
    if (BOPTools_AlgoTools3D::PointInFace(face, p, q, context)) {
      BRep_Builder B;
      TopoDS_Face own = TopoDS::Face(face.EmptyCopied());
      for (TopExp_Explorer w(face, TopAbs_WIRE); w.More(); w.Next()) B.Add(own, w.Current());
      BRepMesh_IncrementalMesh mesh(own, .01, false, .1, false);
      TopLoc_Location at;
      const auto t = BRep_Tool::Triangulation(own, at);
      if (t.IsNull() || !t->HasUVNodes()) return false;
      double most = 0;
      for (int i = 1; i <= t->NbTriangles(); i++) {
        int a, b, c;
        t->Triangle(i).Get(a, b, c);
        const gp_Vec x(t->Node(a), t->Node(b)), y(t->Node(a), t->Node(c));
        const double area = x.Crossed(y).Magnitude();
        if (area <= most) continue;
        most = area;
        q = gp_Pnt2d((t->UVNode(a).XY() + t->UVNode(b).XY() + t->UVNode(c).XY()) / 3);
      }
      if (most == 0) return false;
      p = surface->Value(q.X(), q.Y());
    }
    return BOPTools_AlgoTools3D::GetNormalToSurface(surface, q.X(), q.Y(), n);
  }
  // How far a place is from the part, and the part's place nearest to it. Faces further away than
  // the distance the part grows by do not matter.
  std::pair<double, gp_Pnt> nearest(const gp_Pnt& p, const std::vector<Bnd_Box>& boxes) const {
    std::pair<double, gp_Pnt> r{1e300, p};
    Bnd_Box here;
    here.Add(p);
    here.Enlarge(by_ * 1.01 + 1e-4);
    const TopoDS_Vertex v = BRepBuilderAPI_MakeVertex(p).Vertex();
    for (size_t i = 0; i < faces_.size(); i++) {
      if (boxes[i].IsOut(here)) continue;
      BRepExtrema_DistShapeShape d(v, faces_[i].was);
      if (d.IsDone() && d.NbSolution() > 0 && d.Value() < r.first)
        r = {d.Value(), d.PointOnShape2(1)};
    }
    return r;
  }

  // The grown faces run through each other only around the inner edges, so only those there are
  // cut. Of what comes out, the grown part's own surface is what lies at the distance from the
  // part: the rest is nearer. `wide`: how far round an edge to look, as a multiple of what two flat
  // faces need.
  TopoDS_Shape untangleNear(const TopoDS_Shape& tangled, double near, double wide) const {
    std::vector<Bnd_Box> round;
    for (auto& e : edges_) {
      if (!e.inner) continue;
      double turn = 0;
      for (int i = 0; i <= 8; i++) {
        const double t = e.from + (e.to - e.from) * i / 8;
        turn = std::max(turn, normal(e, 0, t).Angle(normal(e, 1, t)));
      }
      const double reach = wide * by_ / std::max(.1, std::cos(turn / 2));
      const int parts = e.curve->IsKind(STANDARD_TYPE(Geom_Line)) ? 1 : 16;
      for (int i = 0; i < parts; i++) {
        Bnd_Box b;
        for (int j = 0; j <= 4; j++)
          b.Add(e.curve->Value(e.from + (e.to - e.from) * (i + j / 4.) / parts));
        b.Enlarge(reach);
        round.push_back(b);
      }
    }
    std::vector<Bnd_Box> boxes(faces_.size());
    for (size_t i = 0; i < faces_.size(); i++) BRepBndLib::Add(faces_[i].was, boxes[i], false);
    std::vector<TopoDS_Shape> kept, cut;
    for (TopExp_Explorer f(tangled, TopAbs_FACE); f.More(); f.Next()) {
      Bnd_Box b;
      BRepBndLib::Add(f.Current(), b, false);
      const bool there =
          std::any_of(round.begin(), round.end(), [&](const Bnd_Box& r) { return !r.IsOut(b); });
      (there ? cut : kept).push_back(f.Current());
    }
    NeighbourFiller crossings(cut);
    crossings.SetRunParallel(threads_ > 1);  // pair by pair, put together in their order
    crossings.SetFuzzyValue(near);
    crossings.Perform();
    if (crossings.HasErrors()) throw Unusable("its faces cannot be cut along a sharp inner edge");
    BOPAlgo_Builder fuse;
    for (auto& f : cut) fuse.AddArgument(f);
    fuse.SetRunParallel(threads_ > 1);
    fuse.SetFuzzyValue(near);
    fuse.PerformWithFiller(crossings);
    if (fuse.HasErrors()) throw Unusable("its faces cannot be cut along a sharp inner edge");
    Handle(IntTools_Context) context = new IntTools_Context;
    TopTools_IndexedMapOfShape seen;
    for (auto& f : cut) {
      TopTools_ListOfShape pieces = fuse.Modified(f);
      if (pieces.IsEmpty() && !fuse.IsDeleted(f)) pieces.Append(f);
      for (const TopoDS_Shape& piece : pieces) {
        if (seen.Contains(piece)) continue;
        seen.Add(piece);
        const TopoDS_Face face = TopoDS::Face(piece);
        gp_Pnt p;
        gp_Dir n;
        if (!within(face, context, p, n)) {
          if (lens(face).empty())
            throw Unusable("a crease beside a sharp inner edge is too narrow");
          kept.push_back(face);  // `closed` does away with it
          continue;
        }
        const auto [far, from] = nearest(p, boxes);
        if (far < by_ - 5e-6) continue;
        // seen from outside, away from the part
        const bool out = gp_Vec(from, p).Dot(gp_Vec(n)) > 0;
        kept.push_back(face.Oriented(out ? TopAbs_FORWARD : TopAbs_REVERSED));
      }
    }
    return closed(kept);
  }

  // Where two roundings touch before they cross, the kernel can miss how they do. Taking places a
  // little apart as one settles that.
  TopoDS_Shape untangle(const TopoDS_Shape& tangled) const {
    std::string why;
    for (const double wide : {1.2, 4.})
      for (const double near : {0.0, 2e-6}) {
        try {
          const TopoDS_Shape r = untangleNear(tangled, near, wide);
          if (BRepCheck_Analyzer(r).IsValid()) return r;
        } catch (const Unusable& e) {
          why = e.what();
        }
      }
    for (const double near : {0.0, 2e-6, 1e-5, 1e-4}) {
      try {
        return untangle(tangled, near);
      } catch (const Unusable& e) {
        why = e.what();
      }
    }
    throw Unusable(why);
  }
  TopoDS_Shape untangle(const TopoDS_Shape& tangled, double near) const {
    BOPAlgo_MakerVolume cut;
    for (TopExp_Explorer f(tangled, TopAbs_FACE); f.More(); f.Next()) cut.AddArgument(f.Current());
    cut.SetIntersect(true);
    cut.SetRunParallel(false);
    cut.SetFuzzyValue(near);
    cut.SetAvoidInternalShapes(true);  // the ends of the faces inside the grown part
    cut.Perform();
    if (cut.HasErrors()) throw Unusable("its faces cannot be cut along a sharp inner edge");
    // What borders the grown part borders one of its cells, not two.
    TopTools_IndexedMapOfShape known;
    std::vector<std::pair<TopoDS_Shape, int>> uses;
    for (TopExp_Explorer c(cut.Shape(), TopAbs_SOLID); c.More(); c.Next()) {
      if (!belongs(TopoDS::Solid(c.Current()))) continue;
      for (TopExp_Explorer f(c.Current(), TopAbs_FACE); f.More(); f.Next()) {
        if (f.Current().Orientation() > TopAbs_REVERSED) continue;
        const int k = known.Add(f.Current());
        if (k > (int)uses.size()) uses.push_back({f.Current(), 0});
        uses[k - 1].second++;
      }
    }
    std::vector<TopoDS_Shape> faces;
    for (auto& f : uses)
      if (f.second == 1) faces.push_back(f.first);
    return closed(faces);
  }
};

}  // namespace datum_occt::sweep
