// What a builder of ChFi3d says after Compute, and the shape that comes out.
#pragma once
#include "chfi3d_bodies.hxx"

#include <TopOpeBRepBuild_HBuilder.hxx>
#include <TopOpeBRepDS_HDataStructure.hxx>

namespace cf {
/// Write "#" and the FNV-1a hash of the text of a shape instead of the text.
inline bool hashes = false;
inline std::string brep(const TopoDS_Shape &s) {
  std::ostringstream os;
  BRepTools::Write(s, os, false, false, TopTools_FormatVersion_CURRENT);
  std::string t = os.str();
  if (!hashes) return jstr(t);
  uint64_t h = 0xcbf29ce484222325ull;
  for (unsigned char c : t) h = (h ^ c) * 0x100000001b3ull;
  char b[24];
  std::snprintf(b, sizeof b, "\"#%016llx\"", (unsigned long long)h);
  return b;
}

/// The state of `B` after Compute; `es` are the edges it was given.
template <class Builder> void made(L &o, Builder &B, const Body &b, const Index &ix, const std::vector<TopoDS_Edge> &es) {
  o.i(B.IsDone()).i(B.HasResult()).i(B.NbFaultyContours());
  for (int i = 1; i <= B.NbFaultyContours(); ++i) o.i(B.FaultyContour(i));
  o.i(B.NbFaultyVertices());
  for (int i = 1; i <= B.NbFaultyVertices(); ++i) o.i(ix.of(B.FaultyVertex(i)));
  L c;
  for (int i = 1; i <= B.NbElements(); ++i) {
    c.i(B.StripeStatus(i)).i(B.NbComputedSurfaces(i)).n(B.Length(i)).i(ix.of(B.FirstVertex(i))).i(ix.of(B.LastVertex(i)));
    c.n(B.Abscissa(i, B.LastVertex(i))).n(B.RelativeAbscissa(i, B.FirstVertex(i))).i(B.Closed(i)).i(B.ClosedAndTangent(i));
  }
  for (auto &e : es) {
    int k = 0;
    c.i(B.Contains(e)).i(B.Contains(e, k)).i(k);
  }
  o.raw(c.str());
  // The data structure that the builder works on: what Compute does to the tolerances and the ranges of the curves.
  L d;
  const TopOpeBRepDS_DataStructure &ds = B.myDS->DS();
  d.i(ds.NbSurfaces()).i(ds.NbCurves()).i(ds.NbPoints()).i(ds.NbShapes());
  for (int i = 1; i <= ds.NbSurfaces(); ++i) d.n(ds.Surface(i).Tolerance());
  for (int i = 1; i <= ds.NbCurves(); ++i) {
    double f = 0, l = 0;
    bool r = ds.Curve(i).Range(f, l);
    d.n(ds.Curve(i).Tolerance()).i(r).n(r ? f : 0).n(r ? l : 0);
  }
  for (int i = 1; i <= ds.NbPoints(); ++i) d.n(ds.Point(i).Tolerance()).p(ds.Point(i).Point());
  for (int i = 1; i <= ds.NbShapes(); ++i) d.i(ix.of(ds.Shape(i)));
  o.raw(d.str());
  if (B.IsDone()) {
    L g;
    for (TopAbs_ShapeEnum t : {TopAbs_EDGE, TopAbs_VERTEX}) {
      IMap m;
      TopExp::MapShapes(b.s, t, m);
      for (int i = 1; i <= m.Extent(); ++i) g.i(B.Generated(m(i)).Extent());
    }
    o.raw(g.str());
    o.raw(brep(B.Shape()));
  } else if (B.HasResult())
    o.raw(brep(B.BadShape()));
}
}  // namespace cf
