// More families of hlr_check: bodies as datum's designs make them, bodies that touch each other, steps along a helix,
// loose lines beside bodies. Included by hlr_check.cpp, whose helpers it uses.
#include <Geom_TrimmedCurve.hxx>

namespace {
TopoDS_Shape prism(const TopoDS_Wire& w, const gp_Vec& v) { return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w), v); }
TopoDS_Wire poly(const std::vector<gp_Pnt>& pts) {
  BRepBuilderAPI_MakePolygon p;
  for (const gp_Pnt& q : pts) p.Add(q);
  p.Close();
  return p.Wire();
}
TopoDS_Shape hexagon(double s, double h) {
  std::vector<gp_Pnt> p;
  for (int i = 0; i < 6; i++) p.push_back({s / sqrt(3.) * cos(i * M_PI / 3), s / sqrt(3.) * sin(i * M_PI / 3), 0});
  return prism(poly(p), gp_Vec(0, 0, h));
}
TopoDS_Edge helix(double rad, double pitch, double turns, double z, double half_angle = 0) {
  occ::handle<Geom_Surface> c;
  if (half_angle != 0) c = new Geom_ConicalSurface(gp_Ax3(gp_Pnt(0, 0, z), Z), half_angle, rad);
  else c = new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(0, 0, z), Z), rad);
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(2 * M_PI, pitch)), c, 0, turns * hypot(2 * M_PI, pitch));
  BRepLib::BuildCurve3d(e);
  return e;
}
// A profile in the XZ plane swept along a helix.
TopoDS_Shape along_helix(const std::vector<gp_Pnt>& profile, double rad, double pitch, double turns, double z) {
  BRepOffsetAPI_MakePipeShell p(BRepBuilderAPI_MakeWire(helix(rad, pitch, turns, z)).Wire());
  p.SetMode(gp_Dir(0, 0, 1));
  p.Add(poly(profile));
  p.Build();
  p.MakeSolid();
  return p.Shape();
}
TopoDS_Shape bolt(Rnd& r) {
  const double d = r.g(3, 12, 1), p = d < 5 ? 0.5 : d < 9 ? 1.25 : 1.75, l = r.g(8, 25, 1), h = 0.6 * d, depth = 0.6134 * p;
  TopoDS_Shape head;
  switch (r.i(0, 2)) {
    case 0: head = common(hexagon(1.6 * d, h), cone(gp_Pnt(0, 0, -d), Z, 0.8 * d + 0.3 * d + d, 0.8 * d, h + d)); break;
    case 1: head = cut(cyl(gp_Pnt(0, 0, 0), Z, 0.75 * d, d), hlr::moved(hexagon(0.8 * d, d), Z, 0, gp_Vec(0, 0, 0.5 * d))); break;
    default: head = cut(cone(gp_Pnt(0, 0, 0), Z, d / 2, d, d / 2), hlr::moved(hexagon(0.6 * d, d), Z, 0, gp_Vec(0, 0, 0.2 * d))); break;
  }
  TopoDS_Shape shank = cyl(gp_Pnt(0, 0, -l), Z, d / 2, l);
  if (r.one_in(2)) { try { BRepFilletAPI_MakeChamfer c(shank); TopExp_Explorer e(shank, TopAbs_EDGE); for (; e.More(); e.Next()) { BRepAdaptor_Curve a(TopoDS::Edge(e.Current())); if (a.GetType() == GeomAbs_Circle && a.Circle().Location().Z() < -l + 1e-6) { c.Add(depth, TopoDS::Edge(e.Current())); break; } } shank = c.Shape(); } catch (const Standard_Failure&) {} }
  if (!r.one_in(4)) {
    const double r0 = d / 2 - depth, turns = r.one_in(3) ? std::floor((l - 2) / p) : (l - 2) / p;
    const TopoDS_Shape groove = along_helix({{r0, 0, -p / 16}, {r0, 0, p / 16}, {d / 2 + 0.1 * p, 0, p * 0.49}, {d / 2 + 0.1 * p, 0, -p * 0.49}}, d / 2, p, turns, -l - (r.one_in(2) ? p : 0));
    const TopoDS_Shape t = cut(shank, groove);
    if (!t.IsNull() && TopExp_Explorer(t, TopAbs_FACE).More()) shank = t;
  }
  return fuse(head, shank);
}
// Walls, bosses with ribs to the wall, bores through them, all with draft or roundings now and then.
TopoDS_Shape bracket(Rnd& r) {
  const double w = r.g(30, 70, 1), d = r.g(20, 40, 1), t = r.g(2, 5), h = r.g(10, 30, 1);
  TopoDS_Shape s = fuse(block(0, 0, 0, w, d, t), block(0, 0, 0, t, d, h));
  for (int k = r.i(1, 3); k > 0; k--) {
    const double y = r.g(2, d - 4), rt = r.g(1.5, 3), a = r.g(5, w / 2), b = r.g(4, h - 2);
    s = fuse(s, prism(poly({{0, y, 0}, {t + a, y, 0}, {t + a, y, t}, {t, y, t + b}, {0, y, t + b}}), gp_Vec(0, rt, 0)));
  }
  const double x = r.g(w / 2, w - 8), y = d / 2, rb = r.g(3, 6), hb = r.g(4, 15);
  s = fuse(s, r.one_in(2) ? cyl(gp_Pnt(x, y, 0), Z, rb, t + hb) : cone(gp_Pnt(x, y, 0), Z, rb, rb * 0.8, t + hb));
  s = cut(s, cyl(gp_Pnt(x, y, r.one_in(2) ? -1 : t), Z, rb * 0.5, t + hb + 2));
  for (double q : {0.25, 0.75}) s = cut(s, fuse(cyl(gp_Pnt(-1, q * d, h * 0.7), gp_Dir(1, 0, 0), 1.6, t + 2), cone(gp_Pnt(t - 1.5, q * d, h * 0.7), gp_Dir(1, 0, 0), 1.6, 3.1, 1.5)));
  if (r.one_in(2)) s = unify(s);
  if (r.one_in(2)) s = round_some(r, s, r.g(0.5, 1.5, 0.25), 3, r.one_in(2));
  return s;
}
// A closed outline of lines and cubic pieces, as type has it.
TopoDS_Wire glyph(Rnd& r, double x, double size, bool cubic) {
  const double w = 0.55 * size, h = size;
  auto at = [&](double a, double b) { return gp_Pnt(x + a * w, b * h, 0); };
  auto bezier = [&](std::initializer_list<gp_Pnt> l) { NCollection_Array1<gp_Pnt> q(1, int(l.size())); int i = 1; for (const gp_Pnt& p : l) q(i++) = p; return BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(q)); };
  BRepBuilderAPI_MakeWire m;
  if (cubic) {
    // An S-like bow.
    m.Add(bezier({at(0, 0.2), at(0.2, -0.1), at(1.1, -0.1), at(1, 0.3)}));
    m.Add(bezier({at(1, 0.3), at(0.9, 0.7), at(0.2, 0.5), at(0.25, 0.8)}));
    m.Add(bezier({at(0.25, 0.8), at(0.4, 0.95), at(0.8, 0.9), at(0.9, 0.75)}));
    m.Add(BRepBuilderAPI_MakeEdge(at(0.9, 0.75), at(1, 0.9)));
    m.Add(bezier({at(1, 0.9), at(0.7, 1.1), at(0, 1.1), at(0, 0.75)}));
    m.Add(bezier({at(0, 0.75), at(0, 0.4), at(0.8, 0.55), at(0.75, 0.25)}));
    m.Add(bezier({at(0.75, 0.25), at(0.7, 0.05), at(0.2, 0.1), at(0.1, 0.3)}));
    m.Add(BRepBuilderAPI_MakeEdge(at(0.1, 0.3), at(0, 0.2)));
  } else {
    m.Add(BRepBuilderAPI_MakeEdge(at(0, 0), at(0.25, 0)));
    m.Add(BRepBuilderAPI_MakeEdge(at(0.25, 0), at(0.25, 0.4)));
    m.Add(bezier({at(0.25, 0.4), at(1, 0.4), at(1, 0.7)}));
    m.Add(bezier({at(1, 0.7), at(1, 1), at(0.4, 1)}));
    m.Add(BRepBuilderAPI_MakeEdge(at(0.4, 1), at(0, 1)));
    m.Add(BRepBuilderAPI_MakeEdge(at(0, 1), at(0, 0)));
  }
  return m.Wire();
}
TopoDS_Shape text(Rnd& r) {
  const double size = r.g(3, 9, 1), t = r.g(2, 4), rise = r.g(0.4, 1.4, 0.2);
  const int n = r.i(2, 5);
  const bool up = r.one_in(2);
  const double w = n * size * 0.7 + 4;
  TopoDS_Shape s = block(-2, -2, -t, w, size + 4, t);
  if (r.one_in(2)) s = round_some(r, s, 1.5, 1, true);
  for (int k = 0; k < n; k++) {
    TopoDS_Shape g = prism(glyph(r, k * size * 0.7, size, r.one_in(2)), gp_Vec(0, 0, rise));
    if (!up) { gp_Trsf m; m.SetTranslation(gp_Vec(0, 0, -rise)); g = BRepBuilderAPI_Transform(g, m, true); }
    s = up ? fuse(s, g) : cut(s, g);
  }
  return s;
}
TopoDS_Shape turned(Rnd& r) {
  // A turned part with grooves, shoulders, chamfers and roundings, and a bore.
  std::vector<gp_Pnt> p = {{0, 0, 0}};
  double z = 0, x = r.g(3, 8);
  p.push_back({x, 0, 0});
  for (int k = r.i(2, 5); k > 0; k--) {
    z += r.g(1, 6); p.push_back({x, 0, z});
    double y = r.g(2, 10);
    if (y == x) y += 1;
    if (r.one_in(3)) z += r.g(0.5, 2);
    p.push_back({y, 0, z});
    x = y;
  }
  z += r.g(1, 6); p.push_back({x, 0, z}); p.push_back({0, 0, z});
  TopoDS_Shape s = BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(poly(p)), gp_Ax1(gp_Pnt(0, 0, 0), Z));
  if (r.one_in(2)) s = cut(s, cyl(gp_Pnt(0, 0, r.one_in(2) ? -1 : z / 2), Z, 1, z + 2));
  if (r.one_in(2)) s = round_some(r, s, 0.4, 2, false);
  if (r.one_in(3)) s = cut(s, BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(0, 0, z / 2), Z), 5, 1));
  if (r.one_in(3)) s = cut(s, block(-1, 0, z * 0.6, 2, 12, 3));
  return s;
}
TopoDS_Shape gear(Rnd& r) {
  // Spline flanks between two circles.
  const int n = r.i(8, 18);
  const double ro = 10, ri = 8, k = M_PI / n;
  BRepBuilderAPI_MakeWire m;
  auto at = [](double q, double a) { return gp_Pnt(q * cos(a), q * sin(a), 0); };
  for (int i = 0; i < n; i++) {
    const double a = 2 * k * i;
    const gp_Pnt b0 = at(ri, a), b1 = at(ro, a + 0.35 * k), b2 = at(ro, a + 0.75 * k), b3 = at(ri, a + 1.1 * k), b4 = at(ri, a + 2 * k);
    m.Add(BRepBuilderAPI_MakeEdge(hlr::spline({b0, at(8.7, a + 0.12 * k), at(9.4, a + 0.22 * k), b1}, false)));
    m.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(b1, at(ro, a + 0.55 * k), b2).Value()));
    m.Add(BRepBuilderAPI_MakeEdge(hlr::spline({b2, at(9.4, a + 0.88 * k), at(8.7, a + 0.98 * k), b3}, false)));
    m.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(b3, at(ri, a + 1.5 * k), b4).Value()));
  }
  TopoDS_Shape s = prism(m.Wire(), gp_Vec(0, 0, r.g(2, 8)));
  s = cut(s, cyl(gp_Pnt(0, 0, -1), Z, r.g(1.5, 4), 12));
  if (r.one_in(2)) s = fuse(s, cut(cyl(gp_Pnt(0, 0, 0), Z, 5, 12), cyl(gp_Pnt(0, 0, -1), Z, 2, 14)));
  return s;
}
TopoDS_Shape spring(Rnd& r) {
  const double rad = r.g(4, 8), wire = r.g(0.5, 1.5, 0.25), pitch = 2 * wire + r.g(0.5, 3), turns = r.one_in(2) ? r.i(1, 3) : r.u(0.6, 3.4);
  const TopoDS_Edge e = helix(rad, pitch, turns, 0);
  BRepOffsetAPI_MakePipeShell p(BRepBuilderAPI_MakeWire(e).Wire());
  p.SetMode(gp_Dir(0, 0, 1));
  BRepAdaptor_Curve c(e);
  gp_Pnt q; gp_Vec t; c.D1(c.FirstParameter(), q, t);
  p.Add(r.one_in(2) ? BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(q, gp_Dir(t)), wire))).Wire() : poly({{rad - wire, 0, -wire}, {rad + wire, 0, -wire}, {rad + wire, 0, wire}, {rad - wire, 0, wire}}));
  p.Build();
  p.MakeSolid();
  TopoDS_Shape s = p.Shape();
  if (r.one_in(3)) s = cut(s, block(-20, -20, -20, 40, 40, 20));
  if (r.one_in(3)) s = fuse(s, cyl(gp_Pnt(0, 0, -wire), Z, rad, turns * pitch + 2 * wire));
  return s;
}
TopoDS_Shape design(Rnd& r) {
  TopoDS_Shape s;
  switch (r.i(0, 8)) {
    case 0: case 1: s = bolt(r); break;
    case 2: case 3: s = bracket(r); break;
    case 4: s = text(r); break;
    case 5: s = turned(r); break;
    case 6: s = gear(r); break;
    case 7: s = spring(r); break;
    default: s = housing(r); break;
  }
  if (r.one_in(5)) {
    // One half and its mirror image.
    gp_Trsf t; t.SetMirror(gp_Ax2(gp_Pnt(0, 0, 0), r.one_in(2) ? gp_Dir(1, 0, 0) : gp_Dir(0, 1, 0)));
    const TopoDS_Shape m = BRepBuilderAPI_Transform(s, t, r.one_in(2));
    s = r.one_in(2) ? fuse(s, m) : m;
  }
  if (r.one_in(6)) { gp_Trsf t; t.SetRotation(gp_Ax1(gp_Pnt(3, 0, 0), r.dir()), r.u(-3, 3)); s = s.Moved(TopLoc_Location(t)); }
  return s;
}
// One turn, or a few, of a step: its ends lie above each other, joined by an upright edge.
TopoDS_Shape ramp(Rnd& r) {
  const double pitch = r.g(1, 5), ri = r.g(1, 4), ro = ri + r.g(1, 5), turns = r.one_in(3) ? r.i(1, 3) : r.one_in(2) ? r.u(0.3, 1.3) : 1;
  const double h = r.one_in(2) ? pitch : r.u(0.2, 0.95) * pitch;
  TopoDS_Shape s = along_helix({{ri, 0, 0}, {ro, 0, 0}, {ro, 0, h}, {ri, 0, h}}, ro, pitch, turns, 0);
  if (r.one_in(2)) s = fuse(s, cyl(gp_Pnt(0, 0, 0), Z, ri, pitch * (turns + 1)));
  else if (r.one_in(2)) s = cut(cyl(gp_Pnt(0, 0, 0), Z, ro, pitch * (turns + 1)), s);
  return s;
}
TopoDS_Shape sized(Rnd& r) {
  gp_Trsf t;
  t.SetScale(gp_Pnt(0, 0, 0), std::pow(10, r.u(-3, 3)));
  return BRepBuilderAPI_Transform(design(r), t, true);
}

// Bodies that lie on each other, touch in a line or a point, fill a bore without play.
std::vector<hlr::Body> touching(Rnd& r) {
  std::vector<TopoDS_Shape> v;
  const double a = r.g(2, 6), h = r.g(3, 9);
  switch (r.i(0, 7)) {
    case 0: v = {block(0, 0, 0, 10, 10, 4), block(r.g(-5, 5), r.g(-5, 5), 4, 10, 10, h), cyl(gp_Pnt(5, 5, 4 + h), Z, a, h)}; break;
    case 1: v = {cut(block(-10, -10, 0, 20, 20, h), cyl(gp_Pnt(0, 0, -1), Z, a, h + 2)), cyl(gp_Pnt(0, 0, r.g(-3, 3)), Z, a, r.one_in(2) ? h : h + 4)}; break;
    case 2: v = {block(-10, -10, -3, 20, 20, 3), BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, a), a), BRepPrimAPI_MakeSphere(gp_Pnt(2 * a, 0, a), a)}; break;
    case 3: v = {cyl(gp_Pnt(0, 0, 0), Z, a, h), cyl(gp_Pnt(2 * a, 0, 0), Z, a, h), cyl(gp_Pnt(a, a * sqrt(3.), r.g(0, 3)), Z, a, h)}; break;
    case 4: v = {cone(gp_Pnt(0, 0, 0), Z, a, a + 3, 3), cut(block(-12, -12, 0, 24, 24, 3), cone(gp_Pnt(0, 0, 0), Z, a, a + 3, 3))}; break;
    case 5: v = {BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), a), cut(block(-9, -9, -9, 18, 18, 9), BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), a))}; break;
    case 6: { const TopoDS_Shape s = design(r); v = {s, s}; break; }
    default: v = {BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(0, 0, 0), Z), a + 2, 1), cyl(gp_Pnt(0, 0, -3), Z, a + 1, 6), cut(cyl(gp_Pnt(0, 0, -3), Z, a + 5, 6), cyl(gp_Pnt(0, 0, -4), Z, a + 3, 8))}; break;
  }
  std::vector<hlr::Body> out;
  gp_Trsf t;
  if (r.one_in(3)) t.SetRotation(gp_Ax1(gp_Pnt(1, 2, 3), r.dir()), r.u(-3, 3));
  for (const TopoDS_Shape& s : v) out.push_back(hlr::body("b", s.Moved(TopLoc_Location(t))));
  return out;
}
// Bodies, and beside them a shape of loose lines, as the drawing of an exploded view has them.
std::vector<hlr::Body> with_lines(Rnd& r) {
  std::vector<hlr::Body> out;
  const TopoDS_Shape p = design(r);
  out.push_back(hlr::body("b0", p));
  gp_Trsf t; t.SetTranslation(gp_Vec(r.g(-9, 9), r.g(-9, 9), r.g(10, 40)));
  out.push_back(hlr::body("b1", r.one_in(2) ? p.Moved(TopLoc_Location(t)) : design(r).Moved(TopLoc_Location(t))));
  BRep_Builder b; TopoDS_Compound c; b.MakeCompound(c);
  for (int k = r.i(1, 6); k > 0; k--) {
    const gp_Pnt a(r.g(-10, 30), r.g(-10, 30), r.g(-20, 5));
    b.Add(c, BRepBuilderAPI_MakeEdge(a, r.one_in(2) ? a.Translated(gp_Vec(r.axis()) * r.g(5, 60)) : a.Translated(gp_Vec(r.dir()) * 40.)).Shape());
  }
  out.push_back(hlr::body("lines", c));
  return out;
}

// Round bodies whose seam is the border of what is seen, or lies a hair beside it: turned about their axis by an angle
// that is 0 or tiny, and seen across the axis. Alone, with cuts through the seam, with a second body before or behind.
std::vector<hlr::Body> seams(Rnd& r, gp_Dir& n, gp_Dir& x) {
  const double a = r.g(2, 6), b = r.u(0.2, 0.9) * a;
  auto round_body = [&]() -> TopoDS_Shape {
    switch (r.i(0, 6)) {
      case 0: case 1: return BRepPrimAPI_MakeTorus(a, b);
      case 2: return BRepPrimAPI_MakeSphere(a);
      case 3: return BRepPrimAPI_MakeCylinder(a, r.g(2, 10));
      case 4: return BRepPrimAPI_MakeCone(a, r.one_in(2) ? 0 : a / 2, r.g(2, 10));
      case 5: return hlr::turned_spline();
      default: return turned(r);
    }
  };
  TopoDS_Shape s = round_body();
  switch (r.i(0, 5)) {
    case 0: s = cut(s, cyl(gp_Pnt(-20, 0, r.g(-1, 1)), gp_Dir(1, 0, 0), r.g(0.5, 1.5), 40)); break;
    case 1: s = cut(s, block(0, r.one_in(2) ? -20 : 0, -20, 20, 20, 40)); break;
    case 2: s = fuse(s, cyl(gp_Pnt(0, 0, r.g(-2, 2)), gp_Dir(1, 0, 0), 1, 12)); break;
    default: break;
  }
  const double tiny[] = {0, 0, 0, 1e-16, 1e-13, 1e-11, 1e-9, 1e-8, 1e-7, 1e-6, 1e-5, 1e-4, 1e-3};
  const double turn = (r.one_in(2) ? 1 : -1) * tiny[r.i(0, 12)] + M_PI / 2 * r.i(0, 3), lean = r.one_in(3) ? tiny[r.i(0, 12)] : 0;
  if (r.one_in(2)) s = hlr::moved(s, Z, turn * 180 / M_PI);
  else { gp_Trsf t; t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), Z), turn); s = s.Moved(TopLoc_Location(t)); }
  std::vector<hlr::Body> out = {hlr::body("b0", s)};
  const int more = r.i(0, 5);
  if (more == 0) out.push_back(hlr::body("b1", hlr::moved(round_body(), Z, 90 * r.i(0, 3), gp_Vec(r.g(-6, 6), -20, r.g(-6, 6)))));
  if (more == 1) out.push_back(hlr::body("b1", block(r.g(-6, 0), 20, r.g(-6, 0), r.g(2, 9), 3, r.g(2, 9))));
  n = gp_Dir(sin(r.one_in(2) ? turn : 0), -cos(r.one_in(2) ? turn : 0), lean);
  x = gp_Dir(gp_Vec(0, 0, 1).Crossed(gp_Vec(n)));
  return out;
}
}  // namespace
