// More bodies made by chance for step_check, most of them with poles: holes with a drill's tip, domes, sockets, turned arcs,
// balls that lie any way and are cut beside, at and through their pole, cavities, rounded and offset blocks, bodies that share faces.
//   step_check2 gen FIRST LAST DIR    as step_check does it; its `back`, `read` and `measure` do the rest
#define main step_check_main
#include "step_check.cpp"
#undef main

#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepOffset_Mode.hxx>

static gp_Dir any_dir() {
  static const gp_Dir nice[] = {gp::DX(), gp::DY(), gp::DZ(), gp::DX().Reversed(), gp::DY().Reversed(), gp::DZ().Reversed()};
  if (is_nice) return nice[whole(0, 5)];
  gp_Vec v;
  do v = gp_Vec(real(-1, 1), real(-1, 1), real(-1, 1));
  while (v.Magnitude() < 0.1);
  return gp_Dir(v);
}
static gp_Trsf turn(const gp_Dir& d, const double a) {
  gp_Trsf t;
  t.SetRotation(gp_Ax1(gp_Pnt(), d), a);
  return t;
}
static gp_Trsf shift_by(const double x, const double y, const double z) {
  gp_Trsf t;
  t.SetTranslation(gp_Vec(x, y, z));
  return t;
}
// The z axis goes to `d`, and before that everything is turned about it.
static gp_Trsf axis_to(const gp_Dir& d, const double a) {
  gp_Trsf t;
  if (!d.IsParallel(gp::DZ(), 1e-9)) t.SetRotation(gp_Ax1(gp_Pnt(), gp::DZ().Crossed(d)), gp::DZ().Angle(d));
  else if (d.IsOpposite(gp::DZ(), 1e-9)) t.SetRotation(gp::OX(), M_PI);
  return t * turn(gp::DZ(), a);
}
static double any_turn() { return is_nice ? M_PI / 2 * whole(0, 3) : real(0, 2 * M_PI); }

// A ball about the origin whose axis lies anywhere.
static Body ball(const double r) {
  const gp_Dir d = any_dir();
  return move({BRepPrimAPI_MakeSphere(r).Shape(), of([=](const gp_Pnt& p) { return p.Distance(gp_Pnt()) - r; }), say("ball", {r, d.X(), d.Y(), d.Z()})},
              axis_to(d, any_turn()), "axis", chance(0.5));
}
// An outline of points and arcs in the half plane x >= 0 (x, z), turned about z.
static Body lathe(const std::vector<TopoDS_Edge>& edges, const double a, const std::string& text) {
  const Outline o = outline_of(edges);
  std::vector<gp_Pnt> poly;
  for (const gp_Pnt& q : o.poly) poly.push_back(gp_Pnt(q.X(), q.Z(), 0));
  const TopoDS_Face f = BRepBuilderAPI_MakeFace(gp_Pln(gp::ZOX()), o.w, true);
  TopoDS_Shape s = a >= 2 * M_PI ? BRepPrimAPI_MakeRevol(f, gp::OZ()).Shape() : BRepPrimAPI_MakeRevol(f, gp::OZ(), a).Shape();
  GProp_GProps v;
  BRepGProp::VolumeProperties(s, v);
  if (v.Mass() < 0) s.Reverse();
  return {s, of([=](const gp_Pnt& q) { return std::max(from_outline(poly, std::hypot(q.X(), q.Y()), q.Z()), wedge(q, a)); }), text};
}
static TopoDS_Edge line(const double x1, const double z1, const double x2, const double z2) {
  return BRepBuilderAPI_MakeEdge(gp_Pnt(x1, 0, z1), gp_Pnt(x2, 0, z2)).Edge();
}
static TopoDS_Edge arc(const double x1, const double z1, const double xm, const double zm, const double x2, const double z2) {
  return BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(gp_Pnt(x1, 0, z1), gp_Pnt(xm, 0, zm), gp_Pnt(x2, 0, z2)).Value()).Edge();
}

// What a drill leaves: a cylinder with a tip, the tip below 0, or with a round end.
static Body drill(const double r, const double deep, const bool is_round) {
  const double tip = r * (is_nice ? 1. : 0.6008606190275604);
  if (is_round) return lathe({arc(0, -r, r * std::sqrt(0.5), -r * std::sqrt(0.5), r, 0), line(r, 0, r, deep), line(r, deep, 0, deep), line(0, deep, 0, -r)}, 2 * M_PI, say("ballnose", {r, deep}));
  return lathe({line(0, -tip, r, 0), line(r, 0, r, deep), line(r, deep, 0, deep), line(0, deep, 0, -tip)}, 2 * M_PI, say("drill", {r, deep}));
}
static Body drilled() {
  const double a = whole(20, 60), b = whole(20, 60), c = whole(8, 25);
  Body s = plain_box(a, b, c);
  for (int n = whole(1, 4); n > 0; --n) {
    const double r = size(1, 5), z = whole(0, int(c) - 2);
    const Body t = move(drill(r, 60, chance(0.4)), turn(gp::DZ(), any_turn()), "turn", true);
    const double x = whole(-int(a) / 2, int(a) / 2), y = whole(-int(b) / 2, int(b) / 2);
    if (chance(0.7)) s = join(s, move(t, shift_by(x, y, z), "at", true), 1);
    else s = join(s, move(t, shift_by(x / 2, 0, c / 2) * turn(gp::DX(), is_nice ? M_PI / 2 : real(0.3, 2.8)), "side", true), 1);
  }
  return s;
}
static Body dome() {
  const double r = size(2, 8);
  Body b;
  const int kind = whole(0, 3);
  if (kind == 0) {  // A capsule of its parts.
    const double h = size(2, 9);
    b = join(join(plain_cylinder(r, h), ball(r), 0), move(ball(r), shift_by(0, 0, h), "up", true), 0);
  } else if (kind == 1) {  // Sockets in a block, the middle of the ball on its face, above it or on an edge.
    b = plain_box(whole(6, 30), whole(6, 30), 12);
    for (int n = whole(1, 3); n > 0; --n) b = join(b, move(ball(r), shift_by(whole(-6, 6), whole(-6, 6), chance(0.5) ? 12 : 12 + real(-0.8, 0.8) * r), "socket", true), chance(0.8) ? 1 : 0);
  } else if (kind == 2) {  // Balls that cross each other.
    b = ball(r);
    for (int n = whole(1, 2); n > 0; --n) {
      const gp_Vec v = gp_Vec(any_dir()) * (is_nice ? r : real(0.3, 1.5) * r);
      b = join(b, move(ball(size(2, 8)), shift_by(v.X(), v.Y(), v.Z()), "to", true), whole(0, 2));
    }
  } else {  // A ball with bores through its middle or beside it, any way.
    b = ball(r);
    for (int n = whole(1, 3); n > 0; --n) {
      const double q = chance(0.3) ? 0 : real(0, 0.6) * r;
      b = join(b, move(at(plain_cylinder(r * real(0.1, 0.45), 40), q, 0, chance(0.6) ? -20 : 0), axis_to(any_dir(), any_turn()), "bore", true), 1);
    }
  }
  return b;
}
// Arcs whose middle is not on the axis: lemons, apples, rings that touch the axis, pears.
static Body turned_arc() {
  const double a = part_of_turn(), r = size(3, 7);
  const int kind = whole(0, 4);
  if (kind == 0) {  // A lemon: an arc about a chord.
    const double bulge = real(0.2, 0.95) * r;
    return lathe({arc(0, -r, bulge, 0, 0, r), line(0, r, 0, -r)}, a, say("lemon", {r, bulge, a}));
  }
  if (kind == 1) {  // An apple: more than half of a circle.
    const double x = real(0.2, 0.8) * r, z = std::sqrt(r * r - x * x);
    return lathe({arc(0, -z, x + r, 0, 0, z), line(0, z, 0, -z)}, a, say("apple", {r, x, a}));
  }
  if (kind == 2) {  // A lens or a drop: arcs and lines to the axis.
    const double w = size(2, 6), h = real(0.3, 1.) * w;
    return lathe({arc(0, -h, w * 0.6, -h * 0.7, w, 0), line(w, 0, 0, h), line(0, h, 0, -h)}, a, say("drop", {w, h, a}));
  }
  if (kind == 3) {  // A dome on a neck, its arc beginning on the axis with a level tangent.
    const double h = size(2, 6), c = r * std::sqrt(0.5);
    return lathe({line(0, -h, r, -h), line(r, -h, r, 0), arc(r, 0, c, c, 0, r), line(0, r, 0, -h)}, a, say("bullet", {r, h, a}));
  }
  const double q = size(1, 3), h = 3 * q;  // A cup with a round bottom.
  return lathe({line(0, -h, r + q, -h), line(r + q, -h, r + q, r), line(r + q, r, r, r), arc(r, r, r * std::sqrt(0.5), r - r * std::sqrt(0.5), 0, 0), line(0, 0, 0, -h)}, a,
               say("cup", {r, q, a}));
}
// Planes beside the pole and through it, by hair's breadths and by much.
static Body pole_planes() {
  const double r = size(3, 8);
  const bool is_cone = chance(0.3);
  const double h = size(3, 9);
  Body b = is_cone ? move(plain_cone(r, 0, h), shift_by(0, 0, r - h), "tip", true)
                   : Body{BRepPrimAPI_MakeSphere(r).Shape(), of([=](const gp_Pnt& p) { return p.Distance(gp_Pnt()) - r; }), say("sphere", {r})};
  for (int n = whole(1, 4); n > 0; --n) {
    static const double off[] = {0, 0, 1e-5, 1e-3, 1e-2, 0.1, 0.5, 2};
    const double lean = is_nice ? M_PI / 12 * whole(0, 6) : real(0, M_PI / 2), d = off[whole(0, 7)] * (chance(0.5) ? 1 : -1);
    b = join(b, move(plain_box(60, 60, 40), shift_by(0, 0, r + d) * turn(gp::DZ(), any_turn()) * turn(gp::DY(), lean), "plane", true), 1);
  }
  return move(b, axis_to(any_dir(), any_turn()), "lie", chance(0.5));
}
static Body cavities() {
  Body b = chance(0.5) ? plain_box(24, 24, 24) : at(ball(12), 0, 0, 12);
  for (int n = whole(1, 3); n > 0; --n) {
    const double r = size(1, 4), x = whole(-5, 5), y = whole(-5, 5), z = whole(7, 17);
    const Body in = chance(0.5) ? ball(r) : chance(0.5) ? move(drill(r, 3, chance(0.5)), axis_to(any_dir(), any_turn()), "lie", true) : move(torus(), turn(any_dir(), any_turn()) , "lie", true);
    b = join(b, move(in, shift_by(x, y, z), "in", true), 1);
  }
  return b;
}
// The points no farther than t from a block: balls at its corners.
static Body rounded_block() {
  const double a = size(4, 12), b = size(4, 12), c = size(4, 12), t = real(0.2, 1.8);
  const bool is_offset = chance(0.5);
  TopoDS_Shape s = BRepPrimAPI_MakeBox(gp_Pnt(-a / 2, -b / 2, -c / 2), a, b, c).Shape();
  if (is_offset) {
    BRepOffsetAPI_MakeOffsetShape o;
    o.PerformByJoin(s, t, 1e-4, BRepOffset_Skin, false, false, GeomAbs_Arc);
    s = o.Shape();
  } else {
    BRepFilletAPI_MakeFillet f(s);
    for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) f.Add(t, TopoDS::Edge(e.Current()));
    s = f.Shape();
  }
  const double k = is_offset ? 0 : t;
  Body body{s, of([=](const gp_Pnt& p) {
              const double x = std::abs(p.X()) - a / 2 + k, y = std::abs(p.Y()) - b / 2 + k, z = std::abs(p.Z()) - c / 2 + k;
              return std::sqrt(std::pow(std::max(x, 0.), 2) + std::pow(std::max(y, 0.), 2) + std::pow(std::max(z, 0.), 2)) + std::min(std::max({x, y, z}), 0.) - t;
            }), say(is_offset ? "offset-block" : "rounded-block", {a, b, c, t})};
  for (int n = whole(0, 2); n > 0; --n) {
    const Body tool = chance(0.5) ? at(plain_cylinder(size(1, 3), 40), 0, 0, -20) : at(plain_box(40, 40, 40), 0, 0, real(0, 1) * c / 2);
    body = join(body, move(tool, turn(any_dir(), any_turn()) * shift_by(whole(-3, 3), whole(-3, 3), 0), "tool", true), whole(1, 2));
  }
  return body;
}
static Body part_of_ring() {
  const double r = size(1, 4), R = chance(0.5) ? r + size(1, 4) : real(0.2, 1) * r, a = part_of_turn();
  const double v1 = is_nice ? M_PI / 4 * whole(0, 6) : real(0, 5), v2 = v1 + (is_nice ? M_PI / 4 * whole(1, 4) : real(0.3, 3));
  if (R > r) return {BRepPrimAPI_MakeTorus(R, r, v1, v2, a).Shape(), nullptr, say("part-of-ring", {R, r, v1, v2, a})};
  return {BRepPrimAPI_MakeTorus(R, r, a).Shape(), nullptr, say("spindle", {R, r, a})};
}
static Body tips() {  // Cones whose tips meet each other and other bodies.
  const double r = size(2, 5), h = size(2, 6);
  Body b = plain_cone(r, 0, h);
  const int kind = whole(0, 3);
  if (kind == 0) b = join(b, move(plain_cone(size(1, 4), 0, h), shift_by(0, 0, 2 * h) * turn(gp::DX(), M_PI), "over", true), 0);
  else if (kind == 1) b = join(plain_box(20, 20, h + (chance(0.5) ? 0 : 2)), move(b, turn(gp::DZ(), any_turn()), "turn", true), 1);
  else if (kind == 2) b = join(b, move(ball(size(1, 4)), shift_by(0, 0, h + (chance(0.5) ? 0 : 1)), "ball", true), whole(0, 2));
  else b = join(b, move(plain_box(9, 9, 60), turn(gp::DZ(), any_turn()) * shift_by(4.5 + (chance(0.6) ? 0 : real(-0.5, 0.5)), 0, -9) , "side", true), whole(1, 2));
  if (chance(0.4)) b = join(b, move(plain_cylinder(0.3 * r, 60), shift_by(chance(0.5) ? 0 : 0.3 * r, 0, -20), "bore", true), 1);
  return b;
}
// One body in pieces that share their faces.
static Body pieces() {
  const Body b = chance(0.6) ? ball(size(3, 7)) : chance(0.5) ? at(plain_cone(5, 0, 7), 0, 0, -3) : plain_cylinder(4, 9);
  TopTools_ListOfShape args, tools;
  args.Append(b.s);
  for (int n = whole(1, 3); n > 0; --n) {
    const gp_Pnt p(chance(0.6) ? 0 : real(-2, 2), 0, 0);
    tools.Append(BRepBuilderAPI_MakeFace(gp_Pln(p, any_dir()), -30, 30, -30, 30).Face());
  }
  BRepAlgoAPI_Splitter s;
  s.SetArguments(args);
  s.SetTools(tools);
  s.Build();
  return {s.Shape(), b.f, "(pieces " + b.text + ")"};
}
static Body squeezed(const Body& b) {
  const double x = real(0.4, 2), y = real(0.4, 2), z = real(0.4, 2);
  gp_GTrsf g;
  g.SetValue(1, 1, x);
  g.SetValue(2, 2, y);
  g.SetValue(3, 3, z);
  const Formula f = b.f;
  const double k = std::min({x, y, z});
  Formula h;
  if (f) h = [=](const gp_Pnt& p) {
    const Side s = f(gp_Pnt(p.X() / x, p.Y() / y, p.Z() / z));
    return Side{s.d * k, s.near * k};
  };
  return {BRepBuilderAPI_GTransform(b.s, g, true).Shape(), h, "(squeeze " + b.text + ")"};
}
static Body basic(const int kind) {
  switch (kind) {
    case 0: return drilled();
    case 1: return dome();
    case 2: return turned_arc();
    case 3: return pole_planes();
    case 4: return cavities();
    case 5: return rounded_block();
    case 6: return part_of_ring();
    case 7: return tips();
    default: return pieces();
  }
}
static Body make2(const int seed) {
  dice.seed(0xd1342543de82ef95ull * (unsigned long)(seed + 13));
  is_nice = seed / 16 % 2 == 0;
  const int kind = seed % 16;
  if (kind < 9) return basic(kind);
  const Body b = basic(whole(0, 7));
  switch (kind) {
    case 9: return squeezed(b);
    case 10: {
      gp_Trsf t;
      t.SetScale(gp_Pnt(), std::pow(10, whole(-3, 4)));
      return move(b, t, "scale", true);
    }
    case 11: {
      gp_Trsf t;
      t.SetMirror(gp_Ax2(gp_Pnt(1, 0, 2), any_dir()));
      return move(b, t, "mirror", true);
    }
    case 12: is_nice = false; return move(b, anywhere(500), "far", chance(0.5));
    case 13: {  // Without its solid, or one face.
      TopTools_IndexedMapOfShape all;
      TopExp::MapShapes(b.s, chance(0.5) ? TopAbs_SHELL : TopAbs_FACE, all);
      return {all.IsEmpty() ? b.s : all(whole(1, all.Extent())), nullptr, "(open " + b.text + ")"};
    }
    case 14: {
      std::vector<TopoDS_Edge> edges;
      for (TopExp_Explorer e(b.s, TopAbs_EDGE); e.More(); e.Next()) if (!BRep_Tool::Degenerated(TopoDS::Edge(e.Current()))) edges.push_back(TopoDS::Edge(e.Current()));
      BRepFilletAPI_MakeFillet f(b.s);
      for (int n = whole(1, 3); n > 0; --n) f.Add(real(0.1, 0.5), edges[size_t(whole(0, int(edges.size()) - 1))]);
      return {f.Shape(), nullptr, "(fillet " + b.text + ")"};
    }
    default: return splines(b);
  }
}

int main(int argc, char** argv) {
  if (argc < 5) return 2;
  Message::DefaultMessenger()->ChangePrinters().Clear();
  for (int i = std::atoi(argv[2]); i < std::atoi(argv[3]); ++i) apart(std::to_string(i), [&] { keep(i, make2(i), argv[4]); });
}
