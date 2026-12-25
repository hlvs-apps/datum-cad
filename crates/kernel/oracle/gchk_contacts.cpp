// The bodies of occt-bop/tests/gchk_contacts.rs in the same places, made and joined by OCCT: which volumes are wrong.
//   gchk_contacts <places> [size]      a line for each kind of contact that has some
#include "oracle.hxx"
#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <map>
static double part(unsigned i, unsigned k) { return double((uint64_t(i) * 7919 + uint64_t(k) * 104729) % 10007) / 10007.; }
static gp_Trsf place(unsigned i) {
  gp_Trsf turn, t;
  const gp_Dir axis(part(i, 1) - 0.5, part(i, 2) - 0.5, part(i, 3) - 0.5);
  turn.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), axis), 3.0 * part(i, 4));
  t.SetTranslation(gp_Vec(100. * part(i, 5) - 50., 100. * part(i, 6) - 50., 100. * part(i, 7) - 50.));
  t.Multiply(turn);
  return t;
}
typedef std::pair<TopoDS_Shape, double> Body;
struct P { double x, y, z; };
static gp_Ax2 axes(P p, P d) { return gp_Ax2(gp_Pnt(p.x, p.y, p.z), gp_Dir(d.x, d.y, d.z)); }
static Body block(P a, P b) { return {BRepPrimAPI_MakeBox(gp_Pnt(a.x, a.y, a.z), gp_Pnt(b.x, b.y, b.z)).Solid(), (b.x - a.x) * (b.y - a.y) * (b.z - a.z)}; }
static Body ball(P p, double r) { return {BRepPrimAPI_MakeSphere(axes(p, {0, 0, 1}), r).Solid(), 4. / 3. * M_PI * r * r * r}; }
static Body drum(P p, P d, double r, double h) { return {BRepPrimAPI_MakeCylinder(axes(p, d), r, h).Solid(), M_PI * r * r * h}; }
static Body cone(P p, P d, double r, double q, double h) { return {BRepPrimAPI_MakeCone(axes(p, d), r, q, h).Solid(), M_PI * h * (r * r + r * q + q * q) / 3.}; }
static Body ring(P p, P d, double r, double q) { return {BRepPrimAPI_MakeTorus(axes(p, d), r, q).Solid(), 2. * M_PI * M_PI * r * q * q}; }
static Body turned(const Body& b, double angle) {
  gp_Trsf t;
  t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), angle);
  return {b.first.Moved(TopLoc_Location(t)), b.second};
}
struct Contact { const char* name; Body a, b; double common; };
static std::vector<Contact> contacts(double r) {
  const P Z{0, 0, 1}, X{1, 0, 0}, O{0, 0, 0};
  const Body plate = block({-20, -20, -4}, {20, 20, 0});
  const double half = 2. / 3. * M_PI * r * r * r, m = std::min(r, 4.);
  const auto twice = [&](const char* name, const Body& b) { return Contact{name, b, turned(b, 0.7 * r), b.second}; };
  return {twice("the same ball turned", ball(O, r)),
          twice("the same drum turned", drum(O, Z, r, 6)),
          twice("the same cone turned", cone(O, Z, r, 1.5 * r, 6)),
          twice("the same ring turned", ring(O, Z, r + 2, 1)),
          {"a ring in a ring that touch", ring(O, Z, r + 2, 1), ring({0, 0, 0.5}, Z, r + 2, 0.5), M_PI * M_PI * (r + 2) / 2},
          {"a ball on a block", plate, ball({0, 0, r}, r), 0.},
          {"a drum that lies on a block", plate, drum({-3, 0, r}, X, r, 6), 0.},
          {"a drum that stands on a block", plate, drum(O, Z, r, 6), 0.},
          {"a ring on a block", plate, ring({0, 0, 1}, Z, r + 2, 1), 0.},
          {"a ring that stands on a block", plate, ring({0, 0, r + 3}, X, r + 2, 1), 0.},
          {"a cone on its tip", plate, cone(O, Z, 0, r, 5), 0.},
          {"a ball beside a ball", ball(O, r), ball({r + 2, 0, 0}, 2), 0.},
          {"a ball above a ball", ball(O, r), ball({0, 0, r + 2}, 2), 0.},
          {"a ball in a ball that touch", ball(O, r + 1), ball({1, 0, 0}, r), 2 * half},
          {"a ball beside a drum", drum({0, 0, -5}, Z, r, 10), ball({r + 2, 0, 0}, 2), 0.},
          {"a ball on a drum", drum({0, 0, -5}, Z, r, 5), ball({0, 0, 2}, 2), 0.},
          {"a ball in a drum", drum({0, 0, -9}, Z, r, 18), ball(O, r), 2 * half},
          {"a ball at the end of a drum", drum(O, Z, r, 9), ball({0, 0, 9}, r), half},
          {"a ring round a drum", drum({0, 0, -5}, Z, r, 10), ring(O, Z, r + 1, 1), 0.},
          {"drums side by side", drum(O, Z, r, 6), drum({r + 2, 0, 1}, Z, 2, 6), 0.},
          {"drums across each other that touch", drum({0, 0, -9}, Z, r, 18), drum({-9, r + 2, 0}, X, 2, 18), 0.},
          {"drums in line", drum(O, Z, r, 6), drum({0, 0, 6}, Z, r, 3), 0.},
          {"a drum in a drum that touch", drum(O, Z, r + 1, 6), drum({1, 0, 0}, Z, r, 6), M_PI * r * r * 6},
          {"a cone on a drum", drum(O, Z, r, 6), cone({0, 0, 6}, Z, r, 0, 4), 0.},
          {"a cone on a cone", cone(O, Z, 0, r, 4), cone(O, {0, 0, -1}, 0, r, 4), 0.},
          {"a ball in a corner", block({-9, -9, -9}, {9, 9, 9}), ball({9 - r, 9 - r, 9 - r}, r), 2 * half},
          {"a drum in a corner", block({-9, -9, -9}, {9, 9, 9}), drum({9 - r, 9 - r, -9}, Z, r, 18), M_PI * r * r * 18},
          {"a ball half in a block", plate, ball(O, m), 2. / 3. * M_PI * m * m * m},
          {"a ring half in a block", plate, ring(O, Z, r + 2, 1), M_PI * M_PI * (r + 2)}};
}
int main(int count, char** v) {
  const unsigned many = std::atoi(v[1]);
  const double size = count > 2 ? std::atof(v[2]) : 1;
  std::map<std::string, std::vector<unsigned>> bad;
  for (unsigned i = 0; i < many; ++i) {
    const double r = std::vector<double>{1, 2, 2.5, 5}[i % 4];
    gp_Trsf t = place(i);
    t.SetScaleFactor(size);
    for (const Contact& c : contacts(r)) {
      const auto moved = [&](const TopoDS_Shape& s, bool copy) { return copy ? BRepBuilderAPI_Transform(s, t, true).Shape() : s.Moved(TopLoc_Location(t)); };
      const TopoDS_Shape a = moved(c.a.first, size != 1 || i & 8), b = moved(c.b.first, size != 1 || i & 16);
      const std::pair<BOPAlgo_Operation, double> ops[] = {{BOPAlgo_FUSE, c.a.second + c.b.second - c.common}, {BOPAlgo_CUT, c.a.second - c.common}, {BOPAlgo_COMMON, c.common}};
      for (const auto& [op, right] : ops) {
        std::string how;
        try {
          BRepAlgoAPI_BooleanOperation x;
          NCollection_List<TopoDS_Shape> p, q;
          p.Append(a), q.Append(b);
          x.SetArguments(p), x.SetTools(q), x.SetOperation(op), x.SetRunParallel(false), x.Build();
          GProp_GProps g;
          if (x.HasErrors()) how = "refused";
          else BRepGProp::VolumeProperties(x.Shape(), g);
          if (how.empty() && !(std::abs(g.Mass() / (size * size * size) - right) < 1e-4 * (c.a.second + c.b.second))) how = "a wrong volume";
        } catch (const Standard_Failure&) { how = "exception"; }
        if (!how.empty()) bad[std::string(c.name) + ": " + how + (op == BOPAlgo_FUSE ? " of Fuse" : op == BOPAlgo_CUT ? " of Cut" : " of Common")].push_back(i);
      }
    }
  }
  for (const auto& [k, l] : bad) {
    std::printf("%s %zu times:", k.c_str(), l.size());
    for (std::size_t i = 0; i < std::min<std::size_t>(l.size(), 12); ++i) std::printf(" %u", l[i]);
    std::printf("\n");
  }
}
