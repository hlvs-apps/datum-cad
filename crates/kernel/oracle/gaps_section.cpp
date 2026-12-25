// BRepAlgoAPI_Section of a body with a whole plane, a whole cylinder or another whole surface, as datum asks for it.
//   gaps_section <family>-<seed> ... > gaps_section.json
//     {name, brep, kind, at: numbers, result: brep or null, errors: the names of the alerts}
// kind 0: the plane through at[0..2] across at[3..5]; kind 1: the cylinder with radius at[6] about that axis;
// kind 2: the sphere with radius at[6] about at[0..2].
#include "gchk_pairs.hxx"
#include <BRepAlgoAPI_Section.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Message_Report.hxx>
#include <Standard_Failure.hxx>
#include <sstream>
using namespace gchk;

static std::string text(const TopoDS_Shape& s) {
  std::ostringstream w;
  BRepTools::Write(s, w);
  std::string o = "\"";
  for (const char c : w.str()) o += c == '\n' ? "\\n" : std::string(1, c);
  return o + "\"";
}

int main(int count, char** v) {
  oracle::Out out;
  out.begin("gaps_section");
  for (int i = 1; i < count; ++i) {
    const std::string name = v[i];
    std::fflush(stdout);
    const pid_t child = fork();
    if (child) {
      int status = 0;
      waitpid(child, &status, 0);
      if (WIFSIGNALED(status)) std::fprintf(stderr, "%s: signal %d\n", v[i], WTERMSIG(status));
      else if (WEXITSTATUS(status) == 1) out.first = false;
      continue;
    }
    const itimerval limit = {{0, 0}, {20, 0}};
    setitimer(ITIMER_VIRTUAL, &limit, nullptr);
    bool said = false;
    try {
      const TopoDS_Shape made = make(std::atoi(name.c_str()), std::atoll(name.c_str() + name.find('-') + 1)).a.s;
      std::ostringstream w;
      BRepTools::Write(made, w);
      const std::string brep = text(made);
      for (int k = 0; k < 4; ++k) {
        std::istringstream back(w.str());
        TopoDS_Shape s;
        BRepTools::Read(s, back, BRep_Builder());
        const int kind = k < 2 ? 0 : k == 2 ? 1 : 2, axis = whole(0, 2);
        const bool whole_number = yes(0.5), aslant = k == 1;
        const auto place = [&] { return whole_number ? double(whole(-1, 6)) : real(-2, 8); };
        const gp_Pnt o(place(), place(), place());
        const gp_Dir d = aslant ? gp_Dir(real(-1, 1), real(-1, 1), real(0.1, 1)) : axis == 0 ? gp::DX() : axis == 1 ? gp::DY() : gp::DZ();
        const double r = whole(1, 6);
        BRepAlgoAPI_Section c = kind == 0 ? BRepAlgoAPI_Section(s, gp_Pln(o, d), false)
                              : kind == 1 ? BRepAlgoAPI_Section(s, new Geom_CylindricalSurface(gp_Ax3(o, d), r), false)
                                          : BRepAlgoAPI_Section(s, new Geom_SphericalSurface(gp_Ax3(o, d), r), false);
        c.Approximation(true), c.SetRunParallel(false), c.SetNonDestructive(true), c.Build();
        std::string errors;
        for (const occ::handle<Message_Alert>& a : c.GetReport()->GetAlerts(Message_Fail)) errors += (errors.empty() ? "" : " ") + std::string(a->DynamicType()->Name());
        out.case_("{\"name\":\"" + name + " " + std::to_string(k) + "\",\"brep\":" + brep + ",\"kind\":" + std::to_string(kind) + ",\"at\":" +
                  oracle::arr({o.X(), o.Y(), o.Z(), d.X(), d.Y(), d.Z(), r}) + ",\"result\":" + (c.HasErrors() ? "null" : text(c.Shape())) + ",\"errors\":\"" + errors + "\"}");
        std::fflush(stdout), said = true;
      }
    } catch (const Standard_Failure&) {}
    _exit(said);
  }
  out.end();
}
