// GccAna on the figures of check_gcc.hxx. Case: as gcc_common.hxx says.
// Arguments: figures per constructor (default 8), seed. Which numbers OCCT never wrote: unwritten.py.
#define GCC_FIGURES_ONLY
#include "gcc_ana.cpp"
#include "check_gcc.hxx"

int main(int argc, char **argv) {
  Nasty g(argc > 2 ? std::strtoull(argv[2], nullptr, 10) : 4711);
  out.begin("check_gcc_ana");
  figures(g, argc > 1 ? std::atoi(argv[1]) : 8);
  out.end();
}
