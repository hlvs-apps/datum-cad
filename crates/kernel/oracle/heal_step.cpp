// heal_step <file.step> <out.brep>: a STEP file as it is translated, with every healing step switched off.
#include <DESTEP_Parameters.hxx>
#include <STEPControl_Reader.hxx>
#include <ShapeProcess.hxx>

#include "heal_common.hxx"

int main(int argc, char **argv) {
  if (argc < 3) return 2;
  STEPControl_Reader r;
  if (r.ReadFile(argv[1]) != IFSelect_RetDone) return 3;
  r.SetShapeProcessFlags(ShapeProcess::OperationsFlags());
  r.TransferRoots();
  heal::save(argv[2], heal::text(r.OneShape()));
}
