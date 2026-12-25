#!/bin/bash
# build.sh OCCT FOLDER: makes FOLDER/step_for_datum, the functions of datum-occt about STEP files on OCCT 8.0.2.
#   step_for_datum read FILE ...           what datum gets of files
#   step_for_datum write FIRST LAST DIR    what it writes of unions made by chance from these seeds (DIR: for the files)
# The golden step_for_datum is made of both.
set -e
here=$(cd "$(dirname "$0")" && pwd); shim=$here/../../../datum-occt/src; occt=$1; out=$2; mkdir -p "$out/src"
cp "$here"/rust_stub.h "$out"; cp "$here"/src/*.h "$shim"/step_solids.h "$shim"/step_file.h "$out/src"
cp "$shim"/step_solids.cpp "$shim"/step_file.cpp "$out"
# A header that 8.0 has no more.
echo '#include <BRep_CurveRepresentation.hxx>
#include <NCollection_List.hxx>
using BRep_ListIteratorOfListOfCurveRepresentation = NCollection_List<occ::handle<BRep_CurveRepresentation>>::Iterator;' \
  > "$out/BRep_ListIteratorOfListOfCurveRepresentation.hxx"
python3 -I "$here/slices.py" "$shim" "$out/slices.cpp" "$occt/include/opencascade"
g++ -O1 -std=c++17 -ffp-contract=off -w -I"$out" -I"$here/.." -I"$occt/include/opencascade" \
  "$out"/{slices,step_solids,step_file}.cpp "$here/main.cpp" -o "$out/step_for_datum" \
  -L"$occt/lib" -Wl,--disable-new-dtags,-rpath,"$occt/lib" -lTKernel -lTKMath -lTKG2d -lTKG3d -lTKGeomBase -lTKBRep \
  -lTKGeomAlgo -lTKTopAlgo -lTKPrim -lTKBO -lTKBool -lTKShHealing -lTKCDF -lTKLCAF -lTKCAF -lTKXCAF -lTKXSBase -lTKDESTEP -lTKDE
