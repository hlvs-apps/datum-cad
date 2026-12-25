#!/usr/bin/env python3
"""ordered_offset.py <OCCT source folder> <folder>: writes BRepOffset with maps that keep their order into the folder.

The 3D offset of OCCT goes through maps in the order of the addresses of the shapes, so its result changes from run to
run. In the copy NCollection_DataMap and NCollection_Map of shapes are the classes of ordered_maps.hxx."""
import pathlib, re, sys

source, out = pathlib.Path(sys.argv[1]) / "src/ModelingAlgorithms/TKOffset/BRepOffset", pathlib.Path(sys.argv[2])
DATA_MAP = re.compile(r"NCollection_DataMap\s*<\s*TopoDS_Shape,\s*")
SET = re.compile(r"NCollection_Map<\s*TopoDS_Shape,\s*TopTools_ShapeMapHasher>")
# Maps that BOPAlgo gives out stay what they are.
LISTS = "const OrderedDataMap<NCollection_List<TopoDS_Shape>>&"
OF_BOP = re.compile(re.escape(LISTS) + r"(\s*(?:theImages\b|\w+\s*=\s*\w+\.(?:Images|Origins)\(\)))")


def data_maps(s):
    done, at = "", 0
    while m := DATA_MAP.search(s, at):
        depth, end = 1, m.end()
        while depth:
            depth += {"<": 1, ">": -1}.get(s[end], 0)
            end += 1
        inner = s[m.end():end - 1].rstrip()
        ours = inner.endswith("TopTools_ShapeMapHasher")
        value = inner.removesuffix("TopTools_ShapeMapHasher").rstrip().rstrip(",")
        done += s[at:m.start()] + (f"OrderedDataMap<{value}>" if ours else s[m.start():end])
        at = end
    return done + s[at:]


out.mkdir(parents=True, exist_ok=True)
for f in sorted(source.glob("BRepOffset*.[ch]xx")):
    s = SET.sub("OrderedMap", f.read_text())
    while (t := data_maps(s)) != s:
        s = t
    s = OF_BOP.sub(LISTS.replace(">>&", ">>::Base&") + r"\1", s)
    s = s.replace("#include", '#include "ordered_maps.hxx"\n#include', 1)
    (out / f.name).write_text(s)
