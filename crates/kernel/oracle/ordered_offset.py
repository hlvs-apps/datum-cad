#!/usr/bin/env python3
"""ordered_offset.py <OCCT source folder> <folder>: writes BRepOffset with maps that keep their order into the folder.

The 3D offset of OCCT goes through maps in the order of the addresses of the shapes, so its result changes from run to
run. In the copy NCollection_DataMap and NCollection_Map of shapes are the classes of ordered_maps.hxx, and three of the
port's departures are made (DEPARTURES.md): BRepAlgo_Image gives a shape without an image a list with that shape alone,
a pcurve on a face without edges stays in its period, and a larger surface is made from a copy."""
import pathlib, re, sys

toolkits, out = pathlib.Path(sys.argv[1]) / "src/ModelingAlgorithms", pathlib.Path(sys.argv[2])
source = toolkits / "TKOffset/BRepOffset"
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


def repair(source, name, old, new):
    s = source.read_text()
    assert old in s, name
    (out / name).write_text("#include <list>\n" + s.replace(old, new, 1))


repair(toolkits / "TKBool/BRepAlgo/BRepAlgo_Image.cxx", "BRepAlgo_Image.cxx",
       "    static NCollection_List<TopoDS_Shape> L;\n    L.Append(S);\n    return L;",
       "    static std::list<NCollection_List<TopoDS_Shape>> l;\n    l.emplace_back();\n    l.back().Append(S);\n"
       "    return l.back();")
repair(out / "BRepOffset_Tool.cxx", "BRepOffset_Tool.cxx",
       "aSurf = occ::down_cast<Geom_BoundedSurface>(S);", "aSurf = occ::down_cast<Geom_BoundedSurface>(S->Copy());")
repair(out / "BRepOffset_Tool.cxx", "BRepOffset_Tool.cxx", "  FindPeriod(F, umin, umax, vmin, vmax);\n\n  if (S->IsU",
       "  if (!TopExp_Explorer(F, TopAbs_EDGE).More()) return;\n  FindPeriod(F, umin, umax, vmin, vmax);\n\n  if (S->IsU")
