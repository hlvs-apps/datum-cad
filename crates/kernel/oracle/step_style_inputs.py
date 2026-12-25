#!/usr/bin/env python3
"""step_style_inputs.py FOLDER SEED NUMBER GOLDEN...: files of assemblies whose components have styles of their own, for
`step_caf read`. They are made of the texts in goldens of step_caf: records for the style of a component where it lies in the
whole tree are added, and links between styles, products and representations are mixed up. Prints the names of the files."""
import json, pathlib, random, re, sys

folder, seed, number = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
rnd = random.Random(seed)
pathlib.Path(folder).mkdir(parents=True, exist_ok=True)
MIXED = ("STYLED_ITEM", "OVER_RIDING_STYLED_ITEM", "CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM", "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION",
         "PRESENTATION_STYLE_BY_CONTEXT", "PRESENTATION_STYLE_ASSIGNMENT", "SPECIFIED_HIGHER_USAGE_OCCURRENCE", "PRODUCT_DEFINITION_SHAPE",
         "SHAPE_DEFINITION_REPRESENTATION", "SHAPE_REPRESENTATION_RELATIONSHIP", "INVISIBILITY", "PRESENTATION_LAYER_ASSIGNMENT",
         "NEXT_ASSEMBLY_USAGE_OCCURRENCE", "REPRESENTATION_RELATIONSHIP")


def kind(record):
    m = re.match(r"\(?\s*([A-Z0-9_]+)", record)
    return m.group(1) if m else "?"


def split(text):
    a = text.index("DATA;") + 5
    b = text.index("ENDSEC;", a)
    records = {int(n): " ".join(r.split()) for n, r in re.findall(r"#(\d+)\s*=\s*((?:'(?:[^']|'')*'|[^';])*);", text[a:b])}
    return text[:a], records, text[b:]


def add_styles(records):
    of = lambda *kinds: [n for n, r in records.items() if kind(r) in kinds]
    links = [n for n, r in records.items() if "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION" in r]
    shapes = of("SHAPE_REPRESENTATION", "ADVANCED_BREP_SHAPE_REPRESENTATION", "MANIFOLD_SURFACE_SHAPE_REPRESENTATION")
    styles = of("PRESENTATION_STYLE_ASSIGNMENT", "PRESENTATION_STYLE_BY_CONTEXT")
    items = of("STYLED_ITEM", "OVER_RIDING_STYLED_ITEM")
    lists = of("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION")
    if not (links and shapes and styles and items and lists):
        return False
    for _ in range(rnd.choice([1, 1, 2, 4])):
        n = max(records) + 1
        way = rnd.sample(links, min(len(links), rnd.choice([1, 1, 2, 3])))
        used = [int(x) for l in way for x in re.findall(r"REPRESENTATION_RELATIONSHIP\s*\('[^']*','[^']*',#(\d+),#(\d+)\)", records[l]) for x in x]
        shape = rnd.choice(used if used and rnd.random() < 0.8 else shapes)
        records[n] = (f"CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM('',({','.join(f'#{s}' for s in rnd.sample(styles, 1))}),#{shape},"
                      f"#{rnd.choice(items)},({','.join(f'#{w}' for w in way)}))")
        at = rnd.choice(lists)
        records[at] = records[at].replace("(", "(", 1).replace(",(", f",(#{n},", 1)
    return True


def mix(records):
    names = [n for n, r in records.items() if kind(r) in MIXED or "REPRESENTATION_RELATIONSHIP" in r]
    if not names:
        return
    n = rnd.choice(names)
    refs = list(re.finditer(r"#(\d+)", records[n]))
    if not refs:
        return
    m = rnd.choice(refs)
    like = [k for k, r in records.items() if kind(r) == kind(records.get(int(m.group(1)), "")) or rnd.random() < 0.002]
    records[n] = records[n][: m.start()] + rnd.choice([f"#{rnd.choice(like)}"] * 5 + ["$"]) + records[n][m.end() :]


texts = [c["text"] for g in sys.argv[4:] for c in json.load(open(g), strict=False)["cases"] if len(c.get("text") or "") < 60000 and "NEXT_ASSEMBLY" in c["text"]]
files = [split(t) for t in texts]
for i in range(number):
    head, records, tail = rnd.choice(files)
    records = dict(records)
    added = rnd.random() < 0.6 and add_styles(records)
    for _ in range(rnd.choice([0, 1, 2, 3]) if added else rnd.choice([1, 2, 3])):
        mix(records)
    name = f"{folder}/{i:05}.stp"
    body = "\n".join(f"#{n}={r};" for n, r in records.items())
    pathlib.Path(name).write_text(f"{head}\n{body}\n{tail}", encoding="utf-8")
    print(name)
