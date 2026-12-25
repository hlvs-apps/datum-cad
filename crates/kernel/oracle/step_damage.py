#!/usr/bin/env python3
"""step_damage.py FOLDER SEED NUMBER FILE...: copies of STEP files in which one to four things are wrong: a sense is turned,
an entity takes the place of another one of its type, a number is a little or much off, an item of a list is missing or
stands there twice, something is undefined. Prints the names of the files."""
import pathlib, random, re, sys

folder, seed, number = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
rnd = random.Random(seed)
pathlib.Path(folder).mkdir(parents=True, exist_ok=True)


def split(text):
    """The head, the records of the data by number, the tail."""
    a = text.index("DATA;") + 5
    b = text.index("ENDSEC;", a)
    records = {int(n): " ".join(r.split()) for n, r in re.findall(r"#(\d+)\s*=\s*((?:'(?:[^']|'')*'|[^';])*);", text[a:b])}
    return text[:a], records, text[b:]


def kind(record):
    m = re.match(r"\(?\s*([A-Z0-9_]+)", record)
    return m.group(1) if m else "?"


def damage(records):
    skip = ("PRODUCT", "APPLICATION", "SHAPE_DEFINITION", "ADVANCED_BREP_SHAPE")
    names = [n for n, r in records.items() if not kind(r).startswith(skip)]
    for _ in range(50 if names else 0):
        n = rnd.choice(names)
        r = records[n]
        what = rnd.choice(["sense", "sense", "ref", "ref", "ref", "number", "number", "number", "drop", "double", "null", "swap"])
        if what == "sense":
            at = [m for m in re.finditer(r"\.(T|F)\.", r)]
            if at:
                m = rnd.choice(at)
                records[n] = r[: m.start()] + (".F." if m.group(1) == "T" else ".T.") + r[m.end() :]
                return
        elif what in ("ref", "null"):
            at = [m for m in re.finditer(r"#(\d+)", r)]
            if at:
                m = rnd.choice(at)
                old = int(m.group(1))
                if what == "null":
                    if rnd.random() < 0.6:
                        continue
                    new = "$"
                else:
                    same = [k for k, x in records.items() if k != old and old in records and kind(x) == kind(records[old])]
                    if not same:
                        continue
                    new = f"#{rnd.choice(same)}"
                records[n] = r[: m.start()] + new + r[m.end() :]
                return
        elif what == "number":
            at = [m for m in re.finditer(r"(?<![#\w.])-?\d+\.\d*(?:E[+-]?\d+)?", r)]
            if at:
                m = rnd.choice(at)
                x = float(m.group())
                x = rnd.choice([x + 1e-9, x + 1e-6, x + 1e-4, x + 0.01, x - 0.3, x * 1.5, -x, 0.0, x + rnd.uniform(-5, 5)])
                s = repr(x).upper()
                records[n] = r[: m.start()] + (s if "." in s else s.replace("E", ".E")) + r[m.end() :]
                return
        elif what in ("drop", "double", "swap"):
            at = [m for m in re.finditer(r"\((#\d+(?:,\s*#\d+)+)\)", r)]
            if at:
                m = rnd.choice(at)
                items = [i.strip() for i in m.group(1).split(",")]
                i = rnd.randrange(len(items))
                if what == "drop":
                    del items[i]
                elif what == "double":
                    items.insert(i, items[i])
                else:
                    j = rnd.randrange(len(items))
                    items[i], items[j] = items[j], items[i]
                records[n] = r[: m.start()] + "(" + ",".join(items) + ")" + r[m.end() :]
                return


files = [split(pathlib.Path(f).read_text(encoding="latin1")) for f in sys.argv[4:]]
for i in range(number):
    head, records, tail = files[i % len(files)]
    records = dict(records)
    for _ in range(rnd.choice([1, 1, 2, 4])):
        damage(records)
    name = f"{folder}/{i:05}.stp"
    body = "\n".join(f"#{n}={r};" for n, r in records.items())
    pathlib.Path(name).write_text(f"{head}\n{body}\n{tail}", encoding="latin1")
    print(name)
