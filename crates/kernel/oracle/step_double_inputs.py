#!/usr/bin/env python3
"""step_double_inputs.py FOLDER SEED NUMBER FILE...: copies of STEP files in which up to 60 records stand twice, with some of
the links to the first one going to the second, for `step_rewrite --tidy`. Prints the names of the files."""
import pathlib, random, re, sys

folder, seed, number = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
rnd = random.Random(seed)
pathlib.Path(folder).mkdir(parents=True, exist_ok=True)
for i, path in zip(range(number), sorted(sys.argv[4:]) * number):
    text = pathlib.Path(path).read_text(encoding="latin1")
    a = text.index("DATA;") + 5
    b = text.index("ENDSEC;", a)
    records = {int(n): " ".join(r.split()) for n, r in re.findall(r"#(\d+)\s*=\s*((?:'(?:[^']|'')*'|[^';])*);", text[a:b])}
    kinds = {}
    for n, r in records.items():
        kinds.setdefault(re.match(r"\(?\s*([A-Z0-9_]*)", r).group(1), []).append(n)
    users = {}
    for n, r in records.items():
        for m in re.findall(r"#(\d+)", r):
            users.setdefault(int(m), []).append(n)
    for _ in range(rnd.choice([3, 20, 60]) if records else 0):
        old = rnd.choice(kinds[rnd.choice(sorted(kinds))])
        new = max(records) + 1
        records[new] = records[old]
        for user in users.get(old, []):
            if rnd.random() < 0.5:
                records[user] = re.sub(rf"#{old}\b", f"#{new}", records[user])
                users.setdefault(new, []).append(user)
        for m in re.findall(r"#(\d+)", records[new]):
            users.setdefault(int(m), []).append(new)
    name = f"{folder}/{i:05}.stp"
    body = "\n".join(f"#{n}={r};" for n, r in records.items())
    pathlib.Path(name).write_text(f"{text[:a]}\n{body}\n{text[b:]}", encoding="latin1")
    print(name)
