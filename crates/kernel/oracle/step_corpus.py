#!/usr/bin/env python3
"""step_corpus.py FOLDER OUT [JOBS]: what bin/step_write makes of each .brep file of FOLDER, and bin/step_read of the file
that comes out. Each runs by itself, since OCCT crashes at some, which are left out (OUT/crashed). The answers, for the
tests files_of_a_folder: OUT/write.json (STEP_WRITE_GOLDEN) and OUT/read.json (STEP_READ_GOLDEN)."""
import concurrent.futures as cf, json, pathlib, subprocess, sys

HERE = pathlib.Path(__file__).resolve().parent
folder, out = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2]).resolve()
(out / "files").mkdir(parents=True, exist_ok=True)
crashed = []


def case(*command):
    try:
        done = subprocess.run(command, capture_output=True, timeout=120)
    except subprocess.TimeoutExpired:
        return None
    text = done.stdout.decode("latin1")
    # The kernel prints about files that it cannot read.
    lines = [line for line in text.splitlines() if line.startswith("{") and not line.startswith('{"oracle"')]
    return None if done.returncode or not lines else lines[0]


def both(job):
    i, brep = job
    # The place in the list decides about the settings.
    written = case(HERE / "bin/step_write", *["-"] * (i % 77), brep)
    if not written or "output" not in json.loads(written):
        crashed.append(f"write {brep}")
        return None, None
    file = out / "files" / (brep.stem + ".step")
    file.write_text(json.loads(written)["output"], encoding="latin1")
    read = case(HERE / "bin/step_read", "files=1", file)
    if not read:
        crashed.append(f"read {file}")
    return written, read


jobs = list(enumerate(sorted(folder.glob("*.brep"))))
with cf.ThreadPoolExecutor(int(sys.argv[3]) if len(sys.argv) > 3 else 12) as pool:
    done = list(pool.map(both, jobs))
for k, name in enumerate(("write", "read")):
    cases = [d[k] for d in done if d[k]]
    (out / f"{name}.json").write_text('{"cases":[\n' + ",\n".join(cases) + "\n]}\n", encoding="latin1")
    print(f"{name}: {len(cases)} of {len(jobs)}")
(out / "crashed").write_text("\n".join(sorted(crashed)))
