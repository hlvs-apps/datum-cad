#!/usr/bin/env python3
"""step_read_many.py SEED FILES PER_OPTION [LONGEST]: what bin/step_read says about files of step_shape_inputs.py, each read by
itself, since OCCT crashes at some, which are left out, as are those with more than LONGEST characters. FILES are read as they
are, and PER_OPTION others with each option.

The goldens: 31 9 1 16000 (step_read), 3 500 20 (step_read_files)."""
import concurrent.futures as cf, pathlib, subprocess, sys, tempfile

HERE = pathlib.Path(__file__).resolve().parent
OPTIONS = [
    "raw=1", "nonmanifold=1", "ideas=1 nonmanifold=1", "ideas=1 nonmanifold=1 raw=1", "all_shapes=1", "tessellated=0", "tessellated=2", "product_mode=0",
    "assembly_level=2", "assembly_level=3", "assembly_level=4", "shape_repr=2", "shape_repr=3", "shape_repr=4", "shape_repr=5",
    "shape_repr=6", "shape_repr=7", "relationship=0", "shape_aspect=0", "constr=1", "root_trsf=0", "surfacecurve=2",
    "surfacecurve=-2", "surfacecurve=3", "surfacecurve=-3", "max_forced=1 max_precision=0.01", "precision=0.001", "angle=1",
    "angle=2", "context=2", "context=3", "unit=25.4", "each=1 product_mode=0", "each=2", "each=3", "each=4", "each=5", "each=6",
    "each=7", "each=8", "each=9",
]


def read(job):
    options, file = job
    try:
        done = subprocess.run([HERE / "bin/step_read", *options.split(), file], capture_output=True, timeout=60)
    except subprocess.TimeoutExpired:
        return None
    out = done.stdout.decode("latin1")
    return None if done.returncode else out[out.index("[") + 1 : out.rindex("]}")].strip()


seed, files, per_option = map(int, sys.argv[1:4])
longest = int(sys.argv[4]) if len(sys.argv) > 4 else sys.maxsize
with tempfile.TemporaryDirectory() as folder:
    made = [sys.executable, HERE / "step_shape_inputs.py", folder, str(seed), str(files + per_option * len(OPTIONS))]
    names = subprocess.run(made, capture_output=True, text=True, check=True).stdout.split()
    jobs = [("", f) for f in names[:files]]
    jobs += [(o, f) for i, o in enumerate(OPTIONS) for f in names[files + i * per_option : files + (i + 1) * per_option]]
    with cf.ThreadPoolExecutor() as pool:
        cases = [c for c in pool.map(read, jobs) if c and len(c) <= longest]
print('{"oracle":"step_read","occt":"8.0.2","cases":[\n' + ",\n".join(cases) + "\n]}")
