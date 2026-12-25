#!/usr/bin/env python3
"""make_goldens.py <folder of OCCT 8.0.2> <folder of the answers> [name ...]

Builds the oracle programs and writes the stored answers that are missing in the folder, side by side.
A file that is there stays as it is: remove it to have it made again. A name is one of an answer file, without .json."""
import concurrent.futures as cf, os, pathlib, subprocess, sys, tempfile, time

HERE = pathlib.Path(__file__).resolve().parent
LIMIT = 3 * 3600  # seconds; the slowest take about an hour

# Programs that write more than one file: the arguments for each. All others take none and write <program>.json.
PARTS = {
    "appdef_variational": {"appdef_variational": [], "appdef_variational_small": ["small"]},
    "brepfill_evolved": {"brepfill_evolved": [], "brepfill_evolved_volume": ["volume"]},
    "brepfill_pipeshell": {f"brepfill_pipeshell_{k}": [k] for k in ("datum", "modes", "corners")},
    "brepfill_thrusections": {f"brepfill_thrusections_{k}": [k] for k in ("datum", "modes")},
    "bop_pairs": {"bop_pairs": ["2", "1", "0"], "bop_pairs_many": ["150", "60", "96"]},
    "gaps_ds": {},  # Takes two bodies: see occt-probe ds.
    "check_mutants": {"check_mutants": ["60"], "check_mutants_exact": ["30", "exact"]},
    "convert_offset": {"convert_offset": ["64"], "convert_offset_many": ["4000"]},
    "classify_inter": {"classify_inter_bodies": ["bodies"]},
    "fillet2d_api": {"fillet2d_api": [], "fillet2d_api_many": ["4000"]},
    "fillet2d_builder": {"fillet2d_builder": [], "fillet2d_builder_many": ["4000"]},
    "gcc_ana": {"gcc_ana": [], "gcc_ana_many": ["400"]},
    "gcc_geom2d": {"gcc_geom2d": [], "gcc_geom2d_many": ["500"]},
    "gce": {"gce": [], "gce_many": ["200"]},
    "geom_grid": {"geom_grid": ["2"], "geom_grid_many": ["400"]},
    "heal_ops": {"heal_many": []},  # Its arguments: see heal_questions.
    **{name: {} for name in ("heal_corpus", "heal_step", "heal_wires")},  # They write the bodies for it.
    "hlr_contour": {"hlr_contour": [], "hlr_contour_draft": ["draft"]},
    "hlr_outliner": {"hlr_outliner": [], "hlr_outliner_iso": ["3"]},
    "intss_impimp": {"intss_impimp": ["0"], "intss_impimp_ct": ["1"], "intss_impimp_cycy": ["2"], "intss_impimp_cycy2": ["3"]},
    "intss_inter": {"intss_inter_gg": ["0"], "intss_inter_inf": ["1"], "intss_inter_gp": ["2"], "intss_inter_pp": ["3"],
                    "intss_inter_aux": ["4"]},
    "intss_model": {"intss_model": [], "intss_model_pl": ["pl"], "intss_model_poly": ["poly"]},
    "intss_prmprm": {"intss_prmprm": ["0"], "intss_prmprm_q": ["1"], "intss_prmprm_lst": ["2"], "intss_prmprm_grid": ["3"],
                     "intss_prmprm_b": ["4"], "intss_prmprm_q2": ["5"], "intss_prmprm_wlt": ["6"], "intss_prmprm_tz": ["7"]},
    "intss_walk": {"intss_walk": ["16"], "intss_walk_hard": ["12", "hard"]},
    "offset2d_make": {"offset2d_make": [], "offset2d_make_tangent": ["12", "tangent"]},
    "check_sweeps": {f"check_sweeps_{k}": [k, seed, "100"] for k, seed in [("datum", "21"), ("loft", "21"), ("pipe", "21"), ("support", "1"), ("pipeshell", "27")]},
    "topo_bintools": {"topo_bintools_bodies": ["bodies"]},
}

# OCCT leaves numbers unwritten here, among the answers: unwritten.py finds them.
UNWRITTEN = {"gcc_ana", "gcc_geom2d"}


def jobs():
    for source in sorted(HERE.glob("*.cpp")):
        if not source.stem.endswith("_bench"):
            for name, args in PARTS.get(source.stem, {source.stem: []}).items():
                yield name, source.stem, args


def heal_questions(folder):
    """The arguments that make heal_many: an operation and a body each. The bodies are written into the folder."""
    fixtures = HERE.parent / "bench" / "fixtures"
    questions = [line.split(":") for line in open(HERE / "heal_many.txt") if not line.startswith("#")]
    questions = [(operation, body) for operation, bodies in questions for body in bodies.split()]
    for program in ("heal_corpus", "heal_wires"):
        subprocess.run([HERE / "bin" / program, folder], check=True, stderr=subprocess.DEVNULL)
    for body in {b for _, b in questions if b.startswith("step_")}:
        step = fixtures / f"{body.removeprefix('step_')}.step"
        subprocess.run([HERE / "bin" / "heal_step", step, f"{folder}/{body}.brep"], check=True, stdout=subprocess.DEVNULL)
    return ["--json", "heal_many", *(f"{operation}:{folder}/{body}.brep" for operation, body in questions)]


def make(job, folder):
    if job[0] != "heal_many":
        return run(job, folder)
    with tempfile.TemporaryDirectory(prefix="heal-") as bodies:
        return run((*job[:2], heal_questions(bodies)), folder)


def run(job, folder):
    name, program, args = job
    part, start = folder / f"{name}.json.{os.getpid()}", time.time()
    command = [HERE / "bin" / program, *args]
    if program in UNWRITTEN:
        command = [sys.executable, HERE / "unwritten.py", HERE / "bin" / program, part, *args]
    try:
        with open(os.devnull if program in UNWRITTEN else part, "w") as out:
            code = subprocess.run(command, stdout=out, stderr=subprocess.DEVNULL, timeout=LIMIT,
                                  env={**os.environ, "OMP_NUM_THREADS": "1"}).returncode
    except subprocess.TimeoutExpired:
        code = f"stopped after {LIMIT} s"
    if code:
        part.unlink(missing_ok=True)
    else:
        part.rename(folder / f"{name}.json")
    return name, code, time.time() - start


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    occt, folder, only = sys.argv[1], pathlib.Path(sys.argv[2]).resolve(), set(sys.argv[3:])
    todo = [j for j in jobs() if (not only or j[0] in only) and not (folder / f"{j[0]}.json").exists()]
    if unknown := only - {j[0] for j in jobs()}:
        sys.exit(f"no such answers: {', '.join(sorted(unknown))}")
    cores = os.cpu_count() or 4
    programs = {program for _, program, _ in todo}
    if "heal_ops" in programs:
        programs |= {"heal_corpus", "heal_step", "heal_wires"}
    programs = sorted(f"bin/{program}" for program in programs)
    if programs:
        subprocess.run(["make", "-s", "-C", str(HERE), f"-j{cores}", f"OCCT={occt}", *programs], check=True)
    failed = 0
    with cf.ThreadPoolExecutor(cores) as pool:
        for done in cf.as_completed([pool.submit(make, j, folder) for j in todo]):
            name, code, seconds = done.result()
            failed += bool(code)
            print(f"{name}: {f'FAILED, {code}' if code else 'written'}, {seconds:.0f} s", flush=True)
    print(f"{len(todo) - failed} written, {failed} failed")
    sys.exit(failed > 0)


if __name__ == "__main__":
    main()
