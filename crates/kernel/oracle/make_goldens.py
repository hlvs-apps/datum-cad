#!/usr/bin/env python3
"""make_goldens.py <folder of OCCT 8.0.2> <folder of the answers> [name ...]

Builds the oracle programs and writes the stored answers that are missing in the folder, side by side.
A file that is there stays as it is: remove it to have it made again. A name is one of an answer file, without .json."""
import concurrent.futures as cf, os, pathlib, subprocess, sys, time

HERE = pathlib.Path(__file__).resolve().parent
LIMIT = 3 * 3600  # seconds; the slowest take about an hour

# Programs that write more than one file: the arguments for each. All others take none and write <program>.json.
DESIGNS = [("plate", 30), ("housing", 20), ("text", 12), ("thread", 12), ("turned", 40), ("gear", 6), ("pair", 100), ("bent", 40),
           ("wires", 100), ("sheet", 100), ("compound", 80), ("swept", 60)]


def designs(first, part, faults, *what):
    """Arguments of checks_designs: some bodies of each family, from the number `first` on."""
    return [x for family, count in DESIGNS for x in (family, str(first), str(max(1, count // part)), faults, *what, ",")][:-1]


AGAIN = ["grown", "drafted", "chamfered", "splined", "sewn", "tangent", "cells", "section", "unified", "hollow", "filled", "seams", "near",
         "words", "ribbed"]
NUMBERS = [f for f in AGAIN if f not in ("splined", "sewn", "filled")] + ["wavy", "band", "filled"]


def again(families, *what):
    """Arguments of checks_again: the same for each of the families."""
    return [x for family in families for x in (family, *what, ",")][:-1]


PARTS = {
    "checks_again": {
        "checks_again_whole": [*again(AGAIN, "0", "40", "0", "boxes", "self", "modes"), ",",
                               *again(["wavy", "band"], "0", "60", "0", "boxes", "self", "modes")],
        "checks_again_broken": again(AGAIN, "100", "16", "5", "boxes", "self", "modes"),
        "checks_again_numbers": again(NUMBERS, "700", "8", "10", "boxes", "self", "text"),
        "checks_again_letters": ["letters", "0", "40", "0", "self"],
        "checks_again_facets": ["facets", "0", "60", "0", "boxes", "self", "modes"],
        "checks_again_few": ["seams", "3", "2", "2", "boxes", "self", "modes", ",", "tangent", "5", "2", "2", "boxes", "self", "modes", ",",
                             "wavy", "3", "1", "0", "boxes", ",", "band", "2", "1", "0", "boxes"],
        "checks_of_two": ["two", "0", "300"],
        "checks_of_two_few": ["two", "218", "8"],
    },
    "checks_designs": {
        "checks_designs_whole": designs(500, 1, "0", "boxes", "self", "modes"),
        "checks_designs_broken": designs(10, 2, "4", "boxes"),
        "checks_designs_exact": designs(300, 4, "4", "exact"),
        "checks_designs_aborted": designs(10, 2, "3", "self", "modes"),
        "checks_designs_conics": ["conic", "0", "60", "0", "self", "modes"],
        "checks_designs_odd": ["odd", "0", "64", "3", "boxes", "self", "modes"],
        "checks_designs_beyond": ["beyond", "0", "40", "0", "boxes"],
        "checks_designs_turned": ["sheet", "503", "1", "0", ",", "pair", "515", "1", "0", ",", "pair", "23", "1", "0"],
        "checks_designs_slow": ["pair", "21", "1", "3", "boxes"],
        "checks_designs_few": ["plate", "14", "1", "1", "boxes", "self", ",", "pair", "506", "3", "2", "boxes", "self", ",", "wires", "12", "2", "2",
                               "self", ",", "sheet", "505", "2", "1", "boxes", "self"],
    },
    "int2d_self": {"int2d_self": [], "int2d_self_many": ["424242", "6"]},
    "convert_offset": {"convert_offset": ["64"], "convert_offset_many": ["4000"]},
    "classify_inter": {"classify_inter_bodies": ["bodies"]},
    "geom_grid": {"geom_grid": ["2"], "geom_grid_many": ["400"]},
    "intss_impimp": {"intss_impimp": ["0"], "intss_impimp_ct": ["1"], "intss_impimp_cycy": ["2"], "intss_impimp_cycy2": ["3"]},
    "intss_inter": {"intss_inter_gg": ["0"], "intss_inter_inf": ["1"], "intss_inter_gp": ["2"], "intss_inter_pp": ["3"],
                    "intss_inter_aux": ["4"]},
    "intss_model": {"intss_model": [], "intss_model_pl": ["pl"], "intss_model_poly": ["poly"]},
    "intss_prmprm": {"intss_prmprm": ["0"], "intss_prmprm_q": ["1"], "intss_prmprm_lst": ["2"], "intss_prmprm_grid": ["3"],
                     "intss_prmprm_b": ["4"], "intss_prmprm_q2": ["5"], "intss_prmprm_wlt": ["6"], "intss_prmprm_tz": ["7"]},
    "intss_walk": {"intss_walk": ["16"], "intss_walk_hard": ["12", "hard"]},
    "topo_bintools": {"topo_bintools_bodies": ["bodies"]},
}


def jobs():
    for source in sorted(HERE.glob("*.cpp")):
        if not source.stem.endswith("_bench"):
            for name, args in PARTS.get(source.stem, {source.stem: []}).items():
                yield name, source.stem, args


def make(job, folder):
    name, program, args = job
    part, start = folder / f"{name}.json.{os.getpid()}", time.time()
    try:
        with open(part, "w") as out:
            code = subprocess.run([str(HERE / "bin" / program), *args], stdout=out, stderr=subprocess.DEVNULL, timeout=LIMIT,
                                  env={**os.environ, "OMP_NUM_THREADS": "1"}).returncode
    except subprocess.TimeoutExpired:
        code = f"stopped after {LIMIT} s"
    if code:
        part.unlink()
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
    programs = sorted({f"bin/{program}" for _, program, _ in todo})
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
