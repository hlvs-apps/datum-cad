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


PARTS = {
    "bop_pairs": {"bop_pairs": ["2", "1", "0"], "bop_pairs_many": ["150", "60", "96"]},
    "gchk_bool": {"gchk_booleans": ["json", "13-19", "13-33"], "gchk_booleans_bare": ["json", "22-2", "22-13"],
                  "gchk_booleans_rings": ["json", "25-5027", "39-75"],
                  "gchk_booleans_leaning": ["json", "18-59", "18-55", "23-126"],
                  "gchk_booleans_leaning_many": ["json", *(f"23-{seed}" for seed in range(100, 171)), *(f"18-{seed}" for seed in range(100, 191))],
                  "gchk_booleans_bare_many": ["json", *(f"22-{seed}" for seed in range(1, 61))],
                  "gchk_booleans_placed_many": ["json", *(f"{family}-{seed}" for seed in range(1, 4) for family in
                                                          (*range(26, 39), *range(100, 105), *range(108, 114), 121, 123, *range(126, 132), *range(134, 139))
                                                          if (family % 100, seed) != (37, 2))],  # OCCT's fuse keeps both bodies.
                  "gchk_booleans_many": ["json", *(f"{family}-{seed}" for seed in range(300, 305) for family in range(20) if family not in (5, 7))]},
    "gchk_chain": {"gchk_chain": "1460 1427 1225 1345 1424 1540 1409".split(), "gchk_chain_many": [str(seed) for seed in range(1001, 1201)]},
    "gchk_contacts": {},  # Takes how many places and prints a text.
    "gchk_tools": {"gchk_tools": ("volume-34-22 volume-0-24 volume-4-24 volume-13-22 wires-11-26 wires-8-24 wires-19-22 fuse-34-22 fuse-27-22 fuse-30-23 "
                                  "inside-11-25 inside-35-24 ray-27-21 ray-0-23 ray-30-22 fuse-21-51").split(),
                   "gchk_tools_many": [f"{kind}-{family}-{seed}" for seed in (23, 24) for family in (*range(5), 6, *range(8, 14), 18, 19, 21, *range(24, 36))
                                       for kind in ("volume", "wires", "fuse", "inside", "ray")]},
    "gchk_defeature": {"gchk_defeature": ["1", "5", "6", "12", "13", "20", "41", "328", "370"]},
    "gchk_measure": {"gchk_measure": ["40"]},
    "gchk_query": {"gchk_query": ["json", "cflidDvn2pgsxkjaAPm", "1-3", "4-2"],
                   "gchk_query_many": ["json", "cflidDvn2pgsxkjaA", *(f"{family}-{seed}" for seed in range(300, 304) for family in range(14) if family != 5)]},
    "gaps_cells": {"gaps_cells": ["30"], "gaps_cells_many": ["300"]},
    "gaps_defeature": {"gaps_defeature": ["14"], "gaps_defeature_many": ["240"]},
    "gaps_periodic": {"gaps_periodic": ["14"], "gaps_periodic_many": ["200"]},
    "gaps_section": {"gaps_section": ["0-1", "1-2", "4-2", "9-2"],
                     "gaps_section_many": [f"{family}-{seed}" for seed in range(1, 7) for family in (*range(13), 18, 19, 21)]},
    "gaps_simplify": {"gaps_simplify": "0-1 0-2 0-3 2-1 2-2 9-1 12-1 13-1 17-1 17-2".split(),
                      "gaps_simplify_many": [f"{family}-{seed}" for seed in range(1, 11) for family in (*range(20), 24) if family not in (5, 7)]},
    "gaps_ds": {},  # Takes two bodies: see occt-probe ds.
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
