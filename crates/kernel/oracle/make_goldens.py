#!/usr/bin/env python3
"""make_goldens.py <folder of OCCT 8.0.2> <folder of the answers> [name ...]

Builds the oracle programs and writes the stored answers that are missing in the folder, side by side.
A file that is there stays as it is: remove it to have it made again. A name is one of an answer file, without .json."""
import concurrent.futures as cf, os, pathlib, subprocess, sys, tempfile, time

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
    "blend_free": {},  # These five take the number of a body; the stored files are cases picked from many bodies.
    "blend_laws": {},
    "blend_nasty": {},
    "blend_ops": {},
    "blend_rest": {},
    "blend_kpart": {"blend_kpart": ["small"], "blend_kpart_all": []},
    "blend_spine": {"blend_spine": ["60"], "blend_spine_all": ["2000"]},
    "blend_walk": {"blend_walk": ["small"], "blend_walk_all": []},
    "blend_ways": {"blend_ways": ["small"], "blend_ways_all": [], "blend_sections_all": ["sections"], "blend_smooth": ["smooth"],
                   "blend_smooth_all": ["smooth_all"]},
    "appdef_variational": {"appdef_variational": [], "appdef_variational_small": ["small"]},
    "brepfill_evolved": {"brepfill_evolved": [], "brepfill_evolved_volume": ["volume"]},
    "brepfill_pipeshell": {f"brepfill_pipeshell_{k}": [k] for k in ("datum", "modes", "corners")},
    "brepfill_thrusections": {f"brepfill_thrusections_{k}": [k] for k in ("datum", "modes")},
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
    "check_mutants": {"check_mutants": ["60"], "check_mutants_exact": ["30", "exact"]},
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
    "fillet2d_api": {"fillet2d_api": [], "fillet2d_api_many": ["4000"]},
    "fillet2d_builder": {"fillet2d_builder": [], "fillet2d_builder_many": ["4000"]},
    "gcc_ana": {"gcc_ana": [], "gcc_ana_many": ["400"]},
    "gcc_geom2d": {"gcc_geom2d": [], "gcc_geom2d_many": ["500"]},
    "gce": {"gce": [], "gce_many": ["200"]},
    # These take a family or seeds, and OCCT crashes on some of them: see the top of each file.
    "hlr_check": {},
    "hlr_calls": {},
    "geom_grid": {"geom_grid": ["2"], "geom_grid_many": ["400"]},
    "heal_ops": {"heal_many": []},  # Its arguments: see FROM_FILES.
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
    "offset3d_random": {"offset3d_random_tool": ["tool"], "offset3d_random_pairs": ["pairs", "2"], "offset3d_random_offset": ["offset", "2"],
                        "offset3d_sides_tool": ["sides_tool"], "offset3d_sides_offset": ["sides_offset", "2"]},
    "step_caf": {"step_caf_all": ["100", "400"], "step_caf_odd": ["1000", "1150", "odd"], "step_caf_some": ["2000", "2300", "some"]},
    "step_geom_write": {"step_geom_write": [], "step_geom_write_many": ["100"]},
    "step_write": {"step_write": [], "step_write_own": ["all"]},
    "offset2d_make": {"offset2d_make": [], "offset2d_make_tangent": ["12", "tangent"]},
    "check_sweeps": {f"check_sweeps_{k}": [k, seed, "100"] for k, seed in [("datum", "21"), ("loft", "21"), ("pipe", "21"), ("support", "1"), ("pipeshell", "27")]},
    "check_sweeps_solids": {f"check_sweeps_solids_{k.replace('-', '_')}": [k, *which] for k, *which in [
        ("pipeshell", "2", "31", "9"), ("pipe", "2", "40"), ("loft", "1", "50"), ("ruled", "2", "300"), ("draft", "1", "100"), ("support", "1", "150"), ("corner", "1", "100"),
        ("turned-pipeshell", "1", "200"), ("turned-pipe", "1", "200"), ("turned-loft", "1", "200"), ("pointed-pipeshell", "1", "100")]},
    # These take shapes in files, or write such files: the head of each source names the calls.
    **{name: {} for name in ("mesh_copy", "mesh_corpus", "mesh_gen", "mesh_steps", "meshcheck", "meshcheck_cuts", "meshcheck_gen",
                              "meshcheck_odd")},
    **{f"chfi3d_{k}": {f"chfi3d_{k}": [], f"chfi3d_{k}_small": ["small"]}
       for k in ("below", "compute", "corner_parts", "ds", "geom", "spine", "stripe", "topo", "walk")},
    "chfi3d_chamfer": {"chfi3d_chamfer": [], **{f"chfi3d_chamfer_{k}": [k] for k in ("small", "more", "open", "random")},
                       "chfi3d_chamfer_random_5": ["SEED=5", "random"]},
    "chfi3d_corner": {**{f"chfi3d_corner_{k}": [k] for k in ("all", "small", "more", "random", "round", "prepare")},
                      **{f"chfi3d_corner_{k}_5": ["SEED=5", k] for k in ("random", "round")},
                      "chfi3d_corner_closed": ["SEED=5", "random", "random_12", "10"]},
    "chfi3d_surf": {"chfi3d_surf": [], "chfi3d_surf_small": ["small"], "chfi3d_surf_more": ["more"]},
    "fillet_designs": {"fillet_designs": ["0", "840"], "fillet_designs_small": ["0", "5"]},
    "fchk_calls": {"fchk_calls": ["600+80", "840+80", "1160+80", "100012+60", "100252+60", "200006+40", "200206+40", "300000+40", "300120+21"],
                   "fchk_lost": ["653:13", "1495:7", "300037:0", "300044:4", "442:15", "100446:1,3", "100608:5", "300123:15",
                                 "1084:8", "300170:10"],
                   "fchk_corners": ["852:7", "1535:9"]},
    "fchk2_calls": {"fchk2_calls": ["1000+180", "1348", "3022", "3247", "9088", "9148"],
                    "fchk2_lost": ["1345:7", "3217:20,34", "3382:30", "9202:3", "9463:1,3", "3383:25"],
                    "fchk2_crossed": ["3082:30", "1285:35", "1038:35", "1101:27", "1136:21"],
                    "fchk2_rims": ["20353:3"]},
    "fillet_surf": {"fillet_surf": [], "fillet_surf_small": ["small"]},
    "tob_hbuilder": {"tob_hbuilder": ["0", "5"], "tob_hbuilder_many": ["0", "700"], "tob_hbuilder_pairs": ["pairs", "6", "3"],
                     "tob_hbuilder_pairs_many": ["pairs", "0", "160"], "tob_hbuilder_approx": ["approx", "0", "100"],
                     "tob_hbuilder_bounded": ["bounded", "0", "100"], "tob_hbuilder_bounded_small": ["bounded", "6", "1"],
                     "tob_hbuilder_parts": ["parts", "0", "200"], "tob_hbuilder_parts_small": ["parts", "1198", "12"]},
    "tob_tool": {"tob_tool": ["1"], "tob_tool_many": ["150"], "tob_tool_rest": ["rest", "1"], "tob_tool_rest_many": ["rest", "150"]},
    "topopebrepds_funcs": {"topopebrepds_funcs": [], "topopebrepds_funcs_small": ["small"], "topopebrepds_approx": ["approx"],
                           "topopebrepds_approx_small": ["approx", "small"]},
    "topopebrepds_tools": {"topopebrepds_tools": [], "topopebrepds_tools_small": ["small"], "topopebrepds_fuzz": ["fuzz"],
                           "topopebrepds_rest": ["rest"], "topopebrepds_rest_small": ["rest", "small"]},
    # Ten kinds of bodies in turn; "all": with all joins and options.
    "offset3d_bodies": {"offset3d_bodies": ["0", "159"], "offset3d_bodies_all": ["500", "579", "all"]},
    # Bodies of thirteen kinds in turn, and from 10000 on of seven with poles.
    "offset3d_check": {"offset3d_check": ["0", "259"], "offset3d_check_poles": ["10000", "10209"]},
    "offset3d_check_more": {f"offset3d_check_{k}": [k, "0", last] for k, last in
                            [("draft", "129"), ("middle", "90"), ("simple", "259"), ("api", "129"), ("normproj", "129")]}
                           | {"offset3d_second_draft": ["draft", "20000", "20029", "second"]},
    # Fourteen kinds more, from 20000 on bodies beside seams, from 30000 on folded spline faces.
    "offset3d_second": {"offset3d_second": ["0", "139"], "offset3d_second_seams": ["20000", "20059"], "offset3d_second_folded": ["30000", "30059"]},
    "offset3d_known": {"offset3d_known": ["0", "199"]},
    "offset3d_make": {"offset3d_make_ordered": []},
    "offset3d_simple": {"offset3d_simple": [], "offset3d_sheets": ["sheets"]},
    "offset3d_splits": {"offset3d_splits_ordered": []},
    "step_read": {"step_read_files": ["step_read_many.py", "3", "500", "20"]},  # By a script that runs the program.
    "step_rewrite": {"step_rewrite_all": []},  # These two take files that scripts write: see FROM_FILES.
    "step_to_geom": {"step_to_geom_many": []},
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


def written_by(script, folder, *args):
    """The names of the files that a script writes into the folder."""
    return subprocess.run([sys.executable, HERE / script, folder, *args], check=True, capture_output=True, text=True).stdout.split()


# The arguments of answers about files that are made first, in a folder that is gone afterwards.
FROM_FILES = {
    "heal_many": heal_questions,
    "step_rewrite_all": lambda folder: ["--json", *written_by("step_inputs.py", folder, "2", "4", "2500")],
    "step_to_geom_many": lambda folder: written_by("step_geom_inputs.py", folder, "2", "400"),
}
# Answers that lie in the folder and cannot be made here: picked from many runs, or about files that are not in the repository.
BY_HAND = {
    **{f"blend_{part}_all": "cases of many bodies, one after the other, see the heads of blend_nasty.cpp, blend_laws.cpp and blend_rest.cpp"
       for part in ("ball", "kfree", "kmore", "laws", "more", "nasty")},
    "check_filling_c0_all": "the cases of brepfill_filling in which a filling is not smooth",
    "check_sweeps_closed_guide": "two cases of check_sweeps",
    "heal_check2_many": "bodies of heal_check2 and what heal_ops makes of them",
    **{f"hlr_check_{k}": "drawings of many seeds, OCCT crashes on some: see the head of hlr_check.cpp" for k in ("designs", "parallels")},
    **{name: "bodies that mesh_gen, meshcheck_gen, meshcheck_cuts and meshcheck_odd write into a folder beside it, see the heads of meshcheck.cpp and mesh_corpus.cpp"
       for name in ("mesh_corpus", "meshcheck_cuts", "meshcheck_odd", "meshcheck_relative")},
    "offset3d_parts": "parts from STEP files",
    **{f"offset3d_fault_{k}": "runs of offset3d_check and offset3d_bodies" for k in ("panic", "crash", "hang", "other")},
    "offset3d_fault_damaged": "bodies of offset3d_second in which one number is another",
    "offset3d_second_draft_small": "runs of offset3d_second_draft",
    **{name: "STEP files of datum's tests, of the bench and of other programs" for name in ("step_ask_all", "step_caf_files", "step_for_datum_all")},
    "step_write_booleans": "the bodies of the bench as .brep files",
    "step_write_corpus": "the bodies of heal_corpus and heal_wires",
}


def make(job, folder):
    name, program, args = job
    if name not in FROM_FILES:
        return run(job, folder)
    with tempfile.TemporaryDirectory(prefix="goldens-") as files:
        return run((name, program, FROM_FILES[name](files)), folder)


def run(job, folder):
    name, program, args = job
    part, start = folder / f"{name}.json.{os.getpid()}", time.time()
    seed = dict(a.split("=") for a in args if a.startswith("SEED="))  # Goes into the environment, for other random bodies.
    args = [a for a in args if not a.startswith("SEED=")]
    command = [HERE / "bin" / program, *args]
    if program in UNWRITTEN:
        command = [sys.executable, HERE / "unwritten.py", HERE / "bin" / program, part, *args]
    if args and args[0].endswith(".py"):
        command = [sys.executable, HERE / args[0], *args[1:]]
    try:
        with open(os.devnull if program in UNWRITTEN else part, "w") as out:
            code = subprocess.run(command, stdout=out, stderr=subprocess.DEVNULL, timeout=LIMIT,
                                  env={**os.environ, "OMP_NUM_THREADS": "1", **seed}).returncode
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
        sys.exit("\n".join(f"{name}: {BY_HAND.get(name, 'no such answers')}" for name in sorted(unknown)))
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
