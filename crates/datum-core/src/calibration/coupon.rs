//! The THREAD COUPON (LANGUAGE.md §11.4, `datum calibrate coupon`): the marked test plate that
//! measures a printer's thread fit. datum writes it as ordinary datum SOURCE — built and
//! exported like any design (`datum build coupon.datum -o coupon.stl`), every piece with its
//! clearance written as the 4th argument, so a calibration never moves a coupon.
//!
//! Per size (`M8 x 1.25`): a row of SCREWS printed standing (the head on the bed, the thread
//! up), a row of NUTS printed standing (the thread axis vertical) and a row of nuts printed
//! LYING (the axis horizontal), each piece at one step of the clearance LADDER ([`Ladder`]:
//! `center + (k - mid) * step` for `k = 1 ..= steps`). Screws are only printed standing (the
//! owner never prints screws lying). A step the builders refuse — a printed M6 screw looser
//! than +0.008 mm does not engage the tested hole (`E0499`) — is left out and listed in
//! [`Coupon::skipped`].
//!
//! MARKS, the same on every piece (the owner's M6 coupon of 2026-12-08):
//!
//! - the CLEARANCE STEP `k` = the number of GROOVES (1 wide, 0.8 deep, 2 apart) across one side
//!   face, along the thread axis (1 = the tightest);
//! - the PRINT ORIENTATION = the number of round DOTS (pits Ø2, 1 deep) on one end face: 1 dot
//!   standing, 2 dots lying.
//!
//! The source's header holds the legend for the owner and, one line per size, piece and
//! orientation, the machine-readable LADDER (`// datum-coupon M8x1.25 hole lying 1=-0.1mm …`,
//! [`read_ladders`]): a best pair read off the pieces' marks ([`BestPair`]) becomes the
//! measured fit from the coupon itself ([`fit_from_marks`]), whatever ladder it was printed
//! with. Everything is a pure function of the spec: byte-deterministic.
//!
//! BASIS ([`Basis`]): a coupon measures clearances against datum's tested thread (`pretuned`,
//! `printed_thread(…, c)`) or against the ISO 68-1 basic thread (`iso`,
//! `printed_thread_iso(…, c)`); every ladder line records it (`basis=iso`; a line without it,
//! written before the key, is pretuned), and a coupon is only recorded into a printer of the
//! same basis ([`coupon_basis`]).

use crate::calibration::{
    check_value_of, fmt_mm, format_clearance, format_size, piece_word, size_arg, Orientation,
};
use crate::printed_thread::{radii_with_of, Basis, Kind};

/// The first line of every coupon datum writes (it only ever overwrites a file starting so).
pub const MARK: &str = "// datum calibrate coupon";

/// The prefix of a machine-readable ladder line in the coupon's header.
pub const LADDER_LINE: &str = "// datum-coupon ";

/// The clearance ladder of a coupon: `steps` pieces `step` mm apart, centred on `center`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ladder {
    /// The clearance of the middle piece (mm): 0 = datum's tested thread.
    pub center: f64,
    /// The clearance step between neighbouring pieces (mm).
    pub step: f64,
    /// How many pieces per row (odd, 1 ..= 7: the middle one is the center; 1 = only the center,
    /// one fit tried at a time).
    pub steps: usize,
}

/// The owner's M6 ladder: five steps of 0.05 mm around the tested thread (−0.10 … +0.10 mm).
pub const DEFAULT_LADDER: Ladder = Ladder {
    center: 0.0,
    step: 0.05,
    steps: 5,
};

impl Ladder {
    /// The clearance (mm) of the piece with `k` grooves (`1 ..= steps`), rounded to 1e-6 mm.
    pub fn clearance(&self, k: usize) -> f64 {
        let mid = (self.steps as f64 + 1.0) / 2.0;
        let c = self.center + (k as f64 - mid) * self.step;
        let c = (c * 1e6).round() / 1e6;
        if c == 0.0 {
            0.0
        } else {
            c
        }
    }

    /// Whether this ladder can be printed and read: an odd number of steps from 1 to 7 (the
    /// grooves must fit a side face; 1 is the center alone), a step of more than 0 and at most 0.25 mm, a center of
    /// at most ±0.5 mm.
    pub fn check(&self) -> Result<(), String> {
        if !(1..=7).contains(&self.steps) || self.steps.is_multiple_of(2) {
            return Err(format!(
                "a coupon has 1, 3, 5 or 7 steps (the middle one is the center), not {}",
                self.steps
            ));
        }
        if !(self.step.is_finite() && self.step > 0.0 && self.step <= 0.25) {
            return Err(format!(
                "the clearance step must be more than 0 and at most 0.25 mm, not {} mm",
                fmt_mm(self.step)
            ));
        }
        if !(self.center.is_finite() && self.center.abs() <= 0.5) {
            return Err(format!(
                "the ladder's center must be within ±0.5 mm of datum's tested thread, not {} mm",
                fmt_mm(self.center)
            ));
        }
        Ok(())
    }
}

/// One piece of a coupon.
#[derive(Clone, Debug, PartialEq)]
pub struct Piece {
    /// Its binding in the source (and its file name in `datum export`): `m8_nut_lying_2`.
    pub name: String,
    pub d: f64,
    pub pitch: f64,
    pub kind: Kind,
    pub orientation: Orientation,
    /// Its number of grooves (the ladder step).
    pub grooves: usize,
    /// Its clearance (mm).
    pub clearance: f64,
}

/// A generated coupon.
#[derive(Clone, Debug, PartialEq)]
pub struct Coupon {
    /// The datum source (write it to a `.datum` file).
    pub source: String,
    /// The legend for the owner (also the source's header, without the comment marks).
    pub legend: String,
    /// Every piece, in plate order.
    pub pieces: Vec<Piece>,
    /// The ladder steps left out, and why.
    pub skipped: Vec<String>,
}

/// The dimensions of one size's pieces (mm).
struct Dims {
    /// Screw head: square side and height.
    head_w: f64,
    head_h: f64,
    /// Screw thread length.
    thread_len: f64,
    /// Nut block: square side and height (along the thread).
    nut_w: f64,
    nut_h: f64,
}

fn dims(d: f64, steps: usize) -> Dims {
    // Every groove (1 wide, 2 apart) must fit a side face: 2·steps.
    let grooves = 2.0 * steps as f64;
    let nut_h = (d.max(6.0) * 2.0).round() / 2.0;
    Dims {
        head_w: (d + 4.0).max(grooves).ceil(),
        head_h: (0.5 * d).max(3.5),
        thread_len: nut_h + 2.0,
        nut_w: (d + 6.0).max(grooves + 2.0).ceil(),
        nut_h,
    }
}

/// `m8`, `m8x1` (a pitch other than the ISO coarse one), `m3_5`: a size in a binding name.
fn ident(d: f64, pitch: f64) -> String {
    let base = format!("m{}", fmt_mm(d));
    let s = if crate::norms::coarse_pitch_mm(d).is_some_and(|c| (c - pitch).abs() < 1e-9) {
        base
    } else {
        format!("{base}x{}", fmt_mm(pitch))
    };
    s.replace(['.', '-'], "_")
}

/// A length literal of the source: `12.5mm`, `-0.1mm`.
fn mm(v: f64) -> String {
    format!("{}mm", fmt_mm(v))
}

/// Generate the coupon of `sizes` (diameter, pitch in mm; in the order given, each once) on
/// `ladder`, on datum's tested thread. `Err` when the ladder or a size cannot be printed at
/// all.
pub fn generate(sizes: &[(f64, f64)], ladder: &Ladder) -> Result<Coupon, String> {
    generate_of(sizes, ladder, Basis::Pretuned)
}

/// The ladder center a coupon on `basis` uses when none is given: 0 on datum's tested thread
/// (the owner's M6 ladder); on the ISO basic thread +0.05 mm per piece — its clearance 0 has
/// no flank gap at all, so the ladder (−0.05 … +0.15 mm with the default step) starts at a
/// tight fit instead of an interference.
pub fn default_center(basis: Basis) -> f64 {
    match basis {
        Basis::Pretuned => 0.0,
        Basis::Iso => 0.05,
    }
}

/// [`generate`] on `basis`: every piece calls the builder of that basis with its clearance
/// (`printed_thread_iso(…, c)` on the ISO basis), the ladder lines record it.
pub fn generate_of(sizes: &[(f64, f64)], ladder: &Ladder, basis: Basis) -> Result<Coupon, String> {
    ladder.check()?;
    if sizes.is_empty() {
        return Err("name at least one thread size (`--size M8`)".into());
    }
    let mut seen: Vec<(f64, f64)> = Vec::new();
    for &(d, p) in sizes {
        if seen
            .iter()
            .any(|&(a, b)| (a - d).abs() < 1e-6 && (b - p).abs() < 1e-6)
        {
            return Err(format!("the size {} is given twice", format_size(d, p)));
        }
        // The size itself (with the tested clearance) must be one the hole builder takes.
        check_value_of(Kind::Hole, basis, d, p, 0.0)
            .map_err(|e| format!("{} cannot be printed: {e}", format_size(d, p)))?;
        seen.push((d, p));
    }
    let gap = 4.0;
    let mut pieces: Vec<Piece> = Vec::new();
    let mut skipped: Vec<String> = Vec::new();
    let mut lets: Vec<String> = Vec::new();
    let mut ladders: Vec<String> = Vec::new();
    let mut legend: Vec<String> = Vec::new();
    let mut y0 = 0.0;
    for &(d, p) in sizes {
        let dm = dims(d, ladder.steps);
        let pitch_x = dm.head_w.max(dm.nut_w) + gap;
        let id = ident(d, p);
        let size = format_size(d, p);
        legend.push(String::new());
        legend.push(format!(
            "{size} — the clearance of each piece by its number of grooves:"
        ));
        let mut head = format!("  {:<16}", "grooves");
        for k in 1..=ladder.steps {
            head.push_str(&format!("{k:>9}"));
        }
        legend.push(head);
        let rows: [(Kind, Orientation, &str); 3] = [
            (Kind::Screw, Orientation::Standing, "screw standing"),
            (Kind::Hole, Orientation::Standing, "nut standing"),
            (Kind::Hole, Orientation::Lying, "nut lying"),
        ];
        let mut y = y0;
        for (kind, o, label) in rows {
            let depth = match (kind, o) {
                (Kind::Screw, _) => dm.head_w,
                (Kind::Hole, Orientation::Standing) => dm.nut_w,
                (Kind::Hole, Orientation::Lying) => dm.nut_h,
            };
            let mut row = format!("  {label:<16}");
            let mut ladder_line = format!(
                "{LADDER_LINE}{} {} {} basis={}",
                size_arg(d, p),
                piece_word(kind),
                o.word(),
                basis.word()
            );
            let mut any = false;
            for k in 1..=ladder.steps {
                let c = ladder.clearance(k);
                if let Err(why) = check_value_of(kind, basis, d, p, c) {
                    // The builder's engagement message ends with the clearance that still
                    // engages: that is the reason worth a line.
                    let why = match why.rsplit_once(": ") {
                        Some((_, tail)) if why.contains("does not engage") => {
                            format!("it would not engage the tested partner — {tail}")
                        }
                        _ => why,
                    };
                    row.push_str(&format!("{:>9}", "—"));
                    skipped.push(format!(
                        "{size} {label} with {k} groove{} ({}): {why}",
                        if k == 1 { "" } else { "s" },
                        format_clearance(c)
                    ));
                    continue;
                }
                any = true;
                row.push_str(&format!("{:>9}", format_clearance(c)));
                ladder_line.push_str(&format!(" {k}={}", format_clearance(c)));
                let x = (k - 1) as f64 * pitch_x;
                let (name, call) = match (kind, o) {
                    (Kind::Screw, _) => (
                        format!("{id}_screw_{k}"),
                        format!(
                            "move(screw({}, {}, {}, {k}, {}, {}, {}), {}, {}, 0mm)",
                            mm(d),
                            mm(p),
                            mm(c),
                            mm(dm.head_w),
                            mm(dm.head_h),
                            mm(dm.thread_len),
                            mm(x),
                            mm(y - dm.head_w / 2.0)
                        ),
                    ),
                    (Kind::Hole, o) => {
                        let r = radii_with_of(Kind::Hole, basis, d, p, c);
                        // The 45° exit chamfer: from inside the minor bore up to 0.3 mm past
                        // the major diameter at the far face, ending 1 mm above it.
                        let base = r.bottom - 0.25;
                        let top = r.major + 1.3;
                        let z0 = dm.nut_h - (r.major + 0.3 - base);
                        let nut = format!(
                            "nut({}, {}, {}, {k}, {}, {}, {}, {}, {}, {})",
                            mm(d),
                            mm(p),
                            mm(c),
                            if o == Orientation::Standing { 1 } else { 2 },
                            mm(dm.nut_w),
                            mm(dm.nut_h),
                            mm(2.0 * base),
                            mm(2.0 * top),
                            mm(z0)
                        );
                        match o {
                            Orientation::Standing => (
                                format!("{id}_nut_standing_{k}"),
                                format!("move({nut}, {}, {}, 0mm)", mm(x), mm(y - dm.nut_w / 2.0)),
                            ),
                            Orientation::Lying => (
                                format!("{id}_nut_lying_{k}"),
                                format!(
                                    "move(rotate({nut}, 1, 0, 0, 90deg), {}, {}, {})",
                                    mm(x),
                                    mm(y),
                                    mm(dm.nut_w / 2.0)
                                ),
                            ),
                        }
                    }
                };
                lets.push(format!("    let {name} = {call};"));
                pieces.push(Piece {
                    name,
                    d,
                    pitch: p,
                    kind,
                    orientation: o,
                    grooves: k,
                    clearance: c,
                });
            }
            legend.push(row);
            if any {
                ladders.push(ladder_line);
            }
            y -= depth + gap;
        }
        y0 = y - gap;
    }
    if pieces.is_empty() {
        return Err("no piece of this ladder can be printed".into());
    }
    let mut out = String::new();
    out.push_str(&format!(
        "{MARK} — a printed-thread test coupon (LANGUAGE.md §11.4). Generated by datum; do not \
         edit.\n"
    ));
    out.push_str(&format!(
        "// Sizes: {}. Ladder: {} steps of {} around {} (the middle step). Basis: {}.\n",
        sizes
            .iter()
            .map(|&(d, p)| format_size(d, p))
            .collect::<Vec<_>>()
            .join(", "),
        ladder.steps,
        format_clearance(ladder.step),
        format_clearance(ladder.center),
        basis.word()
    ));
    out.push_str("//\n");
    for l in legend_header(basis)
        .lines()
        .chain(legend.iter().map(String::as_str))
    {
        if l.is_empty() {
            out.push_str("//\n");
        } else {
            out.push_str(&format!("// {l}\n"));
        }
    }
    out.push_str("//\n");
    for l in &ladders {
        out.push_str(l);
        out.push('\n');
    }
    out.push_str("\nfn main() {\n    process fdm;\n");
    for l in &lets {
        out.push_str(l);
        out.push('\n');
    }
    out.push_str("    let coupon = union(\n");
    for (i, piece) in pieces.iter().enumerate() {
        let sep = if i + 1 == pieces.len() { "" } else { "," };
        out.push_str(&format!("        {}{sep}\n", piece.name));
    }
    out.push_str("    );\n");
    out.push_str("    // no two pieces touch on the bed\n");
    out.push_str("    obligation(interference(coupon) <= 0.0, fdm);\n");
    out.push_str("    emit coupon;\n}\n");
    match basis {
        Basis::Pretuned => out.push_str(HELPERS),
        Basis::Iso => out.push_str(
            &HELPERS
                .replace("printed_thread(", "printed_thread_iso(")
                .replace("printed_thread_hole(", "printed_thread_hole_iso(")
                .replace("datum's\n// hole,", "the ISO\n// hole,"),
        ),
    }
    let mut text = legend_header(basis);
    for l in &legend {
        text.push_str(l);
        text.push('\n');
    }
    Ok(Coupon {
        source: out,
        legend: text,
        pieces,
        skipped,
    })
}

/// The legend's fixed part.
fn legend_header(basis: Basis) -> String {
    format!(
        "How to read the pieces:\n\
     - CLEARANCE STEP = the number of GROOVES across one side face (1 = the tightest);\n\
     - PRINT ORIENTATION = the number of round DOTS on one end face: 1 standing, 2 lying.\n\
     Screw every screw into the nuts of its size, standing and lying; note per size the screw\n\
     and the standing and lying nut of the best pair (no play, no force), then record them.\n\
     Clearance: the change of the flank gap against {} (positive looser).\n",
        basis.reference()
    )
}

/// The coupon's helper functions (the same for every coupon).
const HELPERS: &str = r#"
// CLEARANCE mark: k grooves 1 wide, 0.8 deep, 2 apart, centred on x = 0, across the face
// y = yf, through z0 .. z1.
fn grooves(s: Solid, k: Count, yf: Length, z0: Length, z1: Length) -> Solid {
    let g = [move(box(1mm, 2mm, z1 - z0 + 2mm), (i - (k - 1) / 2.0) * 2mm - 0.5mm, yf - 0.8mm, z0 - 1mm) for i in 0..k];
    return cut(s, union(..g));
}

// ORIENTATION mark: round pits Ø2, 1 deep, into the end face z = zf, at the points `at`.
fn dot(at: (Length, Length), zf: Length) -> Solid {
    let (x, y) = at;
    return move(cylinder(2mm, 2mm, datum_z()), x, y, zf - 1mm);
}
fn dots(s: Solid, at: [(Length, Length)], zf: Length) -> Solid {
    let p = [dot(at[i], zf) for i in 0..len(at)];
    return cut(s, union(..p));
}

// A test screw, printed standing: a w x w x h head on z = 0 (the bed), then `len` of thread
// d x p at clearance c; the grooves on the head's +Y side, one dot in its bed face.
fn screw(d: Length, p: Length, c: Length, k: Count, w: Length, h: Length, len: Length) -> Solid {
    let head = move(box(w, w, h + 0.01mm), -w / 2, -w / 2, 0mm);
    let thread = move(printed_thread(d, p, len, c), 0mm, 0mm, h);
    return dots(grooves(fuse(head, thread), k, w / 2, 0mm, h), [(0mm, -w / 4)], 0mm);
}

// A test nut: a w x w x h block, the thread d x p at clearance c through it along +Z (datum's
// hole, its entry chamfer at z = 0) and a 45° exit chamfer (a cone from `cb` at `cz` to `ct`);
// the grooves on its +Y side, o dots (1 standing, 2 lying) in its face z = h.
fn nut(d: Length, p: Length, c: Length, k: Count, o: Count, w: Length, h: Length, cb: Length, ct: Length, cz: Length) -> Solid {
    let block = move(box(w, w, h), -w / 2, -w / 2, 0mm);
    let hole = printed_thread_hole(d, p, h + 1mm, c);
    let exit = move(cone(cb, ct, (ct - cb) / 2, datum_z()), 0mm, 0mm, cz);
    let at = [(-w / 2 + 2mm, -w / 2 + 2mm), (w / 2 - 2mm, -w / 2 + 2mm)];
    let marked = dots(grooves(block, k, w / 2, 0mm, h), [at[i] for i in 0..o], h);
    return cut(marked, fuse(hole, exit));
}
"#;

/// One machine-readable ladder line of a coupon: the size, the piece, the orientation and the
/// clearance (mm) of each number of grooves.
#[derive(Clone, Debug, PartialEq)]
pub struct LadderLine {
    pub d: f64,
    pub pitch: f64,
    pub kind: Kind,
    pub orientation: Orientation,
    /// What its clearances are measured against (`basis=…`; a line without it is pretuned).
    pub basis: Basis,
    /// `(grooves, clearance mm)`, in the order written.
    pub steps: Vec<(usize, f64)>,
}

/// Read the ladder lines of a coupon's source ([`LADDER_LINE`]). `Err` names the first line
/// that is not one (a hand-edited coupon), or a source that is no datum coupon.
pub fn read_ladders(source: &str) -> Result<Vec<LadderLine>, String> {
    if !source.starts_with(MARK) {
        return Err(format!(
            "not a coupon datum wrote (its first line is not `{MARK} …`)"
        ));
    }
    let mut out = Vec::new();
    for (n, line) in source.lines().enumerate() {
        let Some(rest) = line.strip_prefix(LADDER_LINE) else {
            continue;
        };
        let bad = || format!("line {}: `{line}` is not a ladder line", n + 1);
        let mut words = rest.split_whitespace();
        let (Some(size), Some(piece), Some(o)) = (words.next(), words.next(), words.next()) else {
            return Err(bad());
        };
        let (d, pitch) = crate::calibration::parse_size(size).map_err(|_| bad())?;
        let kind = match piece {
            "screw" => Kind::Screw,
            "hole" => Kind::Hole,
            _ => return Err(bad()),
        };
        let orientation = match o {
            "standing" => Orientation::Standing,
            "lying" => Orientation::Lying,
            _ => return Err(bad()),
        };
        let mut steps = Vec::new();
        let mut basis = Basis::Pretuned;
        let mut words = words.peekable();
        if let Some(b) = words.peek().and_then(|w| w.strip_prefix("basis=")) {
            basis = Basis::parse(b).ok_or_else(bad)?;
            words.next();
        }
        for w in words {
            let (k, c) = w.split_once('=').ok_or_else(bad)?;
            let k: usize = k.parse().map_err(|_| bad())?;
            let c = crate::calibration::parse_clearance(c).map_err(|_| bad())?;
            steps.push((k, c));
        }
        if steps.is_empty() {
            return Err(bad());
        }
        out.push(LadderLine {
            d,
            pitch,
            kind,
            orientation,
            basis,
            steps,
        });
    }
    Ok(out)
}

/// The basis of a coupon's ladder lines ([`read_ladders`]): every line's (pretuned when the
/// coupon has none). `Err` when its lines name two (a hand-edited coupon).
pub fn coupon_basis(ladders: &[LadderLine]) -> Result<Basis, String> {
    let first = ladders.first().map_or(Basis::Pretuned, |l| l.basis);
    if ladders.iter().any(|l| l.basis != first) {
        return Err(
            "the coupon's ladder lines name two bases (`basis=pretuned` and `basis=iso`): one \
             coupon measures against one basis — generate it again"
                .to_string(),
        );
    }
    Ok(first)
}

/// The marks of the best pair of one size, as read off the printed pieces: the number of
/// grooves of the best screw (printed standing) and of the best nut printed standing and lying.
/// A piece not given is not recorded.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BestPair {
    pub screw: Option<usize>,
    pub hole_standing: Option<usize>,
    pub hole_lying: Option<usize>,
}

/// The measured fit of the size `d` x `pitch` from a coupon's ladder lines ([`read_ladders`])
/// and the marks of its best pair — what `ThreadCalibration::record` takes — and notes for
/// the owner: a best piece at an END of its ladder may mean the right clearance lies beyond
/// it. `Err` names a size, piece or number of grooves the coupon does not have.
pub fn fit_from_marks(
    ladders: &[LadderLine],
    d: f64,
    pitch: f64,
    best: &BestPair,
) -> Result<(crate::calibration::ThreadFit, Vec<String>), String> {
    let size = format_size(d, pitch);
    let same = |a: f64, b: f64| (a - b).abs() < 1e-6;
    if !ladders.iter().any(|l| same(l.d, d) && same(l.pitch, pitch)) {
        let on: Vec<String> = ladders.iter().fold(Vec::new(), |mut acc, l| {
            let s = format_size(l.d, l.pitch);
            if !acc.contains(&s) {
                acc.push(s);
            }
            acc
        });
        return Err(format!(
            "this coupon has no {size} pieces (it has {})",
            if on.is_empty() {
                "none".to_string()
            } else {
                on.join(", ")
            }
        ));
    }
    if best == &BestPair::default() {
        return Err(format!(
            "give the grooves of the best {size} screw and / or nuts (standing, lying)"
        ));
    }
    let mut fit = crate::calibration::ThreadFit::new(d, pitch);
    let mut notes = Vec::new();
    for (kind, o, k) in [
        (Kind::Screw, Orientation::Standing, best.screw),
        (Kind::Hole, Orientation::Standing, best.hole_standing),
        (Kind::Hole, Orientation::Lying, best.hole_lying),
    ] {
        let Some(k) = k else { continue };
        let what = match kind {
            Kind::Screw => format!("{size} screws"),
            Kind::Hole => format!("{size} nuts printed {}", o.word()),
        };
        let line = ladders
            .iter()
            .find(|l| same(l.d, d) && same(l.pitch, pitch) && l.kind == kind && l.orientation == o)
            .ok_or_else(|| format!("this coupon has no {what}"))?;
        let Some(&(_, c)) = line.steps.iter().find(|(g, _)| *g == k) else {
            let ks: Vec<String> = line.steps.iter().map(|(g, _)| g.to_string()).collect();
            return Err(format!(
                "the {what} on this coupon have {} grooves, not {k}",
                ks.join(", ")
            ));
        };
        fit.piece_mut(kind).set(o, c);
        let first = line.steps.first().map(|s| s.0);
        let last = line.steps.last().map(|s| s.0);
        if line.steps.len() > 1 && (Some(k) == first || Some(k) == last) {
            let end = if Some(k) == first {
                "tightest"
            } else {
                "loosest"
            };
            notes.push(format!(
                "the best of the {what} is the {end} on the coupon ({}): the right clearance may \
                 lie beyond it — print a coupon centred there (`datum calibrate coupon --size {} \
                 --center {}`)",
                format_clearance(c),
                size_arg(d, pitch),
                format_clearance(c)
            ));
        }
    }
    Ok((fit, notes))
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=a best pair read off the pieces' marks becomes exactly the clearances of
    // those pieces, read from the coupon's OWN ladder lines (a coupon centred elsewhere is read
    // right), and a best piece at a ladder's end says the value may lie beyond it (the owner's
    // M6 result, 1 groove = the tightest step, is such a case); fails_when=marks map through the
    // default ladder instead of the coupon's, a groove count the coupon lacks is accepted, or the
    // end-of-ladder hint is missing; why_new=new; seam=none; no_claim=where the result is
    // recorded (the owner's decision).
    #[test]
    fn a_best_pair_is_read_by_its_marks() {
        let all = |k| BestPair {
            screw: Some(k),
            hole_standing: Some(k),
            hole_lying: Some(k),
        };
        // the owner's own M6 coupon (the default ladder): 1 groove each
        let owner =
            read_ladders(&generate(&[(6.0, 1.0)], &DEFAULT_LADDER).unwrap().source).unwrap();
        let (fit, notes) = fit_from_marks(&owner, 6.0, 1.0, &all(1)).unwrap();
        assert_eq!(fit.screw.standing, Some(-0.1));
        assert_eq!(fit.hole.standing, Some(-0.1));
        assert_eq!(fit.hole.lying, Some(-0.1));
        assert_eq!(fit.screw.lying, None, "screws are printed standing only");
        assert_eq!(notes.len(), 3, "{notes:?}");
        assert!(
            notes[0].contains("is the tightest on the coupon (-0.1mm)")
                && notes[0].contains("--size M6x1 --center -0.1mm"),
            "{notes:?}"
        );
        // a follow-up coupon centred there: the middle piece is -0.1, nothing at an end
        let tight = Ladder {
            center: -0.1,
            ..DEFAULT_LADDER
        };
        let l = read_ladders(&generate(&[(6.0, 1.0)], &tight).unwrap().source).unwrap();
        let (fit, notes) = fit_from_marks(&l, 6.0, 1.0, &all(3)).unwrap();
        assert_eq!(fit.hole.lying, Some(-0.1));
        assert!(notes.is_empty(), "{notes:?}");
        // only what was given is recorded
        let only = BestPair {
            hole_lying: Some(2),
            ..BestPair::default()
        };
        let (fit, _) = fit_from_marks(&l, 6.0, 1.0, &only).unwrap();
        assert_eq!((fit.hole.lying, fit.hole.standing), (Some(-0.15), None));
        assert!(fit.screw.is_empty());
        // what the coupon does not have
        let e = fit_from_marks(&owner, 8.0, 1.25, &all(1)).unwrap_err();
        assert!(e.contains("no M8 x 1.25 pieces (it has M6 x 1)"), "{e}");
        let e = fit_from_marks(&owner, 6.0, 1.0, &all(4)).unwrap_err();
        assert!(
            e.contains("the M6 x 1 screws on this coupon have 1, 2, 3 grooves, not 4"),
            "{e}"
        );
        assert!(fit_from_marks(&owner, 6.0, 1.0, &BestPair::default()).is_err());
    }

    #[test]
    fn the_default_ladder_is_the_owners_m6_ladder() {
        let c: Vec<f64> = (1..=5).map(|k| DEFAULT_LADDER.clearance(k)).collect();
        assert_eq!(c, [-0.1, -0.05, 0.0, 0.05, 0.1]);
        let tight = Ladder {
            center: -0.1,
            ..DEFAULT_LADDER
        };
        assert_eq!(tight.clearance(1), -0.2);
        assert_eq!(tight.clearance(3), -0.1);
        for bad in [
            Ladder {
                steps: 0,
                ..DEFAULT_LADDER
            },
            Ladder {
                steps: 4,
                ..DEFAULT_LADDER
            },
            Ladder {
                steps: 9,
                ..DEFAULT_LADDER
            },
            Ladder {
                step: 0.0,
                ..DEFAULT_LADDER
            },
            Ladder {
                step: 0.3,
                ..DEFAULT_LADDER
            },
            Ladder {
                center: 0.6,
                ..DEFAULT_LADDER
            },
            Ladder {
                center: f64::NAN,
                ..DEFAULT_LADDER
            },
        ] {
            assert!(bad.check().is_err(), "{bad:?}");
        }
    }

    // Value: protects=the coupon holds exactly the pieces the calibration routine needs —
    // screws standing only, nuts standing and lying, one per ladder step the builders accept
    // (an M6 screw looser than the tested hole allows is left out, as on the owner's M6
    // coupon) — and its ladder lines read back to the same clearances; fails_when=a screw
    // prints lying, an unbuildable step is emitted (E0499 at check) or silently dropped, or
    // the ladder lines disagree with the pieces; why_new=the coupon generator is new;
    // seam=none; no_claim=that the source compiles (the integration test does).
    #[test]
    fn the_coupon_has_the_pieces_and_ladders_of_each_size() {
        let c = generate(&[(6.0, 1.0), (8.0, 1.25)], &DEFAULT_LADDER).unwrap();
        let count = |d: f64, kind: Kind, o: Orientation| {
            c.pieces
                .iter()
                .filter(|p| p.d == d && p.kind == kind && p.orientation == o)
                .count()
        };
        assert_eq!(count(6.0, Kind::Screw, Orientation::Standing), 3);
        assert_eq!(count(6.0, Kind::Screw, Orientation::Lying), 0);
        assert_eq!(count(6.0, Kind::Hole, Orientation::Standing), 5);
        assert_eq!(count(6.0, Kind::Hole, Orientation::Lying), 5);
        assert_eq!(count(8.0, Kind::Screw, Orientation::Standing), 5);
        assert_eq!(c.skipped.len(), 2, "{:?}", c.skipped);
        assert!(c.skipped[0].contains("M6 x 1 screw standing with 4 grooves"));
        let ladders = read_ladders(&c.source).unwrap();
        assert_eq!(ladders.len(), 6);
        for piece in &c.pieces {
            let line = ladders
                .iter()
                .find(|l| {
                    l.d == piece.d && l.kind == piece.kind && l.orientation == piece.orientation
                })
                .unwrap();
            assert!(
                line.steps.contains(&(piece.grooves, piece.clearance)),
                "{piece:?}"
            );
        }
        assert!(c.source.starts_with(MARK));
        assert!(c
            .source
            .contains("let m8_nut_lying_5 = move(rotate(nut(8mm, 1.25mm, 0.1mm, 5, 2,"));
        assert!(c.legend.contains("M6 x 1 — the clearance"));
        // deterministic
        assert_eq!(
            generate(&[(6.0, 1.0), (8.0, 1.25)], &DEFAULT_LADDER).unwrap(),
            c
        );
    }

    // Value: protects=`--steps 1` (the owner tries one fit at a time, a few pieces per print)
    // gives per size exactly one screw standing and one nut each way, all at the center with 1
    // groove, and recording that one piece takes the center without an end-of-ladder hint;
    // fails_when=a one-step ladder is refused, shifts off the center, prints more pieces, or
    // records with "the right clearance may lie beyond it"; why_new=1 step is new;
    // seam=none; no_claim=that the source compiles (the integration test does).
    #[test]
    fn a_one_step_coupon_is_one_fit() {
        let one = Ladder {
            center: -0.1,
            step: 0.05,
            steps: 1,
        };
        assert!(one.check().is_ok());
        assert_eq!(one.clearance(1), -0.1);
        let c = generate(&[(8.0, 1.25)], &one).unwrap();
        let rows: Vec<(Kind, Orientation, usize, f64)> = c
            .pieces
            .iter()
            .map(|p| (p.kind, p.orientation, p.grooves, p.clearance))
            .collect();
        assert_eq!(
            rows,
            [
                (Kind::Screw, Orientation::Standing, 1, -0.1),
                (Kind::Hole, Orientation::Standing, 1, -0.1),
                (Kind::Hole, Orientation::Lying, 1, -0.1),
            ]
        );
        let l = read_ladders(&c.source).unwrap();
        let best = BestPair {
            screw: Some(1),
            hole_standing: Some(1),
            hole_lying: Some(1),
        };
        let (fit, notes) = fit_from_marks(&l, 8.0, 1.25, &best).unwrap();
        assert_eq!(
            (fit.screw.standing, fit.hole.standing, fit.hole.lying),
            (Some(-0.1), Some(-0.1), Some(-0.1))
        );
        assert!(notes.is_empty(), "{notes:?}");
    }

    #[test]
    fn a_bad_request_is_refused() {
        assert!(generate(&[], &DEFAULT_LADDER).is_err());
        assert!(generate(&[(6.0, 1.0), (6.0, 1.0)], &DEFAULT_LADDER)
            .unwrap_err()
            .contains("twice"));
        assert!(generate(&[(4.0, 0.7)], &DEFAULT_LADDER)
            .unwrap_err()
            .contains("M4 x 0.7 cannot be printed"));
        assert!(read_ladders("fn main() {}").is_err());
        let bad = format!("{MARK}\n{LADDER_LINE}M6x1 bolt standing 1=0mm\n");
        assert!(read_ladders(&bad).unwrap_err().contains("line 2"));
        assert_eq!(ident(8.0, 1.0), "m8x1");
        assert_eq!(ident(8.0, 1.25), "m8");
    }

    // Value: protects=an ISO-basis coupon: every piece calls the ISO builder with its own
    // clearance (no calibration moves it), every ladder line records `basis=iso`, a pretuned
    // coupon records `basis=pretuned`, a line written before the key reads as pretuned and a
    // coupon naming two bases is refused; fails_when=the coupon calls `printed_thread` on the
    // ISO basis, the ladder loses the basis, or old coupons stop reading; why_new=the basis is
    // new; seam=`datum calibrate record` (its mismatch refusal, the CLI test); no_claim=the
    // geometry of the pieces (the builders' tests).
    #[test]
    fn a_coupon_records_its_basis() {
        let ladder = Ladder {
            center: default_center(Basis::Iso),
            ..DEFAULT_LADDER
        };
        let c = generate_of(&[(6.0, 1.0)], &ladder, Basis::Iso).unwrap();
        assert!(
            c.source.contains("printed_thread_iso(d, p, len, c)"),
            "{}",
            c.source
        );
        assert!(c
            .source
            .contains("printed_thread_hole_iso(d, p, h + 1mm, c)"));
        assert!(!c.source.contains("printed_thread("), "{}", c.source);
        assert!(c
            .source
            .contains("// datum-coupon M6x1 screw standing basis=iso 1=-0.05mm"));
        assert!(c.legend.contains("against the ISO 68-1 basic thread"));
        let lines = read_ladders(&c.source).unwrap();
        assert!(lines.iter().all(|l| l.basis == Basis::Iso));
        assert_eq!(coupon_basis(&lines), Ok(Basis::Iso));
        let p = generate(&[(6.0, 1.0)], &DEFAULT_LADDER).unwrap();
        assert!(p
            .source
            .contains("// datum-coupon M6x1 hole lying basis=pretuned 1=-0.1mm"));
        assert_eq!(
            coupon_basis(&read_ladders(&p.source).unwrap()),
            Ok(Basis::Pretuned)
        );
        // a coupon written before the basis key
        let old = p.source.replace(" basis=pretuned", "");
        let lines = read_ladders(&old).unwrap();
        assert_eq!(coupon_basis(&lines), Ok(Basis::Pretuned));
        assert_eq!(lines, read_ladders(&p.source).unwrap());
        // mixed
        let mixed = p.source.replacen("basis=pretuned", "basis=iso", 1);
        assert!(coupon_basis(&read_ladders(&mixed).unwrap()).is_err());
        assert!(read_ladders(&p.source.replacen("basis=pretuned", "basis=x", 1)).is_err());
    }
}
