//! PRINTER CALIBRATION (LANGUAGE.md §11.4): what test coupons measured on ONE printer, so
//! that every design printed on it uses the measured fit instead of datum's built-in one.
//!
//! Today it holds the THREAD FIT ([`ThreadCalibration`]): per printed-thread SIZE (`M6 x 1`),
//! per PIECE (the screw `printed_thread`, the hole `printed_thread_hole`) and per PRINT
//! ORIENTATION ([`Orientation`]: standing — the thread axis within 45° of the build direction —
//! or lying), the CLEARANCE: the change of the flank gap against datum's tested thread, i.e.
//! the optional 4th argument of the two builders ([`crate::printed_thread`], positive looser).
//! A thread call WITHOUT that argument takes its clearance from the calibration
//! ([`ThreadCalibration::lookup`]); a call with it keeps its own (a coupon, a deliberate fit).
//! Without a calibration every thread is datum's tested thread, exactly as before.
//!
//! - **Lookup.** By the exact size (nominal diameter AND pitch, [`ThreadCalibration::fit`]):
//!   a size, or a piece of it, that was not measured is datum's tested thread ([`Fit::Tested`]
//!   — the evaluator warns, `W0711`); nothing is interpolated between sizes. A piece measured
//!   in only one orientation uses that value in the other one too (the evaluator warns,
//!   `W0712`): the owner of the first calibration never prints screws lying, so screws are
//!   measured standing only.
//! - **The file** ([`parse`] / [`write`]): `datum-printer.toml`, TOML read with byte spans,
//!   every error `E0711` with a caret into the file; written sorted by printer and size,
//!   byte-deterministic. It holds one or more named PRINTERS ([`Printers`]), each with its
//!   measured fits:
//!
//!   ```toml
//!   [printer.neu]                                # the printer's id: `fdm { printer: neu }`
//!   name = "Neuer Drucker"                       # optional, shown in messages
//!
//!   [[printer.neu.thread]]
//!   size = "M6 x 1"                              # `M<d> x <pitch>`; `M6` = the ISO coarse pitch
//!   screw = { standing = "-0.1mm" }              # the clearance of each piece and orientation
//!   hole = { standing = "-0.1mm", lying = "-0.1mm" }
//!   measured_on = "2026-12-08"                   # optional, `YYYY-MM-DD`
//!   note = "best pair: screw 1 groove, nut 1 groove, no play"   # optional
//!   ```
//!
//!   Every value must be one the builders accept ([`printed_thread::validate_with`]): at most
//!   a quarter pitch, a printed screw from M6, a hole from M5, and engaging the tested partner
//!   — so a calibration never turns a design's every thread call into an `E0499`.
//! - **Which printer** prints a part (LANGUAGE.md §11.4), the first of: the `printer:` of its
//!   resolved `fdm` settings (its own `part.process = fdm { printer: neu }`, else an enclosing
//!   assembly's, else the design's `process fdm { printer: neu };`); else the DEFAULT printer
//!   ([`Printers::default`]): `--printer` on the command line, else `[printer] default` of the
//!   project's `datum.toml`, else the file's only printer. The file is found by [`discover`]
//!   (the nearest `datum-printer.toml` walking up from the design, to the repository root).
//! - **The coupon** ([`coupon`]): the marked test plate that measures it, as datum source.
//! - **Recording** a coupon's result ([`ThreadCalibration::record`]): the measured values
//!   replace those of the same size, piece and orientation; every other value stays.
//!
//! Nothing here reads a file or a clock ([`discover`] is the only I/O): the caller hands the
//! text in (and a date when it records one). Everything is deterministic: printers are sorted
//! by id, entries by size, every collection is a `Vec`.

use crate::diag::{Diagnostic, Label};
use crate::naming::{get, parse_toml, toml_str, Reader, Tv};
use crate::printed_thread::{self, Kind};
use crate::span::Span;

pub mod coupon;
pub mod discover;

/// How a printed thread lies on the bed: its axis against the build direction (the part's
/// `print_up`, LANGUAGE.md §7.4).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Orientation {
    /// The thread axis within [`STANDING_MAX_DEG`] of the build direction: every layer cuts
    /// the thread across (a nut printed flat, a screw printed upright).
    Standing,
    /// The thread axis further from it: the layers run along the thread.
    Lying,
}

/// The largest angle (degrees) between a thread's axis and the build direction at which it
/// still prints STANDING; at a larger one it prints LYING.
pub const STANDING_MAX_DEG: f64 = 45.0;

impl Orientation {
    /// Both orientations, standing first.
    pub const ALL: [Orientation; 2] = [Orientation::Standing, Orientation::Lying];

    /// `standing` / `lying` — the word in the file, on the command line and in messages.
    pub fn word(self) -> &'static str {
        match self {
            Orientation::Standing => "standing",
            Orientation::Lying => "lying",
        }
    }

    /// The other orientation.
    pub fn other(self) -> Orientation {
        match self {
            Orientation::Standing => Orientation::Lying,
            Orientation::Lying => Orientation::Standing,
        }
    }

    /// The orientation of a thread whose axis is `axis` in a part printed with `up` as its
    /// build direction (both in the part's frame; neither needs to be a unit vector). `None`
    /// for a zero or non-finite vector. The sign of the axis does not matter.
    pub fn of(axis: [f64; 3], up: [f64; 3]) -> Option<Orientation> {
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let (na, nu) = (dot(axis, axis).sqrt(), dot(up, up).sqrt());
        if !(na.is_finite() && nu.is_finite() && na > 1e-12 && nu > 1e-12) {
            return None;
        }
        let cos = (dot(axis, up) / (na * nu)).abs();
        // cos 45° itself counts as standing (the boundary is inclusive, up to rounding).
        if cos >= STANDING_MAX_DEG.to_radians().cos() - 1e-12 {
            Some(Orientation::Standing)
        } else {
            Some(Orientation::Lying)
        }
    }
}

/// The measured clearance (mm) of one piece per orientation; `None` where it was not measured.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Clearances {
    pub standing: Option<f64>,
    pub lying: Option<f64>,
}

impl Clearances {
    /// The value measured for orientation `o`.
    pub fn get(&self, o: Orientation) -> Option<f64> {
        match o {
            Orientation::Standing => self.standing,
            Orientation::Lying => self.lying,
        }
    }

    /// Set the value of orientation `o`.
    pub fn set(&mut self, o: Orientation, v: f64) {
        match o {
            Orientation::Standing => self.standing = Some(v),
            Orientation::Lying => self.lying = Some(v),
        }
    }

    /// Whether nothing was measured.
    pub fn is_empty(&self) -> bool {
        self.standing.is_none() && self.lying.is_none()
    }

    /// The clearance a piece printed in orientation `o` gets, and the orientation that value
    /// was measured in: its own when measured, else the other one's. `None` when neither was.
    pub fn resolve(&self, o: Orientation) -> Option<(f64, Orientation)> {
        self.get(o)
            .map(|v| (v, o))
            .or_else(|| self.get(o.other()).map(|v| (v, o.other())))
    }
}

/// The measured fit of one thread size.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadFit {
    /// Nominal diameter, mm.
    pub d: f64,
    /// Pitch, mm.
    pub pitch: f64,
    /// The printed screw's clearances (`printed_thread`).
    pub screw: Clearances,
    /// The printed hole's clearances (`printed_thread_hole`).
    pub hole: Clearances,
    /// The day it was measured (`YYYY-MM-DD`), if recorded.
    pub measured_on: Option<String>,
    /// A free note (which coupon, what fitted).
    pub note: Option<String>,
}

impl ThreadFit {
    /// An empty fit of the size `d` x `pitch`.
    pub fn new(d: f64, pitch: f64) -> ThreadFit {
        ThreadFit {
            d,
            pitch,
            screw: Clearances::default(),
            hole: Clearances::default(),
            measured_on: None,
            note: None,
        }
    }

    /// The clearances of piece `kind`.
    pub fn piece(&self, kind: Kind) -> &Clearances {
        match kind {
            Kind::Screw => &self.screw,
            Kind::Hole => &self.hole,
        }
    }

    /// The clearances of piece `kind`, mutable.
    pub fn piece_mut(&mut self, kind: Kind) -> &mut Clearances {
        match kind {
            Kind::Screw => &mut self.screw,
            Kind::Hole => &mut self.hole,
        }
    }

    /// Whether this fit is of the size `d` x `pitch` (mm).
    pub fn is_size(&self, d: f64, pitch: f64) -> bool {
        same(self.d, d) && same(self.pitch, pitch)
    }
}

/// What the calibration gives one thread piece.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fit {
    /// Nothing measured for this size and piece: datum's tested thread (clearance 0).
    Tested,
    /// The measured `clearance` (mm), measured in orientation `measured` — the asked one, or
    /// the other one when only that was measured.
    Measured {
        clearance: f64,
        measured: Orientation,
    },
}

/// The printer calibration an evaluation builds its printed threads with: `None` = no
/// `datum-printer.toml` (every design compiles exactly as before: datum's tested threads).
/// Shared, so every evaluation of one compile (a re-run, the reference build of a parametric
/// export) reads the same one.
pub type Calibration = Option<std::sync::Arc<Printers>>;

/// One printer's measured thread fits: a PRINTER of `datum-printer.toml` (see the module
/// docs).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ThreadCalibration {
    /// Its id — its key in the file (`[printer.neu]`), the name `fdm { printer: neu }`,
    /// `--printer neu` and `[printer] default = "neu"` use.
    pub id: String,
    /// Its `name`, shown in messages.
    pub name: Option<String>,
    /// What its clearances are measured against (`basis = "iso"`; missing: `pretuned`, the
    /// meaning every calibration written before the key had): a thread call it calibrates is
    /// built on this basis ([`printed_thread::Basis`]).
    pub basis: printed_thread::Basis,
    /// The file it was read from, as shown in messages (empty when built in memory).
    pub source: String,
    /// One fit per size, sorted by (diameter, pitch).
    pub fits: Vec<ThreadFit>,
}

/// Where the DEFAULT printer ([`Printers::default`]) was chosen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DefaultFrom {
    /// `--printer <id>` on the command line.
    Flag,
    /// `[printer] default = "<id>"` of the project's `datum.toml`.
    Project,
    /// The file holds this one printer only.
    Only,
}

impl DefaultFrom {
    /// How messages say where it was chosen.
    pub fn describe(self) -> &'static str {
        match self {
            DefaultFrom::Flag => "`--printer`",
            DefaultFrom::Project => "`[printer] default` of datum.toml",
            DefaultFrom::Only => "the only printer of the file",
        }
    }
}

/// Every printer of a calibration file, and the DEFAULT one: the printer of every part whose
/// source names none (`fdm { printer: … }`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Printers {
    /// The file, as shown in messages (empty when built in memory).
    pub source: String,
    /// Every printer, sorted by id.
    pub profiles: Vec<ThreadCalibration>,
    /// The default printer (an index into [`Self::profiles`]) and where it was chosen;
    /// `None`: no default — a part that names no printer gets datum's tested threads when
    /// the file holds no printer, and is `E0714` when it holds several.
    pub default: Option<(usize, DefaultFrom)>,
}

impl Printers {
    /// One printer, the default (an in-memory calibration).
    pub fn single(cal: ThreadCalibration) -> Printers {
        Printers {
            source: cal.source.clone(),
            profiles: vec![cal],
            default: Some((0, DefaultFrom::Only)),
        }
    }

    /// The index of the printer `id`.
    pub fn index(&self, id: &str) -> Option<usize> {
        self.profiles.iter().position(|p| p.id == id)
    }

    /// The printer at `i`.
    pub fn get(&self, i: usize) -> Option<&ThreadCalibration> {
        self.profiles.get(i)
    }

    /// The default printer's index.
    pub fn default_index(&self) -> Option<usize> {
        self.default.map(|(i, _)| i)
    }

    /// The printers' ids for messages: `` `alt`, `neu` `` (`no printer`).
    pub fn ids(&self) -> String {
        if self.profiles.is_empty() {
            return "no printer".to_string();
        }
        self.profiles
            .iter()
            .map(|p| format!("`{}`", p.id))
            .collect::<Vec<_>>()
            .join(", ")
    }

    /// How messages name the file: `` `datum-printer.toml` `` (`the printer calibration` in
    /// memory).
    pub fn describe_file(&self) -> String {
        if self.source.is_empty() {
            "the printer calibration".to_string()
        } else {
            format!("`{}`", self.source)
        }
    }

    /// Choose the DEFAULT printer by its precedence: `flag` (`--printer`), else `project`
    /// (`[printer] default` of datum.toml), else the file's only printer. `Err` names the one
    /// of the two that is not a printer of the file, and what the file holds.
    pub fn choose_default(
        &mut self,
        flag: Option<&str>,
        project: Option<&str>,
    ) -> Result<(), (DefaultFrom, String)> {
        let pick = |id: &str, from: DefaultFrom| {
            self.index(id).map(|i| (i, from)).ok_or_else(|| {
                (
                    from,
                    format!(
                        "{} has no printer `{id}` (it has {})",
                        self.describe_file(),
                        self.ids()
                    ),
                )
            })
        };
        self.default = match (flag, project) {
            (Some(id), _) => Some(pick(id, DefaultFrom::Flag)?),
            (None, Some(id)) => Some(pick(id, DefaultFrom::Project)?),
            (None, None) if self.profiles.len() == 1 => Some((0, DefaultFrom::Only)),
            (None, None) => None,
        };
        Ok(())
    }

    /// The printer `id`, added (sorted in) when the file does not hold it yet — what recording
    /// a coupon into a printer writes to.
    pub fn profile_mut(&mut self, id: &str) -> &mut ThreadCalibration {
        let i = match self.index(id) {
            Some(i) => i,
            None => {
                self.profiles.push(ThreadCalibration {
                    id: id.to_string(),
                    source: self.source.clone(),
                    ..ThreadCalibration::default()
                });
                self.profiles.sort_by(|a, b| a.id.cmp(&b.id));
                self.index(id).unwrap_or(0)
            }
        };
        &mut self.profiles[i]
    }
}

/// Whether `id` is a printer id: a datum identifier (`neu`, `prusa_mk4`) — letters, digits and
/// `_`, not starting with a digit, no keyword — at most 64 bytes. The reason when not.
pub fn check_id(id: &str) -> Result<(), String> {
    let lexed = crate::lexer::lex(id);
    let ident = lexed.errors.is_empty()
        && matches!(lexed.tokens.as_slice(),
            [t] if matches!(&t.node, crate::token::Token::Ident(n) if n == id));
    if !ident || id.len() > 64 || !id.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_') {
        return Err(format!(
            "`{id}` is not a printer id: use letters, digits and `_`, not starting with a digit \
             and not a keyword (e.g. `neu`, `prusa_mk4`), at most 64 characters — the design \
             names it as `fdm {{ printer: <id> }}`"
        ));
    }
    Ok(())
}

/// One value [`ThreadCalibration::record`] changed.
#[derive(Clone, Debug, PartialEq)]
pub struct Change {
    pub d: f64,
    pub pitch: f64,
    pub kind: Kind,
    pub orientation: Orientation,
    /// The value before (`None`: not measured before).
    pub old: Option<f64>,
    pub new: f64,
}

impl ThreadCalibration {
    /// The fit of the size `d` x `pitch` (mm), if measured.
    pub fn fit(&self, d: f64, pitch: f64) -> Option<&ThreadFit> {
        self.fits.iter().find(|f| f.is_size(d, pitch))
    }

    /// The clearance of a `kind` piece of the size `d` x `pitch` printed in orientation `o`.
    pub fn lookup(&self, kind: Kind, d: f64, pitch: f64, o: Orientation) -> Fit {
        match self.fit(d, pitch).and_then(|f| f.piece(kind).resolve(o)) {
            Some((clearance, measured)) => Fit::Measured {
                clearance,
                measured,
            },
            None => Fit::Tested,
        }
    }

    /// The measured sizes of piece `kind`, for messages: `M6 x 1, M8 x 1.25` (`none`).
    pub fn sizes(&self, kind: Kind) -> String {
        let s: Vec<String> = self
            .fits
            .iter()
            .filter(|f| !f.piece(kind).is_empty())
            .map(|f| format_size(f.d, f.pitch))
            .collect();
        if s.is_empty() {
            "none".to_string()
        } else {
            s.join(", ")
        }
    }

    /// How messages name it: ``the calibration of printer `neu` («Neuer Drucker»,
    /// `datum-printer.toml`)``.
    pub fn describe(&self) -> String {
        let mut s = format!("the calibration of printer `{}`", self.id);
        let extra: Vec<String> = self
            .name
            .iter()
            .map(|n| format!("«{n}»"))
            .chain((!self.source.is_empty()).then(|| format!("`{}`", self.source)))
            .collect();
        if !extra.is_empty() {
            s.push_str(&format!(" ({})", extra.join(", ")));
        }
        s
    }

    /// Record a coupon's result `fit`: each of its measured values replaces the value of the
    /// same size, piece and orientation (a new size is added); every value it does not hold
    /// stays. Its `measured_on` / `note`, when given, replace the entry's. Returns what
    /// changed, in a fixed order (screw before hole, standing before lying).
    pub fn record(&mut self, fit: &ThreadFit) -> Vec<Change> {
        let i = match self.fits.iter().position(|f| f.is_size(fit.d, fit.pitch)) {
            Some(i) => i,
            None => {
                self.fits.push(ThreadFit::new(fit.d, fit.pitch));
                self.fits
                    .sort_by(|a, b| a.d.total_cmp(&b.d).then(a.pitch.total_cmp(&b.pitch)));
                self.fits
                    .iter()
                    .position(|f| f.is_size(fit.d, fit.pitch))
                    .unwrap_or(0)
            }
        };
        let entry = &mut self.fits[i];
        let mut changes = Vec::new();
        for kind in [Kind::Screw, Kind::Hole] {
            for o in Orientation::ALL {
                if let Some(v) = fit.piece(kind).get(o) {
                    let old = entry.piece(kind).get(o);
                    entry.piece_mut(kind).set(o, v);
                    if old != Some(v) {
                        changes.push(Change {
                            d: entry.d,
                            pitch: entry.pitch,
                            kind,
                            orientation: o,
                            old,
                            new: v,
                        });
                    }
                }
            }
        }
        if fit.measured_on.is_some() {
            entry.measured_on = fit.measured_on.clone();
        }
        if fit.note.is_some() {
            entry.note = fit.note.clone();
        }
        changes
    }
}

/// Whether two sizes (mm) are the same.
fn same(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

/// A length in mm for messages and the file: at most four decimals, no trailing zeros
/// (`-0.1`, `1.25`, `0`).
pub fn fmt_mm(v: f64) -> String {
    let t = format!("{v:.4}");
    let t = t.trim_end_matches('0').trim_end_matches('.');
    if t == "-0" {
        "0".to_string()
    } else {
        t.to_string()
    }
}

/// A thread size as written: `M6 x 1`, `M8 x 1.25`.
pub fn format_size(d: f64, pitch: f64) -> String {
    format!("M{} x {}", fmt_mm(d), fmt_mm(pitch))
}

/// A thread size as given on the command line (no blanks): `M6x1`, `M8x1.25`.
pub fn size_arg(d: f64, pitch: f64) -> String {
    format!("M{}x{}", fmt_mm(d), fmt_mm(pitch))
}

/// A clearance as written in the file: `-0.1mm`, `0.05mm`, `0mm`.
pub fn format_clearance(c: f64) -> String {
    format!("{}mm", fmt_mm(c))
}

/// A clearance in messages: `-0.1 mm`, `+0.05 mm`, `0 mm`.
pub fn describe_clearance(c: f64) -> String {
    let t = fmt_mm(c);
    if c > 0.0 && t != "0" {
        format!("+{t} mm")
    } else {
        format!("{t} mm")
    }
}

/// Parse a thread size: `M6 x 1`, `M6x1`, `m8 X 1.25`, or `M6` (its ISO coarse pitch). The
/// diameter and pitch in mm, or why not.
pub fn parse_size(text: &str) -> Result<(f64, f64), String> {
    let t = text.trim();
    let bad = || {
        format!(
            "`{text}` is not a thread size: write `M<diameter> x <pitch>` in mm (`M6 x 1`, \
             `M8 x 1.25`), or `M6` for the ISO coarse pitch"
        )
    };
    let rest = t
        .strip_prefix('M')
        .or_else(|| t.strip_prefix('m'))
        .ok_or_else(bad)?;
    let (d_text, p_text) = match rest.find(['x', 'X']) {
        Some(i) => (&rest[..i], Some(&rest[i + 1..])),
        None => (rest, None),
    };
    let num = |s: &str| -> Option<f64> {
        let s = s.trim();
        if s.is_empty() || !s.bytes().all(|c| c.is_ascii_digit() || c == b'.') {
            return None;
        }
        s.parse::<f64>().ok().filter(|v| v.is_finite() && *v > 0.0)
    };
    let d = num(d_text).ok_or_else(bad)?;
    let pitch = match p_text {
        Some(p) => num(p).ok_or_else(bad)?,
        None => crate::norms::coarse_pitch_mm(d).ok_or_else(|| {
            format!(
                "`{text}`: M{} has no ISO coarse pitch — give the pitch (`M{} x <pitch>`)",
                fmt_mm(d),
                fmt_mm(d)
            )
        })?,
    };
    Ok((d, pitch))
}

/// Parse a clearance written as a length in mm (`-0.1mm`, `+0.05 mm`, `0mm`).
pub fn parse_clearance(text: &str) -> Result<f64, String> {
    let t = text.trim();
    let bad = || format!("`{text}` is not a clearance: write a length in mm, e.g. `-0.1mm`");
    let number = t.strip_suffix("mm").ok_or_else(bad)?.trim_end();
    if number.is_empty()
        || !number
            .bytes()
            .all(|c| c.is_ascii_digit() || matches!(c, b'.' | b'-' | b'+'))
    {
        return Err(bad());
    }
    let v: f64 = number.parse().map_err(|_| bad())?;
    if !v.is_finite() {
        return Err(bad());
    }
    Ok(if v == 0.0 { 0.0 } else { v })
}

/// Whether a `kind` piece of the size `d` x `pitch` with clearance `c` is one the builders
/// accept (any length): [`printed_thread::validate_with`]'s verdict, its `E0499` message when
/// not.
pub fn check_value(kind: Kind, d: f64, pitch: f64, c: f64) -> Result<(), String> {
    check_value_of(kind, printed_thread::Basis::Pretuned, d, pitch, c)
}

/// [`check_value`] of a clearance on `basis`.
pub fn check_value_of(
    kind: Kind,
    basis: printed_thread::Basis,
    d: f64,
    pitch: f64,
    c: f64,
) -> Result<(), String> {
    // A length every buildable size accepts: past the screw's tip chamfer, below the
    // runaway limit.
    let len = 10.0 * pitch + 10.0;
    printed_thread::validate_of(kind, basis, d, pitch, len, c)
}

/// The piece word in the file and in messages.
pub fn piece_word(kind: Kind) -> &'static str {
    match kind {
        Kind::Screw => "screw",
        Kind::Hole => "hole",
    }
}

/// Parse a printer calibration file's text placed at `base` in the combined source; `source`
/// is how messages name the file. Errors are `E0711` (syntax and schema, a caret into the
/// file); the printers are returned only when there are none. No default is chosen here
/// ([`Printers::choose_default`]).
pub fn parse(text: &str, base: usize, source: &str) -> (Option<Printers>, Vec<Diagnostic>) {
    let root = match parse_toml(text, base, "the printer calibration", "E0711") {
        Ok(t) => t,
        Err(d) => return (None, vec![d]),
    };
    let mut r = Reader {
        code: "E0711",
        what: "printer calibration",
        diags: Vec::new(),
    };
    let mut printers = Printers {
        source: source.to_string(),
        ..Printers::default()
    };
    for (k, ks, ..) in &root {
        if k != "printer" {
            let hint = if k == "thread" {
                " — every measured size belongs to a printer: `[[printer.<id>.thread]]` under \
                 `[printer.<id>]`"
            } else {
                ""
            };
            r.err(
                format!("unknown key `{k}` in the printer calibration (known: printer){hint}"),
                *ks,
            );
        }
    }
    if let Some((_, _, v, vs)) = get(&root, "printer") {
        match v {
            Tv::Table(t) => {
                for (id, ks, pv, ps) in t {
                    if let Err(msg) = check_id(id) {
                        r.err(msg, *ks);
                        continue;
                    }
                    match pv {
                        Tv::Table(pt) => {
                            if let Some(p) = parse_printer(&mut r, id, pt, source) {
                                printers.profiles.push(p);
                            }
                        }
                        other => r.err(
                            format!(
                                "[printer.{id}] must be a table (its `name` and \
                                 `[[printer.{id}.thread]]` entries), found {}",
                                other.kind()
                            ),
                            *ps,
                        ),
                    }
                }
            }
            other => r.err(
                format!(
                    "`printer` must be a table of printers (`[printer.neu]`), found {}",
                    other.kind()
                ),
                *vs,
            ),
        }
    }
    if !r.diags.is_empty() {
        return (None, r.diags);
    }
    printers.profiles.sort_by(|a, b| a.id.cmp(&b.id));
    (Some(printers), r.diags)
}

/// One printer `[printer.<id>]` (its errors pushed to `r`).
fn parse_printer(
    r: &mut Reader,
    id: &str,
    t: &[(String, Span, Tv, Span)],
    source: &str,
) -> Option<ThreadCalibration> {
    let before = r.diags.len();
    r.only(t, &["name", "basis", "thread"], &format!("[printer.{id}]"));
    let mut cal = ThreadCalibration {
        id: id.to_string(),
        source: source.to_string(),
        ..ThreadCalibration::default()
    };
    if let Some((_, _, v, vs)) = get(t, "name") {
        cal.name = r.str_of(v, *vs, &format!("[printer.{id}] name"));
    }
    if let Some((_, _, v, vs)) = get(t, "basis") {
        if let Some(word) = r.str_of(v, *vs, &format!("[printer.{id}] basis")) {
            match printed_thread::Basis::parse(&word) {
                Some(b) => cal.basis = b,
                None => r.err(
                    format!(
                        "[printer.{id}] basis must be \"pretuned\" (the clearances change datum's \
                         tested thread; also when `basis` is missing) or \"iso\" (they change the \
                         ISO 68-1 basic thread), found \"{word}\""
                    ),
                    *vs,
                ),
            }
        }
    }
    let basis = cal.basis;
    let mut fits: Vec<(ThreadFit, Span)> = Vec::new();
    if let Some((_, _, v, vs)) = get(t, "thread") {
        let Tv::Arr(xs) = v else {
            r.err(
                format!(
                    "`thread` must be an array of tables (`[[printer.{id}.thread]]`), found {}",
                    v.kind()
                ),
                *vs,
            );
            return None;
        };
        for (x, s) in xs {
            let Tv::Table(t) = x else {
                r.err(
                    format!("a thread entry must be a table, found {}", x.kind()),
                    *s,
                );
                continue;
            };
            if let Some(fit) = parse_fit(r, t, *s, basis) {
                if let Some((_, first)) = fits.iter().find(|(f, _)| f.is_size(fit.d, fit.pitch)) {
                    r.diags.push(
                        Diagnostic::error(
                            format!(
                                "printer calibration: the size {} is listed twice for printer \
                                 `{id}`",
                                format_size(fit.d, fit.pitch)
                            ),
                            *s,
                        )
                        .with_code("E0711")
                        .with_label(Label::new(*first, "first listed here")),
                    );
                    continue;
                }
                fits.push((fit, *s));
            }
        }
    }
    if r.diags.len() > before {
        return None;
    }
    let mut fits: Vec<ThreadFit> = fits.into_iter().map(|(f, _)| f).collect();
    fits.sort_by(|a, b| a.d.total_cmp(&b.d).then(a.pitch.total_cmp(&b.pitch)));
    cal.fits = fits;
    Some(cal)
}

/// One thread entry (its errors pushed to `r`).
fn parse_fit(
    r: &mut Reader,
    t: &[(String, Span, Tv, Span)],
    s: Span,
    basis: printed_thread::Basis,
) -> Option<ThreadFit> {
    r.only(
        t,
        &["size", "screw", "hole", "measured_on", "note"],
        "a thread entry",
    );
    let Some((_, _, sv, ss)) = get(t, "size") else {
        r.err("a thread entry needs `size` (e.g. `size = \"M6 x 1\"`)", s);
        return None;
    };
    let text = r.str_of(sv, *ss, "`size`")?;
    let (d, pitch) = match parse_size(&text) {
        Ok(x) => x,
        Err(msg) => {
            r.err(msg, *ss);
            return None;
        }
    };
    let mut fit = ThreadFit::new(d, pitch);
    let before = r.diags.len();
    for kind in [Kind::Screw, Kind::Hole] {
        let word = piece_word(kind);
        let Some((_, ks, v, vs)) = get(t, word) else {
            continue;
        };
        let Tv::Table(pt) = v else {
            r.err(
                format!(
                    "`{word}` must be a table of clearances per orientation (`{word} = {{ \
                     standing = \"-0.1mm\" }}`), found {}",
                    v.kind()
                ),
                *vs,
            );
            continue;
        };
        r.only(pt, &["standing", "lying"], &format!("`{word}`"));
        for o in Orientation::ALL {
            let Some((_, _, cv, cs)) = get(pt, o.word()) else {
                continue;
            };
            let Some(ct) = r.str_of(cv, *cs, &format!("`{word}.{}`", o.word())) else {
                continue;
            };
            match parse_clearance(&ct)
                .and_then(|c| check_value_of(kind, basis, d, pitch, c).map(|()| c))
            {
                Ok(c) => fit.piece_mut(kind).set(o, c),
                Err(msg) => r.err(
                    format!(
                        "the {} {word} clearance {ct:?} cannot be built: {msg}",
                        format_size(d, pitch)
                    ),
                    *cs,
                ),
            }
        }
        if pt.is_empty() {
            r.err(
                format!("`{word}` needs a clearance `standing` and / or `lying`"),
                *ks,
            );
        }
    }
    if get(t, "screw").is_none() && get(t, "hole").is_none() {
        r.err(
            format!(
                "the {} entry measures nothing: give `screw` and / or `hole`",
                format_size(d, pitch)
            ),
            s,
        );
    }
    if let Some((_, _, v, vs)) = get(t, "measured_on") {
        if let Some(date) = r.str_of(v, *vs, "`measured_on`") {
            if crate::partlist::parse_iso_date(&date).is_none() {
                r.err(
                    format!("`measured_on` must be a date `YYYY-MM-DD`, found \"{date}\""),
                    *vs,
                );
            } else {
                fit.measured_on = Some(date);
            }
        }
    }
    if let Some((_, _, v, vs)) = get(t, "note") {
        fit.note = r.str_of(v, *vs, "`note`");
    }
    if r.diags.len() > before {
        return None;
    }
    Some(fit)
}

/// The calibration file's text: a fixed header, then every printer sorted by id with every
/// size sorted — byte-deterministic for a given calibration (the default is not part of it).
pub fn write(printers: &Printers) -> String {
    let mut s = String::from(
        "# datum printer calibration (LANGUAGE.md §11.4): the measured thread fit of each printer.\n\
         # Per printer (`[printer.<id>]`, chosen by `fdm { printer: <id> }`, `--printer <id>` or\n\
         # `[printer] default` of datum.toml), size, piece (screw / hole) and print orientation\n\
         # (standing / lying): the clearance — the change of the flank gap against datum's tested\n\
         # thread (the 4th argument of `printed_thread` / `printed_thread_hole`; positive looser).\n\
         # Every printed thread without that argument uses it. Written by `datum calibrate record`;\n\
         # comments are not kept.\n",
    );
    let mut profiles: Vec<&ThreadCalibration> = printers.profiles.iter().collect();
    profiles.sort_by(|a, b| a.id.cmp(&b.id));
    for p in profiles {
        write_printer(&mut s, p);
    }
    s
}

/// One printer's section of the file.
fn write_printer(s: &mut String, cal: &ThreadCalibration) {
    s.push_str(&format!("\n[printer.{}]\n", cal.id));
    if let Some(name) = &cal.name {
        s.push_str(&format!("name = {}\n", toml_str(name)));
    }
    if cal.basis != printed_thread::Basis::Pretuned {
        s.push_str(&format!("basis = {}\n", toml_str(cal.basis.word())));
    }
    let mut fits: Vec<&ThreadFit> = cal.fits.iter().collect();
    fits.sort_by(|a, b| a.d.total_cmp(&b.d).then(a.pitch.total_cmp(&b.pitch)));
    for f in fits {
        s.push_str(&format!("\n[[printer.{}.thread]]\n", cal.id));
        s.push_str(&format!(
            "size = {}\n",
            toml_str(&format_size(f.d, f.pitch))
        ));
        for kind in [Kind::Screw, Kind::Hole] {
            let c = f.piece(kind);
            if c.is_empty() {
                continue;
            }
            let parts: Vec<String> = Orientation::ALL
                .iter()
                .filter_map(|&o| {
                    c.get(o)
                        .map(|v| format!("{} = {}", o.word(), toml_str(&format_clearance(v))))
                })
                .collect();
            s.push_str(&format!(
                "{} = {{ {} }}\n",
                piece_word(kind),
                parts.join(", ")
            ));
        }
        if let Some(d) = &f.measured_on {
            s.push_str(&format!("measured_on = {}\n", toml_str(d)));
        }
        if let Some(n) = &f.note {
            s.push_str(&format!("note = {}\n", toml_str(n)));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const OWNER_M6: &str = "[printer.neu]\nname = \"Neu\"\n\n[[printer.neu.thread]]\n\
        size = \"M6 x 1\"\nscrew = { standing = \"-0.1mm\" }\n\
        hole = { standing = \"-0.1mm\", lying = \"-0.1mm\" }\n\
        measured_on = \"2026-12-08\"\nnote = \"no play\"\n";

    fn file(text: &str) -> Printers {
        let (cal, diags) = parse(text, 0, "datum-printer.toml");
        assert!(diags.is_empty(), "{diags:?}");
        cal.expect("parsed")
    }

    /// The file's only printer.
    fn parsed(text: &str) -> ThreadCalibration {
        let mut p = file(text);
        assert_eq!(p.profiles.len(), 1);
        p.profiles.remove(0)
    }

    /// The errors of one thread entry `entry` of printer `p`.
    fn entry_errors(entry: &str) -> Vec<String> {
        errors(&format!("[[printer.p.thread]]\n{entry}"))
    }

    fn errors(text: &str) -> Vec<String> {
        let (cal, diags) = parse(text, 0, "x.toml");
        assert!(cal.is_none());
        assert!(
            diags.iter().all(|d| d.code.as_deref() == Some("E0711")),
            "{diags:?}"
        );
        diags.into_iter().map(|d| d.message).collect()
    }

    // Value: protects=the file the calibration routine writes reads back to the same
    // calibration, byte-identically again (a recorded calibration is stable across runs);
    // fails_when=write drops a value / an orientation, sorts unstably, or parse reads a
    // value differently; why_new=the printer calibration is new; seam=none;
    // no_claim=hand-written comments survive (they do not: documented).
    #[test]
    fn the_file_round_trips_byte_for_byte() {
        let cal = parsed(OWNER_M6);
        assert_eq!((cal.id.as_str(), cal.name.as_deref()), ("neu", Some("Neu")));
        let fit = cal.fit(6.0, 1.0).expect("M6");
        assert_eq!(
            fit.screw,
            Clearances {
                standing: Some(-0.1),
                lying: None
            }
        );
        assert_eq!(
            fit.hole,
            Clearances {
                standing: Some(-0.1),
                lying: Some(-0.1)
            }
        );
        let mut printers = file(OWNER_M6);
        // a second printer, added out of order: written sorted by id
        let mut fit = ThreadFit::new(8.0, 1.25);
        fit.hole.set(Orientation::Lying, 0.05);
        printers.profile_mut("alt").record(&fit);
        let text = write(&printers);
        assert!(
            text.contains(
                "[printer.neu]\nname = \"Neu\"\n\n[[printer.neu.thread]]\nsize = \"M6 x 1\"\n\
                 screw = { standing = \"-0.1mm\" }\n"
            ),
            "{text}"
        );
        assert!(
            text.find("[printer.alt]") < text.find("[printer.neu]"),
            "{text}"
        );
        let again = file(&text);
        assert_eq!(again.profiles[1], cal);
        assert_eq!(again.profiles[0].id, "alt");
        assert_eq!(write(&again), text);
    }

    // Value: protects=the DEFAULT printer's precedence — `--printer` over datum.toml's
    // `[printer] default` over the file's only printer, none with several and nothing chosen —
    // and a name that is no printer of the file is refused, saying which and what the file
    // has; fails_when=the project default overrides the flag, an unknown name silently falls
    // back, or several printers pick one by order; why_new=the owner's A+B+C decision;
    // seam=none; no_claim=a part's own `printer:` (eval, above all of these).
    #[test]
    fn the_default_printer_follows_its_precedence() {
        let mut two = file(&format!("{OWNER_M6}[printer.alt]\nname = \"Alt\"\n"));
        let pick = |p: &mut Printers, flag: Option<&str>, project: Option<&str>| {
            p.choose_default(flag, project)
                .map(|()| p.default.map(|(i, from)| (p.profiles[i].id.clone(), from)))
        };
        use DefaultFrom::{Flag, Only, Project};
        assert_eq!(
            pick(&mut two, Some("alt"), Some("neu")),
            Ok(Some(("alt".into(), Flag)))
        );
        assert_eq!(
            pick(&mut two, None, Some("neu")),
            Ok(Some(("neu".into(), Project)))
        );
        assert_eq!(pick(&mut two, None, None), Ok(None), "several, none chosen");
        let mut one = file(OWNER_M6);
        assert_eq!(pick(&mut one, None, None), Ok(Some(("neu".into(), Only))));
        let e = pick(&mut two, None, Some("prusa")).unwrap_err();
        assert_eq!(e.0, Project);
        assert!(
            e.1.contains("`datum-printer.toml` has no printer `prusa` (it has `alt`, `neu`)"),
            "{}",
            e.1
        );
        assert_eq!(pick(&mut two, Some("x"), None).unwrap_err().0, Flag);
        // an empty file: no printer, no default
        let mut none = file("");
        assert_eq!(pick(&mut none, None, None), Ok(None));
    }

    // Value: protects=the lookup gives each piece its own measured value, the other
    // orientation's when only that was measured, and datum's tested thread for a size or
    // piece never measured (no interpolation); fails_when=a lookup matches the diameter
    // only (M8 x 1 taking M8 x 1.25), interpolates, or crosses screw and hole;
    // why_new=new; seam=none; no_claim=the orientation of a thread in a design (eval).
    #[test]
    fn the_lookup_is_per_size_piece_and_orientation() {
        let mut cal = parsed(OWNER_M6);
        let mut m8 = ThreadFit::new(8.0, 1.25);
        m8.hole.set(Orientation::Standing, -0.05);
        m8.hole.set(Orientation::Lying, 0.05);
        cal.record(&m8);
        use Orientation::{Lying, Standing};
        let m = |clearance, measured| Fit::Measured {
            clearance,
            measured,
        };
        assert_eq!(
            cal.lookup(Kind::Screw, 6.0, 1.0, Standing),
            m(-0.1, Standing)
        );
        // screws were measured standing only: a lying one takes that value
        assert_eq!(cal.lookup(Kind::Screw, 6.0, 1.0, Lying), m(-0.1, Standing));
        assert_eq!(cal.lookup(Kind::Hole, 8.0, 1.25, Lying), m(0.05, Lying));
        assert_eq!(
            cal.lookup(Kind::Hole, 8.0, 1.25, Standing),
            m(-0.05, Standing)
        );
        // the M8 screw, another pitch, an unmeasured size: the tested thread
        assert_eq!(cal.lookup(Kind::Screw, 8.0, 1.25, Standing), Fit::Tested);
        assert_eq!(cal.lookup(Kind::Hole, 8.0, 1.0, Standing), Fit::Tested);
        assert_eq!(cal.lookup(Kind::Hole, 10.0, 1.5, Standing), Fit::Tested);
        assert_eq!(cal.sizes(Kind::Hole), "M6 x 1, M8 x 1.25");
        assert_eq!(cal.sizes(Kind::Screw), "M6 x 1");
    }

    // Value: protects=recording a coupon replaces exactly the measured values, keeps the
    // rest, adds a new size in sorted place, and reports each change; fails_when=a record
    // wipes the other orientation / piece, or re-sorts nondeterministically; why_new=new;
    // seam=none; no_claim=where the file lives (the owner's decision).
    #[test]
    fn recording_replaces_only_what_was_measured() {
        let mut cal = parsed(OWNER_M6);
        let mut m12 = ThreadFit::new(12.0, 1.75);
        m12.screw.set(Orientation::Standing, 0.05);
        m12.measured_on = Some("2026-12-10".into());
        let ch = cal.record(&m12);
        assert_eq!(ch.len(), 1);
        assert_eq!((ch[0].old, ch[0].new), (None, 0.05));
        let mut m6 = ThreadFit::new(6.0, 1.0);
        m6.hole.set(Orientation::Lying, -0.15);
        let ch = cal.record(&m6);
        assert_eq!(ch.len(), 1);
        assert_eq!(
            (ch[0].kind, ch[0].orientation),
            (Kind::Hole, Orientation::Lying)
        );
        assert_eq!((ch[0].old, ch[0].new), (Some(-0.1), -0.15));
        let fit = cal.fit(6.0, 1.0).unwrap();
        assert_eq!(fit.hole.standing, Some(-0.1));
        assert_eq!(fit.screw.standing, Some(-0.1));
        assert_eq!(fit.note.as_deref(), Some("no play"), "kept");
        let sizes: Vec<(f64, f64)> = cal.fits.iter().map(|f| (f.d, f.pitch)).collect();
        assert_eq!(sizes, [(6.0, 1.0), (12.0, 1.75)]);
        // recording the same value again changes nothing
        assert!(cal.record(&m6).is_empty());
    }

    #[test]
    fn sizes_and_clearances_parse_and_print() {
        assert_eq!(parse_size("M6 x 1"), Ok((6.0, 1.0)));
        assert_eq!(parse_size("m8X1.25"), Ok((8.0, 1.25)));
        assert_eq!(parse_size(" M12 "), Ok((12.0, 1.75)));
        assert!(parse_size("M7")
            .unwrap_err()
            .contains("no ISO coarse pitch"));
        for bad in ["6 x 1", "M", "Mx1", "M6 x", "M-6 x 1", "M6 x 1mm", "M6 x 0"] {
            assert!(parse_size(bad).is_err(), "{bad}");
        }
        assert_eq!(format_size(8.0, 1.25), "M8 x 1.25");
        assert_eq!(parse_clearance("-0.10mm"), Ok(-0.1));
        assert_eq!(parse_clearance("+0.05 mm"), Ok(0.05));
        assert_eq!(parse_clearance("-0mm"), Ok(0.0));
        for bad in ["-0.1", "0.1 cm", "mm", "1e-1mm", "nanmm"] {
            assert!(parse_clearance(bad).is_err(), "{bad}");
        }
        assert_eq!(format_clearance(-0.1), "-0.1mm");
        assert_eq!(format_clearance(0.0), "0mm");
        assert_eq!(describe_clearance(0.05), "+0.05 mm");
        assert_eq!(describe_clearance(-0.1), "-0.1 mm");
    }

    // Value: protects=a thread is standing within 45° of the build direction, lying past it,
    // either sign of the axis; fails_when=the sign or the boundary flips; why_new=new;
    // seam=none; no_claim=how the evaluator finds the axis.
    #[test]
    fn the_orientation_is_the_axis_against_the_build_direction() {
        use Orientation::{Lying, Standing};
        let z = [0.0, 0.0, 1.0];
        assert_eq!(Orientation::of(z, z), Some(Standing));
        assert_eq!(Orientation::of([0.0, 0.0, -3.0], z), Some(Standing));
        assert_eq!(Orientation::of([1.0, 0.0, 0.0], z), Some(Lying));
        assert_eq!(
            Orientation::of([1.0, 0.0, 1.0], z),
            Some(Standing),
            "45° is standing"
        );
        assert_eq!(Orientation::of([1.0, 0.0, 0.99], z), Some(Lying));
        assert_eq!(
            Orientation::of([0.0, 1.0, 0.0], [0.0, -1.0, 0.0]),
            Some(Standing)
        );
        assert_eq!(Orientation::of([0.0, 0.0, 0.0], z), None);
        assert_eq!(Orientation::of([f64::NAN, 0.0, 1.0], z), None);
    }

    // Value: protects=every error of the file is E0711 at the offending value with a message
    // that names the fix, and a value the builders would refuse is refused here (a
    // calibration never turns every thread call into E0499); fails_when=a broken entry is
    // silently skipped, or an M6 screw looser than its engagement allows is accepted;
    // why_new=new; seam=none; no_claim=the rendering of the caret (diag.rs).
    #[test]
    fn a_broken_file_is_e0711_at_the_value() {
        let e = entry_errors("size = \"M6\"\nscrew = { standing = \"0.05mm\" }\n");
        assert!(e[0].contains("does not engage"), "{e:?}");
        let e = entry_errors("size = \"M5\"\nscrew = { standing = \"0mm\" }\n");
        assert!(e[0].contains("too small to print"), "{e:?}");
        let e = entry_errors("size = \"M6\"\nhole = { standing = \"0.3mm\" }\n");
        assert!(e[0].contains("quarter"), "{e:?}");
        let e = entry_errors("size = \"M6\"\nhole = { flat = \"0mm\" }\n");
        assert!(e.iter().any(|m| m.contains("unknown key `flat`")), "{e:?}");
        let e = entry_errors("size = \"M6\"\n");
        assert!(e[0].contains("measures nothing"), "{e:?}");
        let e = entry_errors("size = \"M6\"\nhole = { standing = -0.1 }\n");
        assert!(e[0].contains("must be a string"), "{e:?}");
        let e = entry_errors("screw = { standing = \"0mm\" }\n");
        assert!(e[0].contains("needs `size`"), "{e:?}");
        let e = entry_errors(
            "size = \"M6\"\nhole = { lying = \"0mm\" }\n\
             [[printer.p.thread]]\nsize = \"M6 x 1\"\nhole = { standing = \"0mm\" }\n",
        );
        assert!(e[0].contains("listed twice for printer `p`"), "{e:?}");
        let e = entry_errors(
            "size = \"M6\"\nhole = { lying = \"0mm\" }\nmeasured_on = \"8.12.2026\"\n",
        );
        assert!(e[0].contains("YYYY-MM-DD"), "{e:?}");
        let e = errors("[printer.p.thread]\nsize = 1\n");
        assert!(e[0].contains("array of tables"), "{e:?}");
        let e = errors("[[printer.p.thread]\n");
        assert!(e[0].contains("not valid TOML"), "{e:?}");
        // the single-printer form of a first draft says where a size belongs
        let e = errors("[[thread]]\nsize = \"M6\"\nhole = { lying = \"0mm\" }\n");
        assert!(e[0].contains("[[printer.<id>.thread]]"), "{e:?}");
        // a printer id is a datum identifier; a printer is a table of known keys
        let e = errors("[printer.\"neuer drucker\"]\nname = \"x\"\n");
        assert!(e[0].contains("is not a printer id"), "{e:?}");
        let e = errors("[printer.fn]\n");
        assert!(e[0].contains("is not a printer id"), "{e:?}");
        let e = errors("[printer]\nneu = \"x\"\n");
        assert!(e[0].contains("[printer.neu] must be a table"), "{e:?}");
        let e = errors("[printer.neu]\nnmae = \"x\"\n");
        assert!(
            e[0].contains("unknown key `nmae` in [printer.neu]"),
            "{e:?}"
        );
        // the caret sits on the value
        let text = "[[printer.p.thread]]\nsize = \"M6\"\nhole = { standing = \"9mm\" }\n";
        let (_, d) = parse(text, 100, "x.toml");
        let at = text.find("\"9mm\"").unwrap() + 100;
        assert_eq!(d[0].span, Span::new(at, at + 5));
    }

    // Value: protects=a printer's BASIS: missing is `pretuned` (every existing file keeps its
    // meaning and is written back byte-identically, no `basis` line), `iso` is read and written
    // back, a bad word is E0711 naming both, and its values are judged on that basis (an ISO
    // M6 screw of +0.05 mm engages, the pretuned one does not); fails_when=a missing key reads
    // as ISO, the writer adds `basis = "pretuned"`, or values are judged on the wrong basis;
    // why_new=the basis is new; seam=the evaluator's calibrated threads; no_claim=the coupon.
    #[test]
    fn a_printers_basis_is_pretuned_unless_it_says_iso() {
        let cal = parsed(OWNER_M6);
        assert_eq!(cal.basis, printed_thread::Basis::Pretuned);
        assert!(!write(&file(OWNER_M6)).contains("basis"));
        let iso = "[printer.p]\nbasis = \"iso\"\n\n[[printer.p.thread]]\nsize = \"M6 x 1\"\n\
                   screw = { standing = \"0.05mm\" }\n";
        let cal = parsed(iso);
        assert_eq!(cal.basis, printed_thread::Basis::Iso);
        let text = write(&file(iso));
        assert!(text.contains("[printer.p]\nbasis = \"iso\"\n"), "{text}");
        assert_eq!(write(&file(&text)), text);
        let e = errors("[printer.p]\nbasis = \"metric\"\n");
        assert!(
            e.iter().any(|m| m.contains("basis must be \"pretuned\"")
                && m.contains("\"iso\"")
                && m.contains("\"metric\"")),
            "{e:?}"
        );
        // the same value on the pretuned basis does not engage the tested hole
        let e = errors(&iso.replace("basis = \"iso\"\n", ""));
        assert!(e.iter().any(|m| m.contains("does not engage")), "{e:?}");
    }
}
