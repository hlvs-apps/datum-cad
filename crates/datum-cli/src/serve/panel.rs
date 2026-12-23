//! The parameter panel: which parameters the shown part function has, the user's pins, and
//! what both come to.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use datum_core::configure::{display_unit, parse_value, render_value, ArgModel, ArgRow};
use datum_core::units::Quantity;
use datum_view_proto::{ParamRow, Params, ParamsOf};
use tokio::sync::{oneshot, Mutex};

use super::handle::Panel;
use crate::configure;

/// Pins as typed.
pub(super) type Pins = BTreeMap<String, String>;

pub(super) struct PanelState {
    /// `part` or `alias::part`.
    pub function: String,
    output: PathBuf,
    model: ArgModel,
    /// The pins every build uses.
    pins: Pins,
    /// The last change when it was refused: what was typed, and why not, by name.
    refused: Option<(Pins, BTreeMap<String, String>)>,
    /// Every parameter's value in the build on screen.
    values: BTreeMap<String, Quantity>,
    /// What an earlier wrapper held and could not be taken over.
    pub lost: Option<String>,
}

/// The part function as the source has it at one moment.
pub(super) struct Reading {
    model: ArgModel,
    values: BTreeMap<String, Quantity>,
}

/// What a build needs to read the panel again and to pass on.
#[derive(Clone)]
pub(super) struct PanelJob {
    pub design: PathBuf,
    pub function: String,
    pub output: PathBuf,
    pins: Pins,
}

impl PanelState {
    /// Find the function and check the pins. `Err`: the report `datum configure` prints.
    pub async fn open(compiler: &Compiler, design: &Path, panel: Panel) -> Result<Self, String> {
        let design = design.to_path_buf();
        let open = move || {
            let target = configure::load(&design, panel.function.as_deref(), &panel.output)
                .map_err(|fail| plain(&fail))?;
            let earlier =
                configure::earlier(&panel.output, &target.model).map_err(|e| e.to_string())?;
            let mut pins = adopt(&target.model, &earlier.pins);
            pins.extend(panel.pins);
            check(&target.model, &pins).map_err(|errors| {
                let all: Vec<String> = errors.into_values().collect();
                format!("[E0477] {}", all.join("; "))
            })?;
            Ok(PanelState {
                function: target.model.callee.clone(),
                lost: earlier.lost(&panel.output, &target),
                output: panel.output,
                values: evaluate(&target, &pins),
                model: target.model,
                pins,
                refused: None,
            })
        };
        compiler.run(open).await?
    }

    /// Replace the pins. Refused as a whole when one is wrong: the old ones stay in force and
    /// the rows show what was typed and why not.
    pub fn set(&mut self, pins: Pins) -> Result<(), String> {
        match check(&self.model, &pins) {
            Ok(()) => {
                self.pins = pins;
                self.refused = None;
                Ok(())
            }
            Err(errors) => {
                let why = errors.values().cloned().collect::<Vec<_>>().join("; ");
                self.refused = Some((pins, errors));
                Err(why)
            }
        }
    }

    /// For the next build.
    pub fn job(&self, design: &Path) -> PanelJob {
        PanelJob {
            design: design.to_path_buf(),
            function: self.function.clone(),
            output: self.output.clone(),
            pins: self.pins.clone(),
        }
    }

    /// A build with this reading is on screen now. Pins of parameters the source no longer
    /// has are dropped and returned.
    pub fn built(&mut self, reading: Reading) -> Vec<String> {
        self.model = reading.model;
        self.values = reading.values;
        let gone: Vec<String> = self
            .pins
            .iter()
            .filter(|(name, value)| configure::parse_pin(&self.model, name, value).is_err())
            .map(|(name, _)| name.clone())
            .collect();
        self.pins.retain(|name, _| !gone.contains(name));
        gone
    }

    /// Why the pins on screen cannot be saved.
    pub fn unsaveable(&self) -> Option<String> {
        let (_, errors) = self.refused.as_ref()?;
        Some(errors.values().cloned().collect::<Vec<_>>().join("; "))
    }

    /// The panel as the tabs show it.
    pub fn wire(&self) -> Params {
        let none = BTreeMap::new();
        let (pins, errors) = match &self.refused {
            Some((typed, errors)) => (typed, errors),
            None => (&self.pins, &none),
        };
        Params {
            of: ParamsOf::Function {
                function: self.function.clone(),
                output: self.output.display().to_string(),
            },
            rows: self
                .model
                .rows
                .iter()
                .map(|row| {
                    let unit = display_unit(row.dim);
                    // Without the noise of the conversion (90.00000000000001°).
                    let shown = |q: &Quantity| (unit.from_canonical(q.value) * 1e9).round() / 1e9;
                    let value = self.values.get(&row.name).or(row.default.as_ref());
                    ParamRow {
                        name: row.name.clone(),
                        group: None,
                        source: None,
                        doc: row.description.clone(),
                        dimension: row.dim.type_name().into_owned(),
                        unit: unit.spelling.to_string(),
                        value: value.map(shown),
                        pin: pins.get(&row.name).cloned(),
                        formula: row.formula.clone(),
                        range: range(row.default.as_ref().map(shown), value.map(shown)),
                        error: errors.get(&row.name).cloned(),
                    }
                })
                .collect(),
        }
    }
}

impl PanelJob {
    /// The function as the source has it now. `None` when it cannot be read: then the build
    /// fails on the same source and says why.
    pub async fn read(&self, compiler: &Compiler) -> Option<(Reading, Vec<(String, String)>)> {
        let job = self.clone();
        let read = move || {
            let target = configure::load(&job.design, Some(&job.function), &job.output).ok()?;
            let usable: Pins = job
                .pins
                .into_iter()
                .filter(|(name, value)| configure::parse_pin(&target.model, name, value).is_ok())
                .collect();
            let reading = Reading {
                values: evaluate(&target, &usable),
                model: target.model,
            };
            Some((reading, usable.into_iter().collect()))
        };
        compiler.run(read).await.ok().flatten()
    }

    /// The pins as they are, when the source could not be read.
    pub fn pins(&self) -> Vec<(String, String)> {
        self.pins.clone().into_iter().collect()
    }

    /// Write the wrapper as `datum configure --headless` does for these pins.
    pub async fn save(self, compiler: &Compiler) -> Result<PathBuf, String> {
        let save = move || {
            let target = configure::load(&self.design, Some(&self.function), &self.output)
                .map_err(|fail| plain(&fail))?;
            let pins = quantities(&target.model, &self.pins)
                .map_err(|errors| errors.into_values().collect::<Vec<_>>().join("; "))?;
            configure::replaceable(&self.output, &target).map_err(|e| e.to_string())?;
            configure::write_wrapper(&self.design, &self.output, &target, &pins)
                .map_err(|fail| plain(&fail))?;
            Ok(self.output)
        };
        compiler.run(save).await?
    }
}

/// The values of all pins, or what is wrong with each bad one.
fn quantities(
    model: &ArgModel,
    pins: &Pins,
) -> Result<BTreeMap<String, Quantity>, BTreeMap<String, String>> {
    let mut good = BTreeMap::new();
    let mut bad = BTreeMap::new();
    for (name, value) in pins {
        match configure::parse_pin(model, name, value) {
            Ok(q) => {
                good.insert(name.clone(), q);
            }
            Err(why) => {
                bad.insert(name.clone(), why);
            }
        }
    }
    if bad.is_empty() {
        Ok(good)
    } else {
        Err(bad)
    }
}

fn check(model: &ArgModel, pins: &Pins) -> Result<(), BTreeMap<String, String>> {
    quantities(model, pins).map(|_| ())
}

fn evaluate(target: &configure::Target, pins: &Pins) -> BTreeMap<String, Quantity> {
    let pins = quantities(&target.model, pins).unwrap_or_default();
    datum_core::eval::evaluate_for_configure_calibrated(
        &target.program,
        &target.symbol,
        &pins,
        &target.calibration,
    )
    .resolved_args
}

/// The pins of an earlier wrapper as the user would type them. A wrapper also holds the
/// defaults of its time; one that still is the default is not a choice of the user.
fn adopt(model: &ArgModel, wrapper: &BTreeMap<String, Quantity>) -> Pins {
    model
        .rows
        .iter()
        .filter_map(|row| {
            let q = wrapper.get(&row.name)?;
            let chosen = row.derived || row.default.is_none_or(|d| d.value != q.value);
            chosen.then(|| (row.name.clone(), typed(row, q)))
        })
        .collect()
}

/// A value in a spelling the panel and `--set` accept, exactly the same value again: the
/// source's spelling where that is one literal (`90deg`), else number and unit (`12.5mm²`).
fn typed(row: &ArgRow, q: &Quantity) -> String {
    let source = render_value(q);
    match parse_value(&row.name, &source, row.dim) {
        Ok(back) if back.value == q.value => source,
        _ => {
            let unit = display_unit(row.dim);
            format!("{}{}", unit.from_canonical(q.value), unit.spelling)
        }
    }
}

/// A slider's ends. The source names no limits, so: from 0 to twice the default, and always
/// far enough for the value it stands at.
fn range(default: Option<f64>, value: Option<f64>) -> Option<[f64; 2]> {
    let middle = default.filter(|d| *d != 0.0 && d.is_finite())?;
    let at = value.unwrap_or(middle);
    Some([
        (2.0 * middle).min(0.0).min(at),
        (2.0 * middle).max(0.0).max(at),
    ])
}

/// A report without colour codes and without the word the panel shows anyway.
fn plain(fail: &configure::Fail) -> String {
    let mut out = String::with_capacity(fail.report.len());
    let mut chars = fail.report.chars();
    while let Some(c) = chars.next() {
        if c == '\u{1b}' {
            // A colour code: ESC [ … m.
            chars.by_ref().find(|c| *c == 'm');
        } else {
            out.push(c);
        }
    }
    out.trim().trim_start_matches("error: ").to_string()
}

/// Runs a session's compiler code off the async threads, on the stack the compiler needs, and one
/// piece at a time: nothing can stop it, so work that nobody waits for any more goes on to its
/// end. What is given up before its turn never starts.
#[derive(Clone, Default)]
pub(super) struct Compiler(Arc<Mutex<()>>);

impl Compiler {
    /// `Err` when it panicked.
    pub async fn run<T: Send + 'static>(
        &self,
        work: impl FnOnce() -> T + Send + 'static,
    ) -> Result<T, String> {
        let turn = self.0.clone().lock_owned().await;
        let (done, result) = oneshot::channel();
        std::thread::Builder::new()
            .name("datum-compile".into())
            .stack_size(crate::COMPILE_STACK_BYTES)
            .spawn(move || {
                let _until_done = turn;
                let _ = done.send(work());
            })
            .map_err(|e| format!("no thread for the compiler: {e}"))?;
        result
            .await
            .map_err(|_| "the compiler panicked while reading the parameters".into())
    }
}
