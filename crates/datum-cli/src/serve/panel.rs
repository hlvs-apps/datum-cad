//! The parameter panel: which numbers of the design, or of one part function, the user can try,
//! the values they hold ("pins"), and what both come to.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use datum_core::configure::{display_unit, parse_value, render_value, ArgModel, ArgRow};
use datum_core::diag::SourceMap;
use datum_core::span::Span;
use datum_core::tune::{self, Calls, TuneRow};
use datum_core::units::Quantity;
use datum_view_proto::{ParamChange, ParamRow, Params, ParamsOf, SourceRef};
use tokio::sync::{oneshot, Mutex};

use super::handle::{NotTaken, Panel};
use crate::configure;
use crate::display::source::Places;

/// Pins as typed.
pub(super) type Pins = BTreeMap<String, String>;

/// Whose numbers they are.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Of {
    /// The design as `fn main` builds it.
    Design,
    /// One part function, shown alone.
    Function {
        /// `part` or `alias::part`.
        name: String,
        /// The wrapper Save writes.
        output: PathBuf,
    },
}

/// One number that can be tried.
struct Row {
    /// Its key is its name in the panel, and what the build takes a value for it under.
    tune: TuneRow,
    /// The heading, and its name there. The arguments of a single function have none.
    group: Option<(String, String)>,
    /// The expression that sets it.
    source: Option<SourceRef>,
    /// What the source alone sets it to.
    own: Option<Quantity>,
    /// [`ParamRow::since`]
    since: u64,
}

pub(super) struct PanelState {
    pub of: Of,
    /// As the source had them for the build on screen; empty before there is one of a design.
    rows: Vec<Row>,
    /// Which calls their keys mean.
    calls: Calls,
    /// The pins every build uses.
    pins: Pins,
    /// The last change when it was refused: what was typed, and why not, by name.
    refused: Option<(Pins, BTreeMap<String, String>)>,
    /// Every parameter's value in the build on screen.
    values: BTreeMap<String, Quantity>,
    /// The pins the agent has in a message.
    received: BTreeSet<String>,
    /// Those it had when it called `show`. They are no pins any more, and nobody has told it yet
    /// which of them the source has.
    given: Vec<ParamChange>,
    /// The rows are from before that `show`.
    unread: bool,
    /// What an earlier wrapper held and could not be taken over.
    pub lost: Option<String>,
}

/// The rows as the source has them at one moment, and what they come to.
pub(super) struct Reading {
    rows: Vec<Row>,
    calls: Calls,
    /// The keys of the rows before that may mean another number now ([`Calls::moved`]).
    moved: BTreeSet<String>,
    values: BTreeMap<String, Quantity>,
    /// The pins there is still the parameter for that they were set on.
    pub pins: Pins,
}

/// What a build needs to read the panel again and to pass on.
#[derive(Clone)]
pub(super) struct PanelJob {
    pub design: PathBuf,
    pub of: Of,
    pub pins: Pins,
    /// The calls as the rows on screen have them.
    calls: Calls,
    /// The values the agent had got when it called `show`: numbers it may have written since.
    given: Vec<(String, String)>,
}

impl PanelState {
    /// The panel of a whole design. Nothing is read here, or opening it would take longer: the
    /// first build brings the rows.
    pub fn of_design() -> Self {
        PanelState {
            of: Of::Design,
            rows: Vec::new(),
            calls: Calls::default(),
            pins: Pins::new(),
            refused: None,
            values: BTreeMap::new(),
            received: BTreeSet::new(),
            given: Vec::new(),
            unread: true,
            lost: None,
        }
    }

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
            for name in pins.keys() {
                if !target.model.rows.iter().any(|row| row.name == *name) {
                    let of = &target.model.fn_name;
                    return Err(format!(
                        "[E0477] `{name}` is not a tunable argument of `{of}`"
                    ));
                }
            }
            let reading = Reading::of_function(&design, &target, &pins);
            quantities(&reading.rows, &pins).map_err(|errors| {
                let all: Vec<String> = errors.into_values().collect();
                format!("[E0477] {}", all.join("; "))
            })?;
            Ok(PanelState {
                of: Of::Function {
                    name: target.model.callee.clone(),
                    output: panel.output.clone(),
                },
                lost: earlier.lost(&panel.output, &target),
                values: reading.values,
                pins: without_effect(&reading.rows, pins),
                rows: reading.rows,
                ..Self::of_design()
            })
        };
        compiler.run(open).await?
    }

    /// The pins as the rows show them: those in force, or what was typed last and refused.
    fn typed(&self) -> &Pins {
        self.refused.as_ref().map_or(&self.pins, |(typed, _)| typed)
    }

    /// Whether what somebody set at `name` in rows with this [`ParamRow::since`] is meant for the
    /// row that has the name now.
    fn is_since(&self, name: &str, since: u64) -> bool {
        self.row(name).is_some_and(|row| row.since == since)
    }

    /// Of what a page has `edited`, the names that may have come to mean another number before
    /// this was heard, as sentences.
    pub fn late(&self, edited: &BTreeMap<String, u64>) -> Vec<String> {
        let late = |(name, since): &(&String, &u64)| {
            self.row(name).is_some() && !self.is_since(name, **since)
        };
        edited
            .iter()
            .filter(late)
            .map(|(name, _)| other_calls(name))
            .collect()
    }

    /// Replace the pins. Refused as a whole when one is wrong: the old ones stay in force and
    /// the rows show what was typed and why not. Pins the source has no parameter for are left
    /// out: the page that sent them has not heard yet that it is gone.
    ///
    /// `edited`: as [`datum_view_proto::ClientMsg::SetParams`] has it. All else the page only
    /// repeats, perhaps from before the agent's `show` has ended it, so for that counts what is
    /// held here.
    pub fn set(
        &mut self,
        mut pins: Pins,
        edited: Option<&BTreeMap<String, u64>>,
    ) -> Result<(), String> {
        if let Some(edited) = edited {
            let new = |name: &String| {
                let since = edited.get(name);
                since.is_some_and(|since| self.is_since(name, *since))
            };
            let held = self.typed().iter().filter(|(name, _)| !new(name));
            let held: Pins = held
                .map(|(name, pin)| (name.clone(), pin.clone()))
                .collect();
            pins.retain(|name, _| new(name));
            pins.extend(held);
        }
        pins.retain(|name, _| self.row(name).is_some());
        match quantities(&self.rows, &pins) {
            Ok(_) => {
                let pins = without_effect(&self.rows, pins);
                let old = std::mem::replace(&mut self.pins, pins);
                let same = |name: &String| self.pins.get(name) == old.get(name);
                self.received.retain(same);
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

    /// Whether there is anything to try.
    pub fn is_empty(&self) -> bool {
        self.of == Of::Design && self.rows.is_empty()
    }

    fn row(&self, key: &str) -> Option<&Row> {
        self.rows.iter().find(|row| row.tune.key == key)
    }

    /// Those in force.
    pub fn pins(&self) -> &Pins {
        &self.pins
    }

    /// For the next build.
    pub fn job(&self, design: &Path) -> PanelJob {
        PanelJob {
            design: design.to_path_buf(),
            of: self.of.clone(),
            pins: self.pins.clone(),
            calls: self.calls.clone(),
            given: (self.given.iter())
                .map(|change| (change.name.clone(), change.to.clone()))
                .collect(),
        }
    }

    /// Build `generation`, which has this reading, is on screen now. Pins the source has itself
    /// since then go quietly. Those of parameters it no longer has, or perhaps under another name,
    /// are dropped, and why is returned for each.
    pub fn built(&mut self, reading: Reading, generation: u64) -> Vec<String> {
        self.unread = false;
        let before = std::mem::replace(&mut self.rows, reading.rows);
        self.calls = reading.calls;
        let moved = reading.moved;
        for row in &mut self.rows {
            let key = &row.tune.key;
            let old = before.iter().find(|old| old.tune.key == *key);
            let old = old.filter(|_| !moved.contains(key));
            row.since = old.map_or(generation, |old| old.since);
        }
        self.values = reading.values;
        let mut gone = BTreeMap::new();
        for (name, value) in &self.pins {
            if self.row(name).is_none_or(|row| row.parse(value).is_err()) {
                let why = format!("the source has no such parameter now; `{name}` is unpinned");
                gone.insert(name.clone(), why);
            } else if moved.contains(name) {
                gone.insert(name.clone(), other_calls(name));
            }
        }
        self.pins.retain(|name, _| !gone.contains_key(name));
        if let Some((typed, errors)) = &mut self.refused {
            typed.retain(|name, _| !moved.contains(name));
            errors.retain(|name, _| !moved.contains(name));
            if errors.is_empty() {
                self.refused = None;
            }
        }
        // Nobody can tell whether the source has those now.
        self.given.retain(|change| !moved.contains(&change.name));
        self.pins = without_effect(&self.rows, std::mem::take(&mut self.pins));
        // A formula that gives the value since the last edit has it too. But it follows the other
        // pins, so only when all of them are like that is the picture the same without them.
        let gives = |rows: &[Row], name: &String, value: &String| {
            let row = rows.iter().find(|row| row.tune.key == *name);
            row.is_some_and(|row| row.comes_to(value))
        };
        let new = |(name, value)| gives(&self.rows, name, value) && !gives(&before, name, value);
        if self.pins.iter().all(new) {
            self.pins.clear();
        }
        self.received.retain(|name| self.pins.contains_key(name));
        gone.into_values().collect()
    }

    /// The agent has got these values, or its client has thrown the answer away that held them.
    pub fn received(&mut self, changes: &[ParamChange], arrived: bool) {
        for change in changes {
            if !arrived {
                self.received.remove(&change.name);
            } else if self.pins.get(&change.name) == Some(&change.to) {
                self.received.insert(change.name.clone());
            }
        }
    }

    /// The agent shows its source: from here on that is the truth about the values it has got.
    pub fn agent_shows(&mut self) {
        self.unread = true;
        for name in std::mem::take(&mut self.received) {
            let Some(value) = self.pins.remove(&name) else {
                continue;
            };
            // Beside one that was refused it stands in the rows still.
            if let Some((typed, _)) = &mut self.refused {
                if typed.get(&name) == Some(&value) {
                    typed.remove(&name);
                }
            }
            self.given.retain(|change| change.name != name);
            let row = self.rows.iter().find(|row| row.tune.key == name);
            self.given.extend(row.map(|row| row.change(&value)));
        }
    }

    /// The values the agent had got before it called `show` that the source on screen has not.
    /// Said once.
    pub fn not_taken(&mut self) -> Vec<NotTaken> {
        if self.unread {
            return Vec::new();
        }
        let given = std::mem::take(&mut self.given);
        let has = |change: &ParamChange| {
            let row = self.row(&change.name);
            row.is_some_and(|row| row.comes_to(&change.to))
        };
        let missing = given.into_iter().filter(|change| !has(change));
        missing
            .map(|change| {
                let row = self.row(&change.name);
                NotTaken {
                    gone: row.is_none(),
                    has: row.and_then(|row| Some(row.spelled(row.own.as_ref()?))),
                    source: row.and_then(|row| row.source.clone()),
                    name: change.name,
                    wanted: change.to,
                }
            })
            .collect()
    }

    /// What `pins` change, as far as the rows are known.
    pub fn changes(&self, pins: &Pins) -> Vec<ParamChange> {
        changes(&self.rows, pins)
    }

    /// Why the pins on screen cannot be saved.
    pub fn unsaveable(&self) -> Option<String> {
        if self.of == Of::Design {
            let why = "only the values of a single part function can be saved into a file";
            return Some(why.to_string());
        }
        let (_, errors) = self.refused.as_ref()?;
        Some(errors.values().cloned().collect::<Vec<_>>().join("; "))
    }

    /// The panel as a tab shows it of which `heard` changes were taken; `None` for a design
    /// without parameters.
    pub fn wire(&self, heard: u64) -> Option<Params> {
        if self.is_empty() {
            return None;
        }
        let pins = self.typed();
        let error = |key: &String| self.refused.as_ref()?.1.get(key).cloned();
        let rows = self.rows.iter().map(|row| {
            let value = self.values.get(&row.tune.key).or(row.own.as_ref());
            let [value, own] = [value, row.own.as_ref()].map(|q| q.map(|q| row.number(q)));
            ParamRow {
                name: row.tune.key.clone(),
                group: row.group.clone(),
                source: row.source.clone(),
                doc: row.tune.arg.description.clone(),
                dimension: row.tune.arg.dim.type_name().into_owned(),
                unit: display_unit(row.tune.arg.dim).spelling.to_string(),
                value,
                own,
                pin: pins.get(&row.tune.key).cloned(),
                formula: row.tune.arg.formula.clone(),
                range: range(own, value),
                error: error(&row.tune.key),
                since: row.since,
            }
        });
        Some(Params {
            of: match &self.of {
                Of::Design => ParamsOf::Design,
                Of::Function { name, output } => ParamsOf::Function {
                    function: name.clone(),
                    output: output.display().to_string(),
                },
            },
            rows: rows.collect(),
            heard,
        })
    }
}

impl Row {
    fn parse(&self, value: &str) -> Result<Quantity, String> {
        self.tune.parse(value)
    }

    /// In the unit it is shown in, without the noise of the conversion (90.00000000000001°).
    fn number(&self, q: &Quantity) -> f64 {
        (display_unit(self.tune.arg.dim).from_canonical(q.value) * 1e9).round() / 1e9
    }

    fn spelled(&self, q: &Quantity) -> String {
        format!(
            "{}{}",
            self.number(q),
            display_unit(self.tune.arg.dim).spelling
        )
    }

    /// Whether the source alone gives this value, whatever it writes there.
    fn comes_to(&self, value: &str) -> bool {
        let same = |a: f64, b: f64| (a - b).abs() <= 1e-9 * a.abs().max(b.abs());
        match (&self.own, self.parse(value)) {
            (Some(own), Ok(q)) => same(own.value, q.value),
            _ => false,
        }
    }

    fn change(&self, to: &str) -> ParamChange {
        ParamChange {
            name: self.tune.key.clone(),
            source: self.source.clone(),
            from: self.own.as_ref().map(|q| self.spelled(q)),
            to: to.to_string(),
            formula: self.tune.arg.formula.clone(),
        }
    }
}

impl Reading {
    /// The whole design. `None` when it cannot be read: then the build fails on the same source
    /// and says why.
    fn of_design(design: &Path, job: &PanelJob) -> Option<Self> {
        let loaded = datum_core::module::load(design);
        if loaded.has_errors() {
            return None;
        }
        let model = tune::discover(&loaded);
        let own = tune::resolve(&loaded, &model, &BTreeMap::new());
        let name = design.display().to_string();
        let sources = SourceMap::new(name, loaded.source.clone(), loaded.files.clone());
        let mut places = Places::new(&sources, design);
        let rows = model.rows.iter().map(|row| Row {
            tune: row.clone(),
            group: Some((row.group.clone(), row.arg.name.clone())),
            source: places.at(row.at),
            own: own.get(&row.key).copied(),
            since: 0,
        });
        let rows: Vec<Row> = rows.collect();
        let written = |key: &str| {
            let row = rows.iter().find(|row| row.tune.key == key);
            let asked = job
                .pins
                .iter()
                .chain(job.given.iter().map(|(name, to)| (name, to)));
            let mut asked = asked.filter(|(name, _)| *name == key);
            row.is_some_and(|row| asked.any(|(_, to)| row.comes_to(to)))
        };
        let moved = job.calls.moved(&model.calls, written);
        let mut pins = job.pins.clone();
        pins.retain(|name, _| !moved.contains(name));
        let resolve = |pins: &_| tune::resolve(&loaded, &model, pins);
        Some(Reading {
            calls: model.calls.clone(),
            moved,
            ..Self::with(rows, own, &pins, resolve)
        })
    }

    /// One part function.
    fn of_function(design: &Path, target: &configure::Target, pins: &Pins) -> Self {
        let evaluate = |pins: &_| {
            datum_core::eval::evaluate_for_configure_calibrated(
                &target.program,
                &target.symbol,
                pins,
                &target.calibration,
            )
            .resolved_args
        };
        let own = evaluate(&BTreeMap::new());
        let mut places = Places::new(&target.sources, design);
        let rows = target.model.rows.iter().map(|row| {
            let at = row.set_at.or(row.declared_at).unwrap_or(Span::new(0, 0));
            Row {
                tune: TuneRow {
                    key: row.name.clone(),
                    group: String::new(),
                    arg: row.clone(),
                    at,
                },
                group: None,
                source: places.at(at),
                own: own.get(&row.name).copied().or(row.default),
                since: 0,
            }
        });
        let rows = rows.collect();
        Self::with(rows, own, pins, evaluate)
    }

    fn with(
        rows: Vec<Row>,
        own: BTreeMap<String, Quantity>,
        pins: &Pins,
        resolve: impl Fn(&BTreeMap<String, Quantity>) -> BTreeMap<String, Quantity>,
    ) -> Self {
        let mut pins = pins.clone();
        let row = |name: &String| rows.iter().find(|row| row.tune.key == *name);
        pins.retain(|name, value| row(name).is_some_and(|row| row.parse(value).is_ok()));
        let values = match quantities(&rows, &pins) {
            Ok(pins) if !pins.is_empty() => resolve(&pins),
            _ => own,
        };
        Reading {
            rows,
            calls: Calls::default(),
            moved: BTreeSet::new(),
            values,
            pins,
        }
    }

    /// What its pins change.
    pub fn changes(&self) -> Vec<ParamChange> {
        changes(&self.rows, &self.pins)
    }
}

impl PanelJob {
    /// The source as it is now.
    pub async fn read(&self, compiler: &Compiler) -> Option<Reading> {
        let job = self.clone();
        let read = move || match &job.of {
            Of::Design => Reading::of_design(&job.design, &job),
            Of::Function { name, output } => {
                let target = configure::load(&job.design, Some(name), output).ok()?;
                Some(Reading::of_function(&job.design, &target, &job.pins))
            }
        };
        compiler.run(read).await.ok().flatten()
    }

    /// Write the wrapper as `datum configure --headless` does for these pins.
    pub async fn save(self, compiler: &Compiler) -> Result<PathBuf, String> {
        let Of::Function { name, output } = self.of else {
            return Err("a whole design has no wrapper".to_string());
        };
        let save = move || {
            let target =
                configure::load(&self.design, Some(&name), &output).map_err(|fail| plain(&fail))?;
            let mut pins = BTreeMap::new();
            for (name, value) in &self.pins {
                let q = configure::parse_pin(&target.model, name, value)?;
                pins.insert(name.clone(), q);
            }
            configure::replaceable(&output, &target).map_err(|e| e.to_string())?;
            configure::write_wrapper(&self.design, &output, &target, &pins)
                .map_err(|fail| plain(&fail))?;
            Ok(output)
        };
        compiler.run(save).await?
    }
}

/// Why nothing is held at `name` any more ([`Calls::moved`]).
fn other_calls(name: &str) -> String {
    format!("the source has other calls now, and `{name}` may mean another one; it is unpinned")
}

/// The values of all pins, or what is wrong with each bad one. Every one has a row.
fn quantities(
    rows: &[Row],
    pins: &Pins,
) -> Result<BTreeMap<String, Quantity>, BTreeMap<String, String>> {
    let mut good = BTreeMap::new();
    let mut bad = BTreeMap::new();
    for row in rows {
        let Some(value) = pins.get(&row.tune.key) else {
            continue;
        };
        match row.parse(value) {
            Ok(q) => {
                good.insert(row.tune.key.clone(), q);
            }
            Err(why) => {
                bad.insert(row.tune.key.clone(), why);
            }
        }
    }
    if bad.is_empty() {
        Ok(good)
    } else {
        Err(bad)
    }
}

/// `pins` without those the source has as they are. One that stands in the place of a formula
/// stays also where both come to the same: the formula would follow the others.
fn without_effect(rows: &[Row], mut pins: Pins) -> Pins {
    let row = |name: &String| rows.iter().find(|row| row.tune.key == *name);
    pins.retain(|name, value| {
        !row(name).is_some_and(|row| row.tune.arg.formula.is_none() && row.comes_to(value))
    });
    pins
}

/// What the pins change, in the order of the rows.
fn changes(rows: &[Row], pins: &Pins) -> Vec<ParamChange> {
    let pinned = rows
        .iter()
        .filter_map(|row| Some((row, pins.get(&row.tune.key)?)));
    pinned.map(|(row, value)| row.change(value)).collect()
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
