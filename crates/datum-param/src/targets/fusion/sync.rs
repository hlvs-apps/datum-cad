//! INCREMENTAL push: what `datum fusion-push` needs to bring an existing folder of a DOCUMENTS
//! export up to date instead of pushing it again (docs/targets/FUSION.md §14).
//!
//! Every document datum saves carries its datum IDENTITY (a part's key — its naming site
//! for a named part, else its member path —, `parameters`, `assembly`) and the FINGERPRINTS of
//! what built it, as design attributes. The export writes them into each document's main
//! script as one `// DATUM-DOC {json}` line ([`manifest_line`]):
//!
//! - `fp` — the document's scripts, byte for byte, with the export identities taken out (they
//!   hash the whole model, so they change with any change anywhere): equal = the document is
//!   what datum would build now;
//! - `structure` — the same scripts with every number outside a string, and the value a free
//!   parameter is declared with and every parameter's comment, taken out ([`structure_text`]):
//!   equal while only parameter VALUES or DESCRIPTIONS changed — the part's timeline is the one
//!   it has, so updating its derived parameters and comments (and checking it) is enough.
//!
//! The runner then rebuilds a changed part IN its existing document (a new version of the same
//! file, so an outside assembly that inserts it keeps the reference): the timeline wiped
//! except the joint origins, the part's scripts run with [`NEW_DOC`] replaced by [`IN_PLACE`],
//! and every joint origin re-pointed (the prelude's `jointOrigins`), so outside joints on the
//! `datum:<k>` joint origins survive. An update only refreshes the derived parameters and
//! checks the part ([`part_update_script`]).

use crate::model::{ComponentId, ParamModel, ParamRole};

/// The statement every first script of a document starts its document with.
pub const NEW_DOC: &str = "app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);";

/// What [`NEW_DOC`] becomes for a REBUILD in place: the active document must be the one the
/// runner opened and wiped (it stamps `datum` / `rebuild`); the stamp is consumed.
pub const IN_PLACE: &str =
    "{ const rp: any = adsk.core.Application.get().activeProduct; const ra = rp && \
     rp.attributes ? rp.attributes.itemByName('datum', 'rebuild') : null; if (!ra) throw new \
     Error('datum: the document to rebuild in place is not the active one'); ra.deleteMe(); }";

/// Where the runner puts the id of the document an update script opens (a `DataFile.id`).
pub const DOC_ID_MARK: &str = "@datum-doc-id@";

/// The start of a manifest line.
pub const MANIFEST_MARK: &str = "// DATUM-DOC ";

/// One document's manifest: what the runner compares with the attributes the saved document
/// carries.
#[derive(Clone, Debug, PartialEq)]
pub struct DocManifest {
    /// `part`, `parameters` or `assembly`.
    pub kind: String,
    /// The datum identity (stable across renames): a part's naming site `name:<site>` or
    /// member path `member:<path>`; `parameters`; `assembly`.
    pub key: String,
    /// The document name (a part's; the parameters and assembly documents are named by the
    /// runner).
    pub name: String,
    /// A part's component name as an export before part names called it (the member's base
    /// name): how a document of such an export is recognised (adopted).
    pub legacy: Option<String>,
    /// The export identity the document's scripts stamp (`datum` / `export` or `parameters`).
    pub identity: String,
    /// [`fingerprint`] of its scripts.
    pub fp: String,
    /// [`structure`] of its scripts.
    pub structure: String,
    /// The assembly: how many of its scripts insert, joint and check (in that order).
    pub counts: Option<[usize; 3]>,
    /// Its folder in a folder TREE (`[tree]` of the project file, FUSION.md §15): the path
    /// below the tree root its rule gives (before a single-document subfolder is collapsed).
    pub folder: Option<String>,
    /// Why the tree's rules give it no folder (`fusion-push --tree` refuses, `E0951`).
    pub folder_error: Option<String>,
}

/// The start of the export-wide TREE line in the main script's header (`// DATUM-TREE {json}`,
/// FUSION.md §15): the export's scope, the retired folder, the collapse switch and the names
/// the registry retired.
pub const TREE_MARK: &str = "// DATUM-TREE ";

/// A JSON string literal.
pub fn json(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// The manifest's header line (`// DATUM-DOC {json}` and a newline).
pub fn manifest_line(m: &DocManifest) -> String {
    let mut f = vec![
        format!("\"kind\":{}", json(&m.kind)),
        format!("\"key\":{}", json(&m.key)),
        format!("\"name\":{}", json(&m.name)),
    ];
    if let Some(l) = &m.legacy {
        f.push(format!("\"legacy\":{}", json(l)));
    }
    f.push(format!("\"identity\":{}", json(&m.identity)));
    f.push(format!("\"fp\":{}", json(&m.fp)));
    f.push(format!("\"structure\":{}", json(&m.structure)));
    if let Some([a, b, c]) = m.counts {
        f.push(format!("\"counts\":[{a},{b},{c}]"));
    }
    if let Some(p) = &m.folder {
        f.push(format!("\"folder\":{}", json(p)));
    }
    if let Some(e) = &m.folder_error {
        f.push(format!("\"folder_error\":{}", json(e)));
    }
    format!("{MANIFEST_MARK}{{{}}}\n", f.join(","))
}

/// FNV-1a 64.
fn fnv(h: u64, s: &str) -> u64 {
    s.bytes()
        .fold(h, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3))
}

const FNV0: u64 = 0xcbf2_9ce4_8422_2325;

/// FNV-1a 64 of `s` continued from `h` (`0`: a fresh hash), the group hashes of
/// `stages::with_marks`.
pub(crate) fn chain(h: u64, s: &str) -> u64 {
    fnv(if h == 0 { FNV0 } else { h }, s)
}

/// `text` without its comment lines (the header: the mark, the run order, the manifest) and
/// every `volatile` string (the export identities) taken out.
fn content(text: &str, volatile: &[&str]) -> String {
    let mut out = String::with_capacity(text.len());
    for l in text.lines() {
        if l.trim_start().starts_with("//") {
            continue;
        }
        out.push_str(l);
        out.push('\n');
    }
    for v in volatile.iter().filter(|v| !v.is_empty()) {
        out = out.replace(v, "");
    }
    out
}

/// The content fingerprint of a document's scripts (16 hex digits): every script in run
/// order, comment lines and the `volatile` export identities left out, and the values every
/// parameter is DECLARED with masked ([`mask_declared`]: a part script declares every free
/// parameter of the export, also those it does not read) — the values of the parameters the
/// document reads are `reads` (`name=value` lines, hashed as well).
pub fn fingerprint(texts: &[&str], volatile: &[&str], reads: &[String]) -> String {
    let mut h = FNV0;
    for t in texts {
        h = fnv(h, &scan(&content(t, volatile), false));
        h = fnv(h, "\u{0}");
    }
    for r in reads {
        h = fnv(h, r);
        h = fnv(h, "\n");
    }
    format!("{h:016x}")
}

/// The STRUCTURE fingerprint: the scripts as [`structure_text`] reads them — equal when they
/// differ only in numbers outside strings (placement defaults, datum's measured build, joint
/// frames at the export values) and in the values the parameters are declared with.
pub fn structure(texts: &[&str], volatile: &[&str]) -> String {
    structure_masking(texts, volatile, &[])
}

/// [`structure`] with every string literal whose content is one of `masked` (any quotes)
/// written `#` as well: the joint-origin names and keys ([`site_strings`]).
pub fn structure_masking(texts: &[&str], volatile: &[&str], masked: &[String]) -> String {
    let mut h = FNV0;
    for t in texts {
        h = fnv(
            h,
            &scan_masked(&strip_marks(build_of(&content(t, volatile))), true, masked),
        );
        h = fnv(h, "\u{0}");
    }
    format!("{h:016x}")
}

/// What a script BUILDS: its text from `function run()` on — the helpers above it (the
/// prelude, datum's own code) are no part of a document's structure: a datum upgrade that
/// changes a helper is an update, which checks the part against datum's build and rebuilds it
/// when it does not follow.
fn build_of(text: &str) -> &str {
    ["function run() {", "function run(){"]
        .iter()
        .filter_map(|m| text.find(m))
        .min()
        .map_or(text, |i| &text[i..])
}

/// `code` without its group MARK statements (`TLM(g, 'hash');`, `stages::with_marks`): where
/// the build's groups start is no structure.
fn strip_marks(code: &str) -> String {
    let mut out = String::with_capacity(code.len());
    let mut rest = code;
    while let Some(i) = rest.find("TLM(") {
        let prev = rest[..i].chars().next_back();
        if prev.is_some_and(|c| c.is_alphanumeric() || c == '_' || c == '.' || c == '$') {
            out.push_str(&rest[..i + 4]);
            rest = &rest[i + 4..];
            continue;
        }
        out.push_str(&rest[..i]);
        match rest[i..].find(");") {
            Some(j) => rest = &rest[i + j + 2..],
            None => {
                rest = &rest[i..];
                break;
            }
        }
    }
    out.push_str(rest);
    out
}

/// `code` with every numeric literal outside a string written `#`, and the values and the
/// comment every parameter is declared with masked ([`mask_declared`]). Other strings
/// (expressions, names, frozen data) stay as they are.
pub fn structure_text(code: &str) -> String {
    scan(code, true)
}

/// `code` with the VALUES the parameters are declared with written `#`: of `paramRef(datum,
/// fusion, value, unit, note, expect)` the value and the expected internal value, of
/// `param(…, expect)` (a derived parameter: its third argument is its expression) the
/// expected value.
pub fn mask_declared(code: &str) -> String {
    scan(code, false)
}

fn scan(code: &str, numbers: bool) -> String {
    scan_masked(code, numbers, &[])
}

fn scan_masked(code: &str, numbers: bool, strings: &[String]) -> String {
    let b = code.as_bytes();
    let mut out = String::with_capacity(code.len());
    let mut i = 0;
    // Inside a declaration call: (is paramRef, argument index, nesting depth).
    let mut call: Option<(bool, usize, i32)> = None;
    let ident = |c: u8| c.is_ascii_alphanumeric() || c == b'_' || c == b'$';
    // The values a parameter is declared with; in the STRUCTURE (`numbers`) its comment too:
    // a changed description is an update (the comments set in place), never a rebuild.
    let masked = |call: &Option<(bool, usize, i32)>| match call {
        Some((r, n, 0)) => (*r && *n == 2) || *n == 5 || (numbers && *n == 4),
        _ => false,
    };
    while i < b.len() {
        let c = b[i];
        if c == b'\'' || c == b'"' || c == b'`' {
            let start = i;
            i += 1;
            while i < b.len() && b[i] != c {
                if b[i] == b'\\' {
                    i += 1;
                }
                i += 1;
            }
            i = (i + 1).min(b.len());
            let inner = code.get(start + 1..i.saturating_sub(1)).unwrap_or("");
            if masked(&call) || (i - start >= 2 && strings.iter().any(|m| m == inner)) {
                out.push('#');
            } else {
                out.push_str(&code[start..i]);
            }
            continue;
        }
        let num_start =
            c.is_ascii_digit() || (c == b'.' && i + 1 < b.len() && b[i + 1].is_ascii_digit());
        if num_start && !out.as_bytes().last().copied().is_some_and(ident) {
            let start = i;
            while i < b.len()
                && (b[i].is_ascii_alphanumeric()
                    || b[i] == b'.'
                    || ((b[i] == b'+' || b[i] == b'-') && matches!(b[i - 1], b'e' | b'E')))
            {
                i += 1;
            }
            if numbers || masked(&call) {
                // a sign in front belongs to the value
                if masked(&call) && out.ends_with('-') {
                    out.pop();
                }
                out.push('#');
            } else {
                out.push_str(&code[start..i]);
            }
            continue;
        }
        if ident(c) {
            let start = i;
            while i < b.len() && ident(b[i]) {
                i += 1;
            }
            let word = &code[start..i];
            out.push_str(word);
            if (word == "paramRef" || word == "param") && b.get(i) == Some(&b'(') {
                let prev = code[..start].bytes().next_back();
                if !prev.is_some_and(|p| ident(p) || p == b'.') {
                    out.push('(');
                    i += 1;
                    call = Some((word == "paramRef", 0, 0));
                }
            }
            continue;
        }
        if let Some((_, n, depth)) = call.as_mut() {
            match c {
                b'(' | b'[' | b'{' => *depth += 1,
                b')' | b']' | b'}' if *depth == 0 => call = None,
                b')' | b']' | b'}' => *depth -= 1,
                b',' if *depth == 0 => *n += 1,
                _ => {}
            }
        }
        out.push(c as char);
        i += 1;
    }
    out
}

/// The joint-origin NAMES and KEYS in the scripts of part `c` (every part: `None`, the
/// assembly), as the scripts spell them — what [`structure`] leaves out besides the volatile
/// identities: a change of names alone (a renamed face, the source-named joint origins of
/// FUSION.md §14.4 replacing `datum:<k>`) is an UPDATE that renames the joint origins in place,
/// never a rebuild.
pub fn site_strings(model: &ParamModel, c: Option<ComponentId>) -> Vec<String> {
    let mut out = Vec::new();
    for s in super::documents::joint_sites(model) {
        if c.is_some_and(|c| c.0 != s.component) {
            continue;
        }
        out.extend([s.name, s.key, s.legacy[0].clone(), s.legacy[1].clone()]);
    }
    out.sort();
    out.dedup();
    out
}

/// The free parameters part `c` reads (a feature's or a joint origin's expression, directly
/// or through a derived one) with their Fusion names and internal values: what an updated
/// part document must read from the parameters document.
pub fn part_reads(model: &ParamModel, c: ComponentId) -> Vec<(String, String, f64)> {
    let sites = super::documents::joint_sites(model);
    let rows = super::writer::free_param_rows(model);
    model
        .params
        .iter()
        .filter(|p| !p.structural && matches!(p.role, ParamRole::Free { .. }))
        .filter(|p| super::documents::component_reads(model, &sites, c.0, &p.name))
        .filter_map(|p| {
            let (_, fusion, _, _, expect) = rows.iter().find(|r| r.0 == p.name)?;
            Some((p.name.clone(), fusion.clone(), *expect))
        })
        .collect()
}

/// The UPDATE of part document `name` (component `c`; its document opened by id,
/// [`DOC_ID_MARK`]): its references brought to the latest PARAMETERS document (each parameter
/// it reads must then have its value at `model`'s defaults — `datum: reference not updated`
/// otherwise, the runner tries again), recomputed, checked against datum's build
/// (`checkPart`, 1e-4 mm) and its joint origins against datum's frames (`checkJointOrigins`),
/// stamped with `identity`. It is not saved: the runner stamps and saves it. A `datum check:`
/// failure means the document does not follow by an update — the runner rebuilds it.
pub fn part_update_script(
    model: &ParamModel,
    c: ComponentId,
    name: &str,
    identity: &str,
    marks: &[String],
) -> String {
    use super::writer::js;
    let marks_js: Vec<String> = marks.iter().map(|h| js(h)).collect();
    let row = model
        .components
        .get(c.0)
        .and_then(|k| k.expect.as_ref())
        .map(super::writer::expect_row);
    let sites = super::documents::joint_sites(model);
    let jo = super::documents::site_rows(&sites, c.0, |_, _| {
        ["0".to_string(), "0".to_string(), "0".to_string()]
    });
    let comments: Vec<String> = declared_comments(model)
        .iter()
        .map(|(d, c)| format!("[{}, {}]", js(d), js(c)))
        .collect();
    let reads: Vec<String> = part_reads(model, c)
        .iter()
        .map(|(d, f, e)| format!("[{}, {}, {}]", js(d), js(f), num(*e)))
        .collect();
    let check = match &row {
        Some(r) => format!("  CHECKS.push(checkPart({}, root, {r}));\n", js(name)),
        None => String::new(),
    };
    let jos = if jo.is_empty() {
        String::new()
    } else {
        format!("  checkJointOrigins(root, [{}]);\n", jo.join(", "))
    };
    let body = format!(
        "// [datum name, Fusion name, value (internal units)] — the parameters this part reads\n\
         const READS: any[][] = [{reads}];\n\
         // [datum name, comment] — every parameter the part declares (FUSION.md §3.4)\n\
         const COMMENTS: any[][] = [{comments}];\n\
         function run() {{\n\
         \x20 const app = adsk.core.Application.get();\n\
         \x20 // (an open copy was closed by the runner in a call of its own: closing and opening in one \
         call can hang the engine)\n\
         \x20 const file = app.data.findFileById('{DOC_ID_MARK}');\n\
         \x20 if (!file) throw new Error('no document {DOC_ID_MARK}');\n\
         \x20 const opened = app.documents.open(file, true);\n\
         \x20 if (!opened) throw new Error('cannot open ' + file.name);\n\
         \x20 opened.activate();\n\
         \x20 opened.updateAllReferences();\n\
         \x20 // the update may reload the document: take it (and its design) again\n\
         \x20 const doc = app.activeDocument;\n\
         \x20 DESIGN = doc.products.itemByProductType('DesignProductType') as Design;\n\
         \x20 const root = DESIGN.rootComponent;\n\
         \x20 for (const [dn, fn, e] of READS) {{\n\
         \x20   let p: any = null;\n\
         \x20   for (const cand of [fn, fn + '_', fn + '__']) if (!p) p = DESIGN.userParameters.itemByName(cand);\n\
         \x20   if (!p) throw new Error('datum check: part ' + {n} + ' has no parameter ' + dn);\n\
         \x20   if (Math.abs(p.value - e) > 1e-9 * Math.max(1, Math.abs(e))) throw new Error('datum: \
         reference not updated: ' + {n} + ' reads ' + dn + ' = ' + p.value + ', expected ' + e);\n\
         \x20 }}\n\
         \x20 DESIGN.computeAll();\n\
         \x20 checkHealth();\n\
         \x20 const COMMENTED = setComments(DESIGN, COMMENTS);\n\
         \x20 const CHECKS: any[] = [];\n\
         {check}{jos}\
         \x20 DESIGN.attributes.add('datum', 'export', {id});\n\
         \x20 // the build's group marks now hash THIS export's groups (the same structure)\n\
         \x20 {{ const H = [{marks}]; const a = DESIGN.attributes.itemByName('datum', 'marks'); \
         const m: any[] = a ? JSON.parse(a.value) : []; if (m.length && m.length === H.length) \
         DESIGN.attributes.add('datum', 'marks', JSON.stringify(m.map((x: any) => [x[0], H[x[0]], \
         x[2]]))); else if (a) a.deleteMe(); }}\n\
         \x20 report({{ ok: true, part: {n}, checks: CHECKS, joint_origins: JO_REPORT, comments: COMMENTED }});\n\
         }}\n\nrun();\n",
        marks = marks_js.join(", "),
        reads = reads.join(", "),
        comments = comments.join(", "),
        n = js(name),
        id = js(identity),
    );
    format!(
        "// Generated by datum-param (Fusion 360 target, DOCUMENTS). Do not edit: re-export \
         instead.\n// UPDATE of part `{name}` in its saved document: its parameters follow the \
         parameters document, its geometry and joint origins checked (docs/targets/FUSION.md \
         §14).\n{}{body}",
        super::prelude::prelude_for(&body)
    )
}

/// Where the runner puts the token its SCRATCH build of a part is stamped with (`datum` /
/// `scratch`): the document an EDIT script reads the new values from.
pub const SCRATCH_MARK: &str = "@datum-scratch@";

/// The in-place EDIT (FUSION.md §14.3) as TypeScript: `datumEdit(T, S)` brings part design `T`
/// to the values of design `S` — the same export built fresh in a scratch document — where
/// both timelines (up to datum's `datum Z up` move) have the SAME structure: the same kinds of
/// items, sketches with the same curves, constraints, dimensions and profiles, features with
/// the same dimensions. Then every user parameter's and dimension's expression, every sketch
/// point's position, every circle's radius and every free move's transform of `S` is set in
/// `T` — Fusion carries every face along, as for a parameter change, so a joint made outside
/// on a raw face keeps it. Anything else differs: `datum: not editable: …` (the runner
/// rebuilds the document).
const EDIT_JS: &str = r#"
function datumTimeline(d: any): any[] {
  const tl = d.timeline; let end = -1;
  for (let i = 0; i < tl.count; i++) { const e: any = tl.item(i).entity; if (e && e.objectType === adsk.fusion.MoveFeature.classType() && e.name === 'datum Z up') end = i; }
  const out: any[] = [];
  for (let i = 0; i <= end; i++) out.push(tl.item(i).entity);
  return out;
}
function datumOwner(p: any): number {
  try { let o: any = p.createdBy; if (o && o.parentSketch) o = o.parentSketch; return o && o.timelineObject ? o.timelineObject.index : -1; } catch (e) { return -1; }
}
function datumDims(d: any, n: number): any {
  const by: any = Object.create(null);
  const mps = d.rootComponent.modelParameters;
  for (let i = 0; i < mps.count; i++) {
    const p = mps.item(i), k = datumOwner(p);
    if (k < 0 || k >= n) continue;
    const key = k + '|' + p.role;
    (by[key] = by[key] || []).push(p);
  }
  return by;
}
function datumSketchSig(s: any): string {
  const c = s.sketchCurves;
  return [s.sketchPoints.count, c.sketchLines.count, c.sketchCircles.count, c.sketchArcs.count, c.sketchEllipses.count,
    c.sketchFittedSplines.count, c.sketchFixedSplines.count, s.geometricConstraints.count, s.sketchDimensions.count, s.profiles.count].join(',');
}
function datumEdit(T: any, S: any): any {
  const bad = (why: string) => { throw new Error('datum: not editable: ' + why); };
  const a = datumTimeline(T), b = datumTimeline(S), n = a.length;
  if (n !== b.length) bad('the timeline has ' + n + ' items, the new build ' + b.length);
  const SK = adsk.fusion.Sketch.classType(), MV = adsk.fusion.MoveFeature.classType(), BF = adsk.fusion.BaseFeature.classType();
  for (let i = 0; i < n; i++) {
    const x = a[i], y = b[i];
    if (!x || !y || x.objectType !== y.objectType) bad('timeline item ' + i + ' is of another kind');
    if (x.objectType === SK && datumSketchSig(x) !== datumSketchSig(y)) bad('sketch ' + y.name + ' has other curves');
    if (x.objectType === SK && x.name !== y.name) x.name = y.name;
    let nx = -1, ny = -1;
    try { nx = x.bodies.count; ny = y.bodies.count; } catch (e) { /* no bodies */ }
    if (nx !== ny) bad('timeline item ' + i + ' makes another number of bodies');
  }
  const da = datumDims(T, n), db = datumDims(S, n);
  const ka = Object.keys(da).sort().join(';'), kb = Object.keys(db).sort().join(';');
  if (ka !== kb) bad('other dimensions');
  for (const k of Object.keys(db)) if (da[k].length !== db[k].length) bad('other dimensions');
  const changed: string[] = [];
  for (let i = 0; i < S.userParameters.count; i++) {
    const u = S.userParameters.item(i), t = T.userParameters.itemByName(u.name);
    if (!t) bad('parameter ' + u.name + ' is new');
    if (t.expression !== u.expression) { t.expression = u.expression; changed.push(u.name + ' = ' + u.expression); }
    if (t.comment !== u.comment) t.comment = u.comment;
    const un = u.attributes.itemByName('datum', 'name');
    if (un && !t.attributes.itemByName('datum', 'name')) t.attributes.add('datum', 'name', un.value);
  }
  for (const k of Object.keys(db)) for (let j = 0; j < db[k].length; j++) {
    const t = da[k][j], u = db[k][j];
    if (t.expression !== u.expression) { t.expression = u.expression; changed.push(t.name + ' = ' + u.expression); }
  }
  T.computeAll();
  const off = (p: any, q: any) => { const g = p.geometry, h = q.geometry; return [h.x - g.x, h.y - g.y, h.z - g.z]; };
  const far = (v: number[]) => Math.hypot(v[0], v[1], v[2]) > 1e-8;
  let moved = 0;
  for (let i = 0; i < n; i++) {
    const x = a[i], y = b[i];
    if (x.objectType === SK) {
      for (let k = 0; k < y.sketchPoints.count; k++) {
        const v = off(x.sketchPoints.item(k), y.sketchPoints.item(k));
        if (far(v)) { x.sketchPoints.item(k).move(adsk.core.Vector3D.create(v[0], v[1], v[2])); moved++; }
      }
      for (let k = 0; k < y.sketchCurves.sketchCircles.count; k++) {
        const c = x.sketchCurves.sketchCircles.item(k), r = y.sketchCurves.sketchCircles.item(k).radius;
        if (Math.abs(c.radius - r) > 1e-8) { c.radius = r; moved++; }
      }
    } else if (x.objectType === MV) {
      const ta = x.transform.asArray(), tb = y.transform.asArray();
      if (ta.some((v: number, k: number) => Math.abs(v - tb[k]) > 1e-10)) {
        let ok = false;
        try { ok = x.redefineAsFreeMove(y.transform); } catch (e) { ok = false; }
        if (!ok) { x.timelineObject.rollTo(true); ok = a[i].redefineAsFreeMove(y.transform); T.timeline.moveToEnd(); }
        if (!ok) bad('the move ' + x.name + ' cannot take its new transform');
        changed.push(x.name + ' moved');
      }
    }
  }
  T.computeAll();
  // The bodies named as the new build names them (a later build finds them by name).
  const ba = T.rootComponent.bRepBodies, bb = S.rootComponent.bRepBodies;
  if (ba.count !== bb.count) bad('another number of bodies');
  for (let k = 0; k < bb.count; k++) if (ba.item(k).name !== bb.item(k).name) ba.item(k).name = bb.item(k).name;
  // Everything followed: every sketch point where the new build has it, every frozen body
  // (datum's exact B-rep, no values to set) what the new build has.
  const va = (f: any) => { let v = 0, s = 0; for (let k = 0; k < f.bodies.count; k++) { v += f.bodies.item(k).volume; s += f.bodies.item(k).area; } return [v, s]; };
  for (let i = 0; i < n; i++) {
    const x = a[i], y = b[i];
    if (x.objectType === BF) {
      const p = va(x), q = va(y);
      if (Math.abs(p[0] - q[0]) > 1e-9 * Math.max(1, q[0]) || Math.abs(p[1] - q[1]) > 1e-9 * Math.max(1, q[1])) bad('frozen body ' + y.name + ' changed');
    }
    if (x.objectType !== SK) continue;
    for (let k = 0; k < y.sketchPoints.count; k++)
      if (far(off(x.sketchPoints.item(k), y.sketchPoints.item(k)))) bad('sketch ' + y.name + ' does not follow its new values');
  }
  return { dimensions: changed.slice(0, 40), changed: changed.length, points: moved };
}
"#;

/// The in-place EDIT of part document `name` (component `c`; opened by id, [`DOC_ID_MARK`]):
/// its references brought up to date, its timeline given the values of the scratch build
/// stamped [`SCRATCH_MARK`] ([`EDIT_JS`] — `datum: not editable` when the structure differs),
/// recomputed, checked against datum's build, its joint origins renamed and stamped where the
/// edit carried them to datum's frames and re-pointed where not (the prelude's
/// `checkJointOrigins` / `jointOrigins`, the rows the part script has), stamped with `identity`; not saved. `None` when a joint origin's offset cannot be written.
pub fn part_edit_script(
    model: &ParamModel,
    c: ComponentId,
    name: &str,
    identity: &str,
) -> Option<String> {
    use super::writer::js;
    let row = model
        .components
        .get(c.0)
        .and_then(|k| k.expect.as_ref())
        .map(super::writer::expect_row);
    let rows = super::writer::joint_origin_rows(model, c.0)?;
    let check = match &row {
        Some(r) => format!("  CHECKS.push(checkPart({}, root, {r}));\n", js(name)),
        None => String::new(),
    };
    let jos = if rows.is_empty() {
        String::new()
    } else {
        format!(
            "  // the joint origins an edit carried to datum's frames renamed and stamped; only those\n\
             \x20 // missing or elsewhere re-pointed (each re-point rolls the timeline twice)\n\
             \x20 const JO_MOVED = checkJointOrigins(root, [{}], true);\n\
             \x20 if (JO_MOVED.length) jointOrigins(root, JO_MOVED, true);\n",
            rows.join(", ")
        )
    };
    let body = format!(
        "{EDIT_JS}\nfunction run() {{\n\
         \x20 const app = adsk.core.Application.get();\n\
         \x20 // (an open copy was closed by the runner in a call of its own)\n\
         \x20 const file = app.data.findFileById('{DOC_ID_MARK}');\n\
         \x20 if (!file) throw new Error('no document {DOC_ID_MARK}');\n\
         \x20 const opened = app.documents.open(file, true);\n\
         \x20 if (!opened) throw new Error('cannot open ' + file.name);\n\
         \x20 opened.activate();\n\
         \x20 opened.updateAllReferences();\n\
         \x20 const doc = app.activeDocument;\n\
         \x20 DESIGN = doc.products.itemByProductType('DesignProductType') as Design;\n\
         \x20 const root = DESIGN.rootComponent;\n\
         \x20 {{ const ups = DESIGN.userParameters; for (let i = 0; i < ups.count; i++) {{ const p = \
         ups.item(i); const n = datumName(p); if (n) NAMES[n] = p.name; }} }}\n\
         \x20 let S: any = null;\n\
         \x20 for (let i = 0; i < app.documents.count; i++) {{ const x = app.documents.item(i); const dd: any \
         = x.products.itemByProductType('DesignProductType'); const at = dd ? \
         dd.attributes.itemByName('datum', 'scratch') : null; if (at && at.value === '{SCRATCH_MARK}') S = \
         dd; }}\n\
         \x20 if (!S) throw new Error('datum: not editable: the new build is not open');\n\
         \x20 const EDIT = datumEdit(DESIGN, S);\n\
         \x20 DESIGN.computeAll();\n\
         \x20 const CHECKS: any[] = [];\n\
         {check}{jos}\
         \x20 DESIGN.timeline.moveToEnd();\n\
         \x20 checkHealth();\n\
         \x20 DESIGN.attributes.add('datum', 'export', {id});\n\
         \x20 {{ const a = S.attributes.itemByName('datum', 'marks'); if (a) DESIGN.attributes.add('datum', \
         'marks', a.value); }}\n\
         \x20 report({{ ok: true, part: {n}, edit: EDIT, checks: CHECKS, joint_origins: JO_REPORT }});\n\
         }}\n\nrun();\n",
        n = js(name),
        id = js(identity),
    );
    Some(format!(
        "// Generated by datum-param (Fusion 360 target, DOCUMENTS). Do not edit: re-export \
         instead.\n// EDIT of part `{name}` in its saved document: the values of the new build set \
         in place, so its faces stay what outside joints hold (docs/targets/FUSION.md §14.3).\n{}{body}",
        super::prelude::prelude_for(&body)
    ))
}

/// The UPDATE of the PARAMETERS document (opened by id, [`DOC_ID_MARK`]): every free parameter
/// set to its value (a parameter the document does not have yet is added, a favourite), the
/// document stamped with `identity`; not saved (the runner stamps and saves it). Parameters the
/// export no longer has stay (parts of an outside assembly may read them) and are reported.
/// `None` when the model has no free parameter.
pub fn parameters_update_script(model: &ParamModel, identity: &str) -> Option<String> {
    let rows = super::writer::free_param_rows(model);
    if rows.is_empty() {
        return None;
    }
    let comments = super::describe::param_comments(model);
    let data: Vec<String> = rows
        .iter()
        .map(|(d, f, t, u, e)| {
            use super::writer::js;
            let c = comments.get(d).map_or("", String::as_str);
            format!(
                "[{}, {}, {}, {}, {}, {}]",
                js(d),
                js(f),
                js(t),
                js(u),
                num(*e),
                js(c)
            )
        })
        .collect();
    Some(format!(
        "// Generated by datum-param (Fusion 360 target, DOCUMENTS). Do not edit: re-export \
         instead.\n\
         // UPDATE of the PARAMETERS document: every free parameter at the export's value, with \
         its comment (docs/targets/FUSION.md §14).\n\
         type Design = import('@adsk/fusion').adsk.fusion.Design;\n\
         {nf}\
         // [datum name, Fusion name, value, unit, expected internal value, comment]\n\
         const ROWS: any[][] = [{data}];\n\
         function run() {{\n\
         \x20 const app = adsk.core.Application.get();\n\
         \x20 // (an open copy was closed by the runner in a call of its own: closing and opening in one \
         call can hang the engine)\n\
         \x20 const file = app.data.findFileById('{DOC_ID_MARK}');\n\
         \x20 if (!file) throw new Error('no document {DOC_ID_MARK}');\n\
         \x20 const doc = app.documents.open(file, true);\n\
         \x20 if (!doc) throw new Error('cannot open ' + file.name);\n\
         \x20 doc.activate();\n\
         \x20 const d = doc.products.itemByProductType('DesignProductType') as Design;\n\
         \x20 const out: any[] = [], seen: string[] = [];\n\
         \x20 for (const [datum, fusion, e, unit, expect, note] of ROWS) {{\n\
         \x20   let p: any = null;\n\
         \x20   for (let i = 0; i < d.userParameters.count; i++) {{ const u = d.userParameters.item(i); \
         if (datumName(u) === datum) p = u; }}\n\
         \x20   let changed = false;\n\
         \x20   if (p) {{ if (p.expression !== e) {{ p.expression = e; changed = true; }} if (p.comment !== \
         note) {{ p.comment = note; changed = true; }} }}\n\
         \x20   else {{\n\
         \x20     for (const cand of [fusion, fusion + '_', fusion + '__']) {{\n\
         \x20       if (d.userParameters.itemByName(cand)) continue;\n\
         \x20       try {{ p = d.userParameters.add(cand, adsk.core.ValueInput.createByString(e), unit, \
         note); }}\n\
         \x20       catch (err) {{ if (String(err).indexOf('param name is not valid') < 0) throw err; \
         continue; }}\n\
         \x20       if (p) break;\n\
         \x20     }}\n\
         \x20     if (!p) throw new Error('parameter ' + datum + ': no valid Fusion name');\n\
         \x20     changed = true;\n\
         \x20   }}\n\
         \x20   p.isFavorite = true;\n\
         \x20   if (!p.attributes.itemByName('datum', 'name')) p.attributes.add('datum', 'name', datum);\n\
         \x20   if (Math.abs(p.value - expect) > 1e-9 * Math.max(1, Math.abs(expect))) throw new \
         Error('parameter ' + datum + ' = ' + p.value + ', expected ' + expect);\n\
         \x20   seen.push(datum);\n\
         \x20   if (changed) out.push({{ datum, fusion: p.name, expression: p.expression }});\n\
         \x20 }}\n\
         \x20 const stale: string[] = [];\n\
         \x20 for (let i = 0; i < d.userParameters.count; i++) {{ const u = d.userParameters.item(i); \
         if (seen.indexOf(String(datumName(u))) < 0) stale.push(u.name); }}\n\
         \x20 d.attributes.add('datum', 'parameters', {id});\n\
         \x20 adsk.result = JSON.stringify({{ ok: true, changed: out, stale }});\n\
         }}\n\nrun();\n",
        data = data.join(", "),
        id = super::writer::js(identity),
        nf = super::prelude::DATUM_NAME_FN,
    ))
}

/// `(datum name, comment)` of every parameter a part document DECLARES as a user parameter
/// (every non-structural one the writer has a unit for), in declaration order: what an update
/// sets in place ([`part_update_script`]).
pub fn declared_comments(model: &ParamModel) -> Vec<(String, String)> {
    let comments = super::describe::param_comments(model);
    model
        .params
        .iter()
        .filter(|p| !p.structural && super::expr::param_unit(p.dim).is_some())
        .map(|p| {
            (
                p.name.clone(),
                comments.get(&p.name).cloned().unwrap_or_default(),
            )
        })
        .collect()
}

/// A number as short as it stays exact to 1e-12 relative.
fn num(v: f64) -> String {
    format!("{v}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_structure_text_hides_numbers_and_declared_values_only() {
        let a = "paramRef('hx', 'hx', '20 mm', 'mm', '', 2);rect(s0_0, 0, 0, 60, 30, '', '', '{w}', '30 mm');checkPart('base', root, [1, 17886.9, 5475.3e-2]);";
        let b = "paramRef('hx', 'hx', '25 mm', 'mm', '', 2.5);rect(s0_0, 0, 0, 70, 30, '', '', '{w}', '30 mm');checkPart('base', root, [1, 18000.1, 1.5E+3]);";
        assert_eq!(structure_text(a), structure_text(b));
        assert!(
            structure_text(a).contains("paramRef('hx', 'hx', #, 'mm', #, #)"),
            "{}",
            structure_text(a)
        );
        // A changed COMMENT (the description, FUSION.md §3.4) is no structure — an update —
        // but it is content: the fingerprint keeps it.
        let d = a.replace("'mm', ''", "'mm', 'Dicke der Bretter → base'");
        assert_eq!(structure_text(a), structure_text(&d));
        assert_ne!(mask_declared(a), mask_declared(&d));
        assert_ne!(fingerprint(&[a], &[], &[]), fingerprint(&[&d], &[], &[]));
        // The values parameters are declared with are masked for the content fingerprint too,
        // every other number stays.
        assert_eq!(
            mask_declared("paramRef('hx', 'hx', '20 mm', 'mm', '', -2);param('d', 'd', '{w} / 2', 'mm', '', 3);f(1)"),
            "paramRef('hx', 'hx', #, 'mm', '', #);param('d', 'd', '{w} / 2', 'mm', '', #);f(1)"
        );
        // A constant inside an expression string is structure.
        let c = a.replace("'30 mm'", "'31 mm'");
        assert_ne!(structure_text(a), structure_text(&c));
        // An identifier with digits stays.
        assert!(structure_text(a).contains("s0_0"));
        // A derived parameter's expression (param's third argument) is the value it is
        // declared with too — but a template: it changes only with the structure anyway.
        assert_eq!(
            structure_text("x.param('a', 'b', 'c')"),
            "x.param('a', 'b', 'c')"
        );
    }

    #[test]
    fn fingerprints_ignore_comments_and_the_volatile_identities() {
        let a = "// datum export x 0123\nDESIGN.attributes.add('datum', 'export', 'x (assembly) 1111');\nf(1);\n";
        let b = "// datum export x 4567\n// DATUM-DOC {}\nDESIGN.attributes.add('datum', 'export', 'x (assembly) 2222');\nf(1);\n";
        assert_eq!(
            fingerprint(&[a], &["x (assembly) 1111"], &[]),
            fingerprint(&[b], &["x (assembly) 2222"], &[])
        );
        assert_ne!(fingerprint(&[a], &[], &[]), fingerprint(&[b], &[], &[]));
        assert_ne!(
            fingerprint(&[a], &["x (assembly) 1111"], &[]),
            fingerprint(&[&a.replace("f(1)", "f(2)")], &["x (assembly) 1111"], &[])
        );
        // The values of the parameters the document reads count.
        assert_ne!(
            fingerprint(&[a], &[], &["w=60 mm".into()]),
            fingerprint(&[a], &[], &["w=70 mm".into()])
        );
        assert_eq!(
            structure(&[a], &["x (assembly) 1111"]),
            structure(&[&a.replace("f(1)", "f(2)")], &["x (assembly) 1111"])
        );
    }

    #[test]
    fn the_structure_is_the_build_without_helpers_marks_and_site_names() {
        let build = "function run() {\n  TLM(0, '0123456789abcdef');\n  f(1, 'box_1');\n  jointOrigins(root, [['datum:auflage_3', 1, 'auflage_3', 'brett 3#base', 'datum:7']]);\n}\nrun();\n";
        let a = format!("function P(x) {{ return x; }}\n{build}");
        // Another helper (a datum upgrade), other marks, another site name: the same structure.
        let b = format!(
            "function P(x) {{ return x * 2; }}\nfunction Q() {{}}\n{}",
            build
                .replace("TLM(0, '0123456789abcdef');", "TLM(0,`fedcba9876543210`);")
                .replace("datum:auflage_3", "datum:7")
        );
        let names: Vec<String> = ["datum:auflage_3", "auflage_3", "brett 3#base", "datum:7"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        assert_eq!(
            structure_masking(&[&a], &[], &names),
            structure_masking(&[&b], &[], &names)
        );
        // Without the names masked the rename shows; another build statement always does.
        assert_ne!(structure(&[&a], &[]), structure(&[&b], &[]));
        let c = a.replace("'box_1'", "'box_2'");
        assert_ne!(
            structure_masking(&[&a], &[], &names),
            structure_masking(&[&c], &[], &names)
        );
        assert_eq!(
            strip_marks("a();TLM(3, 'x');b();xTLM(1);"),
            "a();b();xTLM(1);"
        );
    }

    #[test]
    fn an_edit_script_sets_the_new_builds_values_and_repoints_the_joint_origins() {
        let m = crate::targets::fusion::documents::tests::levers();
        let s = part_edit_script(&m, ComponentId(0), "plate", "x (component #0 plate) 1").unwrap();
        for want in [
            "function datumEdit(",
            DOC_ID_MARK,
            SCRATCH_MARK,
            "datumEdit(DESIGN, S)",
            "checkJointOrigins(root, [['datum:achse'",
            "jointOrigins(root, JO_MOVED, true)",
            "'achse', 'lever#base', 'datum:0'",
            "'datum', 'marks'",
        ] {
            assert!(s.contains(want), "{want}: {s}");
        }
        // The update script renames in place and carries this export's group hashes.
        let u = part_update_script(
            &m,
            ComponentId(0),
            "plate",
            "x",
            &["aa".into(), "bb".into()],
        );
        assert!(u.contains("checkJointOrigins(root, [['datum:achse'"), "{u}");
        assert!(u.contains("const H = ['aa', 'bb']"), "{u}");
        // ... and sets every declared parameter's comment (a changed description is an
        // update), finding each by its datum name
        let mut m = m;
        let w = "w".to_string();
        let q = datum_core::units::Quantity::mm(4.0);
        let leaf = m.arena.param(&w, q).unwrap();
        m.params.push(crate::model::Parameter {
            name: w.clone(),
            dim: q.dim,
            default: q,
            role: ParamRole::Free { leaf },
            structural: false,
            range: Default::default(),
            comment: String::new(),
            description: Some("Breite – neu".into()),
            group: None,
            declared_at: None,
        });
        let u = part_update_script(&m, ComponentId(0), "plate", "x", &[]);
        assert!(u.contains(&format!("['{w}', 'Breite – neu")), "{u}");
        assert!(u.contains("setComments(DESIGN, COMMENTS)"), "{u}");
        assert!(
            u.contains("function setComments(") && u.contains("function datumName("),
            "{u}"
        );
        // the edit in place copies the comments of the new build
        let s = part_edit_script(&m, ComponentId(0), "plate", "x (component #0 plate) 1").unwrap();
        assert!(
            s.contains("if (t.comment !== u.comment) t.comment = u.comment;"),
            "{s}"
        );
    }

    #[test]
    fn a_manifest_line_is_one_json_object() {
        let m = DocManifest {
            kind: "part".into(),
            key: "name:lib/m.datum:kopf_t:teil".into(),
            name: "3-BS-A-2001_Kopf".into(),
            legacy: Some("kopf".into()),
            identity: "m.kopf.fusion (component #0 3-BS-A-2001_Kopf) 00".into(),
            fp: "0123456789abcdef".into(),
            structure: "fedcba9876543210".into(),
            counts: None,
            folder: Some("Komponenten/Verschalung".into()),
            folder_error: None,
        };
        let l = manifest_line(&m);
        assert!(l.contains("\"folder\":\"Komponenten/Verschalung\""), "{l}");
        assert!(l.starts_with(MANIFEST_MARK) && l.ends_with("}\n"), "{l}");
        assert!(l.contains("\"legacy\":\"kopf\""), "{l}");
        assert_eq!(json("a\"b\\c"), "\"a\\\"b\\\\c\"");
    }
}
