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
//!   parameter is declared with, taken out ([`structure_text`]): equal while only parameter
//!   VALUES changed — the part's timeline is the one it has, so updating its derived
//!   parameters (and checking it) is enough.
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
}

/// A JSON string literal.
fn json(s: &str) -> String {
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
    format!("{MANIFEST_MARK}{{{}}}\n", f.join(","))
}

/// FNV-1a 64.
fn fnv(h: u64, s: &str) -> u64 {
    s.bytes()
        .fold(h, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3))
}

const FNV0: u64 = 0xcbf2_9ce4_8422_2325;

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
    let mut h = FNV0;
    for t in texts {
        h = fnv(h, &structure_text(&content(t, volatile)));
        h = fnv(h, "\u{0}");
    }
    format!("{h:016x}")
}

/// `code` with every numeric literal outside a string written `#`, and the values every
/// parameter is declared with masked ([`mask_declared`]). Strings (expressions, names, frozen
/// data) stay as they are.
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
    let b = code.as_bytes();
    let mut out = String::with_capacity(code.len());
    let mut i = 0;
    // Inside a declaration call: (is paramRef, argument index, nesting depth).
    let mut call: Option<(bool, usize, i32)> = None;
    let ident = |c: u8| c.is_ascii_alphanumeric() || c == b'_' || c == b'$';
    let masked = |call: &Option<(bool, usize, i32)>| match call {
        Some((r, n, 0)) => (*r && *n == 2) || *n == 5,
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
            if masked(&call) {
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
) -> String {
    use super::writer::js;
    let row = model
        .components
        .get(c.0)
        .and_then(|k| k.expect.as_ref())
        .map(super::writer::expect_row);
    let sites = super::documents::joint_sites(model);
    let jo = super::documents::site_rows(&sites, c.0, |_, _| {
        ["0".to_string(), "0".to_string(), "0".to_string()]
    });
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
         \x20 const CHECKS: any[] = [];\n\
         {check}{jos}\
         \x20 DESIGN.attributes.add('datum', 'export', {id});\n\
         \x20 report({{ ok: true, part: {n}, checks: CHECKS, joint_origins: JO_REPORT }});\n\
         }}\n\nrun();\n",
        reads = reads.join(", "),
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
    let data: Vec<String> = rows
        .iter()
        .map(|(d, f, t, u, e)| {
            use super::writer::js;
            format!("[{}, {}, {}, {}, {}]", js(d), js(f), js(t), js(u), num(*e))
        })
        .collect();
    Some(format!(
        "// Generated by datum-param (Fusion 360 target, DOCUMENTS). Do not edit: re-export \
         instead.\n\
         // UPDATE of the PARAMETERS document: every free parameter at the export's value \
         (docs/targets/FUSION.md §14).\n\
         type Design = import('@adsk/fusion').adsk.fusion.Design;\n\
         // [datum name, Fusion name, value, unit, expected internal value]\n\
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
         \x20 for (const [datum, fusion, e, unit, expect] of ROWS) {{\n\
         \x20   let p: any = null;\n\
         \x20   for (let i = 0; i < d.userParameters.count; i++) {{ const u = d.userParameters.item(i); \
         if (u.comment === 'datum: ' + datum) p = u; }}\n\
         \x20   let changed = false;\n\
         \x20   if (p) {{ if (p.expression !== e) {{ p.expression = e; changed = true; }} }}\n\
         \x20   else {{\n\
         \x20     for (const cand of [fusion, fusion + '_', fusion + '__']) {{\n\
         \x20       if (d.userParameters.itemByName(cand)) continue;\n\
         \x20       try {{ p = d.userParameters.add(cand, adsk.core.ValueInput.createByString(e), unit, \
         'datum: ' + datum); }}\n\
         \x20       catch (err) {{ if (String(err).indexOf('param name is not valid') < 0) throw err; \
         continue; }}\n\
         \x20       if (p) break;\n\
         \x20     }}\n\
         \x20     if (!p) throw new Error('parameter ' + datum + ': no valid Fusion name');\n\
         \x20     changed = true;\n\
         \x20   }}\n\
         \x20   p.isFavorite = true;\n\
         \x20   if (Math.abs(p.value - expect) > 1e-9 * Math.max(1, Math.abs(expect))) throw new \
         Error('parameter ' + datum + ' = ' + p.value + ', expected ' + expect);\n\
         \x20   seen.push('datum: ' + datum);\n\
         \x20   if (changed) out.push({{ datum, fusion: p.name, expression: p.expression }});\n\
         \x20 }}\n\
         \x20 const stale: string[] = [];\n\
         \x20 for (let i = 0; i < d.userParameters.count; i++) {{ const u = d.userParameters.item(i); \
         if (seen.indexOf(u.comment) < 0) stale.push(u.name); }}\n\
         \x20 d.attributes.add('datum', 'parameters', {id});\n\
         \x20 adsk.result = JSON.stringify({{ ok: true, changed: out, stale }});\n\
         }}\n\nrun();\n",
        data = data.join(", "),
        id = super::writer::js(identity),
    ))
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
            structure_text(a).contains("paramRef('hx', 'hx', #, 'mm', '', #)"),
            "{}",
            structure_text(a)
        );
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
        };
        let l = manifest_line(&m);
        assert!(l.starts_with(MANIFEST_MARK) && l.ends_with("}\n"), "{l}");
        assert!(l.contains("\"legacy\":\"kopf\""), "{l}");
        assert_eq!(json("a\"b\\c"), "\"a\\\"b\\\\c\"");
    }
}
