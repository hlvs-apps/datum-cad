//! FROZEN bodies for Fusion: an exact B-rep description ([`BrepDesc`], from
//! `GeometryBackend::describe_brep`) as TypeScript that rebuilds the very same solid with
//! `BRepBodyDefinition` inside a base feature — the recipe `docs/targets/FUSION.md` §7
//! proves (Fusion cannot import a file on its current engine; no file, no network).
//!
//! The output is a deterministic function of the description and the name:
//!
//! - [`RUNTIME`] — the shared interpreter `datumFrozenBody(root, name, data)`, emitted ONCE
//!   per script before any frozen body;
//! - [`frozen_body_ts`] — one body: `function datumFrozen_<name>(root) { return
//!   datumFrozenBody(root, "<name>", [ … ]); }`, the body's data as one flat numeric array
//!   (layout below), lengths in cm;
//! - [`frozen_body_script`] — a standalone script (runtime + body + a `run()` that opens a
//!   document, builds the body and reports its measurements in `adsk.result`): the
//!   acceptance probe.
//!
//! ## What changes on the way to Fusion
//!
//! Fusion computes its own parameter-space curves and needs neither seams nor degenerate
//! edges: a seam (an edge one face uses twice) is dropped and its loop split there, a
//! degenerate edge (a pole, an apex) is dropped, pcurves are not emitted. A circular edge
//! becomes a `Circle3D` / `Arc3D`; an ellipse, hyperbola or parabola its exact rational
//! quadratic NURBS (a different parameter, same curve); a B-spline a `NurbsCurve3D` (its
//! knots sent distinct with their multiplicities, expanded to Fusion's flat vector in the
//! script); a line runs between its two vertices. Planes take the face's outward normal; a
//! cylinder, cone, sphere
//! or torus its axis, with `isParamReversed` set when the face points towards its axis /
//! centre; a NURBS surface is emitted as described, `isParamReversed` = the face's
//! `reversed`.
//!
//! ## Data layout (`datumFrozenBody`'s `d`)
//!
//! ```text
//! [nv, nv x (x, y, z),
//!  ne, ne x edge, nlump, nlump x lump]
//! edge:  v0, v1, kind, …   1 line (from v0 to v1) | 2 circle (c(3), n(3), r)
//!                          | 3 arc (c(3), n(3), ref(3), r, a0, a1)
//!                          | 4 nurbs (degree, n, rational, poles(3n), weights(n)?, k,
//!                            knots(k), mults(k))
//! lump:  nshell, nshell x (nface, nface x face)
//! face:  paramReversed, kind, …, nloop, nloop x (nco, nco x (edge, opposed))
//!                          1 plane (o(3), n(3)) | 2 cylinder (o(3), axis(3), r)
//!                          | 3 cone (o(3), axis(3), r, halfAngle) | 4 sphere (o(3), r)
//!                          | 5 torus (o(3), axis(3), R, r)
//!                          | 6 nurbs (du, dv, nu, nv, propsU, propsV, rational,
//!                            poles(3 nu nv), weights?, ku, knotsU(ku), multsU(ku),
//!                            kv, knotsV(kv), multsV(kv))
//! ```

use std::fmt::Write as _;

use datum_core::geom::{BSplineCurve3, BrepCurve, BrepDesc, BrepFrame, BrepSurface};

/// Fusion's `NurbsSurfaceProperties` flags (`OpenNurbsSurface = 1`, `RationalNurbsSurface =
/// 8`).
const NURBS_OPEN: u32 = 0x01;
const NURBS_RATIONAL: u32 = 0x08;

/// Why a description cannot become a Fusion frozen body. `code` is the diagnostic code
/// (`E0511`, `docs/ERRORS.md`), `message` names the face / edge and the kind.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FrozenBodyError {
    /// The diagnostic code.
    pub code: &'static str,
    /// What cannot be written, and why.
    pub message: String,
}

impl std::fmt::Display for FrozenBodyError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "[{}] {}", self.code, self.message)
    }
}

impl std::error::Error for FrozenBodyError {}

fn error(message: impl Into<String>) -> FrozenBodyError {
    FrozenBodyError {
        code: "E0511",
        message: message.into(),
    }
}

/// The shared interpreter every frozen body calls (emit once per script, before the
/// bodies). It decodes the flat data (module docs), builds the `BRepBodyDefinition`, adds
/// the body to a new base feature named `frozen_<name>` and returns the body RE-READ from
/// the feature (the one `bRepBodies.add` returns is stale after `finishEdit`, FUSION.md §2).
pub const RUNTIME: &str = r#"type DatumFrozenComponent = import('@adsk/fusion').adsk.fusion.Component;
type DatumFrozenBRepBody = import('@adsk/fusion').adsk.fusion.BRepBody;
type DatumFrozenVertexDef = import('@adsk/fusion').adsk.fusion.BRepVertexDefinition;
type DatumFrozenEdgeDef = import('@adsk/fusion').adsk.fusion.BRepEdgeDefinition;

// datum frozen body: build the exact B-rep `d` (cm / rad, layout in datum-param
// src/targets/fusion/brep.rs) as body `name` in a new base feature `frozen_<name>`.
function datumFrozenBody(root: DatumFrozenComponent, name: string, d: number[]): DatumFrozenBRepBody {
  let i = 0;
  const fail = (what: string) => new Error('frozen body ' + name + ': ' + what);
  const num = (): number => d[i++];
  const pt = () => adsk.core.Point3D.create(d[i++], d[i++], d[i++]);
  const vec = () => adsk.core.Vector3D.create(d[i++], d[i++], d[i++]);
  const reals = (n: number): number[] => { const r = d.slice(i, i + n); i += n; return r; };
  const pts = (n: number) => { const r = []; for (let k = 0; k < n; k++) r.push(pt()); return r; };
  // distinct knots + multiplicities -> Fusion's flat knot vector
  const knots = (): number[] => {
    const k = num(), base = i, r: number[] = [];
    i += 2 * k;
    for (let j = 0; j < k; j++) for (let m = 0; m < d[base + k + j]; m++) r.push(d[base + j]);
    return r;
  };
  const def = adsk.fusion.BRepBodyDefinition.create();
  const verts: DatumFrozenVertexDef[] = [];
  const at: any[] = [];
  const nv = num();
  for (let k = 0; k < nv; k++) {
    at.push(pt());
    const v = def.createVertexDefinition(at[k]);
    if (!v) throw fail('vertex ' + k);
    verts.push(v);
  }
  const edges: DatumFrozenEdgeDef[] = [];
  const ne = num();
  for (let k = 0; k < ne; k++) {
    const i0 = num(), i1 = num(), kind = num();
    let c: any = null;
    if (kind === 1) {
      c = adsk.core.Line3D.create(at[i0], at[i1]);
    } else if (kind === 2) {
      const o = pt(), n = vec();
      c = adsk.core.Circle3D.createByCenter(o, n, num());
    } else if (kind === 3) {
      const o = pt(), n = vec(), ref = vec();
      const r = num(), a0 = num(), a1 = num();
      c = adsk.core.Arc3D.createByCenter(o, n, ref, r, a0, a1);
    } else if (kind === 4) {
      const deg = num(), n = num(), rat = num();
      const p = pts(n);
      const w = rat ? reals(n) : [];
      const kn = knots();
      c = rat ? adsk.core.NurbsCurve3D.createRational(p, deg, kn, w, false)
              : adsk.core.NurbsCurve3D.createNonRational(p, deg, kn, false);
    }
    if (!c) throw fail('edge ' + k + ' (kind ' + kind + '): no curve');
    const e = def.createEdgeDefinitionByCurve(verts[i0], verts[i1], c);
    if (!e) throw fail('edge ' + k + ' (kind ' + kind + '): no edge');
    edges.push(e);
  }
  let face = 0;
  const nl = num();
  for (let l = 0; l < nl; l++) {
    const lump = def.lumpDefinitions.add();
    const ns = num();
    for (let s = 0; s < ns; s++) {
      const shell = lump.shellDefinitions.add();
      const nf = num();
      for (let f = 0; f < nf; f++, face++) {
        const rev = num() !== 0, kind = num();
        let srf: any = null;
        if (kind === 1) {
          srf = adsk.core.Plane.create(pt(), vec());
        } else if (kind === 2) {
          const o = pt(), ax = vec();
          srf = adsk.core.Cylinder.create(o, ax, num());
        } else if (kind === 3) {
          const o = pt(), ax = vec();
          const r = num();
          srf = adsk.core.Cone.create(o, ax, r, num());
        } else if (kind === 4) {
          const o = pt();
          srf = adsk.core.Sphere.create(o, num());
        } else if (kind === 5) {
          const o = pt(), ax = vec();
          const big = num();
          srf = adsk.core.Torus.create(o, ax, big, num());
        } else if (kind === 6) {
          const du = num(), dv = num(), nu = num(), nvv = num(), pu = num(), pv = num(), rat = num();
          const p = pts(nu * nvv);
          const w = rat ? reals(nu * nvv) : [];
          const ku = knots();
          const kv = knots();
          srf = adsk.core.NurbsSurface.create(du, dv, nu, nvv, p, ku, kv, w, pu as any, pv as any);
        }
        if (!srf) throw fail('face ' + face + ' (kind ' + kind + '): no surface');
        const fd = shell.faceDefinitions.add(srf, rev);
        if (!fd) throw fail('face ' + face + ' (kind ' + kind + '): no face');
        const nlo = num();
        for (let lo = 0; lo < nlo; lo++) {
          const ld = fd.loopDefinitions.add();
          const nc = num();
          for (let c = 0; c < nc; c++) {
            const e = edges[num()];
            ld.bRepCoEdgeDefinitions.add(e, num() !== 0);
          }
        }
      }
    }
  }
  if (i !== d.length) throw fail('data length ' + d.length + ', read ' + i);
  def.doFullHealing = true;
  const body = def.createBody();
  if (!body) throw fail('createBody failed: ' + def.outcomeInfo.join('; '));
  const bf = root.features.baseFeatures.add();
  if (!bf) throw fail('no base feature');
  bf.name = 'frozen_' + name;
  bf.startEdit();
  const added = root.bRepBodies.add(body, bf);
  if (!added) throw fail('bRepBodies.add failed');
  added.name = name;
  bf.finishEdit();
  for (let k = 0; k < bf.bodies.count; k++) {
    if (bf.bodies.item(k).name === name) return bf.bodies.item(k);
  }
  throw fail('the body is not in its base feature');
}
"#;

/// The TypeScript for one frozen body: `function datumFrozen_<ident>(root:
/// DatumFrozenComponent): DatumFrozenBRepBody`, calling [`RUNTIME`]'s `datumFrozenBody`
/// with the body's data. `<ident>` is `name` with every character outside `[A-Za-z0-9_]`
/// replaced by `_`; the body and its base feature carry `name` itself.
pub fn frozen_body_ts(desc: &BrepDesc, name: &str) -> Result<String, FrozenBodyError> {
    let data = checked_data(desc, name)?;
    let mut out = header(desc, name);
    let _ = writeln!(out, "  return datumFrozenBody(root, {}, [", js_string(name));
    for chunk in data.chunks(16) {
        let line: Vec<String> = chunk.iter().map(|&v| num(v)).collect();
        let _ = writeln!(out, "    {},", line.join(", "));
    }
    out.push_str("  ]);\n}\n");
    Ok(out)
}

/// A standalone acceptance script: [`RUNTIME`], the body ([`frozen_body_ts`]) and a `run()`
/// that opens a new parametric design, builds the body and reports, in `adsk.result`, its
/// solidity, volume (mm³), area (mm²), centroid and box (mm), face / edge counts, the
/// timeline's health and the build time inside Fusion (ms).
pub fn frozen_body_script(desc: &BrepDesc, name: &str) -> Result<String, FrozenBodyError> {
    let body = frozen_body_ts(desc, name)?;
    Ok(script(&body, name, true))
}

/// The body as SEVERAL scripts, each part's data at most about `max_bytes` (the last also
/// carries the fixed [`RUNTIME`]), for a transport that limits the size of one call. Run
/// them in order in one session: the first opens a new parametric design; every one but the
/// last stores a slice of the body's data, as text, in that design's attributes (group
/// `datum_frozen`, names `<name>#<k>` — design attributes persist across script calls);
/// the last reads them back (removing them), builds the body in the active design and
/// reports like [`frozen_body_script`]. A body that fits is one script.
pub fn frozen_body_chunks(
    desc: &BrepDesc,
    name: &str,
    max_bytes: usize,
) -> Result<Vec<String>, FrozenBodyError> {
    let slices = data_slices(checked_data(desc, name)?, max_bytes);
    let n = slices.len();
    let quoted = js_string(name);
    let mut out = Vec::with_capacity(n);
    for (k, slice) in slices[..n - 1].iter().enumerate() {
        let mut s = String::new();
        let _ = writeln!(
            s,
            "// Generated by datum (datum-param targets::fusion::brep): frozen body {quoted}, \
             data part {} of {n}.",
            k + 1
        );
        s.push_str("type DatumFrozenDesign = import('@adsk/fusion').adsk.fusion.Design;\n");
        s.push_str("function run() {\n  const app = adsk.core.Application.get();\n");
        if k == 0 {
            s.push_str("  app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);\n");
        }
        s.push_str("  const design = app.activeProduct as DatumFrozenDesign;\n");
        if k == 0 {
            s.push_str("  design.designType = adsk.fusion.DesignTypes.ParametricDesignType;\n");
        }
        let _ = writeln!(
            s,
            "  design.attributes.add('datum_frozen', {}, `\n{slice}`);",
            js_string(&format!("{name}#{k}"))
        );
        let _ = writeln!(
            s,
            "  adsk.result = JSON.stringify({{ frozen: {quoted}, part: {}, of: {n} }});\n}}\n\nrun();",
            k + 1
        );
        out.push(s);
    }
    let mut body = header(desc, name);
    if n == 1 {
        let _ = writeln!(
            body,
            "  return datumFrozenBody(root, {quoted}, [{}]);\n}}",
            slices[0]
        );
    } else {
        body.push_str("  const design = root.parentDesign;\n  const parts: string[] = [];\n");
        let _ = writeln!(body, "  for (let k = 0; k < {}; k++) {{", n - 1);
        let _ = writeln!(
            body,
            "    const a = design.attributes.itemByName('datum_frozen', {quoted} + '#' + k);"
        );
        let _ = writeln!(
            body,
            "    if (!a) throw new Error('frozen body ' + {quoted} + ': data part ' + (k + 1) + \
             ' is missing (run the parts in order)');"
        );
        body.push_str("    parts.push(a.value);\n    a.deleteMe();\n  }\n");
        let _ = writeln!(body, "  parts.push(`\n{}`);", slices[n - 1]);
        let _ = writeln!(
            body,
            "  return datumFrozenBody(root, {quoted}, parts.join(',').split(',').map(Number));\n}}"
        );
    }
    out.push(script(&body, name, n == 1));
    Ok(out)
}

/// The body's data as slices of at most about `max_bytes` of text each: 16 numbers per line,
/// lines joined by ",\n" — read back by `split(',').map(Number)` (which skips the
/// whitespace), so a slice is a template literal a reader can follow.
fn data_slices(data: Vec<f64>, max_bytes: usize) -> Vec<String> {
    let mut slices: Vec<Vec<String>> = vec![Vec::new()];
    let mut bytes = 0;
    for v in data {
        let t = num(v);
        let last = slices.last_mut().expect("one slice");
        if !last.is_empty() && bytes + 2 + t.len() > max_bytes.max(64) {
            bytes = t.len();
            slices.push(vec![t]);
        } else {
            bytes += 2 + t.len();
            last.push(t);
        }
    }
    slices
        .iter()
        .map(|s| {
            s.chunks(16)
                .map(|l| l.join(", "))
                .collect::<Vec<_>>()
                .join(",\n")
        })
        .collect()
}

/// One body as a READER of stored data, for a parametric script too large for one call:
/// `function datumFrozen_<ident>(root)` (the same signature as [`frozen_body_ts`]) that reads
/// the body's data back from the active design's attributes (group `datum_frozen`, names
/// `<name>#0`, `<name>#1`, …; removing them) and builds the body with [`RUNTIME`]'s
/// `datumFrozenBody`. Returns the function and the data slices (each at most about
/// `max_bytes` of text) that [`frozen_data_scripts`] stores first.
pub fn frozen_body_reader(
    desc: &BrepDesc,
    name: &str,
    max_bytes: usize,
) -> Result<(String, Vec<String>), FrozenBodyError> {
    let slices = data_slices(checked_data(desc, name)?, max_bytes);
    let quoted = js_string(name);
    let mut body = header(desc, name);
    body.push_str("  const design = root.parentDesign;\n  const parts: string[] = [];\n");
    let _ = writeln!(body, "  for (let k = 0; k < {}; k++) {{", slices.len());
    let _ = writeln!(
        body,
        "    const a = design.attributes.itemByName('datum_frozen', {quoted} + '#' + k);"
    );
    let _ = writeln!(
        body,
        "    if (!a) throw new Error('frozen body ' + {quoted} + ': data part ' + (k + 1) + \
         ' is missing (run the data scripts first, in order, in this document)');"
    );
    body.push_str("    parts.push(a.value);\n    a.deleteMe();\n  }\n");
    let _ = writeln!(
        body,
        "  return datumFrozenBody(root, {quoted}, parts.join(',').split(',').map(Number));\n}}"
    );
    Ok((body, slices))
}

/// The DATA scripts of [`frozen_body_reader`] bodies (`(name, slices)`, in order): every
/// slice stored as a design attribute (`datum_frozen`, `<name>#<k>`), packed into scripts of
/// at most about `max_bytes` each (one slice per script at least). The FIRST opens a new
/// parametric design — the one the parametric script then builds in. Run them in order, in
/// one session, before that script. Script `k` of `n` also stores its MARK (`datum_data`,
/// `part <k>` = `<identity> <k>/<n>`, written with its slices): the parametric script
/// checks every mark (`checkData`) before it builds, so data an older export stored under
/// the same body names is never read.
pub fn frozen_data_scripts(
    bodies: &[(String, Vec<String>)],
    max_bytes: usize,
    identity: &str,
) -> Vec<String> {
    let mut stores: Vec<Vec<String>> = vec![Vec::new()];
    let mut bytes = 0;
    for (name, slices) in bodies {
        for (k, slice) in slices.iter().enumerate() {
            let line = format!(
                "  design.attributes.add('datum_frozen', {}, `\n{slice}`);\n",
                js_string(&format!("{name}#{k}"))
            );
            let last = stores.last_mut().expect("one script");
            if !last.is_empty() && bytes + line.len() > max_bytes {
                bytes = line.len();
                stores.push(vec![line]);
            } else {
                bytes += line.len();
                last.push(line);
            }
        }
    }
    let n = stores.len();
    stores
        .iter()
        .enumerate()
        .map(|(k, lines)| {
            let mut s = String::new();
            let _ = writeln!(
                s,
                "// Generated by datum (datum-param targets::fusion::brep): frozen-body data, \
                 part {} of {n}. Run every part in order, then the parametric script, in one \
                 session.",
                k + 1
            );
            s.push_str("type DatumFrozenDesign = import('@adsk/fusion').adsk.fusion.Design;\n");
            s.push_str("function run() {\n  const app = adsk.core.Application.get();\n");
            if k == 0 {
                s.push_str(
                    "  app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);\n",
                );
            }
            s.push_str("  const design = app.activeProduct as DatumFrozenDesign;\n");
            if k == 0 {
                s.push_str(
                    "  design.designType = adsk.fusion.DesignTypes.ParametricDesignType;\n",
                );
            }
            for l in lines {
                s.push_str(l);
            }
            let _ = writeln!(
                s,
                "  design.attributes.add('datum_data', {}, {});",
                js_string(&format!("part {}", k + 1)),
                js_string(&format!("{identity} {}/{n}", k + 1))
            );
            let _ = writeln!(
                s,
                "  adsk.result = JSON.stringify({{ data: {}, of: {n}, stored: {} }});\n}}\n\nrun();",
                k + 1,
                lines.len()
            );
            s
        })
        .collect()
}

/// The description's data after the checks every writer entry point makes.
fn checked_data(desc: &BrepDesc, name: &str) -> Result<Vec<f64>, FrozenBodyError> {
    if name.is_empty() {
        return Err(error("a frozen body needs a name"));
    }
    desc.validate().map_err(|m| {
        error(format!(
            "frozen body {name:?}: an invalid B-rep description: {m}"
        ))
    })?;
    body_data(desc).map_err(|m| error(format!("frozen body {name:?}: {m}")))
}

/// The comment and signature line of a body's function.
fn header(desc: &BrepDesc, name: &str) -> String {
    let mut out = String::new();
    let _ = writeln!(
        out,
        "// datum frozen body {}: {} faces, {} edges, {} vertices (exact B-rep, describe_brep)",
        js_string(name),
        desc.faces.len(),
        desc.edges.len(),
        desc.vertices.len()
    );
    let _ = writeln!(
        out,
        "function datumFrozen_{}(root: DatumFrozenComponent): DatumFrozenBRepBody {{",
        ident(name)
    );
    out
}

/// A script around one body function: the runtime, the body, and a `run()` that builds it
/// in a new parametric design (`open`) or in the active one, and reports its measurements.
fn script(body: &str, name: &str, open: bool) -> String {
    let mut out = String::new();
    out.push_str("// Generated by datum (datum-param targets::fusion::brep): one frozen body.\n");
    out.push_str("type DatumFrozenDesign = import('@adsk/fusion').adsk.fusion.Design;\n");
    out.push_str(RUNTIME);
    out.push('\n');
    out.push_str(body);
    let open = if open {
        "  app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);\n"
    } else {
        ""
    };
    let _ = write!(
        out,
        r#"
function run() {{
  const t0 = Date.now();
  const app = adsk.core.Application.get();
{open}  const design = app.activeProduct as DatumFrozenDesign;
  design.designType = adsk.fusion.DesignTypes.ParametricDesignType;
  const body = datumFrozen_{ident}(design.rootComponent);
  const t1 = Date.now();
  const pp = body.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy);
  const bb = body.boundingBox;
  const mm = (v: number) => v * 10;
  const health: string[] = [];
  for (let k = 0; k < design.timeline.count; k++) {{
    const it = design.timeline.item(k);
    if (it.healthState !== adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState)
      health.push(it.name + ': ' + it.errorOrWarningMessage);
  }}
  adsk.result = JSON.stringify({{
    name: body.name, solid: body.isSolid, faces: body.faces.count, edges: body.edges.count,
    volume_mm3: pp.volume * 1000, area_mm2: pp.area * 100,
    centroid_mm: [mm(pp.centerOfMass.x), mm(pp.centerOfMass.y), mm(pp.centerOfMass.z)],
    box_mm: [mm(bb.minPoint.x), mm(bb.minPoint.y), mm(bb.minPoint.z), mm(bb.maxPoint.x), mm(bb.maxPoint.y), mm(bb.maxPoint.z)],
    health: health, ms: {{ build: t1 - t0, measure: Date.now() - t1 }}
  }});
}}

run();
"#,
        ident = ident(name)
    );
    out
}

/// `name` as a TypeScript identifier fragment.
fn ident(name: &str) -> String {
    name.chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect()
}

/// `s` as a double-quoted TypeScript string literal.
fn js_string(s: &str) -> String {
    js_quoted(s, '"')
}

/// `s` as a TypeScript string literal in `quote`s: the quote and `\\` escaped, every
/// control character and the JavaScript line terminators U+2028 / U+2029 as `\\uXXXX` (a
/// raw one would end the line, in a string or a comment).
pub(crate) fn js_quoted(s: &str, quote: char) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push(quote);
    for c in s.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            c if c == quote => {
                out.push('\\');
                out.push(c);
            }
            c if (c as u32) < 0x20 || c == '\u{2028}' || c == '\u{2029}' => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push(quote);
    out
}

/// A number in the shortest form that reads back to the same `f64` (`-0` as `0`).
fn num(v: f64) -> String {
    if v == 0.0 {
        return "0".into();
    }
    let s = format!("{v:?}");
    match s.strip_suffix(".0") {
        Some(t) => t.to_owned(),
        None => s,
    }
}

/// mm → Fusion's internal cm.
fn cm(v: f64) -> f64 {
    v / 10.0
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// The flat data of a body (module docs) — or what cannot be written.
fn body_data(desc: &BrepDesc) -> Result<Vec<f64>, String> {
    // The loops Fusion gets: seams and degenerate edges dropped (module docs).
    let mut faces: Vec<Vec<Vec<(usize, bool)>>> = Vec::with_capacity(desc.faces.len());
    for (fi, f) in desc.faces.iter().enumerate() {
        let mut loops = Vec::new();
        for (li, l) in f.loops.iter().enumerate() {
            loops.extend(
                seamless_loops(desc, fi, &l.coedges)
                    .map_err(|m| format!("face {fi} loop {li}: {m}"))?,
            );
        }
        faces.push(loops);
    }
    // The edges and vertices those loops use, in order of first use.
    let mut edge_ix: Vec<Option<usize>> = vec![None; desc.edges.len()];
    let mut edges: Vec<usize> = Vec::new();
    let mut vert_ix: Vec<Option<usize>> = vec![None; desc.vertices.len()];
    let mut verts: Vec<usize> = Vec::new();
    for loops in &faces {
        for &(e, _) in loops.iter().flatten() {
            if edge_ix[e].is_none() {
                edge_ix[e] = Some(edges.len());
                edges.push(e);
                for v in [desc.edges[e].start, desc.edges[e].end] {
                    if vert_ix[v].is_none() {
                        vert_ix[v] = Some(verts.len());
                        verts.push(v);
                    }
                }
            }
        }
    }
    let mut d = vec![verts.len() as f64];
    for &v in &verts {
        d.extend(desc.vertices[v].point.map(cm));
    }
    d.push(edges.len() as f64);
    for &e in &edges {
        let edge = &desc.edges[e];
        d.push(vert_ix[edge.start].unwrap_or(0) as f64);
        d.push(vert_ix[edge.end].unwrap_or(0) as f64);
        let curve = edge
            .curve
            .as_ref()
            .ok_or("a degenerate edge is in a loop")?;
        edge_data(&mut d, curve, edge.range).map_err(|m| format!("edge {e}: {m}"))?;
    }
    // Lumps: each solid (its shells, outer first), each free shell, the loose faces.
    let mut lumps: Vec<Vec<&[usize]>> = desc
        .solids
        .iter()
        .map(|s| {
            s.shells
                .iter()
                .map(|&k| desc.shells[k].faces.as_slice())
                .collect()
        })
        .collect();
    for k in desc.free_shells() {
        lumps.push(vec![desc.shells[k].faces.as_slice()]);
    }
    if !desc.loose_faces.is_empty() {
        lumps.push(vec![desc.loose_faces.as_slice()]);
    }
    d.push(lumps.len() as f64);
    for lump in &lumps {
        d.push(lump.len() as f64);
        for shell in lump {
            d.push(shell.len() as f64);
            for &fi in shell.iter() {
                let f = &desc.faces[fi];
                face_data(&mut d, &f.surface, f.reversed)
                    .map_err(|m| format!("face {fi} ({}): {m}", f.surface.kind()))?;
                d.push(faces[fi].len() as f64);
                for lp in &faces[fi] {
                    d.push(lp.len() as f64);
                    for &(e, r) in lp {
                        d.push(edge_ix[e].unwrap_or(0) as f64);
                        d.push(f64::from(u8::from(r)));
                    }
                }
            }
        }
    }
    Ok(d)
}

/// The loops left of one loop of face `fi` once its seams and degenerate edges are
/// dropped: the runs of coedges between seam coedges, re-joined where a run ends at the
/// vertex another one starts at (a boundary that crosses the seam line — a slot through a
/// full cylinder — is one loop in a seamless kernel). Each result is a closed chain.
fn seamless_loops(
    desc: &BrepDesc,
    fi: usize,
    coedges: &[datum_core::geom::BrepCoedge],
) -> Result<Vec<Vec<(usize, bool)>>, String> {
    let ends = |&(e, r): &(usize, bool)| {
        let e = &desc.edges[e];
        if r {
            (e.end, e.start)
        } else {
            (e.start, e.end)
        }
    };
    let n = coedges.len();
    let seam = |k: usize| desc.is_seam(fi, coedges[k].edge);
    let first = (0..n).find(|&k| seam(k)).map_or(0, |k| k + 1);
    let mut runs: Vec<Vec<(usize, bool)>> = Vec::new();
    let mut run: Vec<(usize, bool)> = Vec::new();
    for step in 0..n {
        let k = (first + step) % n;
        let c = &coedges[k];
        if seam(k) {
            if !run.is_empty() {
                runs.push(std::mem::take(&mut run));
            }
        } else if desc.edges[c.edge].curve.is_some() {
            run.push((c.edge, c.reversed));
        }
    }
    if !run.is_empty() {
        runs.push(run);
    }
    let mut out = Vec::new();
    let mut open: std::collections::VecDeque<Vec<(usize, bool)>> = runs.into();
    while let Some(mut lp) = open.pop_front() {
        while ends(&lp[0]).0 != ends(&lp[lp.len() - 1]).1 {
            let tail = ends(&lp[lp.len() - 1]).1;
            let next = open
                .iter()
                .position(|r| ends(&r[0]).0 == tail)
                .ok_or_else(|| {
                    format!(
                        "dropping its seams leaves an open chain ending at vertex {tail} that \
                         no other part of the loop continues"
                    )
                })?;
            let more = open.remove(next).unwrap_or_default();
            lp.extend(more);
        }
        out.push(lp);
    }
    Ok(out)
}

fn point_on(frame: &BrepFrame, a: f64, b: f64) -> [f64; 3] {
    add(frame.origin, add(scale(frame.x, a), scale(frame.y, b)))
}

/// One edge's `kind, …` (module docs).
fn edge_data(d: &mut Vec<f64>, curve: &BrepCurve, [t0, t1]: [f64; 2]) -> Result<(), String> {
    use std::f64::consts::{FRAC_PI_2, TAU};
    match curve {
        // A line edge runs between its vertices.
        BrepCurve::Line { .. } => d.push(1.0),
        BrepCurve::Circle { frame, radius } => {
            if t1 - t0 >= TAU - 1e-9 {
                d.push(2.0);
                d.extend(frame.origin.map(cm));
                d.extend(frame.z);
                d.push(cm(*radius));
            } else {
                let a0 = t0.rem_euclid(TAU);
                d.push(3.0);
                d.extend(frame.origin.map(cm));
                d.extend(frame.z);
                d.extend(frame.x);
                d.push(cm(*radius));
                d.push(a0);
                d.push(a0 + (t1 - t0));
            }
        }
        BrepCurve::Ellipse {
            frame,
            major_radius: a,
            minor_radius: b,
        } => {
            let k = ((t1 - t0) / FRAC_PI_2).ceil().max(1.0) as usize;
            let seg = |ta: f64, tb: f64| {
                let (tm, h) = ((ta + tb) / 2.0, (tb - ta) / 2.0);
                let w = h.cos();
                (point_on(frame, a * tm.cos() / w, b * tm.sin() / w), w)
            };
            conic(
                d,
                t0,
                t1,
                k,
                |t| point_on(frame, a * t.cos(), b * t.sin()),
                seg,
            );
        }
        BrepCurve::Hyperbola {
            frame,
            major_radius: a,
            minor_radius: b,
        } => {
            let k = (t1 - t0).ceil().max(1.0) as usize;
            let seg = |ta: f64, tb: f64| {
                let (tm, h) = ((ta + tb) / 2.0, (tb - ta) / 2.0);
                let w = h.cosh();
                (point_on(frame, a * tm.cosh() / w, b * tm.sinh() / w), w)
            };
            conic(
                d,
                t0,
                t1,
                k,
                |t| point_on(frame, a * t.cosh(), b * t.sinh()),
                seg,
            );
        }
        BrepCurve::Parabola { frame, focal } => {
            let f = *focal;
            let at = |t: f64| point_on(frame, t * t / (4.0 * f), t);
            // A quadratic polynomial: the middle pole is where the end tangents meet.
            let seg = |ta: f64, tb: f64| {
                let h = (tb - ta) / 2.0;
                (
                    add(
                        at(ta),
                        add(scale(frame.x, h * ta / (2.0 * f)), scale(frame.y, h)),
                    ),
                    1.0,
                )
            };
            conic(d, t0, t1, 1, at, seg);
        }
        BrepCurve::BSpline(b) => nurbs_curve(d, b)?,
    }
    Ok(())
}

/// A conic arc over `[t0, t1]` as `k` rational quadratic segments: `at(t)` the point,
/// `seg(ta, tb)` the middle pole and its weight. Weights all 1 → a non-rational curve.
fn conic(
    d: &mut Vec<f64>,
    t0: f64,
    t1: f64,
    k: usize,
    at: impl Fn(f64) -> [f64; 3],
    seg: impl Fn(f64, f64) -> ([f64; 3], f64),
) {
    let mut poles = vec![at(t0)];
    let mut weights = vec![1.0];
    let mut knots = vec![t0];
    let mut mults = vec![3];
    for s in 0..k {
        let ta = t0 + (t1 - t0) * s as f64 / k as f64;
        let tb = if s + 1 == k {
            t1
        } else {
            t0 + (t1 - t0) * (s + 1) as f64 / k as f64
        };
        let (mid, w) = seg(ta, tb);
        poles.push(mid);
        weights.push(w);
        poles.push(at(tb));
        weights.push(1.0);
        knots.push(tb);
        mults.push(if s + 1 == k { 3 } else { 2 });
    }
    let rational = weights.iter().any(|&w| w != 1.0);
    d.extend([4.0, 2.0, poles.len() as f64, f64::from(u8::from(rational))]);
    for p in &poles {
        d.extend(p.map(cm));
    }
    if rational {
        d.extend(&weights);
    }
    put_knots(d, &knots, &mults);
}

/// `k, knots(k), mults(k)` — the runtime expands them to Fusion's flat knot vector.
fn put_knots(d: &mut Vec<f64>, knots: &[f64], mults: &[u32]) {
    d.push(knots.len() as f64);
    d.extend(knots);
    d.extend(mults.iter().map(|&m| m as f64));
}

fn nurbs_curve(d: &mut Vec<f64>, b: &BSplineCurve3) -> Result<(), String> {
    if b.periodic {
        return Err(
            "a periodic B-spline edge (describe_brep segments edge curves, so this \
                    description did not come from it)"
                .into(),
        );
    }
    d.extend([
        4.0,
        b.degree as f64,
        b.poles.len() as f64,
        f64::from(u8::from(b.weights.is_some())),
    ]);
    for p in &b.poles {
        d.extend(p.map(cm));
    }
    if let Some(w) = &b.weights {
        d.extend(w);
    }
    put_knots(d, &b.knots, &b.mults);
    Ok(())
}

/// One face's `paramReversed, kind, …` (module docs).
fn face_data(d: &mut Vec<f64>, s: &BrepSurface, reversed: bool) -> Result<(), String> {
    // An analytic face points AWAY from its axis / centre when its use agrees with the
    // natural normal of a right-handed frame (or opposes a left-handed one's); Fusion's
    // cylinder / cone / sphere / torus natural normal points away.
    let away = |f: &BrepFrame| reversed != f.right_handed();
    match s {
        BrepSurface::Plane { frame } => {
            let natural = cross(frame.x, frame.y);
            d.push(0.0);
            d.push(1.0);
            d.extend(frame.origin.map(cm));
            d.extend(if reversed {
                scale(natural, -1.0)
            } else {
                natural
            });
        }
        BrepSurface::Cylinder { frame, radius } => {
            d.push(f64::from(u8::from(!away(frame))));
            d.push(2.0);
            d.extend(frame.origin.map(cm));
            d.extend(frame.z);
            d.push(cm(*radius));
        }
        BrepSurface::Cone {
            frame,
            radius,
            semi_angle,
        } => {
            // Fusion's axis points the way the cone widens, the half-angle positive.
            d.push(f64::from(u8::from(!away(frame))));
            d.push(3.0);
            d.extend(frame.origin.map(cm));
            d.extend(if *semi_angle < 0.0 {
                scale(frame.z, -1.0)
            } else {
                frame.z
            });
            d.push(cm(*radius));
            d.push(semi_angle.abs());
        }
        BrepSurface::Sphere { frame, radius } => {
            d.push(f64::from(u8::from(!away(frame))));
            d.push(4.0);
            d.extend(frame.origin.map(cm));
            d.push(cm(*radius));
        }
        BrepSurface::Torus {
            frame,
            major_radius,
            minor_radius,
        } => {
            d.push(f64::from(u8::from(!away(frame))));
            d.push(5.0);
            d.extend(frame.origin.map(cm));
            d.extend(frame.z);
            d.push(cm(*major_radius));
            d.push(cm(*minor_radius));
        }
        BrepSurface::BSpline(b) => {
            if b.u_periodic || b.v_periodic {
                return Err(
                    "a periodic B-spline surface (the Fusion writer emits clamped \
                            NURBS only)"
                        .into(),
                );
            }
            let props = NURBS_OPEN
                | if b.weights.is_some() {
                    NURBS_RATIONAL
                } else {
                    0
                };
            d.push(f64::from(u8::from(reversed)));
            d.push(6.0);
            d.extend([
                b.u_degree as f64,
                b.v_degree as f64,
                b.nu as f64,
                b.nv as f64,
                props as f64,
                props as f64,
                f64::from(u8::from(b.weights.is_some())),
            ]);
            for p in &b.poles {
                d.extend(p.map(cm));
            }
            if let Some(w) = &b.weights {
                d.extend(w);
            }
            put_knots(d, &b.u_knots, &b.u_mults);
            put_knots(d, &b.v_knots, &b.v_mults);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests;
