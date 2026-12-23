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
//! [nt, nt x (r00, r01, r02, tx, r10, …, tz),
//!  nv, nv x (x, y, z),
//!  ne, ne x edge, nlump, nlump x lump]
//! edge:  v0, v1, kind, …   1 line (from v0 to v1) | 2 circle (c(3), n(3), r)
//!                          | 3 arc (c(3), n(3), ref(3), r, a0, a1)
//!                          | 4 nurbs (degree, n, rational, poles(3n), weights(n)?, k,
//!                            knots(k), mults(k))
//!                          | 5 copy (edge, t): edge's curve moved by motion t
//! lump:  nshell, nshell x (nface, nface x face)
//! face:  paramReversed, kind, …, nloop, nloop x (nco, nco x (edge, opposed))
//!                          1 plane (o(3), n(3)) | 2 cylinder (o(3), axis(3), r)
//!                          | 3 cone (o(3), axis(3), r, halfAngle) | 4 sphere (o(3), r)
//!                          | 5 torus (o(3), axis(3), R, r)
//!                          | 6 nurbs (du, dv, nu, nv, propsU, propsV, rational,
//!                            poles(3 nu nv), weights?, ku, knotsU(ku), multsU(ku),
//!                            kv, knotsV(kv), multsV(kv))
//!                          | 7 copy (face, t): face's surface (faces numbered in data
//!                            order) moved by motion t
//! ```
//!
//! COPIES keep the data small: a NURBS curve or surface that is an earlier one moved
//! rigidly (a thread's turns: the same helical faces again and again, turned and raised)
//! is that one's index and the motion (the motions listed once, at the start), found when
//! every pole lands within 1e-9 mm and the weights, multiplicities and normalized knots
//! agree; a straight degree-1 NURBS edge is a line.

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

// datum packed data (datum-param brep.rs `pack`): `<tokens>|<base64>`, whitespace ignored;
// an empty token is the next little-endian float64 of the base64 blob, any other token the
// number it spells.
function datumUnpack(s: string): number[] {
  s = s.replace(/\s+/g, '');
  const bar = s.indexOf('|');
  const bin = atob(s.slice(bar + 1));
  const u = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) u[i] = bin.charCodeAt(i);
  const f = new Float64Array(u.buffer);
  let k = 0;
  return s.slice(0, bar).split(',').map((t) => (t === '' ? f[k++] : Number(t)));
}

// The STAMP of a frozen body's exact geometry: FNV-1a 64 over the float64 bytes of its data `d`
// and of the motion `m` it is built at (datum-param brep.rs `frozen_stamp` computes the same).
function datumFrozenStamp(d: number[], m?: number[]): string {
  const b = new Uint8Array(new Float64Array((m ? d.concat(m) : d).map((v) => v + 0)).buffer);
  let hi = 0xcbf29ce4, lo = 0x84222325;
  for (let i = 0; i < b.length; i++) {
    const x = (lo ^ b[i]) >>> 0, p = x * 435;
    hi = (hi * 435 + Math.floor(p / 4294967296) + x * 256) % 4294967296;
    lo = p % 4294967296;
  }
  const h = (v: number) => ('0000000' + v.toString(16)).slice(-8);
  return 'f1:' + h(hi) + h(lo);
}

// datum frozen body: build the exact B-rep `d` (cm / rad, layout in datum-param
// src/targets/fusion/brep.rs) as body `name` in a new base feature `frozen_<name>`.
// `m` (optional, 12 numbers, row-major [r | t], t in mm): the rigid motion the body is
// built at (every point and direction of the data turned and moved as it is read).
function datumFrozenBody(root: DatumFrozenComponent, name: string, d: number[], m?: number[]): DatumFrozenBRepBody {
  let i = 0;
  const fail = (what: string) => new Error('frozen body ' + name + ': ' + what);
  const num = (): number => d[i++];
  const xyz = (w: number): number[] => {
    const x = d[i++], y = d[i++], z = d[i++];
    return m ? [0, 4, 8].map((r) => m[r] * x + m[r + 1] * y + m[r + 2] * z + w * m[r + 3] / 10) : [x, y, z];
  };
  const pt = () => { const q = xyz(1); return adsk.core.Point3D.create(q[0], q[1], q[2]); };
  const vec = () => { const q = xyz(0); return adsk.core.Vector3D.create(q[0], q[1], q[2]); };
  const reals = (n: number): number[] => { const r = d.slice(i, i + n); i += n; return r; };
  const pts = (n: number) => { const r = []; for (let k = 0; k < n; k++) r.push(pt()); return r; };
  // The rigid motions a COPIED curve / surface is its original moved by ([r | t], cm), seen
  // in the frame the body is built at (m T m⁻¹).
  const mul = (a: number[], b: number[]): number[] => {
    const o: number[] = [];
    for (let r = 0; r < 12; r += 4) {
      for (let c = 0; c < 3; c++) o.push(a[r] * b[c] + a[r + 1] * b[4 + c] + a[r + 2] * b[8 + c]);
      o.push(a[r] * b[3] + a[r + 1] * b[7] + a[r + 2] * b[11] + a[r + 3]);
    }
    return o;
  };
  const inv = (a: number[]): number[] => [0, 1, 2].flatMap((c) => [a[c], a[4 + c], a[8 + c], -(a[c] * a[3] + a[4 + c] * a[7] + a[8 + c] * a[11])]);
  const mc = m ? [m[0], m[1], m[2], m[3] / 10, m[4], m[5], m[6], m[7] / 10, m[8], m[9], m[10], m[11] / 10] : null;
  const T: any[] = [];
  const nt = num();
  for (let k = 0; k < nt; k++) {
    let a = reals(12);
    if (mc) a = mul(mul(mc, a), inv(mc));
    const x = adsk.core.Matrix3D.create();
    x.setWithArray(a.concat([0, 0, 0, 1]));
    T.push(x);
  }
  const copied = (g: any, what: string) => { const c = g ? g.copy() : null; if (!c || !c.transformBy(T[num()])) throw fail(what + ': no copy'); return c; };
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
  const curves: any[] = [];
  const ne = num();
  for (let k = 0; k < ne; k++) {
    const i0 = num(), i1 = num(), kind = num();
    let c: any = null;
    if (kind === 5) {
      c = copied(curves[num()], 'edge ' + k);
    } else if (kind === 1) {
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
    curves.push(c);
    const e = def.createEdgeDefinitionByCurve(verts[i0], verts[i1], c);
    if (!e) throw fail('edge ' + k + ' (kind ' + kind + '): no edge');
    edges.push(e);
  }
  let face = 0;
  const faceGeom: any[] = [];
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
        if (kind === 7) {
          srf = copied(faceGeom[num()], 'face ' + face);
        } else if (kind === 1) {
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
        faceGeom.push(srf);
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
  // what an update and an edit in place compare it by (FUSION.md 14.3)
  bf.attributes.add('datum', 'frozen', datumFrozenStamp(d, m));
  for (let k = 0; k < bf.bodies.count; k++) {
    if (bf.bodies.item(k).name === name) return bf.bodies.item(k);
  }
  throw fail('the body is not in its base feature');
}
"#;

/// The reader of a DOCUMENTS export's frozen-data LIBRARY ([`library_scripts`]): the
/// packed data stored under `key` in the open library document `lib` (found by its
/// `datum` / `library` attribute), unpacked. Emitted after [`RUNTIME`] in library mode.
pub const LIB_RUNTIME: &str = r#"// The frozen data `key` of the open datum library document `lib` (its LIBRARY scripts ran
// first in this session, docs/targets/FUSION.md §13).
function datumLib(lib: string, key: string): number[] {
  const docs = adsk.core.Application.get().documents;
  for (let i = 0; i < docs.count; i++) {
    const p: any = docs.item(i).products.itemByProductType('DesignProductType');
    const a = p ? p.attributes.itemByName('datum', 'library') : null;
    if (!a || a.value !== lib) continue;
    const n = p.attributes.itemByName('datum_lib', key + '#n');
    if (!n) throw new Error('frozen data ' + key + ' is not in the datum library document (run its LIBRARY scripts first)');
    const parts: string[] = [];
    for (let k = 0; k < Number(n.value); k++) {
      const s = p.attributes.itemByName('datum_lib', key + '#' + k);
      if (!s) throw new Error('frozen data ' + key + ': library part ' + k + ' is missing');
      parts.push(s.value);
    }
    return datumUnpack(parts.join(''));
  }
  throw new Error('no datum library document ' + lib + ' is open: run its LIBRARY scripts first, in this session');
}
"#;

/// The TypeScript for one frozen body: `function datumFrozen_<ident>(root:
/// DatumFrozenComponent): DatumFrozenBRepBody`, calling [`RUNTIME`]'s `datumFrozenBody`
/// with the body's data. `<ident>` is `name` with every character outside `[A-Za-z0-9_]`
/// replaced by `_`; the body and its base feature carry `name` itself.
pub fn frozen_body_ts(desc: &BrepDesc, name: &str) -> Result<String, FrozenBodyError> {
    let packed = pack(&checked_data(desc, name)?);
    let mut out = header(desc, name);
    let _ = writeln!(
        out,
        "  return datumFrozenBody(root, {}, datumUnpack(`\n{}`));\n}}",
        js_string(name),
        wrap(&packed)
    );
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
    let slices = data_slices(&pack(&checked_data(desc, name)?), max_bytes);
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
            "  return datumFrozenBody(root, {quoted}, datumUnpack(`\n{}`));\n}}",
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
            "  return datumFrozenBody(root, {quoted}, datumUnpack(parts.join('')));\n}}"
        );
    }
    out.push(script(&body, name, n == 1));
    Ok(out)
}

/// Packed data ([`pack`]) as slices of at most about `max_bytes` of text each, every slice
/// in lines of [`wrap`] — joined back (`join('')`, whitespace ignored) by the reader.
fn data_slices(packed: &str, max_bytes: usize) -> Vec<String> {
    let step = max_bytes.max(32) * 100 / 103;
    let mut out = Vec::new();
    let mut rest = packed;
    while !rest.is_empty() {
        let (a, b) = rest.split_at(step.min(rest.len()));
        out.push(wrap(a));
        rest = b;
    }
    if out.is_empty() {
        out.push(String::new());
    }
    out
}

/// The frozen data as PACKED text (read by [`RUNTIME`]'s `datumUnpack`): the numbers as
/// comma-separated tokens, then `|` and a base64 blob — a number whose shortest decimal
/// form is at most 10 characters is that token, every other one an EMPTY token and its
/// little-endian float64 in the blob (16–19 digits of text become 10.7 characters). Exact:
/// both forms read back to the same `f64`.
pub fn pack(data: &[f64]) -> String {
    let mut toks = String::with_capacity(data.len() * 4);
    let mut blob: Vec<u8> = Vec::new();
    for (i, &v) in data.iter().enumerate() {
        if i > 0 {
            toks.push(',');
        }
        let t = num(v);
        if t.len() <= 10 {
            toks.push_str(&t);
        } else {
            blob.extend_from_slice(&v.to_le_bytes());
        }
    }
    toks.push('|');
    toks.push_str(&base64(&blob));
    toks
}

/// The key of packed data: `d` and its FNV-1a 64-bit hash in hex (equal data, equal key).
pub fn data_key(packed: &str) -> String {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in packed.bytes() {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    format!("d{h:016x}")
}

/// The recipe of a frozen body's STAMP ([`frozen_stamp`]). A change of [`RUNTIME`] that builds
/// other geometry from the same data needs a new one, here and in its `datumFrozenStamp`.
pub const FROZEN_RECIPE: &str = "f1:";

/// The STAMP of the exact geometry of a frozen body ([`FROZEN_RECIPE`] and 16 hex digits):
/// FNV-1a 64 over the bytes of every number of its `data` and of the motion `at` it is built at
/// (`datumFrozenBody`'s `d` and `m`), so equal only for the same body at the same place. The
/// script stamps what it built (`datum` / `frozen` on the base feature); an update, an edit in
/// place (FUSION.md §14.3) and a parameter check (§13.6) compare it: volume, area and box do not
/// tell a hole moved inside a plate.
pub fn frozen_stamp(data: &[f64], at: Option<&[f64]>) -> String {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for v in data.iter().chain(at.unwrap_or(&[])) {
        // (-0 is written 0)
        for b in (v + 0.0).to_le_bytes() {
            h = (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
        }
    }
    format!("{FROZEN_RECIPE}{h:016x}")
}

/// Standard base64 (RFC 4648, with padding).
fn base64(bytes: &[u8]) -> String {
    const A: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for c in bytes.chunks(3) {
        let n = (u32::from(c[0]) << 16)
            | (u32::from(*c.get(1).unwrap_or(&0)) << 8)
            | u32::from(*c.get(2).unwrap_or(&0));
        out.push(A[(n >> 18) as usize & 63] as char);
        out.push(A[(n >> 12) as usize & 63] as char);
        out.push(if c.len() > 1 {
            A[(n >> 6) as usize & 63] as char
        } else {
            '='
        });
        out.push(if c.len() > 2 {
            A[n as usize & 63] as char
        } else {
            '='
        });
    }
    out
}

/// Text in lines of at most 120 characters, each indented two spaces (a template literal a
/// script's line-based tools leave alone; `datumUnpack` drops the whitespace).
fn wrap(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + s.len() / 40);
    for (k, c) in s.as_bytes().chunks(120).enumerate() {
        if k > 0 {
            out.push('\n');
        }
        out.push_str("  ");
        out.push_str(std::str::from_utf8(c).unwrap_or(""));
    }
    out
}

/// The frozen data of `desc` as a body named `name` writes it (the checks every writer entry
/// point makes), PACKED ([`pack`]).
pub fn packed_data(desc: &BrepDesc, name: &str) -> Result<String, FrozenBodyError> {
    Ok(pack(&checked_data(desc, name)?))
}

/// `function D_<key>(): number[]` returning the packed data inline.
pub fn data_fn_inline(key: &str, packed: &str) -> String {
    format!(
        "function D_{key}(): number[] {{ return datumUnpack(`\n{}`); }}\n",
        wrap(packed)
    )
}

/// `function D_<key>(): number[]` reading the packed data back from the active design's
/// attributes (group `datum_frozen`, names `<key>#0`, `<key>#1`, …, kept for another body
/// of the same data), and the slices ([`frozen_data_scripts`] stores them first).
pub fn data_fn_reader(key: &str, packed: &str, max_bytes: usize) -> (String, Vec<String>) {
    let slices = data_slices(packed, max_bytes);
    let f = format!(
        "function D_{key}(): number[] {{\n  const design = DESIGN, parts: string[] = [];\n  for (let k = 0; k < {n}; k++) {{\n    const a = design.attributes.itemByName('datum_frozen', '{key}#' + k);\n    if (!a) throw new Error('frozen data {key}: part ' + (k + 1) + ' is missing (run the data scripts first, in order, in this document)');\n    parts.push(a.value);\n  }}\n  return datumUnpack(parts.join(''));\n}}\n",
        n = slices.len()
    );
    (f, slices)
}

/// `function D_<key>(): number[]` reading the data from the open library document `lib`
/// ([`LIB_RUNTIME`]'s `datumLib`).
pub fn data_fn_library(key: &str, lib: &str) -> String {
    format!(
        "function D_{key}(): number[] {{ return datumLib({}, '{key}'); }}\n",
        js_string(lib)
    )
}

/// One body's function `datumFrozen_<ident>(root)`: [`RUNTIME`]'s `datumFrozenBody` over the
/// data `D_<key>()`.
pub fn body_fn(desc: &BrepDesc, name: &str, key: &str) -> String {
    let mut out = header(desc, name).replace(
        "(root: DatumFrozenComponent)",
        "(root: DatumFrozenComponent, m?: number[])",
    );
    let _ = writeln!(
        out,
        "  return datumFrozenBody(root, {}, D_{key}(), m);\n}}",
        js_string(name)
    );
    out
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
    let slices = data_slices(&pack(&checked_data(desc, name)?), max_bytes);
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
        "  return datumFrozenBody(root, {quoted}, datumUnpack(parts.join('')));\n}}"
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

/// The LIBRARY scripts of a documents export: every distinct frozen data `(key, packed)`
/// stored ONCE per session as attributes (`datum_lib`, `<key>#<k>` slices and `<key>#n` their
/// count) of a library document that stays open while the parts are built — each part's
/// `D_<key>()` reads it from there ([`LIB_RUNTIME`]). Scripts of at most about `max_bytes`;
/// the first opens the document and marks it (`datum` / `library` = `lib`), every later one
/// checks that the active document is it. Run them in order, first, in the session.
pub fn library_scripts(bodies: &[(String, String)], max_bytes: usize, lib: &str) -> Vec<String> {
    let mut stores: Vec<Vec<String>> = vec![Vec::new()];
    let mut bytes = 0;
    for (key, packed) in bodies {
        let slices = data_slices(packed, max_bytes);
        let n = slices.len();
        for (k, slice) in slices.iter().enumerate() {
            let mut line =
                format!("  design.attributes.add('datum_lib', '{key}#{k}', `\n{slice}`);\n");
            if k + 1 == n {
                line.push_str(&format!(
                    "  design.attributes.add('datum_lib', '{key}#n', '{n}');\n"
                ));
            }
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
    let lib_q = js_string(lib);
    stores
        .iter()
        .enumerate()
        .map(|(k, lines)| {
            let mut s = String::new();
            let _ = writeln!(
                s,
                "// Generated by datum (datum-param targets::fusion::brep): the frozen-data LIBRARY, \
                 part {} of {n}. Run every part in order, FIRST in the session: the part scripts \
                 read it from this open document.",
                k + 1
            );
            s.push_str("type DatumLibDesign = import('@adsk/fusion').adsk.fusion.Design;\n");
            s.push_str("function run() {\n  const app = adsk.core.Application.get();\n");
            if k == 0 {
                s.push_str("  app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);\n");
                s.push_str("  const design = app.activeProduct as DatumLibDesign;\n");
                let _ = writeln!(s, "  design.attributes.add('datum', 'library', {lib_q});");
            } else {
                s.push_str("  const design = app.activeProduct as DatumLibDesign;\n");
                let _ = writeln!(
                    s,
                    "  const mark = design.attributes.itemByName('datum', 'library');\n  if (!mark || mark.value !== {lib_q}) throw new Error('library part {} needs the library document active (run the LIBRARY scripts in order)');",
                    k + 1
                );
            }
            for l in lines {
                s.push_str(l);
            }
            let _ = writeln!(
                s,
                "  adsk.result = JSON.stringify({{ library: {}, of: {n}, stored: {} }});\n}}\n\nrun();",
                k + 1,
                lines.len()
            );
            s
        })
        .collect()
}

/// The description's data after the checks every writer entry point makes.
pub(super) fn checked_data(desc: &BrepDesc, name: &str) -> Result<Vec<f64>, FrozenBodyError> {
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
    let mut copies = Copies::default();
    let mut d = vec![verts.len() as f64];
    for &v in &verts {
        d.extend(desc.vertices[v].point.map(cm));
    }
    d.push(edges.len() as f64);
    for (k, &e) in edges.iter().enumerate() {
        let edge = &desc.edges[e];
        d.push(vert_ix[edge.start].unwrap_or(0) as f64);
        d.push(vert_ix[edge.end].unwrap_or(0) as f64);
        let curve = edge
            .curve
            .as_ref()
            .ok_or("a degenerate edge is in a loop")?;
        let mut rec = Vec::new();
        edge_data(&mut rec, curve, edge.range).map_err(|m| format!("edge {e}: {m}"))?;
        let ends = [
            desc.vertices[edge.start].point.map(cm),
            desc.vertices[edge.end].point.map(cm),
        ];
        d.extend(copies.edge(k, rec, ends));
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
                let mut rec = Vec::new();
                face_data(&mut rec, &f.surface, f.reversed)
                    .map_err(|m| format!("face {fi} ({}): {m}", f.surface.kind()))?;
                d.extend(copies.face(rec));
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
    let mut out = vec![copies.motions.len() as f64];
    for m in &copies.motions {
        out.extend(m);
    }
    out.extend(d);
    Ok(out)
}

/// How close (cm) a pole must land to count a curve / surface as a moved copy: 1e-9 mm.
const COPY_TOL: f64 = 1e-10;

/// Originals by shape signature: per signature, the written `(index, poles)`.
type Originals = Vec<(Vec<u64>, Vec<(usize, Vec<[f64; 3]>)>)>;

/// The COPY detection of [`body_data`] (module docs): the NURBS curves and surfaces written
/// so far by their shape signature, and the motions of the copies.
#[derive(Default)]
struct Copies {
    /// Per signature: the written originals `(index, poles)`.
    curves: Originals,
    surfaces: Originals,
    /// The faces written so far (copies included: a copy's index counts like any face).
    faces: usize,
    /// The motions `[r | t]` (cm), each once.
    motions: Vec<[f64; 12]>,
}

impl Copies {
    /// Edge `k`'s record (`kind, …`), or a line / a copy of an earlier curve.
    fn edge(&mut self, k: usize, rec: Vec<f64>, ends: [[f64; 3]; 2]) -> Vec<f64> {
        let Some((sig, poles)) = nurbs_parts(&rec, 0, 1) else {
            return rec;
        };
        // A straight two-pole degree-1 curve between the edge's own vertices is a line.
        if rec[1] == 1.0 && poles.len() == 2 && rec[3] == 0.0 {
            let on = |a: [f64; 3], b: [f64; 3]| dist(a, b) <= COPY_TOL;
            if (on(poles[0], ends[0]) && on(poles[1], ends[1]))
                || (on(poles[0], ends[1]) && on(poles[1], ends[0]))
            {
                return vec![1.0];
            }
        }
        match find_copy(&mut self.curves, sig, poles, k, &mut self.motions) {
            Some((orig, t)) => vec![5.0, orig as f64, t as f64],
            None => rec,
        }
    }

    /// A face's record (`reversed, kind, …` up to its loops), or a copy of an earlier one.
    fn face(&mut self, rec: Vec<f64>) -> Vec<f64> {
        let k = self.faces;
        self.faces += 1;
        let Some((sig, poles)) = nurbs_parts(&rec, 1, 2) else {
            return rec;
        };
        match find_copy(&mut self.surfaces, sig, poles, k, &mut self.motions) {
            Some((orig, t)) => vec![rec[0], 7.0, orig as f64, t as f64],
            None => rec,
        }
    }
}

/// A NURBS record's shape signature (everything but the poles, knots normalized to [0, 1]
/// and rounded to 1e-12) and its poles; `None` for any other kind. `at`: where the kind
/// sits in the record; `dims`: 1 for a curve, 2 for a surface.
fn nurbs_parts(rec: &[f64], at: usize, dims: usize) -> Option<(Vec<u64>, Vec<[f64; 3]>)> {
    let want = if dims == 1 { 4.0 } else { 6.0 };
    if rec.get(at) != Some(&want) {
        return None;
    }
    let head = if dims == 1 { 3 } else { 7 };
    let h = rec.get(at + 1..at + 1 + head)?;
    let n = if dims == 1 {
        h[1] as usize
    } else {
        h[2] as usize * h[3] as usize
    };
    let rational = h[head - 1] != 0.0;
    let mut i = at + 1 + head;
    let poles: Vec<[f64; 3]> = rec
        .get(i..i + 3 * n)?
        .chunks(3)
        .map(|c| [c[0], c[1], c[2]])
        .collect();
    i += 3 * n;
    let mut sig: Vec<u64> = vec![dims as u64];
    sig.extend(h.iter().map(|v| v.to_bits()));
    if rational {
        sig.extend(rec.get(i..i + n)?.iter().map(|v| v.to_bits()));
        i += n;
    }
    for _ in 0..dims {
        let k = *rec.get(i)? as usize;
        let knots = rec.get(i + 1..i + 1 + k)?;
        let mults = rec.get(i + 1 + k..i + 1 + 2 * k)?;
        let (a, b) = (knots[0], knots[k - 1]);
        sig.push(k as u64);
        sig.extend(
            knots
                .iter()
                .map(|&t| (((t - a) / (b - a)) * 1e12).round() as i64 as u64),
        );
        sig.extend(mults.iter().map(|v| v.to_bits()));
        i += 1 + 2 * k;
    }
    (i == rec.len()).then_some((sig, poles))
}

/// An earlier original of the same signature whose poles move rigidly onto `poles`: its
/// index and the motion's index (added when new). Else `poles` becomes an original.
fn find_copy(
    groups: &mut Originals,
    sig: Vec<u64>,
    poles: Vec<[f64; 3]>,
    index: usize,
    motions: &mut Vec<[f64; 12]>,
) -> Option<(usize, usize)> {
    let g = match groups.iter().position(|(s, _)| *s == sig) {
        Some(g) => g,
        None => {
            groups.push((sig, Vec::new()));
            groups.len() - 1
        }
    };
    let found = groups[g]
        .1
        .iter()
        .find_map(|(orig, a)| rigid_fit(a, &poles).map(|m| (*orig, m)));
    match found {
        Some((orig, m)) => {
            let t = motions
                .iter()
                .position(|x| x.iter().zip(&m).all(|(p, q)| (p - q).abs() <= 1e-13))
                .unwrap_or_else(|| {
                    motions.push(m);
                    motions.len() - 1
                });
            Some((orig, t))
        }
        None => {
            groups[g].1.push((index, poles));
            None
        }
    }
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// The proper rigid motion `[r | t]` that moves every point of `a` onto the same point of
/// `b` within [`COPY_TOL`] (from a frame on three spread points of each), if one does.
fn rigid_fit(a: &[[f64; 3]], b: &[[f64; 3]]) -> Option<[f64; 12]> {
    if a.len() != b.len() || a.len() < 3 {
        return None;
    }
    let i1 = (1..a.len()).max_by(|&x, &y| dist(a[x], a[0]).total_cmp(&dist(a[y], a[0])))?;
    let e1 = sub(a[i1], a[0]);
    let off = |p: [f64; 3]| {
        let v = sub(p, a[0]);
        let l = dot(v, e1) / dot(e1, e1);
        dist(v, scale(e1, l))
    };
    let i2 = (1..a.len()).max_by(|&x, &y| off(a[x]).total_cmp(&off(a[y])))?;
    if dist(a[i1], a[0]) < 1e-6 || off(a[i2]) < 1e-6 {
        return None;
    }
    let frame = |p: &[[f64; 3]]| -> Option<[[f64; 3]; 3]> {
        let u = sub(p[i1], p[0]);
        let lu = dot(u, u).sqrt();
        let u = scale(u, 1.0 / lu);
        let w = sub(p[i2], p[0]);
        let w = sub(w, scale(u, dot(w, u)));
        let lw = dot(w, w).sqrt();
        if lu < 1e-9 || lw < 1e-9 {
            return None;
        }
        let w = scale(w, 1.0 / lw);
        Some([u, w, cross(u, w)])
    };
    let (fa, fb) = (frame(a)?, frame(b)?);
    // r = Fb · Faᵀ (rows of F are its axes): r x = Σ_k (fa_k · x) fb_k.
    let mut r = [[0.0; 3]; 3];
    for (i, row) in r.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = (0..3).map(|k| fb[k][i] * fa[k][j]).sum();
        }
    }
    let apply = |p: [f64; 3]| [dot(r[0], p), dot(r[1], p), dot(r[2], p)];
    let t = sub(b[0], apply(a[0]));
    if a.iter().zip(b).any(|(p, q)| {
        let m = apply(*p);
        dist([m[0] + t[0], m[1] + t[1], m[2] + t[2]], *q) > COPY_TOL
    }) {
        return None;
    }
    Some([
        r[0][0], r[0][1], r[0][2], t[0], r[1][0], r[1][1], r[1][2], t[1], r[2][0], r[2][1],
        r[2][2], t[2],
    ])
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
