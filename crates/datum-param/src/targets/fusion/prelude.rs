//! The TypeScript runtime every generated Fusion script carries (FUSION.md recipes).
//!
//! Inline-script contract (§2): no top-level `import` / `export` / `await`, `adsk`
//! ambient, `const enum` members spelled in full (never an aliased enum), no `fs`, output
//! only through `report()` (`adsk.result = JSON.stringify(...)`). The helpers take the
//! writer's DEFAULT values (mm / plane coordinates) to place geometry before the
//! dimensions — whose expressions are templates (`{w} / 4`) — take over.

/// The type aliases and helpers, verbatim.
pub(crate) const PRELUDE: &str = r#"type Design = import('@adsk/fusion').adsk.fusion.Design;
type Component = import('@adsk/fusion').adsk.fusion.Component;
type Occurrence = import('@adsk/fusion').adsk.fusion.Occurrence;
type BRepBody = import('@adsk/fusion').adsk.fusion.BRepBody;
type BRepEdge = import('@adsk/fusion').adsk.fusion.BRepEdge;
type BRepFace = import('@adsk/fusion').adsk.fusion.BRepFace;
type Sketch = import('@adsk/fusion').adsk.fusion.Sketch;
type SketchPoint = import('@adsk/fusion').adsk.fusion.SketchPoint;
type SketchCurve = import('@adsk/fusion').adsk.fusion.SketchCurve;
type Profile = import('@adsk/fusion').adsk.fusion.Profile;

const MM = 0.1; // the API's lengths are centimetres
let DESIGN: Design;
// Name maps have no prototype: a parameter named `constructor` / `toString` is no inherited entry.
const NAMES: { [datum: string]: string } = Object.create(null);

function P(x: number, y: number, z = 0) { return adsk.core.Point3D.create(x * MM, y * MM, z * MM); }
// Whether map `m` has its OWN entry `k` (never an inherited one).
function has(m: any, k: string): boolean { return Object.prototype.hasOwnProperty.call(m, k); }
function N(datum: string): string {
  if (!has(NAMES, datum)) throw new Error('undeclared parameter ' + datum);
  return NAMES[datum];
}
// An expression template: `{name}` is the datum parameter `name`.
function E(t: string): string { return t.replace(/\{([^{}]+)\}/g, (_m: string, n: string) => N(n)); }
// A resolved expression, checked for `unit` (an invalid unitless one would silently be 0).
// isValidExpression rejects a BARE unitless parameter (`n` for unit '') that evaluates
// fine, so a unitless expression is valid when it evaluates (invalid text throws there).
function X(t: string, unit: string): string {
  const e = E(t);
  const um = DESIGN.unitsManager;
  let ok = um.isValidExpression(e, unit);
  if (!ok && unit === '') { try { um.evaluateExpression(e, unit); ok = true; } catch (err) { ok = false; } }
  if (!ok) throw new Error('invalid expression ' + e + ' [' + unit + ']');
  return e;
}
function V(t: string, unit: string) { return adsk.core.ValueInput.createByString(X(t, unit)); }
function neg(e: string) { return '-(' + e + ')'; }
function report(r: any) { adsk.result = JSON.stringify(r); }

// The datum name of user parameter `p`: its `datum` / `name` attribute (FUSION.md §3.4), else
// the `datum: <name>` comment an export before descriptions wrote; `null` for none.
function datumName(p: any): string | null { const a = p.attributes ? p.attributes.itemByName('datum', 'name') : null; if (a) return a.value; const m = /^datum: ([^;]+)/.exec(p.comment); return m ? m[1] : null; }
// Every user parameter of design `d` that `rows` ([datum name, comment]) names gets that
// comment and its `datum` / `name` attribute (an update in place, FUSION.md §14); returns
// the datum names whose comment changed.
function setComments(d: any, rows: any[][]): string[] {
  const want: any = Object.create(null);
  for (const [n, c] of rows) want[n] = c;
  const out: string[] = [];
  for (let i = 0; i < d.userParameters.count; i++) {
    const p = d.userParameters.item(i);
    const n = datumName(p);
    if (n === null || !has(want, n)) continue;
    if (p.comment !== want[n]) { p.comment = want[n]; out.push(n); }
    if (!p.attributes.itemByName('datum', 'name')) p.attributes.add('datum', 'name', n);
  }
  return out;
}
// A user parameter: the Fusion name `fusion` (else `fusion_`, `fusion__` when Fusion
// rejects it), its comment `note` (the description, FUSION.md §3.4), recognised by its
// `datum` / `name` attribute, its value checked against the writer's (`expect`, internal units).
function param(datum: string, fusion: string, t: string, unit: string, note: string, expect: number) {
  const e = X(t, unit);
  const ups = DESIGN.userParameters;
  for (const cand of [fusion, fusion + '_', fusion + '__']) {
    if (ups.itemByName(cand)) continue;
    let p: any = null;
    try { p = ups.add(cand, adsk.core.ValueInput.createByString(e), unit, note); }
    catch (err) { if (String(err).indexOf('param name is not valid') < 0) throw err; continue; }
    if (!p) continue;
    p.attributes.add('datum', 'name', datum);
    NAMES[datum] = cand;
    if (Math.abs(p.value - expect) > 1e-9 * Math.max(1, Math.abs(expect)))
      throw new Error('parameter ' + datum + ' = ' + p.value + ', expected ' + expect);
    return;
  }
  throw new Error('parameter ' + datum + ': no valid Fusion name');
}
// A free parameter of a PART document that follows the shared parameters document
// (FUSION.md §13.6): its expression is the derived copy `<name>_Ref` deriveParams made.
function paramRef(datum: string, fusion: string, t: string, unit: string, note: string, expect: number) {
  for (const cand of [fusion, fusion + '_', fusion + '__']) {
    if (DESIGN.allParameters.itemByName(cand + '_Ref')) return param(datum, cand, cand + '_Ref', unit, note, expect);
  }
  throw new Error('parameter ' + datum + ' is not in the parameters document');
}
// Derive the favourite user parameters of the open PARAMETERS document of export `id` (its
// `datum` / `parameters` attribute): each appears here as `<name>_Ref`.
function deriveParams(id: string) {
  const ds = adsk.core.Application.get().documents;
  let src: any = null, kept: any = null;
  for (let i = 0; i < ds.count; i++) {
    const p: any = ds.item(i).products.itemByProductType('DesignProductType');
    const a = p ? p.attributes.itemByName('datum', 'parameters') : null;
    if (a && a.value === id) src = p;
    // an existing folder's parameters document (datum fusion-push, FUSION.md §14): stamped
    // with its datum identity, its values those of an earlier export when they did not change
    const k = p ? p.attributes.itemByName('datum', 'key') : null;
    if (a && k && k.value === 'parameters') kept = p;
  }
  if (!src) src = kept;
  if (!src) throw new Error('the parameters document of this export is not open: run its PARAMETERS script first');
  const inp = DESIGN.rootComponent.features.deriveFeatures.createInput(src);
  if (!inp) throw new Error('cannot derive from the parameters document');
  inp.isIncludeFavoriteParameters = true;
  DESIGN.rootComponent.features.deriveFeatures.add(inp);
}
// Fusion expression text `e` with every parameter `sub` names (Fusion name -> its expression)
// replaced by that expression in parentheses, until none is left: the conditions are decided
// on the values about to be set, a value that refers to another parameter seeing ITS new value.
// A number (its exponent too) is no name.
function subst(e: string, sub: any): string {
  const limit = Object.keys(sub).length + 1;
  for (let depth = 0; depth <= limit && e.length <= 1000000; depth++) {
    let hit = false;
    e = e.replace(/[0-9.]+(?:[eE][-+]?[0-9]+)?|[A-Za-z_][A-Za-z0-9_]*/g, (w: string) => {
      if (!has(sub, w)) return w;
      hit = true;
      return '(' + sub[w] + ')';
    });
    if (!hit) return e;
  }
  throw new Error('the parameters\' expressions do not resolve (they refer to each other in a cycle): ' + e.slice(0, 200));
}
// datum's conditions on the parameters (`require` / `ensure` / `if` decisions, ranges): rows
// [lhs, op, rhs, unit, factor, floor, outcome, note] — each must decide as it did at export,
// else the model no longer describes the datum design. `sub` (Fusion name -> expression, see
// subst) evaluates those parameters as these expressions instead of their current values.
// Two sides within datum's tolerance band (1e-6 * max(|a|, |b|, floor); floor < 0: absolute)
// are a TIE: Fusion's centimetre floats cannot decide it as datum's millimetres did (1 + 2 <= 3
// mm is 0.1 + 0.2 > 0.3 cm), so `==` holds and an order keeps the outcome recorded at export.
function checkGuards(gs: any[][], sub: any, when: string) {
  const um = DESIGN.unitsManager, bad: string[] = [];
  for (const [l, op, r, unit, factor, floor, outcome, note] of gs) {
    const a = um.evaluateExpression(subst(E(l), sub), unit) / factor, b = um.evaluateExpression(subst(E(r), sub), unit) / factor;
    const tie = Math.abs(a - b) <= 1e-6 * (floor < 0 ? 1 : Math.max(Math.abs(a), Math.abs(b), floor));
    const holds = op === '==' || op === '===' ? tie : tie ? outcome
      : op === '<' ? a < b : op === '<=' ? a <= b : op === '>' ? a > b : a >= b;
    if (holds !== outcome) bad.push(note + ' [' + a + ' ' + op + ' ' + b + (outcome ? ' must hold' : ' must not hold') + ']');
  }
  if (bad.length) throw new Error(when + ': ' + bad.length + ' of datum\'s conditions decide otherwise than at export, so the model no longer describes the datum design (re-export from datum at these values): ' + bad.join('; '));
}
// A frozen coil has no geometry or seat binding that can follow even a small edit.
function checkPinnedGuards(gs: any[][], sub: any, when: string) {
  const um = DESIGN.unitsManager;
  for (const [l, op, r, unit, , , outcome, note] of gs) {
    if (op !== '===') continue;
    const a = um.evaluateExpression(subst(E(l), sub), unit), b = um.evaluateExpression(subst(E(r), sub), unit);
    if ((a === b) !== outcome) throw new Error(when + ': ' + note);
  }
  checkGuards(gs, sub, when);
}
// A SPLIT export: every data script of THIS export (identity `id`, `n` of them) must have run
// in this document, each storing its own mark — never an older export's data under the same
// body names — before anything is built.
function checkData(id: string, n: number) {
  for (let k = 1; k <= n; k++) {
    const a = DESIGN.attributes.itemByName('datum_data', 'part ' + k);
    const want = id + ' ' + k + '/' + n;
    if (!a || a.value !== want)
      throw new Error('data script ' + k + ' of ' + n + ' of the datum export ' + id + ' has not run in this document (found: ' + (a ? a.value : 'nothing') + '): run THIS export\'s data scripts first, in order — nothing was built');
  }
}
function checkHealth() {
  for (let i = 0; i < DESIGN.timeline.count; i++) {
    const it = DESIGN.timeline.item(i);
    if (it.isRolledBack) continue;
    if (it.healthState !== adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState)
      throw new Error('timeline item ' + it.name + ' is not healthy: ' + it.errorOrWarningMessage);
  }
}

// ---- planes and sketch frames ---------------------------------------------------
function basePlane(c: Component, k: number): any { return k === 0 ? c.xYConstructionPlane : k === 1 ? c.xZConstructionPlane : c.yZConstructionPlane; }
function baseAxis(c: Component, k: number): any { return k === 0 ? c.xConstructionAxis : k === 1 ? c.yConstructionAxis : c.zConstructionAxis; }
function dot(a: any, n: number[]) { return a.x * n[0] + a.y * n[1] + a.z * n[2]; }
// A coordinate plane moved along the model normal `n` by `t` (mm).
function offsetPlane(c: Component, base: number, t: string, n: number[], name: string) {
  const b = basePlane(c, base);
  const ci = c.constructionPlanes.createInput();
  ci.setByOffset(b, adsk.core.ValueInput.createByString(dot(b.geometry.normal, n) > 0 ? X(t, 'mm') : neg(X(t, 'mm'))));
  const p = c.constructionPlanes.add(ci)!;
  p.name = name;
  return p;
}
// A coordinate plane turned about a coordinate axis by `t`; `n` is the normal it must
// end up with (the turn sense is checked, not assumed).
function anglePlane(c: Component, base: number, axis: number, t: string, n: number[], name: string) {
  for (const e of [X(t, 'deg'), neg(X(t, 'deg'))]) {
    const ci = c.constructionPlanes.createInput();
    ci.setByAngle(baseAxis(c, axis), adsk.core.ValueInput.createByString(e), basePlane(c, base));
    const p = c.constructionPlanes.add(ci)!;
    if (Math.abs(dot(p.geometry.normal, n)) > 0.9999) { p.name = name; return p; }
    p.deleteMe();
  }
  throw new Error('plane ' + name + ': no orientation matches');
}
// A plane normal to `path` at its start.
function pathPlane(c: Component, path: any, name: string) {
  const ci = c.constructionPlanes.createInput();
  ci.setByDistanceOnPath(path, V('0', ''));
  const p = c.constructionPlanes.add(ci)!;
  p.name = name;
  return p;
}
// A sketch whose (u, v) plane frame (origin `o`, axes `u`, `v`; model mm) maps onto the
// sketch axes by a signed permutation; `flip` when the sketch normal is against u x v.
interface Frame { sk: Sketch; xu: number; xv: number; yu: number; yv: number; flip: boolean; }
// `_axes`: the turned axes as text (writer `turned`), read by the structure only.
function frame(c: Component, plane: any, name: string, o: number[], u: number[], v: number[], _axes = ''): Frame {
  const sk = c.sketches.add(plane)!;
  sk.name = name;
  const m = (q: number[]) => sk.modelToSketchSpace(P(q[0], q[1], q[2]));
  const s0 = m(o), su = m([o[0] + u[0], o[1] + u[1], o[2] + u[2]]), sv = m([o[0] + v[0], o[1] + v[1], o[2] + v[2]]);
  if (Math.hypot(s0.x, s0.y, s0.z) > 1e-6) throw new Error('sketch ' + name + ': the plane origin is not the sketch origin');
  const r = (a: number) => {
    const k = Math.round(a / MM);
    if (Math.abs(a / MM - k) > 1e-6) throw new Error('sketch ' + name + ': the plane axes are not sketch axes');
    return k;
  };
  const f: Frame = { sk, xu: r(su.x - s0.x), xv: r(sv.x - s0.x), yu: r(su.y - s0.y), yv: r(sv.y - s0.y), flip: false };
  if (r(su.z - s0.z) !== 0 || r(sv.z - s0.z) !== 0 || Math.abs(f.xu) + Math.abs(f.xv) !== 1 ||
      Math.abs(f.yu) + Math.abs(f.yv) !== 1 || Math.abs(f.xu) + Math.abs(f.yu) !== 1)
    throw new Error('sketch ' + name + ': the plane axes are not sketch axes');
  const nn = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
  f.flip = dot(sk.xDirection.crossProduct(sk.yDirection), nn) < 0;
  return f;
}
// The sketch-space point of plane coordinates (u, v) (mm).
function at(f: Frame, u: number, v: number) { return P(f.xu * u + f.xv * v, f.yu * u + f.yv * v); }
// Drawn slightly off the target (FUSION.md §4.2): exactly on it, two vertices sharing a
// coordinate over-constrain the next dimension. The sign is kept; a zero moves by 0.1k mm.
function jit(c: number, k: number) { return Math.abs(c) < 1e-9 ? 0.1 * k : c * (1 + 0.01 * k); }
// Chain / polygon vertices: a FIXED 0.1 µm·k off, sign kept (FUSION.md §11 item 16).
function jitc(c: number, k: number) { return Math.abs(c) < 1e-9 ? 0.01 * k : c + Math.sign(c) * 1e-4 * k; }

// Every change of a design costs Fusion a pass over the whole of it: one dimension's expression
// 5 ms in an empty document, 55-80 ms in a part of 240 timeline items (measured 2026-12-22).
// `once` draws in sketch `f` with the solver held and sets every dimension `setDim` was given
// in ONE call, then solves once. The caller checks where the sketch ended.
let DIMQ: [any, string][] | null = null;
function setDim(d: any, e: string) { if (DIMQ) DIMQ.push([d.parameter, e]); else d.parameter.expression = e; }
function setAll(q: [any, string][]) {
  const D: any = DESIGN;
  if (q.length < 2 || !D.modifyParameters) { for (const [p, e] of q) p.expression = e; return; }
  if (!D.modifyParameters(q.map((x) => x[0]), q.map((x) => adsk.core.ValueInput.createByString(x[1])))) throw new Error('dimensions were not set: ' + q.map((x) => x[1]).join(' | ').slice(0, 300));
}
function once(f: Frame, draw: () => void) {
  f.sk.isComputeDeferred = true;
  const q: [any, string][] = DIMQ = [];
  try {
    draw();
    DIMQ = null;
    setAll(q);
  } finally { DIMQ = null; f.sk.isComputeDeferred = false; }
}

// Pin sketch point `pt` to plane coordinates: `ue` / `ve` are expression templates ('' =
// structurally zero), `u` / `v` their default values. A dimension is signed relative to
// the side the point is drawn on, so it is the expression times the sign of its default —
// what rounding leaves of a zero (-1.8e-15) is drawn on the positive side (jit, jitc).
// `only`: 0 = only the sketch-x pin, 1 = only the sketch-y pin (default both).
function pin(f: Frame, pt: SketchPoint, ue: string, u: number, ve: string, v: number, only = -1) {
  const sk = f.sk, o = sk.originPoint, gc = sk.geometricConstraints, dm = sk.sketchDimensions;
  const H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation;
  const Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation;
  const xe = f.xu !== 0 ? ue : ve, xn = f.xu !== 0 ? u : v;
  const ye = f.yu !== 0 ? ue : ve, yn = f.yu !== 0 ? u : v;
  const x = f.xu * u + f.xv * v, y = f.yu * u + f.yv * v;
  if (xe === '' && ye === '') { if (only !== 1) gc.addCoincident(pt, o); return; }
  if (only !== 1) {
    if (xe === '') gc.addVerticalPoints(o, pt);
    else setDim(dm.addDistanceDimension(o, pt, H, P(x / 2, y + 3)), xn > -1e-9 ? X(xe, 'mm') : neg(X(xe, 'mm')));
  }
  if (only !== 0) {
    if (ye === '') gc.addHorizontalPoints(o, pt);
    else setDim(dm.addDistanceDimension(o, pt, Vt, P(x + 3, y / 2)), yn > -1e-9 ? X(ye, 'mm') : neg(X(ye, 'mm')));
  }
}
// The pin ORDERS a drawn chain / polygon tries (FUSION.md §11 item 19): point by point, then
// every sketch-x pin before every sketch-y pin, then y before x. A solve that fails, or a vertex
// that does not end at its target, deletes what was drawn and draws it again in the next order.
const PIN_ORDERS = [[-1], [0, 1], [1, 0]];
function pinIn(f: Frame, order: number[], pins: [SketchPoint, any[]][]) {
  // First try a single solve for the new sketch. Restore computation before
  // measuring or retrying with the incremental orders. No feature uses it yet.
  if (!order.length) {
    once(f, () => { for (const [pt, c] of pins) pin(f, pt, c[2], c[0], c[3], c[1]); });
  } else {
    for (const a of order) for (const [pt, c] of pins) pin(f, pt, c[2], c[0], c[3], c[1], a);
  }
  for (const [pt, c] of pins) solvedAt(f, pt, c[0], c[1]);
}
function undraw(curves: any[], pts: SketchPoint[]) {
  for (const c of curves) if (c.isValid) c.deleteMe();
  for (const p of pts) if (p.isValid) p.deleteMe();
}

// A distance pin is unsigned: the solved vertex must be its target.
function solvedAt(f: Frame, pt: SketchPoint, u: number, v: number) {
  const g = pt.geometry, w = at(f, u, v);
  if (Math.hypot(g.x - w.x, g.y - w.y) > 1e-6)
    throw new Error('sketch ' + f.sk.name + ': a vertex solved to (' + (g.x / MM).toFixed(4) + ', ' + (g.y / MM).toFixed(4) + ') instead of (' + (w.x / MM).toFixed(4) + ', ' + (w.y / MM).toFixed(4) + ') (sketch coordinates, mm)');
}

// ---- sketch curves -----------------------------------------------------------------
// Axis-aligned rectangle: corner (u0, v0), size (w, h) along (u, v) — FUSION.md §4.2.
function rect(f: Frame, u0: number, v0: number, w: number, h: number, ue: string, ve: string, we: string, he: string) {
  const du = ue !== '' && Math.abs(u0) < 1e-9 ? 0.1 : u0, dv = ve !== '' && Math.abs(v0) < 1e-9 ? 0.1 : v0;
  const draw = () => f.sk.sketchCurves.sketchLines.addTwoPointRectangle(at(f, du, dv), at(f, du + w, dv + h));
  const ls = draw(), cs: any[] = [0, 1, 2, 3].map((i) => ls.item(i)), vs: SketchPoint[] = cs.map((l) => l.startSketchPoint).concat(cs.map((l) => l.endSketchPoint));
  try {
    once(f, () => rectIn(f, ls, u0, v0, w, h, ue, ve, we, he));
    for (const t of [at(f, u0, v0), at(f, u0 + w, v0 + h)])
      if (!vs.some((p) => p.geometry.distanceTo(t) <= 1e-6)) throw new Error('sketch ' + f.sk.name + ': the rectangle is not where it was drawn');
    return;
  } catch (e) { undraw(cs, vs); }
  rectIn(f, draw(), u0, v0, w, h, ue, ve, we, he);
}
function rectIn(f: Frame, ls: any, u0: number, v0: number, w: number, h: number, ue: string, ve: string, we: string, he: string) {
  const sk = f.sk, gc = sk.geometricConstraints, dm = sk.sketchDimensions;
  const H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation;
  const Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation;
  // A corner coordinate that only EVALUATES to 0 is drawn off zero, then dimensioned.
  const du = ue !== '' && Math.abs(u0) < 1e-9 ? 0.1 : u0, dv = ve !== '' && Math.abs(v0) < 1e-9 ? 0.1 : v0;
  const target = at(f, du, dv);
  let c = ls.item(0).startSketchPoint;
  for (let i = 0; i < 4; i++) {
    const l = ls.item(i);
    if (Math.abs(l.startSketchPoint.geometry.y - l.endSketchPoint.geometry.y) < 1e-12) gc.addHorizontal(l); else gc.addVertical(l);
    const p = l.startSketchPoint;
    if (p.geometry.distanceTo(target) < c.geometry.distanceTo(target)) c = p;
  }
  for (let i = 0; i < 4; i++) {
    const l = ls.item(i);
    if (l.startSketchPoint !== c && l.endSketchPoint !== c &&
        !(l.startSketchPoint.geometry.isEqualTo(c.geometry) || l.endSketchPoint.geometry.isEqualTo(c.geometry))) continue;
    const a = l.startSketchPoint.geometry, b = l.endSketchPoint.geometry;
    const hz = Math.abs(a.y - b.y) < 1e-12;
    const e = hz === (f.xu !== 0) ? we : he;
    setDim(dm.addDistanceDimension(l.startSketchPoint, l.endSketchPoint, hz ? H : Vt,
      hz ? adsk.core.Point3D.create((a.x + b.x) / 2, Math.min(a.y, b.y) - 0.6, 0)
         : adsk.core.Point3D.create(Math.min(a.x, b.x) - 0.6, (a.y + b.y) / 2, 0)), X(e, 'mm'));
  }
  pin(f, c, ue, u0, ve, v0);
}
// Circle: centre pinned, diameter dimensioned.
function circle(f: Frame, cu: number, cv: number, d: number, ue: string, ve: string, de: string) {
  const sk = f.sk;
  const m = at(f, cu, cv);
  const draw = () => sk.sketchCurves.sketchCircles.addByCenterRadius(at(f, ue === '' ? cu : jit(cu, 1), ve === '' ? cv : jit(cv, 2)), d / 2 * MM);
  const dims = (c: any) => {
    pin(f, c.centerSketchPoint, ue, cu, ve, cv);
    setDim(sk.sketchDimensions.addDiameterDimension(c, adsk.core.Point3D.create(m.x + d * MM, m.y + d * MM, 0)), X(de, 'mm'));
  };
  const c = draw(), o = c.centerSketchPoint;
  try {
    once(f, () => dims(c));
    if (o.geometry.distanceTo(m) <= 1e-6 && Math.abs(c.radius - d / 2 * MM) <= 1e-6) return;
  } catch (e) { /* drawn again, pin by pin */ }
  undraw([c], [o]);
  dims(draw());
}
// Full diameters along datum's signed (u,v) sketch axes. Fusion dimensions ellipses
// by major/minor radius. The axis-order guard protects this assignment on edits.
function ellipse(f: Frame, c: number[], size: number[], ce: string[], se: string[]) {
  const [u, v] = c, [w, h] = size;
  if (w === h) { circle(f, u, v, w, ce[0], ce[1], se[0]); return; }
  const alongU = w > h, sk = f.sk;
  const cu = ce[0] === '' ? u : jit(u, 1), cv = ce[1] === '' ? v : jit(v, 2);
  const x = at(f, cu + w / 2, cv), y = at(f, cu, cv + h / 2);
  const e = sk.sketchCurves.sketchEllipses.add(at(f, cu, cv), alongU ? x : y, alongU ? y : x)!;
  pin(f, e.centerSketchPoint, ce[0], u, ce[1], v);
  const axis = e.majorAxisLine!;
  if (alongU ? f.xu !== 0 : f.xv !== 0) sk.geometricConstraints.addHorizontal(axis);
  else sk.geometricConstraints.addVertical(axis);
  const dims = sk.sketchDimensions;
  dims.addEllipseMajorRadiusDimension(e, at(f, u + w, v + h))!.parameter.expression = '(' + X(se[alongU ? 0 : 1], 'mm') + ') / 2';
  dims.addEllipseMinorRadiusDimension(e, at(f, u - w, v + h))!.parameter.expression = '(' + X(se[alongU ? 1 : 0], 'mm') + ') / 2';
}
// Closed polyline: vertices drawn off target, then each pinned (FUSION.md §4.2).
function poly(f: Frame, pts: number[][], ex: string[][]) {
  const L = f.sk.sketchCurves.sketchLines;
  const D = (i: number) => at(f, jitc(pts[i][0], 2 * i + 1), jitc(pts[i][1], 2 * i + 2));
  let err: any = null;
  for (const order of [[], ...PIN_ORDERS]) {
    let prev = L.addByTwoPoints(D(0), D(1));
    const first = prev, lines: any[] = [prev];
    const vs: SketchPoint[] = [prev.startSketchPoint, prev.endSketchPoint];
    for (let i = 2; i < pts.length; i++) { prev = L.addByTwoPoints(prev.endSketchPoint, D(i)); lines.push(prev); vs.push(prev.endSketchPoint); }
    lines.push(L.addByTwoPoints(prev.endSketchPoint, first.startSketchPoint));
    const pins: [SketchPoint, any[]][] = vs.map((p, i) => [p, [pts[i][0], pts[i][1], ex[i][0], ex[i][1]]]);
    try { pinIn(f, order, pins); return; } catch (e) { err = e; undraw(lines, vs); }
  }
  throw err;
}
// A closed polyline drawn AT its vertices [u0, v0, u1, v1, …] (no parameter moves it, so
// nothing pins it).
function polyAt(f: Frame, uv: number[]) {
  f.sk.isComputeDeferred = true;
  try { polyIn(f, uv); } finally { f.sk.isComputeDeferred = false; }
}
function polyIn(f: Frame, uv: number[]) {
  const L = f.sk.sketchCurves.sketchLines, n = uv.length / 2;
  const first = L.addByTwoPoints(at(f, uv[0], uv[1]), at(f, uv[2], uv[3]));
  let prev = first;
  for (let i = 2; i < n; i++) prev = L.addByTwoPoints(prev.endSketchPoint, at(f, uv[2 * i], uv[2 * i + 1]));
  L.addByTwoPoints(prev.endSketchPoint, first.startSketchPoint);
}
// The letters of a text, drawn AT their places like `polyAt`: `rows` = [shape, u, v, u, v, …], a
// shape its areas, an area its loops (boundary, then holes), a loop its vertices [u, v], or
// [u, v, tu, tv] where an arc through (tu, tv) leaves. `stamp`, the hash of all that, tells an edit
// in place that they are the ones it has (FUSION.md §14.3). Returns how many loops each area has.
function letters(f: Frame, rows: any[][], stamp: string): number[] {
  const loops: number[] = [];
  f.sk.isComputeDeferred = true;
  try {
    for (const [shape, ...to] of rows) for (let i = 0; i < to.length; i += 2) for (const area of shape) {
      for (const ring of area) ringAt(f, ring, to[i], to[i + 1]);
      loops.push(area.length);
    }
  } finally { f.sk.isComputeDeferred = false; }
  f.sk.attributes.add('datum', 'letters', stamp);
  return loops;
}
// One loop of a letter moved by (u, v): every curve from the last one's end point. A sketch point of
// its own per vertex takes twice as long.
function ringAt(f: Frame, ring: number[][], u: number, v: number) {
  const C = f.sk.sketchCurves, ps = ring.map((q) => at(f, q[0] + u, q[1] + v)), n = ps.length;
  let first: any = null, end: any = ps[0];
  ring.forEach((q, k) => {
    const a = ps[k], b = ps[(k + 1) % n], to = k === n - 1 ? first : b;
    let c: any, back = false;
    if (q.length === 2) c = C.sketchLines.addByTwoPoints(end, to);
    else {
      const m = at(f, q[2] + u, q[3] + v);
      c = C.sketchArcs.addByThreePoints(end, m, to);
      // Fusion's arcs run counterclockwise: a clockwise one ends where it starts.
      back = (m.x - a.x) * (b.y - a.y) < (m.y - a.y) * (b.x - a.x);
    }
    const ends = back ? [c.endSketchPoint, c.startSketchPoint] : [c.startSketchPoint, c.endSketchPoint];
    if (!k) first = ends[0];
    end = ends[1];
  });
}
// A chain of lines / three-point arcs from `s` = [u, v, ue, ve]; each segment is
// ['L', u, v, ue, ve] or ['A', mu, mv, mue, mve, u, v, ue, ve, radius ('' = pin the
// mid point)]. `closed`: the last segment ends at the start. Returns the curves in order.
function chain(f: Frame, s: any[], segs: any[][], closed: boolean): SketchCurve[] {
  let err: any = null;
  for (const order of [[], ...PIN_ORDERS]) {
    const r = chainIn(f, s, segs, closed, order);
    if (r.ok) return r.curves;
    err = r.err;
  }
  throw err;
}
function chainIn(f: Frame, s: any[], segs: any[][], closed: boolean, order: number[]): { ok: boolean, curves: SketchCurve[], err: any } {
  const sk = f.sk, L = sk.sketchCurves.sketchLines, A = sk.sketchCurves.sketchArcs, gc = sk.geometricConstraints;
  let k = 1;
  const D = (u: number, v: number) => { const p = at(f, jitc(u, k), jitc(v, k + 1)); k += 2; return p; };
  const p0 = sk.sketchPoints.add(D(s[0], s[1]));
  const pins: [SketchPoint, any[]][] = [[p0, s]];
  const curves: SketchCurve[] = [];
  let prev: SketchPoint = p0;
  for (let i = 0; i < segs.length; i++) {
    const g = segs[i];
    const last = closed && i === segs.length - 1;
    const tu = g[0] === 'L' ? 1 : 5;
    const end = last ? null : D(g[tu], g[tu + 1]);
    let curve: any, ends: SketchPoint[];
    if (g[0] === 'L') {
      curve = L.addByTwoPoints(prev, last ? p0 : end!);
      ends = [curve.startSketchPoint, curve.endSketchPoint];
    } else {
      const mid = D(g[1], g[2]);
      curve = A.addByThreePoints(prev, mid, last ? p0 : end!);
      ends = [curve.startSketchPoint, curve.endSketchPoint];
      if (g[9] !== '') sk.sketchDimensions.addRadialDimension(curve, mid)!.parameter.expression = X(g[9], 'mm');
      else { const mp = sk.sketchPoints.add(mid); gc.addCoincident(mp, curve); pins.push([mp, [g[1], g[2], g[3], g[4]]]); }
    }
    curves.push(curve);
    if (!last) {
      // The end that is not the previous point (an arc may run either way).
      const e = ends[0] === prev || ends[0].geometry.isEqualTo(prev.geometry) ? ends[1] : ends[0];
      pins.push([e, [g[tu], g[tu + 1], g[tu + 2], g[tu + 3]]]);
      prev = e;
    }
  }
  try {
    pinIn(f, order, pins);
    return { ok: true, curves, err: null };
  } catch (e) {
    undraw(curves, pins.map(([p]) => p));
    return { ok: false, curves: [], err: e };
  }
}
// An open fitted spline through model points (mm) — not expression-driven.
function spline(f: Frame, pts: number[][]): SketchCurve[] {
  const oc = adsk.core.ObjectCollection.create();
  for (const p of pts) oc.add(f.sk.modelToSketchSpace(P(p[0], p[1], p[2])));
  return [f.sk.sketchCurves.sketchFittedSplines.add(oc)!];
}
// datum's helix_path(r, p, turns) (axis +Z through (-r, 0, 0), from the origin, right-
// handed) as fixed NURBS curves, and the helix through the profile point (ru, rv) (axial
// section: ru radially outward, rv along the axis) — the guide rail that turns a swept axial
// section with the screw. Returns [path curves, rail curves], one curve per HALF TURN: a
// multi-turn helicoidal face loses its crossings with a cylinder in a boolean (a rod cut by
// a 8-turn groove kept 0.08 mm³ too much, measured 2026-12-02; datum's kernel splits the
// same way). Each 1/16 turn is a degree-9 Bezier piece of the exact helix (Taylor
// coefficients: off by < 1e-10 of the radius), its ends exactly on the helix.
function helix(f: Frame, r: number, p: number, turns: number, ru: number, rv: number): SketchCurve[][] {
  const D = 9, n = Math.max(1, Math.ceil(turns * 2 - 1e-9)), per = 8, h = turns * 2 * Math.PI / (n * per);
  const C = (a: number, k: number) => { let v = 1; for (let i = 1; i <= k; i++) v = v * (a - k + i) / i; return v; };
  const bern = (a: number[]) => a.map((_x, i) => { let s = 0; for (let k = 0; k <= i; k++) s += C(i, k) / C(D, k) * a[k]; return s; });
  const at3 = (R: number, z: number, c: number, s: number, t: number) => f.sk.modelToSketchSpace(P(R * c - r, R * s, z + p * t / (2 * Math.PI)));
  const curves = (R: number, z: number) => {
    const out: SketchCurve[] = [];
    for (let q = 0; q < n; q++) {
      const pts: any[] = [], kn: number[] = [];
      for (let j = 0; j < per; j++) {
        const a0 = (q * per + j) * h, c: number[] = [], s: number[] = [], t: number[] = [];
        let fk = 1;
        for (let k = 0; k <= D; k++) {
          if (k > 0) fk *= k;
          const w = Math.pow(h, k) / fk, m = k % 4;
          c.push(w * [Math.cos(a0), -Math.sin(a0), -Math.cos(a0), Math.sin(a0)][m]);
          s.push(w * [Math.sin(a0), Math.cos(a0), -Math.sin(a0), -Math.cos(a0)][m]);
          t.push(k === 0 ? a0 : k === 1 ? h : 0);
        }
        const bc = bern(c), bs = bern(s), bt = bern(t), a1 = a0 + h;
        for (let i = j === 0 ? 0 : 1; i < D; i++) pts.push(at3(R, z, bc[i], bs[i], bt[i]));
        pts.push(at3(R, z, Math.cos(a1), Math.sin(a1), a1));
      }
      for (let i = 0; i <= D; i++) kn.push(0);
      for (let j = 1; j < per; j++) for (let i = 0; i < D; i++) kn.push(j);
      for (let i = 0; i <= D; i++) kn.push(per);
      out.push(f.sk.sketchCurves.sketchFixedSplines.addByNurbsCurve(adsk.core.NurbsCurve3D.createNonRational(pts, D, kn, false)!)!);
    }
    return out;
  };
  return [curves(r, 0), curves(r + ru, rv)];
}
// A path through every curve of `cs`, in order.
function pathOf(c: Component, cs: SketchCurve[]) {
  const oc = adsk.core.ObjectCollection.create();
  for (const x of cs) oc.add(x);
  return c.features.createPath(oc, false);
}
// sphere(d): a half disc on XZ (04 recipe, sketch coordinates; sketch x = model X).
function halfDisc(f: Frame, d: number, re: string) {
  const sk = f.sk;
  const arc = sk.sketchCurves.sketchArcs.addByCenterStartSweep(P(0, 0), P(0, -d / 2), Math.PI);
  sk.geometricConstraints.addCoincident(arc.centerSketchPoint, sk.originPoint);
  const ln = sk.sketchCurves.sketchLines.addByTwoPoints(arc.startSketchPoint, arc.endSketchPoint);
  sk.geometricConstraints.addVertical(ln);
  sk.sketchDimensions.addRadialDimension(arc, P(d / 2 + 2, 2))!.parameter.expression = X(re, 'mm');
}
// A pipe section: a circle on the plane normal to `path` at its start `s` (model mm).
function pathCircle(c: Component, path: any, s: number[], d: number, de: string, name: string): Frame {
  const sk = c.sketches.add(pathPlane(c, path, name + ' plane'))!;
  sk.name = name;
  const c0 = sk.modelToSketchSpace(P(s[0], s[1], s[2]));
  const circ = sk.sketchCurves.sketchCircles.addByCenterRadius(c0, d / 2 * MM);
  sk.sketchDimensions.addDiameterDimension(circ, adsk.core.Point3D.create(c0.x + 0.5, c0.y + 0.5, 0))!.parameter.expression = X(de, 'mm');
  return { sk, xu: 1, xv: 0, yu: 0, yv: 1, flip: false };
}
// The sketch's region bounded by all its `loops` closed curves (outer + holes).
function profileOf(f: Frame, loops: number): Profile {
  let best: Profile | null = null, area = -1;
  for (let i = 0; i < f.sk.profiles.count; i++) {
    const p = f.sk.profiles.item(i);
    if (p.profileLoops.count !== loops) continue;
    const a = p.areaProperties(adsk.fusion.CalculationAccuracy.HighCalculationAccuracy).area;
    if (a > area) { area = a; best = p; }
  }
  if (!best) throw new Error('sketch ' + f.sk.name + ': no profile with ' + loops + ' loop(s)');
  return best;
}
// The filled AREAS of a sketch of several, for one extrude; `loops`: how many loops (boundary
// and holes) each has. Every loop is the outer one of the region inside it and an inner one of
// the region round it: the curves two regions share tell which lies in which, and the filled
// ones are an even number of loops deep. Fusion's order of the profiles is not read.
function areasOf(f: Frame, loops: number[]): any {
  const ps = f.sk.profiles, n = ps.count, inside: any = Object.create(null), holes: string[][] = [], round: number[] = [];
  for (let i = 0; i < n; i++) {
    const ls = ps.item(i).profileLoops;
    holes.push([]);
    round.push(-1);
    for (let k = 0; k < ls.count; k++) {
      const cs = ls.item(k).profileCurves;
      if (!ls.item(k).isOuter) holes[i].push(cs.item(0).sketchEntity.entityToken);
      else for (let j = 0; j < cs.count; j++) inside[cs.item(j).sketchEntity.entityToken] = i;
    }
  }
  holes.forEach((hs, i) => { for (const h of hs) if (has(inside, h)) round[inside[h]] = i; });
  const out = adsk.core.ObjectCollection.create(), found: number[] = [];
  for (let i = 0; i < n; i++) {
    let deep = 0;
    for (let k = round[i]; k >= 0 && deep <= n; k = round[k]) deep++;
    if (deep % 2 === 0) { out.add(ps.item(i)); found.push(ps.item(i).profileLoops.count); }
  }
  const row = (a: number[]) => a.slice().sort((x, y) => x - y).join(', ');
  if (row(found) !== row(loops)) throw new Error('sketch ' + f.sk.name + ': areas of ' + row(found) + ' loop(s) instead of ' + row(loops));
  return out;
}

// ---- features -------------------------------------------------------------------------
// A body operation by its code: 0 new body, 1 join, 2 cut, 3 intersect.
function OP(k: number) {
  return k === 0 ? adsk.fusion.FeatureOperations.NewBodyFeatureOperation : k === 1 ? adsk.fusion.FeatureOperations.JoinFeatureOperation
    : k === 2 ? adsk.fusion.FeatureOperations.CutFeatureOperation : adsk.fusion.FeatureOperations.IntersectFeatureOperation;
}
// `start`: how far along the frame's normal (u × v) it starts, an expression ('' = on the
// sketch); Fusion counts it along the sketch's own normal.
function extrude(c: Component, f: Frame, prof: Profile, t: string, positive: boolean, op: number, target: BRepBody[] | null, start = '') {
  const ei = c.features.extrudeFeatures.createInput(prof, OP(op));
  if (start) ei.startExtent = adsk.fusion.OffsetStartDefinition.create(V(f.flip ? neg(start) : start, 'mm'));
  if (positive !== f.flip) ei.setDistanceExtent(false, V(t, 'mm'));
  else ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(V(t, 'mm')), adsk.fusion.ExtentDirections.NegativeExtentDirection);
  if (target) ei.participantBodies = target;
  return c.features.extrudeFeatures.add(ei)!;
}
function revolve(c: Component, prof: Profile, axis: number, t: string, op: number, target: BRepBody[] | null) {
  const ri = c.features.revolveFeatures.createInput(prof, baseAxis(c, axis), OP(op));
  ri.setAngleExtent(false, V(t, 'deg'));
  if (target) ri.participantBodies = target;
  return c.features.revolveFeatures.add(ri)!;
}
function sweep(c: Component, prof: Profile, path: any, op: number, target: BRepBody[] | null, rail: SketchCurve[] | null) {
  const si = c.features.sweepFeatures.createInput(prof, path, OP(op));
  if (rail) { si.orientation = adsk.fusion.SweepOrientationTypes.PerpendicularOrientationType; si.guideRail = pathOf(c, rail); }
  if (target) si.participantBodies = target;
  return c.features.sweepFeatures.add(si)!;
}
function loft(c: Component, profs: Profile[], op: number, target: BRepBody[] | null) {
  const li = c.features.loftFeatures.createInput(OP(op));
  for (const p of profs) li.loftSections.add(p);
  if (target) li.participantBodies = target;
  return c.features.loftFeatures.add(li)!;
}
function bodiesOf(feat: any): BRepBody[] {
  const r: BRepBody[] = [];
  for (let i = 0; i < feat.bodies.count; i++) r.push(feat.bodies.item(i));
  return r;
}
// A slot's bodies: `name`, or `name (1)`, … (what `BN` takes back), via temporary names.
function named(bs: BRepBody[], name: string): BRepBody[] {
  bs.forEach((b, i) => { b.name = '~datum ' + name + ' ' + i; });
  bs.forEach((b, i) => { b.name = bs.length === 1 ? name : name + ' (' + (i + 1) + ')'; });
  return bs;
}
// Edge key: the edge whose tangent at its midpoint is parallel to `dir` and whose midpoint
// is nearest `p` (mm) — FUSION.md §5. `_ex`: the expressions `p` follows (only the structure
// reads them, §14.1).
function edgeByKey(bodies: BRepBody[], p: number[], dir: number[], _ex?: string[]): BRepEdge {
  let best: BRepEdge | null = null, bestD = 1e30;
  const q = P(p[0], p[1], p[2]), n = Math.hypot(dir[0], dir[1], dir[2]);
  for (const body of bodies) for (let i = 0; i < body.edges.count; i++) {
    const e = body.edges.item(i);
    const [, s, t] = e.evaluator.getParameterExtents();
    const [, tan] = e.evaluator.getTangent((s + t) / 2);
    tan.normalize();
    if (Math.abs(dot(tan, dir)) / n < 0.9999) continue;
    const [, m] = e.evaluator.getPointAtParameter((s + t) / 2);
    const d = m.distanceTo(q);
    if (d < bestD) { bestD = d; best = e; }
  }
  if (!best || bestD > 1e-3) throw new Error('no edge at key ' + p + ' dir ' + dir);
  return best;
}
function allEdges(bodies: BRepBody[]): BRepEdge[] {
  const r: BRepEdge[] = [];
  for (const body of bodies) for (let i = 0; i < body.edges.count; i++) r.push(body.edges.item(i));
  return r;
}
// Face key: the face of `body` through `p` (mm) whose OUTWARD normal there is `n`. `_ex`: the
// expressions `p` follows (only the structure reads them, §14.1).
function faceByKey(c: Component, bodies: BRepBody[], p: number[], n: number[], _ex?: string[]): BRepFace {
  const pt = P(p[0], p[1], p[2]);
  const hits = c.findBRepUsingPoint(pt, adsk.fusion.BRepEntityTypes.BRepFaceEntityType, 1e-4, false);
  for (let i = 0; i < hits.count; i++) {
    const f = hits.item(i) as BRepFace;
    if (!bodies.some((body) => f.body === body || f.body.entityToken === body.entityToken)) continue;
    const [ok, nn] = f.evaluator.getNormalAtPoint(pt);
    if (ok && dot(nn, n) > 0.9999 * Math.hypot(n[0], n[1], n[2])) return f;
  }
  throw new Error('no face at key ' + p + ' normal ' + n);
}
function fillet(c: Component, edges: BRepEdge[], t: string, chain: boolean) {
  const fi = c.features.filletFeatures.createInput();
  fi.edgeSetInputs.addConstantRadiusEdgeSet(edges, V(t, 'mm'), chain);
  return c.features.filletFeatures.add(fi)!;
}
function chamfer(c: Component, edges: BRepEdge[], t: string) {
  const ci = c.features.chamferFeatures.createInput2();
  ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(edges, V(t, 'mm'), false);
  return c.features.chamferFeatures.add(ci)!;
}
function stitch(c: Component, sheets: BRepBody[]) {
  const fs = c.features.stitchFeatures;
  const input = fs.createInput(adsk.core.ObjectCollection.createWithArray(sheets), V('0.000001 mm', 'mm'));
  const feature = fs.add(input)!;
  if (feature.bodies.count !== 1 || !feature.bodies.item(0)!.isSolid) throw new Error('stitch did not form one closed solid');
  return feature;
}
function thicken(c: Component, sheet: BRepBody, t: string) {
  const sheets = adsk.core.ObjectCollection.createWithArray([sheet]);
  const fs = c.features.thickenFeatures;
  // A parameter named 'thickness' collides with the feature's input expression
  // during add. Seed its evaluated length in internal cm, then bind the parameter.
  const expression = X(t, 'mm');
  const seed = DESIGN.unitsManager.evaluateExpression(expression, 'mm');
  const input = fs.createInput(sheets, adsk.core.ValueInput.createByReal(seed), false, adsk.fusion.FeatureOperations.NewBodyFeatureOperation);
  input.isChainSelection = false;
  const feature = fs.add(input)!;
  feature.thickness!.expression = expression;
  // Thicken can retain the construction sheet. Remove it after the feature so
  // its source remains in the timeline and only the finished solid is exported.
  if (sheet.isValid && !sheet.isSolid) c.features.removeFeatures.add(sheet);
  return feature;
}
function shell(c: Component, faces: BRepFace[], t: string) {
  const si = c.features.shellFeatures.createInput(faces, false);
  si.insideThickness = V(t, 'mm');
  return c.features.shellFeatures.add(si)!;
}
// The target slot's bodies after the combine: ALL the feature leaves (FUSION.md §11 item 15).
function combine(c: Component, targets: BRepBody[], tools: BRepBody[], op: number, keep: boolean): BRepBody[] {
  if (targets.length === 0) throw new Error('combine: the target body slot is empty');
  let ts = targets, tl = tools;
  if (op === 1) { ts = [targets[0]]; tl = targets.slice(1).concat(tools); }
  if (tl.length === 0) return targets;
  const out: BRepBody[] = [];
  ts.forEach((t, k) => {
    const ci = c.features.combineFeatures.createInput(t, adsk.core.ObjectCollection.createWithArray(tl));
    ci.operation = OP(op);
    ci.isKeepToolBodies = keep || k < ts.length - 1;
    const f = c.features.combineFeatures.add(ci)!;
    const tool: { [t: string]: boolean } = {};
    if (ci.isKeepToolBodies) for (const b of tl) if (b.isValid) tool[b.entityToken] = true;
    for (const b of bodiesOf(f)) if (!tool[b.entityToken]) out.push(b);
  });
  return uniqueBodies(out);
}
function translate(c: Component, bs: BRepBody[], x: string, y: string, z: string) {
  const mi = c.features.moveFeatures.createInput2(bs);
  mi.defineAsTranslateXYZ(V(x, 'mm'), V(y, 'mm'), V(z, 'mm'), true);
  return c.features.moveFeatures.add(mi)!;
}
// Rotate about a coordinate axis (k = 0..2) or, k < 0, about the axis through the origin
// and a sketch point at `dir` (FUSION.md §2: no fixed-coordinate construction points).
function rotate(c: Component, bs: BRepBody[], k: number, dir: number[], t: string, name: string) {
  let axis: any;
  if (k >= 0) axis = baseAxis(c, k);
  else {
    const sk = c.sketches.add(c.xYConstructionPlane)!;
    sk.name = name + ' axis';
    const sp = sk.sketchPoints.add(sk.modelToSketchSpace(P(10 * dir[0], 10 * dir[1], 10 * dir[2])));
    const ai = c.constructionAxes.createInput();
    ai.setByTwoPoints(c.originConstructionPoint, sp);
    axis = c.constructionAxes.add(ai)!;
    axis.name = name + ' axis';
  }
  // In a component other than the root a Move takes its axis only in the assembly context
  // of an occurrence of that component (else `Invalid entity`); it still turns the bodies
  // about the axis in the component's own frame (measured 2026-12-01, FUSION.md §6).
  if (c.id !== DESIGN.rootComponent.id) {
    const occ = DESIGN.rootComponent.allOccurrencesByComponent(c);
    if (occ.count > 0) axis = axis.createForAssemblyContext(occ.item(0));
  }
  const mi = c.features.moveFeatures.createInput2(bs);
  mi.defineAsRotate(axis, V(t, 'deg'));
  return c.features.moveFeatures.add(mi)!;
}
// datum's mirror is the reflected copy only: mirror, then remove the sources.
function mirror(c: Component, bs: BRepBody[], k: number): BRepBody[] {
  const plane = k === 0 ? c.yZConstructionPlane : k === 1 ? c.xZConstructionPlane : c.xYConstructionPlane;
  const mi = c.features.mirrorFeatures.createInput(bs, plane);
  // The mirror feature lists the SOURCE bodies too (measured 2026-12-02): keep only the
  // copies, taken again after the sources are removed — a later feature on a listed source
  // loses its body reference on recompute.
  const src: { [t: string]: boolean } = {};
  for (const b of bs) src[b.entityToken] = true;
  const copies: string[] = [];
  for (const b of bodiesOf(c.features.mirrorFeatures.add(mi)!)) if (!src[b.entityToken]) copies.push(b.entityToken);
  for (const b of bs) c.features.removeFeatures.add(b);
  const out: BRepBody[] = [];
  for (let i = 0; i < c.bRepBodies.count; i++) {
    const b = c.bRepBodies.item(i);
    if (copies.indexOf(b.entityToken) >= 0) out.push(b);
  }
  return out;
}
function uniqueBodies(bs: BRepBody[]): BRepBody[] {
  const seen: { [t: string]: boolean } = {}, r: BRepBody[] = [];
  for (const b of bs) { if (!seen[b.entityToken]) { seen[b.entityToken] = true; r.push(b); } }
  return r;
}
// Linear pattern along a coordinate axis; the rectangular pattern needs an EXPLICIT
// second direction of quantity 1 (else 3 coincident copies, FUSION.md §6).
function linPattern(c: Component, ents: any[], k: number, n: string, d: string) {
  const pi = c.features.rectangularPatternFeatures.createInput(ents, baseAxis(c, k),
    V(n, ''), V(d, 'mm'), adsk.fusion.PatternDistanceType.SpacingPatternDistanceType);
  pi.setDirectionTwo(baseAxis(c, (k + 1) % 3), V('1', ''), V('0 mm', 'mm'));
  return c.features.rectangularPatternFeatures.add(pi)!;
}
function cirPattern(c: Component, ents: any[], k: number, n: string, a: string) {
  const pi = c.features.circularPatternFeatures.createInput(ents, baseAxis(c, k));
  pi.quantity = V(n, '');
  pi.totalAngle = V(a, 'deg');
  pi.isSymmetric = false;
  return c.features.circularPatternFeatures.add(pi)!;
}
// A hole at a pinned sketch point; it runs against the neutral plane normal.
function hole(c: Component, f: Frame, u: number, v: number, ue: string, ve: string, kind: number, d: string,
              a: string, b: string, depth: string, tip: string, target: BRepBody[]) {
  const sp = f.sk.sketchPoints.add(at(f, ue === '' ? u : jit(u, 1), ve === '' ? v : jit(v, 2)));
  pin(f, sp, ue, u, ve, v);
  const H = c.features.holeFeatures;
  const hi = kind === 0 ? H.createSimpleInput(V(d, 'mm')) : kind === 1 ? H.createCounterboreInput(V(d, 'mm'), V(a, 'mm'), V(b, 'mm'))
    : H.createCountersinkInput(V(d, 'mm'), V(a, 'mm'), V(b, 'deg'));
  hi.setPositionBySketchPoint(sp);
  if (depth === '') hi.setAllExtent(adsk.fusion.ExtentDirections.PositiveExtentDirection);
  else hi.setDistanceExtent(V(depth, 'mm'));
  hi.tipAngle = V(tip, 'deg');
  if (f.flip) hi.isDefaultDirection = false;
  hi.participantBodies = target;
  return H.add(hi)!;
}

// Fusion's own ISO metric THREAD (datum's printed thread exported as ISO 68-1, LANGUAGE.md
// §11.4) on the cylindrical face of radius r (mm) whose axis is the line through o along a
// (datum's frame, mm) and that overlaps the thread zone [lo, hi] along a the most: modeled,
// the face's full length, tagged `datum` / `thread` = '<designation> <class> <internal>'.
function thread(c: Component, name: string, internal: boolean, des: string, cls: string, r: number,
                o: number[], a: number[], lo: number, hi: number) {
  let best: BRepFace | null = null, over = 0;
  for (let i = 0; i < c.bRepBodies.count; i++) {
    const b = c.bRepBodies.item(i);
    for (let k = 0; k < b.faces.count; k++) {
      const f = b.faces.item(k), g: any = f.geometry;
      if (g.surfaceType !== adsk.core.SurfaceTypes.CylinderSurfaceType) continue;
      if (Math.abs(g.radius * 10 - r) > 1e-4) continue;
      const ax = g.axis, n = Math.hypot(ax.x, ax.y, ax.z), u = [ax.x / n, ax.y / n, ax.z / n];
      if (Math.hypot(u[1] * a[2] - u[2] * a[1], u[2] * a[0] - u[0] * a[2], u[0] * a[1] - u[1] * a[0]) > 1e-6) continue;
      const q = [g.origin.x * 10 - o[0], g.origin.y * 10 - o[1], g.origin.z * 10 - o[2]], t = dot({ x: q[0], y: q[1], z: q[2] }, a);
      if (Math.hypot(q[0] - t * a[0], q[1] - t * a[1], q[2] - t * a[2]) > 1e-4) continue;
      let t0 = 1e99, t1 = -1e99;
      for (let e = 0; e < f.edges.count; e++) {
        for (const v of [f.edges.item(e).startVertex, f.edges.item(e).endVertex]) {
          const p = v.geometry, s = (p.x * 10 - o[0]) * a[0] + (p.y * 10 - o[1]) * a[1] + (p.z * 10 - o[2]) * a[2];
          t0 = Math.min(t0, s); t1 = Math.max(t1, s);
        }
      }
      const ov = Math.min(t1, hi) - Math.max(t0, lo);
      if (ov > over + 1e-9) { best = f; over = ov; }
    }
  }
  if (!best) throw new Error('datum check: thread ' + name + ' (' + des + ' ' + cls + '): no cylindrical face of radius ' + r + ' mm on its axis in ' + c.name);
  const T = c.features.threadFeatures, info = T.createThreadInfo(internal, 'ISO Metric profile', des, cls);
  if (!info) throw new Error('datum check: Fusion has no ISO Metric profile thread ' + des + ' ' + cls + ' (thread ' + name + ')');
  const ti = T.createInput(best, info);
  ti.isModeled = true;
  ti.isFullLength = true;
  const tf = T.add(ti)!;
  tf.name = name;
  tf.attributes.add('datum', 'thread', des + ' ' + cls + ' ' + (internal ? 'internal' : 'external'));
  return tf;
}
// Every thread feature of c datum made (its `datum` / `thread` attribute).
function datumThreads(c: Component): any[] {
  const out: any[] = [];
  for (let i = 0; i < c.features.threadFeatures.count; i++) {
    const t = c.features.threadFeatures.item(i);
    if (t.attributes.itemByName('datum', 'thread')) out.push(t);
  }
  return out;
}
// A box / cylinder built where its constant moves put it (writer fold.rs): the footprint
// `uv` (polygon, model mm) or the circle `circ` = [x, y, d] on XY, extruded from `z0` up by
// `h`.
function prismAt(c: Component, name: string, uv: number[] | null, circ: number[] | null, z0: number | string, h: number | string): BRepBody[] {
  const L = (v: number | string) => V(typeof v === 'string' ? v : String(v) + ' mm', 'mm');
  const f = frame(c, c.xYConstructionPlane, name + ' sketch', [0, 0, 0], [1, 0, 0], [0, 1, 0]);
  if (uv) polyAt(f, uv);
  else if (circ) f.sk.sketchCurves.sketchCircles.addByCenterRadius(at(f, circ[0], circ[1]), circ[2] / 2 * MM);
  // A single footprint needs no high-accuracy area comparison.
  const ps = f.sk.profiles;
  const p = ps.count === 1 && ps.item(0).profileLoops.count === 1 ? ps.item(0) : profileOf(f, 1);
  const ei = c.features.extrudeFeatures.createInput(p, OP(0));
  if (z0 !== 0) ei.startExtent = adsk.fusion.OffsetStartDefinition.create(L(z0));
  ei.setDistanceExtent(false, L(h));
  return named(bodiesOf(c.features.extrudeFeatures.add(ei)!), name);
}
// Several of them with one height range, their footprints `feet` (a polygon, or a circle
// [x, y, d]) apart from each other: one sketch, one extrude, a body each.
function prismsAt(c: Component, name: string, feet: number[][], z0: number | string, h: number | string): BRepBody[] {
  const L = (v: number | string) => V(typeof v === 'string' ? v : String(v) + ' mm', 'mm');
  const f = frame(c, c.xYConstructionPlane, name + ' sketch', [0, 0, 0], [1, 0, 0], [0, 1, 0]);
  f.sk.isComputeDeferred = true;
  try {
    for (const p of feet) {
      if (p.length === 3) f.sk.sketchCurves.sketchCircles.addByCenterRadius(at(f, p[0], p[1]), p[2] / 2 * MM);
      else polyIn(f, p);
    }
  } finally { f.sk.isComputeDeferred = false; }
  const ps = f.sk.profiles, oc = adsk.core.ObjectCollection.create();
  for (let i = 0; i < ps.count; i++) oc.add(ps.item(i));
  if (oc.count !== feet.length) throw new Error('sketch ' + f.sk.name + ': ' + oc.count + ' profiles for ' + feet.length + ' footprints');
  const ei = c.features.extrudeFeatures.createInput(oc, OP(0));
  if (z0 !== 0) ei.startExtent = adsk.fusion.OffsetStartDefinition.create(L(z0));
  ei.setDistanceExtent(false, L(h));
  const bs = bodiesOf(c.features.extrudeFeatures.add(ei)!);
  if (bs.length !== feet.length) throw new Error(name + ': ' + bs.length + ' bodies for ' + feet.length + ' footprints');
  return named(bs, name);
}
// ONE move of `bs` by the constant rigid motion m = [r | t] (row-major, t in mm).
function moveM(c: Component, bs: BRepBody[], m: number[]) {
  const t = adsk.core.Matrix3D.create();
  t.setWithArray([m[0], m[1], m[2], m[3] * MM, m[4], m[5], m[6], m[7] * MM, m[8], m[9], m[10], m[11] * MM, 0, 0, 0, 1]);
  const mi = c.features.moveFeatures.createInput2(bs);
  mi.defineAsFreeMove(t);
  return c.features.moveFeatures.add(mi)!;
}

// datum Z-up → Fusion Y-up: ONE −90° turn about X ends every timeline (FUSION.md §12).
function upright(c: Component) {
  const bs: BRepBody[] = [];
  for (let i = 0; i < c.bRepBodies.count; i++) bs.push(c.bRepBodies.item(i));
  if (!bs.length) return;
  let ax: any = c.xConstructionAxis;
  const o = DESIGN.rootComponent.allOccurrencesByComponent(c);
  if (c.id !== DESIGN.rootComponent.id && o.count) ax = ax.createForAssemblyContext(o.item(0));
  const mi = c.features.moveFeatures.createInput2(bs);
  mi.defineAsRotate(ax, adsk.core.ValueInput.createByString('-90 deg'));
  c.features.moveFeatures.add(mi)!.name = 'datum Z up';
}
// c's bodies vs datum's build e = [solids, mm³, mm², box min, max, |ΔV|, |ΔA|] (FUSION.md §12):
// a surface within 1e-4 mm of datum's — the box to 1e-4 mm, the volume and area to the bounds
// that tolerance gives (export-time, `PartExpect::tolerances`).
// `zUp`: c is measured with its timeline rolled back before `upright` (checkThreads), so its box
// is turned as upright turns it — datum +Z to Fusion +Y, (x, y, z) -> (x, z, -y).
function checkPart(part: string, c: Component, e: number[], zUp = false) {
  let n = 0, vol = 0, area = 0;
  const lo = [1e99, 1e99, 1e99], hi = [-1e99, -1e99, -1e99], bs: string[] = [], bad: string[] = [];
  const mm = adsk.core.Application.get().measureManager, X1 = adsk.core.Vector3D.create(1, 0, 0), Y1 = adsk.core.Vector3D.create(0, 1, 0);
  for (let i = 0; i < c.bRepBodies.count; i++) {
    const b = c.bRepBodies.item(i), pp = b.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy);
    n += b.lumps.count; vol += pp.volume * 1000; area += pp.area * 100;
    bs.push(b.name + ' (' + (pp.volume * 1000).toFixed(4) + ' mm3' + (b.isSolid ? ')' : ', NOT a solid)'));
    if (!b.isSolid) bad.push(b.name + ' is not a solid');
    const ob = mm.getOrientedBoundingBox(b, X1, Y1), m = ob.centerPoint.asArray(), x = [ob.length, ob.width, ob.height];
    for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], (m[k] - x[k] / 2) * 10); hi[k] = Math.max(hi[k], (m[k] + x[k] / 2) * 10); }
  }
  if (zUp) { const l = lo.slice(), h = hi.slice(); lo[1] = l[2]; hi[1] = h[2]; lo[2] = -h[1]; hi[2] = -l[1]; }
  const off = (a: number, b: number, t: number) => !(Math.abs(a - b) <= t);
  const f = (q: number[]) => '(' + q.map((v) => v.toFixed(4)).join(', ') + ')';
  if (n !== e[0]) bad.push(n + ' solid(s) in ' + bs.length + ' bodies, datum built ' + e[0]);
  if (off(vol, e[1], e[9])) bad.push('volume ' + vol.toFixed(6) + ' mm3, datum ' + e[1].toFixed(6) + ' (within ' + e[9] + ')');
  if (off(area, e[2], e[10])) bad.push('area ' + area.toFixed(6) + ' mm2, datum ' + e[2].toFixed(6) + ' (within ' + e[10] + ')');
  if ([0, 1, 2].some((k) => off(lo[k], e[3 + k], 1e-4) || off(hi[k], e[6 + k], 1e-4)))
    bad.push('box ' + f(lo) + '..' + f(hi) + ' mm, datum ' + f(e.slice(3, 6)) + '..' + f(e.slice(6, 9)));
  if (bad.length) throw new Error('datum check: part ' + part + ' does not match datum\'s geometry: ' + bad.join('; ') + ' — its bodies: ' + bs.join(', '));
  const r6 = (v: number) => +v.toFixed(6);
  return { part, solids: n, bodies: bs.length, volume_mm3: r6(vol), area_mm2: r6(area), min: lo.map(r6), max: hi.map(r6),
    datum: { solids: e[0], volume_mm3: e[1], area_mm2: e[2], min: e.slice(3, 6), max: e.slice(6, 9), tol_volume_mm3: e[9], tol_area_mm2: e[10] } };
}
// checkPart of a part with datum's ISO threads (e[11]: how many, LANGUAGE.md §11.4): each one's
// type, designation, class and modeling as datum made it, then its bodies measured BEFORE the
// threads — datum's build is the plain cylinder / bore; a modeled thread is compared by its
// parameters, never by its helix. Only the timeline marker moves (to the first thread and back):
// no feature is edited, which would roll the timeline back through the features after it (cloud
// Fusion refuses that: "Didn't roll editing feature back"). The marker there is before `upright`
// too, so the box is turned as upright turns it.
function checkThreads(part: string, c: Component, e: number[]) {
  const ths = datumThreads(c), bad: string[] = [];
  if (ths.length !== e[11]) bad.push(ths.length + ' datum thread feature(s), datum made ' + e[11]);
  for (const t of ths) {
    const want = t.attributes.itemByName('datum', 'thread').value, i = t.threadInfo;
    const got = i.threadDesignation + ' ' + i.threadClass + ' ' + (i.isInternal ? 'internal' : 'external');
    if (got !== want || i.threadType !== 'ISO Metric profile' || !t.isModeled) bad.push('thread ' + t.name + ' is ' + i.threadType + ' ' + got + (t.isModeled ? '' : ' (not modeled)') + ', datum made ISO Metric profile ' + want + ' (modeled)');
  }
  if (bad.length) throw new Error('datum check: part ' + part + ' does not match datum\'s threads: ' + bad.join('; '));
  if (!ths.length) return Object.assign(checkPart(part, c, e), { threads: 0 });
  const tl = DESIGN.timeline, was = tl.markerPosition;
  tl.markerPosition = Math.min(...ths.map((t) => t.timelineObject.index));
  try { return Object.assign(checkPart(part, c, e, true), { threads: ths.length }); } finally { tl.markerPosition = was; }
}
// The frozen bodies of a saved part are the ones datum builds now: the stamps of their exact
// geometry (`datum` / `frozen`, FUSION.md §14.1) in timeline order. checkPart cannot tell a hole
// moved inside a frozen plate.
function checkFrozen(part: string, want: string[]) {
  const tl: any = DESIGN.timeline, got: any[] = [];
  for (let i = 0; i < tl.count; i++) { const e: any = tl.item(i).entity; if (e && e.objectType === adsk.fusion.BaseFeature.classType()) got.push(e); }
  if (got.length !== want.length) throw new Error('datum check: part ' + part + ' has ' + got.length + ' frozen bodies, datum built ' + want.length);
  got.forEach((e, i) => {
    const a = e.attributes.itemByName('datum', 'frozen');
    if (!a) throw new Error('datum check: part ' + part + ' was saved by a datum that did not stamp the exact geometry of its frozen body ' + e.name + ', so it is compared with a new build once');
    if (a.value !== want[i]) throw new Error('datum check: part ' + part + ': its frozen body ' + e.name + ' has another geometry than datum\'s');
  });
}
// The letters of a saved part are the ones datum sets now, where it sets them: the stamps `letters`
// put on its sketches, in timeline order. checkPart cannot tell "12" from "21".
function checkLetters(part: string, want: string[]) {
  const tl: any = DESIGN.timeline, got: string[] = [];
  for (let i = 0; i < tl.count; i++) {
    const e: any = tl.item(i).entity;
    const a = e && e.objectType === adsk.fusion.Sketch.classType() ? e.attributes.itemByName('datum', 'letters') : null;
    if (a) got.push(a.value);
  }
  if (got.join() !== want.join()) throw new Error('datum check: part ' + part + ': its text has other letters than datum\'s: no parameter moves a letter');
}

// ---- components and measuring ------------------------------------------------------
// A placement: rotation basis columns (x, y, z axes) and a translation (mm).
function M(x: number[], y: number[], z: number[], t: number[]) {
  const m = adsk.core.Matrix3D.create();
  m.setWithCoordinateSystem(P(t[0], t[1], t[2]), adsk.core.Vector3D.create(x[0], x[1], x[2]),
    adsk.core.Vector3D.create(y[0], y[1], y[2]), adsk.core.Vector3D.create(z[0], z[1], z[2]));
  return m;
}
function measure(b: BRepBody) {
  const pp = b.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy);
  const bb = b.boundingBox, c = pp.centerOfMass;
  const r = (v: number) => +(v * 10).toFixed(4);
  return { name: b.name, volume_mm3: +(pp.volume * 1000).toFixed(4), area_mm2: +(pp.area * 100).toFixed(4),
    centroid: [r(c.x), r(c.y), r(c.z)], min: [r(bb.minPoint.x), r(bb.minPoint.y), r(bb.minPoint.z)],
    max: [r(bb.maxPoint.x), r(bb.maxPoint.y), r(bb.maxPoint.z)], faces: b.faces.count, edges: b.edges.count };
}
// Every occurrence the script places carries the script's own id (an attribute of the native
// occurrence, so every instance of a sub-assembly sees it): members are found by it, never by
// Fusion's listing order (it lists the occurrences addNewComponent made first).
function tag(o: Occurrence, k: number) { o.attributes.add('datum', 'occurrence', String(k)); }
function tagOf(o: Occurrence): string {
  const n = o.nativeObject || o;
  const a = n.attributes.itemByName('datum', 'occurrence');
  return a ? a.value : '';
}
// The occurrence at a path of script ids from the root, in the root's (world) context.
function occAt(path: number[]): Occurrence {
  let list = DESIGN.rootComponent.occurrences.asList, o: Occurrence | null = null;
  for (const k of path) {
    o = null;
    for (let i = 0; i < list.count && !o; i++) if (tagOf(list.item(i)) === String(k)) o = list.item(i);
    if (!o) throw new Error('no occurrence with the script id ' + k + ' (path ' + path.join('/') + ')');
    list = o.childOccurrences;
  }
  return o!;
}
// Every body, in world coordinates: the root's own, then per member occurrence.
function measureAll(members: [string, number[]][]) {
  const out: any[] = [];
  const root = DESIGN.rootComponent;
  for (let i = 0; i < root.bRepBodies.count; i++) out.push(measure(root.bRepBodies.item(i)));
  for (const [name, path] of members) {
    const o = occAt(path);
    for (let i = 0; i < o.bRepBodies.count; i++) { const m: any = measure(o.bRepBodies.item(i)); m.occurrence = name; m.component = o.component.name; out.push(m); }
  }
  return out;
}
// Every component's own bodies in its OWN frame (what `datum export` writes per part).
function measureParts() {
  const out: any[] = [];
  const root = DESIGN.rootComponent, all = DESIGN.allComponents;
  for (let i = 0; i < all.count; i++) {
    const c = all.item(i);
    if (c.id === root.id) continue;
    for (let j = 0; j < c.bRepBodies.count; j++) { const m: any = measure(c.bRepBodies.item(j)); m.component = c.name; out.push(m); }
  }
  return out;
}
// ---- joint origins on the part's geometry (docs/targets/JOINTS.md §5) ----------------
// What the part's joint origins sit on (the script's report: `joint_origins`).
const JO_REPORT: any = { circle: 0, plane: 0, origin: [] as string[], kept: 0, removed: [] as string[] };
// The edge / face a joint frame sits on (mm, Fusion frame): k 1 = the circular edge datum's
// build has there (centre p, normal ±n, radius r), else any circular edge centred on the
// frame's axis (o, z) — nearest along it, then the larger; k 2 (or no circle) = a planar face
// with normal ±z through o (the one whose box holds o, else the nearest). Fusion merges faces
// a kernel boolean may leave split (an edge datum's build has can be gone): hence the search.
function anchorEntity(c: Component, k: number, p: number[], n: number[], r: number, o: number[], z: number[]): any {
  const dt = (a: number[], b: number[]) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const sb = (a: number[], b: number[]) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  let best: any = null, bk = [Infinity, Infinity];
  if (k === 1) {
    for (let i = 0; i < c.bRepBodies.count; i++) {
      const b = c.bRepBodies.item(i)!;
      for (let j = 0; j < b.edges.count; j++) {
        const e = b.edges.item(j)!, g: any = e.geometry;
        if (g.objectType !== adsk.core.Circle3D.classType() && g.objectType !== adsk.core.Arc3D.classType()) continue;
        if (Math.abs(dt(g.normal.asArray(), z)) < 1 - 1e-6) continue;
        const cc = g.center.asArray().map((v: number) => v * 10), d = sb(o, cc), al = dt(d, z);
        if (Math.hypot(d[0] - al * z[0], d[1] - al * z[1], d[2] - al * z[2]) > 1e-3) continue;
        const exact = Math.hypot(...sb(cc, p)) <= 1e-3 && Math.abs(g.radius * 10 - r) <= 1e-3;
        const key = exact ? [-1, 0] : [Math.abs(al), -g.radius];
        if (key[0] < bk[0] - 1e-6 || (Math.abs(key[0] - bk[0]) <= 1e-6 && key[1] < bk[1] - 1e-6)) { bk = key; best = e; }
      }
    }
    if (best) return best;
  }
  for (let i = 0; i < c.bRepBodies.count; i++) {
    const b = c.bRepBodies.item(i)!;
    for (let j = 0; j < b.faces.count; j++) {
      const f = b.faces.item(j)!, g: any = f.geometry;
      if (g.objectType !== adsk.core.Plane.classType()) continue;
      const nv = g.normal.asArray();
      if (Math.abs(dt(nv, z)) < 1 - 1e-6) continue;
      const q = g.origin.asArray().map((v: number) => v * 10);
      if (Math.abs(dt(sb(o, q), nv)) > 1e-3) continue;
      const lo = f.boundingBox.minPoint.asArray(), hi = f.boundingBox.maxPoint.asArray();
      let d = 0;
      for (let m = 0; m < 3; m++) d += Math.max(lo[m] * 10 - o[m], 0, o[m] - hi[m] * 10) ** 2;
      if (d < bk[0]) { bk = [d, 0]; best = f; }
    }
  }
  return best;
}
// Group g of a part's build starts here: its hash and the timeline position, kept in the
// design (`datum` / `marks`) for a rebuild that resumes after the unchanged groups (§14.3).
// A stage has one private array. Only its last mark crosses the attributes API.
// On resume discard the old suffix once, retaining the prefix before this stage.
function TLM(g: number, h: string, flush = false) {
  let m: any[] = (TLM as any).rows;
  if (!m) {
    const a = g ? DESIGN.attributes.itemByName('datum', 'marks') : null;
    m = a ? JSON.parse(a.value).filter((x: any) => x[0] < g) : [];
    (TLM as any).rows = m;
  }
  m.push([g, h, DESIGN.timeline.markerPosition]);
  if (flush) DESIGN.attributes.add('datum', 'marks', JSON.stringify(m));
}
// Kept joint origins (FUSION.md §14.3).
let JO_EXIST: any[] = [];
function joSnapshot(c: Component) {
  DESIGN.timeline.moveToEnd();
  JO_EXIST = [];
  for (let i = 0; i < c.jointOrigins.count; i++) {
    const j: any = c.jointOrigins.item(i)!, a = j.attributes.itemByName('datum', 'site');
    JO_EXIST.push({ tmp: 'datum-kept ' + i, key: a ? a.value : null, name: j.name, used: false });
  }
  for (let i = 0; i < JO_EXIST.length; i++) c.jointOrigins.item(i)!.name = JO_EXIST[i].tmp;
}
// A row's kept joint origin (FUSION.md §14.4): by its site key, else by the key an older export
// stamped (`<joint>#base`), else — not stamped — by its name or the older `datum:<k>` name.
function joExisting(name: string, key: string, r: any[] = []): string | null {
  const lk: string = r[22] || '', ln: string = r[23] || '';
  let hit: any = null;
  for (const want of [(e: any) => !!key && e.key === key, (e: any) => !!lk && e.key === lk,
    (e: any) => e.key === null && (e.name === name || (!!ln && e.name === ln))]) {
    for (const e of JO_EXIST) if (!e.used && want(e)) { hit = e; break; }
    if (hit) break;
  }
  if (hit) hit.used = true;
  return hit ? hit.tmp : null;
}
// Rows [name, k, p, n, r, o, z, x, ox, oy, oz, key, older key, older name]: joint origins on datum's frames (JOINTS.md §5).
// `keep`: the joint origins no row names stay (an edit re-points only the rows that moved).
function jointOrigins(c: Component, rows: any[], keep = false) {
  const dt = (a: number[], b: number[]) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cr = (a: number[], b: number[]) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const sc = (a: number[], s: number) => a.map((v) => v * s);
  const bad = (name: string, jo: any) => { throw new Error('datum check: joint origin ' + name + ' of ' + c.name + ' is not datum\'s frame: ' + JSON.stringify(jo.transform.asArray())); };
  joSnapshot(c);
  let lines: any = null, exN: string | null = null;
  const EX = (): any => (exN === null ? null : c.jointOrigins.itemByName(exN));
  const roll = (b: boolean) => { const j = EX(); if (j) j.timelineObject.rollTo(b); return EX(); };
  const off0 = (jo: any, a: string, f: boolean, off: string[]) => {
    if (jo.isFlipped !== f) jo.isFlipped = f;
    // (the wipe left them at zero: setting that again costs as much as a change)
    const ps = [jo.angle, jo.offsetX, jo.offsetY, jo.offsetZ], es = [a, ...off];
    setAll(ps.map((p: any, i: number): [any, string] => [p, es[i]]).filter(([p, e]) => p.expression !== e));
  };
  const done = (jo: any, name: string, key: string) => {
    if (exN !== null) { jo = roll(false); exN = name; }
    jo.name = name;
    if (key) { jo.attributes.add('datum', 'site', key); jo.attributes.add('datum', 'attach', 'stable datum attach point: joint outside parts here (FUSION.md 14.4)'); }
    return jo;
  };
  const onPoint = (name: string, key: string, mk: () => any, o: number[], z: number[], x: number[], off: any[]) => {
    if (!lines) lines = c.sketches.add(c.xYConstructionPlane)!;
    const L = (v: number[]) => { const l = lines.sketchCurves.sketchLines.addByTwoPoints(P(0, 0, 0), P(10 * v[0], 10 * v[1], 10 * v[2])); l.isConstruction = true; return l; };
    let jo: any;
    if (exN !== null) {
      const lz = L(z), lx = L(x), gm = mk();
      try { EX().geometry = gm; } catch (err) { const now = EX().geometry; if (!now || now.geometryType !== gm.geometryType) throw err; }
      EX().zAxisEntity = lz; EX().xAxisEntity = lx;
      off0(EX(), '0 deg', false, ['0 mm', '0 mm', '0 mm']);
      jo = roll(false);
    } else {
      const i = c.jointOrigins.createInput(mk());
      i.zAxisEntity = L(z); i.xAxisEntity = L(x);
      jo = c.jointOrigins.add(i)!;
    }
    const t0 = jo.transform.asArray(), axs = [0, 1, 2].map((q) => [t0[q], t0[4 + q], t0[8 + q]]), p0 = [t0[3] * 10, t0[7] * 10, t0[11] * 10];
    const want = [x, cr(z, x), z];
    if (exN !== null) jo = roll(true);
    const set: [any, string][] = [];
    for (let q = 0; q < 3; q++) {
      const s = dt(axs[q], want[q]);
      if (Math.abs(Math.abs(s) - 1) > 1e-9) bad(name, jo);
      const v = off[q], at = dt(p0, axs[q]), fix = Math.abs(at) > 1e-9 ? ' - (' + at + ' mm)' : '';
      const e = typeof v === 'number' ? (s * v - at) + ' mm' : (s > 0 ? X(v, 'mm') : neg(X(v, 'mm'))) + fix;
      set.push([q === 0 ? jo.offsetX : q === 1 ? jo.offsetY : jo.offsetZ, e]);
    }
    setAll(set);
    jo = done(jo, name, key);
    const t = jo.transform.asArray(), to = [t[3] * 10, t[7] * 10, t[11] * 10];
    if (Math.hypot(to[0] - o[0], to[1] - o[1], to[2] - o[2]) > 1e-4 || dt([t[0], t[4], t[8]], x) < 1 - 1e-9 || dt([t[2], t[6], t[10]], z) < 1 - 1e-9) bad(name, jo);
  };
  for (const r of rows) {
    const name: string = r[0], k: number = r[1], p = r.slice(2, 5), n = r.slice(5, 8), o = r.slice(9, 12), z = r.slice(12, 15), x = r.slice(15, 18), exs = r.slice(18, 21), key: string = r[21] || '';
    exN = joExisting(name, key, r);
    if (exN !== null) { JO_REPORT.kept++; roll(true); lines = c.sketches.add(c.xYConstructionPlane)!; }
    const ent = () => anchorEntity(c, k, p, n, r[8], o, z);
    const e = k ? ent() : null;
    if (!e) {
      JO_REPORT.origin.push(name);
      onPoint(name, key, () => adsk.fusion.JointGeometry.createByPoint(c.originConstructionPoint)!, o, z, x, exs);
      continue;
    }
    if (e.objectType !== adsk.fusion.BRepEdge.classType()) {
      JO_REPORT.plane++;
      const onFace = () => {
        const sk = c.sketches.add(exN === null ? e : ent())!, pts = sk.project(c.originConstructionPoint)!;
        return adsk.fusion.JointGeometry.createByPoint(pts.item(0) as any)!;
      };
      onPoint(name, key, onFace, o, z, x, [exs[0], exs[1], dt(o, z)]);
      continue;
    }
    const g: any = adsk.fusion.JointGeometry.createByCurve(e, adsk.fusion.JointKeyPointTypes.CenterKeyPoint);
    JO_REPORT.circle++;
    const go = g.origin.asArray().map((v: number) => v * 10), gz = g.primaryAxisVector.asArray(), gx = g.secondaryAxisVector.asArray(), gy = cr(gz, gx);
    let ax = [gx, gy, gz];
    if (Math.abs(Math.abs(dt(z, gz)) - 1) <= 1e-6) {
      if (dt(z, gz) < 0) ax = [gx, sc(gy, -1), sc(gz, -1)];
    } else throw new Error('datum check: joint origin ' + name + ' of ' + c.name + ': its axis is not its entity\'s');
    const flip = ax[2] !== gz;
    const ang = Math.atan2(dt(x, ax[1]), dt(x, ax[0])), cs = Math.cos(ang), sn = Math.sin(ang);
    const X1 = [0, 1, 2].map((q) => cs * ax[0][q] + sn * ax[1][q]), Y1 = [0, 1, 2].map((q) => -sn * ax[0][q] + cs * ax[1][q]);
    const d = [o[0] - go[0], o[1] - go[1], o[2] - go[2]];
    const make = (fl: boolean, a: number, off: number[], prev: any) => {
      let jo: any;
      const as = (a * 180 / Math.PI) + ' deg', os = off.map((v) => v + ' mm');
      if (exN !== null) {
        roll(true);
        const e2 = ent();
        if (!e2) bad(name, EX());
        const g2: any = adsk.fusion.JointGeometry.createByCurve(e2, adsk.fusion.JointKeyPointTypes.CenterKeyPoint);
        EX().geometry = g2;
        // Its axes along the edge's own (Fusion refuses `null`, and an axis it keeps from where
        // it sat before — a face's sketch lines, the wipe's construction axes — would override
        // the edge's): the frame is then the edge's, as a joint origin made on it has.
        const L = (v: number[]) => { const l = lines.sketchCurves.sketchLines.addByTwoPoints(P(0, 0, 0), P(10 * v[0], 10 * v[1], 10 * v[2])); l.isConstruction = true; return l; };
        EX().zAxisEntity = L(g2.primaryAxisVector.asArray()); EX().xAxisEntity = L(g2.secondaryAxisVector.asArray());
        off0(EX(), as, fl, os);
        jo = roll(false);
      } else {
        if (prev) prev.deleteMe();
        const i = c.jointOrigins.createInput(g), V = (s: string) => adsk.core.ValueInput.createByString(s);
        i.isFlipped = fl; i.angle = V(as); i.offsetX = V(os[0]); i.offsetY = V(os[1]); i.offsetZ = V(os[2]);
        jo = c.jointOrigins.add(i)!;
      }
      const t = jo.transform.asArray();
      return { jo, fl, a, off, o: [t[3] * 10, t[7] * 10, t[11] * 10], x: [t[0], t[4], t[8]], y: [t[1], t[5], t[9]], z: [t[2], t[6], t[10]] };
    };
    const again = (m: any, fl: boolean, a: number, off: number[]) => make(fl, a, off, m.jo);
    let m = make(flip, ang, [dt(d, X1), dt(d, Y1), dt(d, ax[2])], null);
    if (dt(m.z, z) < 0) m = again(m, !m.fl, m.a, m.off);
    if (dt(m.x, x) < 1 - 1e-12) {
      const da = Math.atan2(dt(x, m.y), dt(x, m.x)), a0 = m.a;
      m = again(m, m.fl, a0 + da, m.off);
      if (dt(m.x, x) < 1 - 1e-9) m = again(m, m.fl, a0 - da, m.off);
    }
    const dd = [o[0] - m.o[0], o[1] - m.o[1], o[2] - m.o[2]];
    if (Math.hypot(dd[0], dd[1], dd[2]) > 1e-6) m = again(m, m.fl, m.a, [m.off[0] + dt(dd, m.x), m.off[1] + dt(dd, m.y), m.off[2] + dt(dd, m.z)]);
    const jo = done(m.jo, name, key);
    if (Math.hypot(m.o[0] - o[0], m.o[1] - o[1], m.o[2] - o[2]) > 1e-4 || dt(m.x, x) < 1 - 1e-9 || dt(m.z, z) < 1 - 1e-9) bad(name, jo);
  }
  DESIGN.timeline.moveToEnd();
  for (const e of JO_EXIST) if (!e.used) { if (keep) c.jointOrigins.itemByName(e.tmp)!.name = e.name; else { JO_REPORT.removed.push(e.name); c.jointOrigins.itemByName(e.tmp)!.deleteMe(); } }
}
// An UPDATE (FUSION.md §14): every joint origin of `rows` there (key, else name) at datum's frame.
// `collect`: the rows whose joint origin is missing or elsewhere are returned, not refused.
function checkJointOrigins(c: Component, rows: any[], collect = false): any[] {
  joSnapshot(c);
  const dt = (a: number[], b: number[]) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const out: any[] = [];
  for (const r of rows) {
    const name: string = r[0], o = r.slice(9, 12), z = r.slice(12, 15), x = r.slice(15, 18), key: string = r[21] || '';
    const tmp = joExisting(name, key, r), jo = tmp === null ? null : c.jointOrigins.itemByName(tmp);
    if (!jo && collect) { out.push(r); continue; }
    if (!jo) throw new Error('datum check: joint origin ' + name + ' of ' + c.name + ' is missing');
    const t = jo.transform.asArray(), to = [t[3] * 10, t[7] * 10, t[11] * 10];
    const off = Math.hypot(to[0] - o[0], to[1] - o[1], to[2] - o[2]) > 1e-4 || dt([t[0], t[4], t[8]], x) < 1 - 1e-9 || dt([t[2], t[6], t[10]], z) < 1 - 1e-9;
    if (off && collect) { out.push(r); continue; }
    if (off)
      throw new Error('datum check: joint origin ' + name + ' of ' + c.name + ' is not datum\'s frame: ' + JSON.stringify(t));
    jo.name = name;
    if (key) { jo.attributes.add('datum', 'site', key); jo.attributes.add('datum', 'attach', 'stable datum attach point: joint outside parts here (FUSION.md 14.4)'); }
    JO_REPORT.kept++;
  }
  for (const e of JO_EXIST) { const j = c.jointOrigins.itemByName(e.tmp); if (j) j.name = e.name; }
  return out;
}
function paramReport() {
  const r: any[] = [];
  for (const k of Object.keys(NAMES)) {
    const p = DESIGN.userParameters.itemByName(NAMES[k])!;
    r.push({ datum: k, fusion: NAMES[k], expression: p.expression, value: p.value });
  }
  return r;
}
"#;

/// The prelude's `datumName` (a user parameter's datum name: its `datum` / `name` attribute,
/// else an older export's `datum: <name>` comment) for a script that carries no prelude.
pub(crate) const DATUM_NAME_FN: &str = "function datumName(p: any): string | null { const a = p.attributes ? p.attributes.itemByName('datum', 'name') : null; if (a) return a.value; const m = /^datum: ([^;]+)/.exec(p.comment); return m ? m[1] : null; }\n";

/// One top-level declaration of [`PRELUDE`] with the comment lines above it; `name` is the
/// declared function / interface (`None`: a type alias or a global, always kept).
struct Chunk {
    name: Option<&'static str>,
    text: String,
}

/// [`PRELUDE`] split into its top-level declarations, in order.
fn chunks() -> Vec<Chunk> {
    let mut out: Vec<Chunk> = Vec::new();
    let mut pending = String::new();
    for line in PRELUDE.lines() {
        if line.starts_with("//") {
            pending.push_str(line);
            pending.push('\n');
            continue;
        }
        let decl = ["function ", "interface "]
            .iter()
            .find_map(|k| line.strip_prefix(k))
            .and_then(|rest| {
                rest.split(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
                    .next()
            })
            .filter(|n| !n.is_empty());
        let top = decl.is_some()
            || ["type ", "const ", "let "]
                .iter()
                .any(|k| line.starts_with(k))
            || line.is_empty();
        match (top, out.last_mut()) {
            (false, Some(last)) => {
                last.text.push_str(&pending);
                pending.clear();
                last.text.push_str(line);
                last.text.push('\n');
            }
            _ => {
                let mut text = std::mem::take(&mut pending);
                text.push_str(line);
                text.push('\n');
                out.push(Chunk { name: decl, text });
            }
        }
    }
    if let (false, Some(last)) = (pending.is_empty(), out.last_mut()) {
        last.text.push_str(&pending);
    }
    out
}

/// Whether `text` calls `name` (a function: `name(`), or names it (an interface, whose
/// name starts upper-case), as a whole word.
fn uses(text: &str, name: &str) -> bool {
    let word = |c: Option<char>| c.is_some_and(|c| c.is_ascii_alphanumeric() || c == '_');
    text.match_indices(name).any(|(i, _)| {
        let before = text[..i].chars().next_back();
        let after = text[i + name.len()..].chars().next();
        !word(before)
            && !word(after)
            && (after == Some('(') || name.starts_with(char::is_uppercase))
    })
}

/// The part of [`PRELUDE`] a script whose own code is `body` needs: every type alias and
/// global, and every helper `body` uses, transitively — in the prelude's order.
pub(crate) fn prelude_for(body: &str) -> String {
    let chunks = chunks();
    let mut keep: Vec<bool> = chunks.iter().map(|c| c.name.is_none()).collect();
    let mut frontier: Vec<String> = vec![body.to_string()];
    while let Some(text) = frontier.pop() {
        for (i, c) in chunks.iter().enumerate() {
            if let (false, Some(n)) = (keep[i], c.name) {
                if uses(&text, n) {
                    keep[i] = true;
                    frontier.push(c.text.clone());
                }
            }
        }
    }
    chunks
        .iter()
        .zip(&keep)
        .filter(|(_, k)| **k)
        .map(|(c, _)| c.text.as_str())
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_prelude_splits_into_named_helpers_and_keeps_what_is_called() {
        let names: Vec<&str> = chunks().iter().filter_map(|c| c.name).collect();
        for n in [
            "P",
            "N",
            "E",
            "X",
            "V",
            "param",
            "frame",
            "Frame",
            "pin",
            "rect",
            "chain",
            "measureAll",
        ] {
            assert!(names.contains(&n), "{n} in {names:?}");
        }
        // Nothing is lost by the split.
        let all: String = chunks().iter().map(|c| c.text.as_str()).collect();
        assert_eq!(all.trim_end(), PRELUDE.trim_end());
        let p = prelude_for("const f = frame(root, p, 'n', [0,0,0], [1,0,0], [0,1,0]); rect(f, 0, 0, 1, 1, '', '', '{w}', '{d}');");
        assert!(p.contains("function rect(") && p.contains("function pin("));
        assert!(p.contains("function X(") && p.contains("interface Frame"));
        assert!(!p.contains("function chain(") && !p.contains("function hole("));
        assert!(p.contains("type Design ="));
        // the standalone copy is the prelude's helper, verbatim
        assert!(PRELUDE.contains(DATUM_NAME_FN));
    }
}
