// The scripts of a part with a frozen body, run against a FAKE of the few Fusion objects they
// use (docs/targets/FUSION.md §14.3). Started by tests/fusion_frozen_edit.rs (`--ignored`) with
// the directory the scripts are in. No Fusion, no network.
//
// The frozen body is built by the build script's own functions; its volume, area and faces are
// computed from what they define (planes with straight and circular edges, cylinders, Bezier
// patches). The other timeline items, a sketch and an extrude with a dimension, are written down
// here.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { stripTypeScriptTypes } from 'node:module';
import { join } from 'node:path';
import vm from 'node:vm';

const dir = process.argv[2];
const text = (name) => readFileSync(join(dir, name), 'utf8');

// ---- the fake ---------------------------------------------------------------------
const named = (space, name, props = {}) => ({ ...props, objectType: `adsk::${space}::${name}` });
const collection = (rows) => ({ count: rows.length, item: (i) => rows[i], rows });
const attributes = () => {
  const m = new Map();
  return {
    add: (g, n, value) => { const a = { groupName: g, name: n, value, deleteMe: () => m.delete(g + '/' + n) }; m.set(g + '/' + n, a); return a; },
    itemByName: (g, n) => m.get(g + '/' + n) ?? null,
  };
};
const xyz = (x, y, z) => ({ x, y, z });
const minus = (a, b) => xyz(a.x - b.x, a.y - b.y, a.z - b.z);
const dot = (a, b) => a.x * b.x + a.y * b.y + a.z * b.z;
const cross = (a, b) => xyz(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
// A Bezier curve's point and derivative at t (de Casteljau).
const bezier = (ps, t) => {
  const mix = (a, b) => xyz(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z));
  const n = ps.length - 1;
  while (ps.length > 2) ps = ps.slice(1).map((p, i) => mix(ps[i], p));
  const d = minus(ps[1], ps[0]);
  return [mix(ps[0], ps[1]), xyz(n * d.x, n * d.y, n * d.z)];
};

class BodyDefinition {
  constructor() {
    this.vertices = []; this.edges = []; this.faces = [];
    const loops = (face) => ({ add: () => { const l = []; face.loops.push(l); return { bRepCoEdgeDefinitions: { add: (e, opposed) => l.push([e, opposed]) } }; } });
    const face = (geometry, reversed) => { const f = { geometry, reversed, loops: [] }; this.faces.push(f); return { loopDefinitions: loops(f) }; };
    this.lumpDefinitions = { add: () => ({ shellDefinitions: { add: () => ({ faceDefinitions: { add: face } }) } }) };
  }
  createVertexDefinition(p) { const v = { geometry: p }; this.vertices.push(v); return v; }
  createEdgeDefinitionByCurve(startVertex, endVertex, geometry) {
    const d = minus(endVertex.geometry, startVertex.geometry);
    const length = geometry.radius ? 2 * Math.PI * geometry.radius : Math.hypot(d.x, d.y, d.z);
    const e = { startVertex, endVertex, geometry, length }; this.edges.push(e); return e;
  }
  // (area, centroid, ∫ x·n dA) of a face
  measure(f) {
    if (f.geometry.poles) {
      // a whole Bezier patch, its poles u-major, by Gauss's rule (3 points) on each of 16 strips
      const { nv, poles } = f.geometry, rows = Array.from({ length: poles.length / nv }, (_, i) => poles.slice(i * nv, (i + 1) * nv));
      const at = Array.from({ length: 48 }, (_, i) => [(Math.floor(i / 3) + 0.5 + (i % 3 - 1) * Math.sqrt(0.15)) / 16, [5, 8, 5][i % 3] / 288]);
      let area = 0, flux = 0, m = xyz(0, 0, 0);
      for (const [u, wu] of at) for (const [v, wv] of at) {
        const [p, du] = bezier(rows.map((r) => bezier(r, v)[0]), u);
        const dv = bezier(rows[0].map((_, k) => bezier(rows.map((r) => r[k]), u)[0]), v)[1];
        const n = cross(du, dv), a = wu * wv * Math.hypot(n.x, n.y, n.z);
        area += a; flux += wu * wv * dot(p, n); m = xyz(m.x + a * p.x, m.y + a * p.y, m.z + a * p.z);
      }
      return [area, xyz(m.x / area, m.y / area, m.z / area), (f.reversed ? -1 : 1) * flux];
    }
    if (f.geometry.radius) {
      const c = f.loops.map((l) => l[0][0].geometry.center), h = minus(c[0], c[1]);
      const area = 2 * Math.PI * f.geometry.radius * Math.hypot(h.x, h.y, h.z);
      const mid = xyz((c[0].x + c[1].x) / 2, (c[0].y + c[1].y) / 2, (c[0].z + c[1].z) / 2);
      return [area, mid, (f.reversed ? -1 : 1) * f.geometry.radius * area];
    }
    let area = 0, m = xyz(0, 0, 0);
    f.loops.forEach((l, k) => {
      const g = l[0][0].geometry, ps = l.map(([e, o]) => (o ? e.endVertex : e.startVertex).geometry);
      // a rectangle's area and centre, or a circle's; every loop but the first is a hole
      const [u, v] = [minus(ps[1] ?? ps[0], ps[0]), minus(ps[3] ?? ps[0], ps[0])];
      const a = (k ? -1 : 1) * (g.radius ? Math.PI * g.radius ** 2 : Math.sqrt(dot(u, u) * dot(v, v)));
      const c = g.center ?? xyz(...['x', 'y', 'z'].map((q) => ps.reduce((s, p) => s + p[q], 0) / ps.length));
      area += a; m = xyz(m.x + a * c.x, m.y + a * c.y, m.z + a * c.z);
    });
    return [area, xyz(m.x / area, m.y / area, m.z / area), area * dot(f.geometry.origin, f.geometry.normal)];
  }
  createBody() {
    const ms = this.faces.map((f) => this.measure(f));
    return {
      name: '', isSolid: true,
      area: ms.reduce((s, m) => s + m[0], 0), volume: ms.reduce((s, m) => s + m[2], 0) / 3,
      faces: collection(this.faces.map((f, k) => ({ geometry: f.geometry, isParamReversed: f.reversed, area: ms[k][0], centroid: ms[k][1] }))),
      edges: collection(this.edges), vertices: collection(this.vertices),
    };
  }
}

const point = { create: xyz };
const kind = (space, name) => ({ classType: () => `adsk::${space}::${name}` });
const adsk = {
  core: {
    Point3D: point, Vector3D: point,
    Line3D: { create: (a, b) => named('core', 'Line3D', { a, b }) },
    Circle3D: { createByCenter: (center, normal, radius) => named('core', 'Circle3D', { center, normal, radius }) },
    Plane: { create: (origin, normal) => named('core', 'Plane', { origin, normal }) },
    Cylinder: { create: (origin, axis, radius) => named('core', 'Cylinder', { origin, axis, radius }) },
    NurbsSurface: {
      create: (du, dv, nu, nv, poles, ku, kv, weights, pu, pv) =>
        named('core', 'NurbsSurface', { nv, poles, getData: () => [true, du, dv, nu, nv, poles, ku, kv, weights, pu, pv] }),
    },
  },
  fusion: {
    BRepBodyDefinition: { create: () => new BodyDefinition() },
    Sketch: kind('fusion', 'Sketch'), MoveFeature: kind('fusion', 'MoveFeature'), BaseFeature: kind('fusion', 'BaseFeature'),
  },
};

// A script of the export without its last line, which runs it: its functions.
function load(source) {
  const context = vm.createContext({ adsk, atob, console });
  const body = stripTypeScriptTypes(source).replace(/\nrun\(\);\s*$/, '\n');
  vm.runInContext(body, context);
  return (code, globals = {}) => { Object.assign(context, globals); return vm.runInContext(code, context); };
}

// A design as the build script `name`.ts makes it: sketch, frozen plate (by the script's own
// functions), the nose's extrude of length `nose`, the turn upright. `letters`: the stamp of the
// letters the sketch holds.
function design(name, nose, letters) {
  const items = [], bodies = [], parameters = [];
  const push = (e) => { e.timelineObject = { index: items.length }; e.attributes = attributes(); items.push(e); return e; };
  const d = {
    timeline: { count: 0, item: (i) => ({ entity: items[i] }) },
    userParameters: { count: 0 }, attributes: attributes(), computeAll() {},
    rootComponent: {
      get bRepBodies() { return { ...collection(bodies), add: (b, bf) => { bodies.push(b); bf.sourceBodies.push({ ...b }); return b; } }; },
      get modelParameters() { return collection(parameters); },
      features: { baseFeatures: { add: () => push(named('fusion', 'BaseFeature', {
        sourceBodies: [], startEdit() {}, finishEdit() { this.bodies = collection([...bodies]); },
      })) } },
    },
  };
  const none = { count: 0 };
  const sketch = push(named('fusion', 'Sketch', {
    name: 'nase', sketchPoints: none, geometricConstraints: none, sketchDimensions: none, profiles: { count: 1 },
    sketchCurves: { sketchLines: none, sketchCircles: none, sketchArcs: none, sketchEllipses: none, sketchFittedSplines: none, sketchFixedSplines: none },
  }));
  if (letters) sketch.attributes.add('datum', 'letters', letters);
  const script = text(name + '.ts'), call = /\[(datumFrozen_platte\(root, \[[^\]]*\]\))\]/.exec(script)[1];
  load(script)(call, { root: d.rootComponent });
  const extrude = push(named('fusion', 'ExtrudeFeature', { bodies: none }));
  parameters.push({ name: 'd1', role: 'AlongDistance', expression: nose, createdBy: extrude });
  push(named('fusion', 'MoveFeature', { name: 'datum Z up', bodies: none, transform: { asArray: () => [] } }));
  d.timeline.count = items.length;
  d.plate = items.find((e) => e.objectType.endsWith('BaseFeature'));
  d.stamp = () => d.plate.attributes.itemByName('datum', 'frozen')?.value;
  d.nose = () => parameters[0].expression;
  return d;
}
// The same as an export without stamps saved it.
const older = (d) => { d.plate.attributes.itemByName('datum', 'frozen').deleteMe(); return d; };

const editing = load(text('edit.ts')), updating = load(text('update.ts'));
const edit = (T, S) => editing('datumEdit(T, S)', { T, S });
const check = /checkFrozen\('teil', \[.*?\]\);/.exec(text('update.ts'))[0];
const update = (T) => updating('DESIGN = T; ' + check, { T });

// ---- the cases ---------------------------------------------------------------------
let n = 0, failed = 0;
function test(what, f) {
  n++;
  try { f(); console.log('ok      ' + what); } catch (e) { failed++; console.log('FAILED  ' + what + ': ' + e.message.split('\n')[0]); }
}
const refused = (T, S, why) => {
  assert.throws(() => edit(T, S), (e) => e.message.startsWith('datum: not editable: ') && why.test(e.message));
  assert.equal(T.nose(), '12 mm', 'nothing is set');
};

test('the moved hole keeps volume and area', () => {
  const [a, b] = ['base', 'hole'].map((k) => design(k, '12 mm').plate.bodies.item(0));
  assert.ok(Math.abs(a.volume - (12 - 0.045 * Math.PI)) < 1e-12, 'cm3: ' + a.volume);
  assert.ok(Math.abs(a.volume - b.volume) < 1e-12 && Math.abs(a.area - b.area) < 1e-12);
});
test('the script stamps what datum computes', () => {
  for (const k of ['base', 'hole', 'nudge', 'pose']) assert.equal(design(k, '12 mm').stamp(), text(k + '.stamp'));
});
test('the same plate, another nose: edited', () => {
  const T = design('base', '12 mm'), stamp = T.stamp();
  const r = edit(T, design('base', '14 mm'));
  assert.deepEqual([T.nose(), T.stamp(), r.changed, r.frozen_compared], ['14 mm', stamp, 1, undefined]);
});
test('the hole moved inside the plate: refused', () => refused(design('base', '12 mm'), design('hole', '14 mm'), /frozen body .* changed$/));
test('the plate built at another pose: refused', () => refused(design('base', '12 mm'), design('pose', '14 mm'), /frozen body .* changed$/));
test('other letters, as many curves: refused before a point is moved', () => {
  refused(design('base', '12 mm', 'd1'), design('base', '14 mm', 'd2'), /the letters of sketch nase changed$/);
  assert.equal(edit(design('base', '12 mm', 'd1'), design('base', '14 mm', 'd1')).changed, 1);
});
test('the letters of a saved document are compared', () => {
  const source = text('letters.ts'), call = /checkLetters\('teil', \[.*?\]\);/.exec(source)[0];
  const check = (T) => load(source)('DESIGN = T; ' + call, { T });
  check(design('base', '12 mm', 'd1'));
  for (const other of ['d2', undefined])
    assert.throws(() => check(design('base', '12 mm', other)), /^Error: datum check: part teil: its text has other letters/);
});
test('no stamp, the same plate, another nose: compared, edited and stamped', () => {
  const T = older(design('base', '12 mm'));
  const r = edit(T, design('base', '14 mm'));
  assert.deepEqual([T.nose(), T.stamp(), r.frozen_compared], ['14 mm', text('base.stamp'), 1]);
  update(T);
});
for (const k of ['hole', 'nudge', 'pose']) {
  test('no stamp, another plate (' + k + '): refused', () => refused(older(design('base', '12 mm')), design(k, '14 mm'), /changed \(saved without a stamp/));
}
test('the mirrored wave keeps volume, area and every centroid', () => {
  const [a, b] = ['wave', 'flip'].map((k) => design(k, '12 mm').plate.bodies.item(0)), near = (p, q) => Math.abs(p - q) < 1e-10;
  assert.ok(near(a.volume, 12) && near(b.volume, 12) && near(a.area, b.area) && a.area > 58.01, 'cm3, cm2: ' + [a.volume, a.area]);
  a.faces.rows.forEach((f, i) => assert.ok(near(f.area, b.faces.rows[i].area) && ['x', 'y', 'z'].every((k) => near(f.centroid[k], b.faces.rows[i].centroid[k]))));
});
test('no stamp, a free-form face, another nose: compared, edited and stamped', () => {
  const T = older(design('wave', '12 mm')), r = edit(T, design('wave', '14 mm'));
  assert.deepEqual([T.nose(), T.stamp(), r.frozen_compared], ['14 mm', text('wave.stamp'), 1]);
});
test('no stamp, the free-form face mirrored in place: refused', () => refused(older(design('wave', '12 mm')), design('flip', '14 mm'), /changed \(saved without a stamp/));
test('no stamp, a free-form face Fusion does not define: refused', () => {
  const T = older(design('wave', '12 mm'));
  T.plate.sourceBodies[0].faces.rows.find((f) => f.geometry.poles).geometry.getData = () => [false];
  refused(T, design('wave', '14 mm'), /which Fusion does not give$/);
});
test('every number that defines a face or an edge is compared', () => {
  const p = xyz(1, 2, 3), z = xyz(0, 0, 1), ref = xyz(1, 0, 0);
  const kinds = {
    Plane: { normal: z }, Cylinder: { origin: p, axis: z, radius: 2 }, Cone: { origin: p, axis: z, radius: 2, halfAngle: 0.5 },
    Sphere: { origin: p, radius: 2 }, Torus: { origin: p, axis: z, majorRadius: 3, minorRadius: 1 },
    Circle3D: { center: p, normal: z, radius: 2 }, Arc3D: { center: p, normal: z, referenceVector: ref, radius: 2, startAngle: 0, endAngle: 3 },
  };
  const same = (a, b) => editing('datumSameShape(datumShape(A), datumShape(B))', { A: a, B: b });
  for (const [kind, is] of Object.entries(kinds)) {
    // (one body: a face and an edge of the same measure whatever defines them)
    const body = (g) => {
      const geometry = named('core', kind, g), end = { geometry: p };
      const face = { geometry, isParamReversed: false, area: 1, centroid: p }, edge = { geometry, length: 1, startVertex: end, endVertex: end };
      return { sourceBodies: [{ volume: 1, faces: collection([face]), edges: collection([edge]), vertices: collection([end]) }] };
    };
    assert.ok(same(body(is), body({ ...is })), kind);
    for (const [k, v] of Object.entries(is)) {
      const other = typeof v === 'number' ? v + 1e-4 : xyz(v.y, v.z, v.x);
      assert.ok(!same(body(is), body({ ...is, [k]: other })), kind + ' ' + k);
    }
  }
  assert.equal(editing('datumShape(A)', { A: { sourceBodies: [{ volume: 1, faces: collection([{ geometry: named('core', 'EllipticalCone') }]) }] } }), null);
});
test('a feature that takes another corner, everything set alike: refused', () => {
  // (the finished plate of S has its hole elsewhere, made by no value and no frozen body)
  const T = design('base', '12 mm'), S = design('base', '14 mm'), same = design('base', '14 mm');
  S.rootComponent.bRepBodies.item(0).faces = design('hole', '14 mm').rootComponent.bRepBodies.item(0).faces;
  assert.throws(() => edit(T, S), /^Error: datum: not editable: the finished part has a face elsewhere/);
  assert.equal(edit(design('base', '12 mm'), same).changed, 1);
});
test('no stamp and no source bodies: refused', () => {
  const T = older(design('base', '12 mm'));
  delete T.plate.sourceBodies;
  refused(T, design('base', '14 mm'), /which Fusion does not give$/);
});
test('the update checks the stamps', () => {
  update(design('base', '12 mm'));
  assert.throws(() => update(design('hole', '12 mm')), /^Error: datum check: .* has another geometry/);
  assert.throws(() => update(older(design('base', '12 mm'))), /^Error: datum check: .* did not stamp/);
});
test('the parameter check: the plate whose hole stayed does not follow, though it measures the same', () => {
  const T = design('base', '12 mm'), doc = { products: { itemByProductType: () => T }, updateAllReferences() {}, save: () => true, close() {} };
  T.allParameters = { itemByName: () => ({ value: T.value }) };
  adsk.core.Application = { get: () => ({ activeDocument: doc }) };
  const step = (name, value) => {
    T.value = value;
    load(text(name + '.ts'))("openDoc = () => doc; datumWork = () => {}; checkPart = (part) => ({ part }); run()", { doc });
    return JSON.parse(adsk.result);
  };
  const there = step('part-teil', 4), back = step('part-teil-back', 2);
  assert.equal(there.followed, false);
  assert.match(there.mismatch, /its frozen body .* has another geometry than datum's/);
  assert.equal(back.followed, true);
});
test('the stamps the Rust test pins', () => assert.equal(load(text('base.ts'))(text('stamps.js')), text('stamps.txt')));
console.log(`${n} cases, ${failed} failed`);
process.exitCode = failed ? 1 : 0;
