// 04 — datum's primitives kept PARAMETRIC (sketch + extrude / revolve, never
// TemporaryBRepManager): box (corner at the origin), cylinder (base on XY, axis +Z),
// cone / frustum and a point-tipped cone (revolve of a dimensioned profile on XZ),
// sphere (revolve of a dimensioned half disc). Each is measured, the user parameters
// change, it is measured again. Also probes a distance dimension that evaluates to 0.
type Design = import('@adsk/fusion').adsk.fusion.Design;
type Component = import('@adsk/fusion').adsk.fusion.Component;
type BRepBody = import('@adsk/fusion').adsk.fusion.BRepBody;
type Sketch = import('@adsk/fusion').adsk.fusion.Sketch;
type SketchPoint = import('@adsk/fusion').adsk.fusion.SketchPoint;

const MM = 0.1;
function P(x: number, y: number, z = 0) { return adsk.core.Point3D.create(x * MM, y * MM, z * MM); }
function V(e: string) { return adsk.core.ValueInput.createByString(e); }
function bodyInfo(b: BRepBody) {
  const pp = b.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy);
  const bb = b.boundingBox, c = pp.centerOfMass;
  const r = (v: number, k: number) => +(v * k).toFixed(4);
  return { name: b.name, volume_mm3: r(pp.volume, 1000), area_mm2: r(pp.area, 100),
    centroid: [r(c.x, 10), r(c.y, 10), r(c.z, 10)],
    min: [r(bb.minPoint.x, 10), r(bb.minPoint.y, 10), r(bb.minPoint.z, 10)],
    max: [r(bb.maxPoint.x, 10), r(bb.maxPoint.y, 10), r(bb.maxPoint.z, 10)] };
}
// Pin a sketch point to signed coordinates (see 02): the dimension's sign is relative
// to the side the point is drawn on, so write sign(default) * expr.
function pin(sk: Sketch, pt: SketchPoint, xe: string, x: number, ye: string, y: number) {
  const gc = sk.geometricConstraints, dims = sk.sketchDimensions, o = sk.originPoint;
  if (Math.abs(x) < 1e-9 && Math.abs(y) < 1e-9) { gc.addCoincident(pt, o); return; }
  if (Math.abs(x) < 1e-9) gc.addVerticalPoints(o, pt);
  else dims.addDistanceDimension(o, pt, adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation,
    P(x / 2, y + 2))!.parameter.expression = x > 0 ? xe : '-(' + xe + ')';
  if (Math.abs(y) < 1e-9) gc.addHorizontalPoints(o, pt);
  else dims.addDistanceDimension(o, pt, adsk.fusion.DimensionOrientations.VerticalDimensionOrientation,
    P(x + 2, y / 2))!.parameter.expression = y > 0 ? ye : '-(' + ye + ')';
}
// Closed polyline (sketch coords, mm) with every vertex pinned; returns the vertices.
// GOTCHA: drawn EXACTLY at the target, two vertices sharing an x (or y) make the next
// origin dimension fail with VCS_SKETCH_OVER_CONSTRAINTS. Draw each vertex slightly
// off (a per-vertex scale that keeps the sign; zeros get a small offset — they are
// held by constraints) and let the dimensions solve it onto the exact target.
function jit(c: number, k: number) { return Math.abs(c) < 1e-9 ? 0.1 * k : c * (1 + 0.01 * k); }
function poly(sk: Sketch, pts: [number, number][], ex: [string, string][]) {
  const L = sk.sketchCurves.sketchLines;
  const vs: SketchPoint[] = [];
  const D = (i: number) => P(jit(pts[i][0], 2 * i + 1), jit(pts[i][1], 2 * i + 2));
  let prev = L.addByTwoPoints(D(0), D(1));
  const first = prev;
  vs.push(prev.startSketchPoint, prev.endSketchPoint);
  for (let i = 2; i < pts.length; i++) { prev = L.addByTwoPoints(prev.endSketchPoint, D(i)); vs.push(prev.endSketchPoint); }
  L.addByTwoPoints(prev.endSketchPoint, first.startSketchPoint);
  for (let i = 0; i < pts.length; i++) pin(sk, vs[i], ex[i][0], pts[i][0], ex[i][1], pts[i][1]);
  return vs;
}

// box(x, y, z): one corner at the origin.
function box(root: Component, name: string, xe: string, ye: string, ze: string, x: number, y: number) {
  const sk = root.sketches.add(root.xYConstructionPlane); sk.name = name + '_sk';
  poly(sk, [[0, 0], [x, 0], [x, y], [0, y]], [['0 mm', '0 mm'], [xe, '0 mm'], [xe, ye], ['0 mm', ye]]);
  const e = root.features.extrudeFeatures.addSimple(sk.profiles.item(0), V(ze),
    adsk.fusion.FeatureOperations.NewBodyFeatureOperation)!;
  e.bodies.item(0).name = name; return e.bodies.item(0);
}
// cylinder(d, h, datum_z()): base disc on XY centred on the origin, up +Z.
function cylinder(root: Component, name: string, de: string, he: string, d: number) {
  const sk = root.sketches.add(root.xYConstructionPlane); sk.name = name + '_sk';
  const c = sk.sketchCurves.sketchCircles.addByCenterRadius(P(0, 0), d / 2 * MM);
  sk.geometricConstraints.addCoincident(c.centerSketchPoint, sk.originPoint);
  sk.sketchDimensions.addDiameterDimension(c, P(d / 2 + 2, d / 2 + 2))!.parameter.expression = de;
  const e = root.features.extrudeFeatures.addSimple(sk.profiles.item(0), V(he),
    adsk.fusion.FeatureOperations.NewBodyFeatureOperation)!;
  e.bodies.item(0).name = name; return e.bodies.item(0);
}
// cone(base_d, top_d, h, datum_z()): revolve the half-section on XZ about Z. On the XZ
// plane sketch +y is model -Z (sketch.transform), so a height h is sketch y = -h.
function cone(root: Component, name: string, bde: string, tde: string, he: string, bd: number, td: number, h: number) {
  const sk = root.sketches.add(root.xZConstructionPlane); sk.name = name + '_sk';
  const pts: [number, number][] = [[0, 0], [bd / 2, 0], [td / 2, -h], [0, -h]];
  const ex: [string, string][] = [['0 mm', '0 mm'], [bde + ' / 2', '0 mm'], [tde + ' / 2', '-(' + he + ')'], ['0 mm', '-(' + he + ')']];
  if (td === 0) { pts.splice(2, 1); ex.splice(2, 1); } // point-tipped: a triangle
  poly(sk, pts, ex);
  const ri = root.features.revolveFeatures.createInput(sk.profiles.item(0), root.zConstructionAxis,
    adsk.fusion.FeatureOperations.NewBodyFeatureOperation);
  ri.setAngleExtent(false, V('360 deg'));
  const r = root.features.revolveFeatures.add(ri)!;
  r.bodies.item(0).name = name; return r.bodies.item(0);
}
// sphere(d): centred on the origin — a half disc (arc + diameter line on the Z axis)
// revolved 360 deg about Z.
function sphere(root: Component, name: string, de: string, d: number) {
  const sk = root.sketches.add(root.xZConstructionPlane); sk.name = name + '_sk';
  const arc = sk.sketchCurves.sketchArcs.addByCenterStartSweep(P(0, 0), P(0, -d / 2), Math.PI);
  sk.geometricConstraints.addCoincident(arc.centerSketchPoint, sk.originPoint);
  const ln = sk.sketchCurves.sketchLines.addByTwoPoints(arc.startSketchPoint, arc.endSketchPoint);
  sk.geometricConstraints.addVertical(ln);
  sk.sketchDimensions.addRadialDimension(arc, P(d / 2 + 2, 2))!.parameter.expression = de + ' / 2';
  const ri = root.features.revolveFeatures.createInput(sk.profiles.item(0), root.zConstructionAxis,
    adsk.fusion.FeatureOperations.NewBodyFeatureOperation);
  ri.setAngleExtent(false, V('360 deg'));
  const r = root.features.revolveFeatures.add(ri)!;
  r.bodies.item(0).name = name; return r.bodies.item(0);
}

function run() {
  const t0 = Date.now();
  const app = adsk.core.Application.get();
  app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);
  const design = app.activeProduct as Design;
  design.designType = adsk.fusion.DesignTypes.ParametricDesignType;
  const root = design.rootComponent;
  const ups = design.userParameters;
  const add = (n: string, e: string, u: string) => ups.add(n, V(e), u, '');
  add('bx', '30 mm', 'mm'); add('by', '20 mm', 'mm'); add('bz', '10 mm', 'mm');
  add('cyl_d', '12 mm', 'mm'); add('cyl_h', '25 mm', 'mm');
  add('cone_b', '16 mm', 'mm'); add('cone_t', '6 mm', 'mm'); add('cone_h', '18 mm', 'mm');
  add('sph_d', '14 mm', 'mm');
  const out: any = {};
  const bodies = [
    box(root, 'box', 'bx', 'by', 'bz', 30, 20),
    cylinder(root, 'cylinder', 'cyl_d', 'cyl_h', 12),
    cone(root, 'frustum', 'cone_b', 'cone_t', 'cone_h', 16, 6, 18),
    cone(root, 'tip_cone', 'cone_b', '0 mm', 'cone_h', 16, 0, 18),
    sphere(root, 'sphere', 'sph_d', 14),
  ];
  out.before = bodies.map(bodyInfo);
  const t1 = Date.now();
  ups.itemByName('bx')!.expression = '35 mm';
  ups.itemByName('bz')!.expression = '12 mm';
  ups.itemByName('cyl_d')!.expression = '20 mm';
  ups.itemByName('cone_b')!.expression = '20 mm';
  ups.itemByName('cone_h')!.expression = '24 mm';
  ups.itemByName('sph_d')!.expression = '30 mm';
  design.computeAll();
  out.after = bodies.map(bodyInfo);
  out.ms = { build: t1 - t0, recompute: Date.now() - t1 };

  // A dimension whose expression evaluates to 0 (not structurally 0): allowed?
  const skz = root.sketches.add(root.xYConstructionPlane); skz.name = 'zero_dim';
  const lz = skz.sketchCurves.sketchLines.addByTwoPoints(P(0, 0), P(5, 3));
  skz.geometricConstraints.addCoincident(lz.startSketchPoint, skz.originPoint);
  const dz = skz.sketchDimensions.addDistanceDimension(skz.originPoint, lz.endSketchPoint,
    adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation, P(2, 6))!;
  try { dz.parameter.expression = 'bx - 35 mm'; out.zeroDim = 'accepted, end x = ' + lz.endSketchPoint.geometry.x * 10; }
  catch (e) { out.zeroDim = 'rejected: ' + String(e).slice(0, 140); }
  adsk.result = JSON.stringify(out);
}

run();
