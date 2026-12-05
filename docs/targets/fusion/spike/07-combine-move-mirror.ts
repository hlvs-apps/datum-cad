// 07 — Combine (cut / join / intersect between bodies), Move (translate by expressions,
// rotate about a construction axis by an expression angle, rotate about an arbitrary
// direction), Mirror (datum's mirror = the reflected copy only: mirror + Remove the
// original). Measured, user parameters changed, recomputed, measured again — are the
// move values parametric?
type Design = import('@adsk/fusion').adsk.fusion.Design;
type Component = import('@adsk/fusion').adsk.fusion.Component;
type BRepBody = import('@adsk/fusion').adsk.fusion.BRepBody;
type Sketch = import('@adsk/fusion').adsk.fusion.Sketch;

const MM = 0.1;
function P(x: number, y: number, z = 0) { return adsk.core.Point3D.create(x * MM, y * MM, z * MM); }
function V(e: string) { return adsk.core.ValueInput.createByString(e); }
function info(b: BRepBody) {
  const pp = b.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy);
  const bb = b.boundingBox, c = pp.centerOfMass;
  const r = (v: number) => +(v * 10).toFixed(4);
  return { name: b.name, valid: b.isValid, volume_mm3: +(pp.volume * 1000).toFixed(4), centroid: [r(c.x), r(c.y), r(c.z)],
    min: [r(bb.minPoint.x), r(bb.minPoint.y), r(bb.minPoint.z)], max: [r(bb.maxPoint.x), r(bb.maxPoint.y), r(bb.maxPoint.z)] };
}
// Origin-cornered box w x d x h (the 04 recipe, rectangle variant).
function box(root: Component, we: string, de: string, he: string, w: number, d: number): BRepBody {
  const sk = root.sketches.add(root.xYConstructionPlane);
  const ls = sk.sketchCurves.sketchLines.addTwoPointRectangle(P(0, 0), P(w, d));
  const gc = sk.geometricConstraints, dm = sk.sketchDimensions;
  for (let i = 0; i < 4; i++) {
    const l = ls.item(i);
    if (Math.abs(l.startSketchPoint.geometry.y - l.endSketchPoint.geometry.y) < 1e-12) gc.addHorizontal(l); else gc.addVertical(l);
  }
  gc.addCoincident(ls.item(0).startSketchPoint, sk.originPoint);
  const H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation;
  const Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation;
  const l0 = ls.item(0), l1 = ls.item(1);
  dm.addDistanceDimension(l0.startSketchPoint, l0.endSketchPoint, H, P(w / 2, -4))!.parameter.expression = we;
  dm.addDistanceDimension(l1.startSketchPoint, l1.endSketchPoint, Vt, P(w + 4, d / 2))!.parameter.expression = de;
  return root.features.extrudeFeatures.addSimple(sk.profiles.item(0), V(he),
    adsk.fusion.FeatureOperations.NewBodyFeatureOperation)!.bodies.item(0);
}
// Cylinder d x h with its axis at (cx, cy), base on XY.
function cyl(root: Component, cxe: string, cye: string, de: string, he: string, cx: number, cy: number, d: number): BRepBody {
  const sk = root.sketches.add(root.xYConstructionPlane);
  const c = sk.sketchCurves.sketchCircles.addByCenterRadius(P(cx * 1.01, cy * 1.02), d / 2 * MM);
  const H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation;
  const Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation;
  sk.sketchDimensions.addDistanceDimension(sk.originPoint, c.centerSketchPoint, H, P(cx / 2, -3))!.parameter.expression = cxe;
  sk.sketchDimensions.addDistanceDimension(sk.originPoint, c.centerSketchPoint, Vt, P(-3, cy / 2))!.parameter.expression = cye;
  sk.sketchDimensions.addDiameterDimension(c, P(cx + d, cy + d))!.parameter.expression = de;
  return root.features.extrudeFeatures.addSimple(sk.profiles.item(0), V(he),
    adsk.fusion.FeatureOperations.NewBodyFeatureOperation)!.bodies.item(0);
}
function moveXYZ(root: Component, b: BRepBody, xe: string, ye: string, ze: string) {
  const mi = root.features.moveFeatures.createInput2([b]);
  mi.defineAsTranslateXYZ(V(xe), V(ye), V(ze), true);
  return root.features.moveFeatures.add(mi)!;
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
  // NOTE: 'cd' (candela) is NOT a valid parameter name.
  add('a', '20 mm', 'mm'); add('tool_d', '10 mm', 'mm'); add('move_x', '100 mm', 'mm'); add('move_z', '5 mm', 'mm');
  add('rot', '30 deg', 'deg');
  const out: any = { notes: [] as string[] };
  const F = root.features;
  const comb = (target: BRepBody, tool: BRepBody, op: number) => {
    const ci = F.combineFeatures.createInput(target, adsk.core.ObjectCollection.createWithArray([tool]));
    ci.operation = op;
    ci.isKeepToolBodies = false;
    return F.combineFeatures.add(ci)!;
  };

  // Combine cut: a x a x a box minus a cylinder through its centre, then the result moved
  // to x = mx (Move by expressions). Later bodies are moved the same way so they do
  // not overlap.
  const cutT = box(root, 'a', 'a', 'a', 20, 20); cutT.name = 'combine_cut';
  const cutC = cyl(root, 'a / 2', 'a / 2', 'tool_d', 'a', 10, 10, 10);
  comb(cutT, cutC, adsk.fusion.FeatureOperations.CutFeatureOperation);
  moveXYZ(root, cutT, 'move_x', '0 mm', 'move_z');

  const joinT = box(root, 'a', 'a', 'a', 20, 20); joinT.name = 'combine_join';
  const joinC = cyl(root, 'a', 'a / 2', 'tool_d', 'a', 20, 10, 10);
  comb(joinT, joinC, adsk.fusion.FeatureOperations.JoinFeatureOperation);
  moveXYZ(root, joinT, '0 mm', '40 mm', '0 mm');

  const intT = box(root, 'a', 'a', 'a', 20, 20); intT.name = 'combine_intersect';
  const intC = cyl(root, 'a', 'a / 2', 'a', 'a', 20, 10, 20);
  comb(intT, intC, adsk.fusion.FeatureOperations.IntersectFeatureOperation);
  moveXYZ(root, intT, '0 mm', '80 mm', '0 mm');

  // Rotate about the Z construction axis by an expression angle.
  const rz = box(root, 'a', 'a / 2', 'a / 4', 20, 10); rz.name = 'rotated_z';
  const ri = F.moveFeatures.createInput2([rz]);
  ri.defineAsRotate(root.zConstructionAxis, V('rot'));
  F.moveFeatures.add(ri);
  moveXYZ(root, rz, '0 mm', '-40 mm', '0 mm');

  // Rotate about an arbitrary direction (1, 1, 1) through the origin: needs an axis
  // entity — try a construction axis by line, then by two construction points.
  const ra = box(root, 'a', 'a / 2', 'a / 4', 20, 10); ra.name = 'rotated_111';
  let axis: any = null;
  try {
    const ai = root.constructionAxes.createInput();
    ai.setByLine(adsk.core.InfiniteLine3D.create(P(0, 0, 0), adsk.core.Vector3D.create(1, 1, 1)));
    axis = root.constructionAxes.add(ai);
    out.notes.push('axis setByLine: ok');
  } catch (e) { out.notes.push('axis setByLine: ' + String(e).slice(0, 120)); }
  if (!axis) {
    // constructionPoints setByPoint(Point3D) is ALSO direct-modeling only ('Environment
    // is not supported'); a SKETCH point (3D coordinates are allowed) works.
    const skp = root.sketches.add(root.xYConstructionPlane); skp.name = 'axis_dir_point';
    const sp = skp.sketchPoints.add(P(10, 10, 10));
    const ai = root.constructionAxes.createInput();
    ai.setByTwoPoints(root.originConstructionPoint, sp);
    axis = root.constructionAxes.add(ai);
    out.notes.push('axis setByTwoPoints(origin, sketch point (10,10,10)): ' + (axis ? 'ok' : 'null'));
  }
  const ra2 = F.moveFeatures.createInput2([ra]);
  ra2.defineAsRotate(axis, V('rot'));
  F.moveFeatures.add(ra2);
  moveXYZ(root, ra, '-60 mm', '0 mm', '0 mm');

  // Free move by a matrix (what a non-expression transform would be).
  const fm = box(root, 'a', 'a', 'a', 20, 20); fm.name = 'free_move';
  const m = adsk.core.Matrix3D.create();
  m.translation = adsk.core.Vector3D.create(0, -10, 0);
  const fi = F.moveFeatures.createInput2([fm]);
  fi.defineAsFreeMove(m);
  F.moveFeatures.add(fi);

  // Mirror: datum mirror(s, 1, 0, 0) is the reflected solid ONLY. Fusion's mirror of a
  // body makes a copy; a Remove feature then drops the source, keeping it parametric.
  const src = box(root, 'a', 'a / 2', 'a / 4', 20, 10); src.name = 'mirror_src';
  moveXYZ(root, src, '30 mm', '-80 mm', '0 mm');
  const mi = F.mirrorFeatures.createInput([src], root.yZConstructionPlane);
  const mf = F.mirrorFeatures.add(mi)!;
  const mirrored = mf.bodies.item(0); mirrored.name = 'mirrored';
  F.removeFeatures.add(src);

  const all = () => { const r: any[] = []; for (let i = 0; i < root.bRepBodies.count; i++) r.push(info(root.bRepBodies.item(i))); return r; };
  out.before = all();
  const t1 = Date.now();
  ups.itemByName('a')!.expression = '24 mm';
  ups.itemByName('move_x')!.expression = '120 mm';
  ups.itemByName('move_z')!.expression = '15 mm';
  ups.itemByName('rot')!.expression = '60 deg';
  design.computeAll();
  out.after = all();
  out.health = [] as string[];
  for (let i = 0; i < design.timeline.count; i++) {
    const it = design.timeline.item(i);
    if (it.healthState !== adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState)
      out.health.push(it.name + ': ' + it.healthState + ' ' + it.errorOrWarningMessage);
  }
  out.ms = { build: t1 - t0, recompute: Date.now() - t1 };
  adsk.result = JSON.stringify(out);
}

run();
