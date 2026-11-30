// 12 — round trip: the hand-written parametric equivalent of probe.datum, written the
// way the Rust -> TS writer should emit it:
//   * every datum argument is a user parameter; the Fusion NAME is resolved at run time
//     (datum `r` is a unit name in Fusion and is rejected -> `r_`), and every expression
//     is built from N('<datum name>') so it always names the declared parameter;
//   * features in datum's order: box (sketch + extrude), fillet_edges(edge_vertical) on
//     edges picked by geometric key, through hole (Hole feature at a pinned sketch point),
//     pocket (extrude cut from a construction plane at the top);
//   * health is checked after every compute; the body is measured.
// Export: MCP.IO {mode: export, format: step} afterwards. Set ARGS below to change a
// parameter for the second export (or edit the user parameter and recompute).
type Design = import('@adsk/fusion').adsk.fusion.Design;
type Component = import('@adsk/fusion').adsk.fusion.Component;
type BRepBody = import('@adsk/fusion').adsk.fusion.BRepBody;
type BRepEdge = import('@adsk/fusion').adsk.fusion.BRepEdge;
type Sketch = import('@adsk/fusion').adsk.fusion.Sketch;
type SketchPoint = import('@adsk/fusion').adsk.fusion.SketchPoint;

const MM = 0.1; // API lengths are centimetres
function P(x: number, y: number, z = 0) { return adsk.core.Point3D.create(x * MM, y * MM, z * MM); }
function V(e: string) { return adsk.core.ValueInput.createByString(e); }

// ---- parameters: datum name -> Fusion name ------------------------------------------
const NAMES: { [datum: string]: string } = {};
function N(datum: string): string {
  const n = NAMES[datum];
  if (n === undefined) throw new Error('undeclared parameter ' + datum);
  return n;
}
function param(design: Design, datum: string, expr: string, unit: string) {
  const um = design.unitsManager;
  if (!um.isValidExpression(expr, unit)) throw new Error('parameter ' + datum + ': invalid expression ' + expr);
  for (const cand of [datum, datum + '_', datum + '__']) {
    try {
      design.userParameters.add(cand, V(expr), unit, 'datum: ' + datum);
      NAMES[datum] = cand;
      return;
    } catch (e) {
      if (String(e).indexOf('param name is not valid') < 0) throw e;
    }
  }
  throw new Error('parameter ' + datum + ': no valid Fusion name');
}
function checkHealth(design: Design) {
  for (let i = 0; i < design.timeline.count; i++) {
    const it = design.timeline.item(i);
    if (it.healthState !== adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState)
      throw new Error('timeline item ' + it.name + ' is not healthy: ' + it.errorOrWarningMessage);
  }
}
// ---- sketch helpers (02 / 03 / 04) --------------------------------------------------
function pinPoint(sk: Sketch, pt: SketchPoint, xe: string, x: number, ye: string, y: number) {
  const o = sk.originPoint, gc = sk.geometricConstraints, dm = sk.sketchDimensions;
  const H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation;
  const Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation;
  if (Math.abs(x) < 1e-9) gc.addVerticalPoints(o, pt);
  else dm.addDistanceDimension(o, pt, H, P(x / 2, y + 3))!.parameter.expression = x > 0 ? xe : '-(' + xe + ')';
  if (Math.abs(y) < 1e-9) gc.addHorizontalPoints(o, pt);
  else dm.addDistanceDimension(o, pt, Vt, P(x + 3, y / 2))!.parameter.expression = y > 0 ? ye : '-(' + ye + ')';
}
// Axis-aligned rectangle: min corner (x0, y0), size (w, h); all four as expressions.
function rect(root: Component, plane: any, name: string, x0: number, y0: number, w: number, h: number,
              x0e: string, y0e: string, we: string, he: string): Sketch {
  const sk = root.sketches.add(plane);
  sk.name = name;
  const ls = sk.sketchCurves.sketchLines.addTwoPointRectangle(P(x0, y0), P(x0 + w, y0 + h));
  const gc = sk.geometricConstraints, dm = sk.sketchDimensions;
  const H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation;
  const Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation;
  let c = ls.item(0).startSketchPoint;
  for (let i = 0; i < 4; i++) {
    const l = ls.item(i);
    if (Math.abs(l.startSketchPoint.geometry.y - l.endSketchPoint.geometry.y) < 1e-12) gc.addHorizontal(l); else gc.addVertical(l);
    const p = l.startSketchPoint; if (p.geometry.x + p.geometry.y < c.geometry.x + c.geometry.y) c = p;
  }
  if (Math.abs(x0) < 1e-9 && Math.abs(y0) < 1e-9) gc.addCoincident(c, sk.originPoint);
  else pinPoint(sk, c, x0e, x0, y0e, y0);
  for (let i = 0; i < 4; i++) {
    const l = ls.item(i);
    if (!(l.startSketchPoint.geometry.isEqualTo(c.geometry) || l.endSketchPoint.geometry.isEqualTo(c.geometry))) continue;
    const hz = Math.abs(l.startSketchPoint.geometry.y - l.endSketchPoint.geometry.y) < 1e-12;
    dm.addDistanceDimension(l.startSketchPoint, l.endSketchPoint, hz ? H : Vt,
      hz ? P(x0 + w / 2, y0 - 6) : P(x0 - 6, y0 + h / 2))!.parameter.expression = hz ? we : he;
  }
  return sk;
}
// Edge key: the edge whose midpoint is nearest p (mm) and whose tangent is parallel to dir.
function edgeByKey(body: BRepBody, p: number[], dir: number[]): BRepEdge {
  let best: BRepEdge | null = null, bestD = 1e30;
  const q = P(p[0], p[1], p[2]), n = Math.hypot(dir[0], dir[1], dir[2]);
  for (let i = 0; i < body.edges.count; i++) {
    const e = body.edges.item(i);
    const [, s, t] = e.evaluator.getParameterExtents();
    const [, tan] = e.evaluator.getTangent((s + t) / 2);
    tan.normalize();
    if (Math.abs(tan.x * dir[0] + tan.y * dir[1] + tan.z * dir[2]) / n < 0.9999) continue;
    const [, m] = e.evaluator.getPointAtParameter((s + t) / 2);
    const d = m.distanceTo(q);
    if (d < bestD) { bestD = d; best = e; }
  }
  if (!best || bestD > 1e-3) throw new Error('no edge at key ' + p + ' dir ' + dir);
  return best;
}
function measure(b: BRepBody) {
  const pp = b.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy);
  const bb = b.boundingBox, c = pp.centerOfMass;
  const r = (v: number) => +(v * 10).toFixed(4);
  return { volume_mm3: +(pp.volume * 1000).toFixed(4), area_mm2: +(pp.area * 100).toFixed(4),
    centroid: [r(c.x), r(c.y), r(c.z)], min: [r(bb.minPoint.x), r(bb.minPoint.y), r(bb.minPoint.z)],
    max: [r(bb.maxPoint.x), r(bb.maxPoint.y), r(bb.maxPoint.z)], faces: b.faces.count, edges: b.edges.count };
}

// ---- the design ----------------------------------------------------------------------
// probe_plate(...) defaults; override here for a second export (datum configure --set).
const ARGS: { [k: string]: string } = {
  w: '60 mm', d: '40 mm', t: '8 mm', r: '4 mm', hole_d: '10 mm',
  pocket_l: '18 mm', pocket_w: '20 mm', pocket_depth: '3 mm',
};

function run() {
  const t0 = Date.now();
  const app = adsk.core.Application.get();
  app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);
  const design = app.activeProduct as Design;
  design.designType = adsk.fusion.DesignTypes.ParametricDesignType;
  const root = design.rootComponent;
  const um = design.unitsManager;
  for (const k of ['w', 'd', 't', 'r', 'hole_d', 'pocket_l', 'pocket_w', 'pocket_depth']) param(design, k, ARGS[k], 'mm');
  // Evaluated values (mm) — the writer knows them statically; they only place the sketch
  // geometry before the dimensions take over.
  const val = (k: string) => design.userParameters.itemByName(N(k))!.value * 10;
  const w = val('w'), d = val('d'), t = val('t'), pl = val('pocket_l'), pw = val('pocket_w');
  const F = root.features;

  // let plate = box(w, d, t);
  const skBox = rect(root, root.xYConstructionPlane, 'plate', 0, 0, w, d, '0 mm', '0 mm', N('w'), N('d'));
  const ext = F.extrudeFeatures.createInput(skBox.profiles.item(0), adsk.fusion.FeatureOperations.NewBodyFeatureOperation);
  ext.setDistanceExtent(false, V(N('t')));
  const body = F.extrudeFeatures.add(ext)!.bodies.item(0);
  body.name = 'probe_plate';

  // let rounded = fillet_edges(plate.edge_vertical, r);
  const keys = [[0, 0, t / 2], [w, 0, t / 2], [w, d, t / 2], [0, d, t / 2]];
  const fi = F.filletFeatures.createInput();
  fi.edgeSetInputs.addConstantRadiusEdgeSet(keys.map(k => edgeByKey(body, k, [0, 0, 1])), V(N('r')), false);
  F.filletFeatures.add(fi);

  // a construction plane on the top face: z = t
  const cpIn = root.constructionPlanes.createInput();
  cpIn.setByOffset(root.xYConstructionPlane, V(N('t')));
  const top = root.constructionPlanes.add(cpIn)!;
  top.name = 'top';

  // cut(rounded, move(cylinder(hole_d, t + 2mm), w / 4, d / 2, -1mm)): a through hole.
  const skHole = root.sketches.add(top);
  skHole.name = 'hole_centre';
  const hp = skHole.sketchPoints.add(P(w / 4 * 1.01, d / 2 * 1.02));
  pinPoint(skHole, hp, N('w') + ' / 4', w / 4, N('d') + ' / 2', d / 2);
  const hi = F.holeFeatures.createSimpleInput(V(N('hole_d')));
  hi.setPositionBySketchPoint(hp);
  hi.setAllExtent(adsk.fusion.ExtentDirections.PositiveExtentDirection);
  hi.participantBodies = [body];
  F.holeFeatures.add(hi);

  // cut(…, move(box(pocket_l, pocket_w, pocket_depth + 1mm), w / 2, (d - pocket_w) / 2, t - pocket_depth))
  const skPocket = rect(root, top, 'pocket', w / 2, (d - pw) / 2, pl, pw,
    N('w') + ' / 2', '(' + N('d') + ' - ' + N('pocket_w') + ') / 2', N('pocket_l'), N('pocket_w'));
  const cut = F.extrudeFeatures.createInput(skPocket.profiles.item(0), adsk.fusion.FeatureOperations.CutFeatureOperation);
  cut.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(V(N('pocket_depth'))),
    adsk.fusion.ExtentDirections.NegativeExtentDirection);
  cut.participantBodies = [body];
  F.extrudeFeatures.add(cut);

  design.computeAll();
  checkHealth(design);
  adsk.result = JSON.stringify({ names: NAMES, body: measure(body), ms: Date.now() - t0,
    params: Object.keys(NAMES).map(k => N(k) + ' = ' + design.userParameters.itemByName(N(k))!.expression) });
}

run();
