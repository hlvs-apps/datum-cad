// 05 — fillet / chamfer on edges selected by a GEOMETRIC KEY (a point on the edge +
// its direction), an all-edges fillet, and a recompute after a user-parameter change:
// does the fillet stay on the corresponding edge (Fusion's own topological naming)?
// Two key lookups are compared: Component.findBRepUsingPoint and a scan of body.edges.
type Design = import('@adsk/fusion').adsk.fusion.Design;
type Component = import('@adsk/fusion').adsk.fusion.Component;
type BRepBody = import('@adsk/fusion').adsk.fusion.BRepBody;
type BRepEdge = import('@adsk/fusion').adsk.fusion.BRepEdge;
type Sketch = import('@adsk/fusion').adsk.fusion.Sketch;

const MM = 0.1;
function P(x: number, y: number, z = 0) { return adsk.core.Point3D.create(x * MM, y * MM, z * MM); }
function V(e: string) { return adsk.core.ValueInput.createByString(e); }
function vol(b: BRepBody) {
  return b.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy).volume * 1000;
}
// Rectangle (x0, y0)-(x0+w, y0+h) mm on XY, dimensioned by expressions (the 03 recipe:
// addTwoPointRectangle + horizontal/vertical + corner and size dimensions).
function rect(root: Component, plane: any, x0: number, y0: number, w: number, h: number,
              xe: string, ye: string, we: string, he: string): Sketch {
  const sk = root.sketches.add(plane);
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
  if (Math.abs(x0) < 1e-9) gc.addVerticalPoints(sk.originPoint, c);
  else dm.addDistanceDimension(sk.originPoint, c, H, P(x0 / 2, y0 - 3))!.parameter.expression = x0 > 0 ? xe : '-(' + xe + ')';
  if (Math.abs(y0) < 1e-9) gc.addHorizontalPoints(sk.originPoint, c);
  else dm.addDistanceDimension(sk.originPoint, c, Vt, P(x0 - 3, y0 / 2))!.parameter.expression = y0 > 0 ? ye : '-(' + ye + ')';
  for (let i = 0; i < 4; i++) {
    const l = ls.item(i);
    if (!(l.startSketchPoint.geometry.isEqualTo(c.geometry) || l.endSketchPoint.geometry.isEqualTo(c.geometry))) continue;
    const hz = Math.abs(l.startSketchPoint.geometry.y - l.endSketchPoint.geometry.y) < 1e-12;
    dm.addDistanceDimension(l.startSketchPoint, l.endSketchPoint, hz ? H : Vt,
      hz ? P(x0 + w / 2, y0 - 6) : P(x0 - 6, y0 + h / 2))!.parameter.expression = hz ? we : he;
  }
  return sk;
}
// Edge key, lookup A: the kernel's point query, filtered by direction.
function edgeAt(root: Component, p: number[], dir: number[]): BRepEdge | null {
  const hits = root.findBRepUsingPoint(P(p[0], p[1], p[2]), adsk.fusion.BRepEntityTypes.BRepEdgeEntityType, 1e-4, false);
  for (let i = 0; i < hits.count; i++) {
    const e = hits.item(i) as BRepEdge;
    if (dirMatch(e, dir)) return e;
  }
  return null;
}
// Edge key, lookup B: scan the body's edges, nearest midpoint whose tangent matches.
function edgeScan(body: BRepBody, p: number[], dir: number[]): BRepEdge | null {
  let best: BRepEdge | null = null, bestD = 1e30;
  for (let i = 0; i < body.edges.count; i++) {
    const e = body.edges.item(i);
    if (!dirMatch(e, dir)) continue;
    const [, s, t] = e.evaluator.getParameterExtents();
    const [, m] = e.evaluator.getPointAtParameter((s + t) / 2);
    const d = m.distanceTo(P(p[0], p[1], p[2]));
    if (d < bestD) { bestD = d; best = e; }
  }
  return best;
}
function dirMatch(e: BRepEdge, dir: number[]) {
  const [, s, t] = e.evaluator.getParameterExtents();
  const [, tan] = e.evaluator.getTangent((s + t) / 2);
  tan.normalize();
  const n = Math.hypot(dir[0], dir[1], dir[2]);
  return Math.abs(tan.x * dir[0] + tan.y * dir[1] + tan.z * dir[2]) / n > 0.9999;
}
function boxBody(root: Component, x0: number, w: number, d: number, xe: string, we: string, de: string, he: string) {
  const sk = rect(root, root.xYConstructionPlane, x0, 0, w, d, xe, '0 mm', we, de);
  const e = root.features.extrudeFeatures.addSimple(sk.profiles.item(0), V(he),
    adsk.fusion.FeatureOperations.NewBodyFeatureOperation)!;
  return e.bodies.item(0);
}
function faceKinds(f: any) {
  const k: string[] = [];
  for (let i = 0; i < f.faces.count; i++) {
    const s = f.faces.item(i).geometry;
    if (s.objectType === adsk.core.Cylinder.classType()) {
      const c = s as any;
      k.push('cyl r=' + (c.radius * 10).toFixed(3) + ' @(' + (c.origin.x * 10).toFixed(2) + ',' + (c.origin.y * 10).toFixed(2) + ')');
    } else k.push(s.objectType.split('::').pop());
  }
  return k;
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
  add('w', '40 mm', 'mm'); add('dd', '30 mm', 'mm'); add('h', '20 mm', 'mm');
  add('fr', '3 mm', 'mm'); add('ch', '2 mm', 'mm'); add('fr_all', '2 mm', 'mm');
  // NOTE: 'pl' is NOT a valid parameter name (a unit) -> 'pkl'.
  add('px', '10 mm', 'mm'); add('pkl', '16 mm', 'mm'); add('pw', '12 mm', 'mm'); add('pd', '6 mm', 'mm');
  const out: any = { lookups: [] as string[] };
  const F = root.features;

  // A: fillet the four vertical edges, each picked by key (corner point at mid height, +Z).
  const A = boxBody(root, 0, 40, 30, '0 mm', 'w', 'dd', 'h'); A.name = 'A_fillet_vertical';
  const keysA = [[0, 0, 10], [40, 0, 10], [40, 30, 10], [0, 30, 10]];
  const edgesA = keysA.map(k => {
    const a = edgeAt(root, k, [0, 0, 1]), b = edgeScan(A, k, [0, 0, 1]);
    out.lookups.push('A ' + k + ': findBRepUsingPoint ' + (a ? 'hit' : 'MISS') + ', scan ' + (b ? 'hit' : 'MISS') +
      ', same=' + (a !== null && b !== null && a.tempId === b.tempId));
    return (a || b)!;
  });
  const fA = F.filletFeatures.createInput();
  fA.edgeSetInputs.addConstantRadiusEdgeSet(edgesA, V('fr'), true);
  const filA = F.filletFeatures.add(fA)!;

  // B: chamfer one top edge (key: midpoint of the y=0 top edge, direction X).
  const B = boxBody(root, 60, 40, 30, '60 mm', 'w', 'dd', 'h'); B.name = 'B_chamfer_top_front';
  const eB = edgeScan(B, [80, 0, 20], [1, 0, 0])!;
  const cB = F.chamferFeatures.createInput2();
  cB.chamferEdgeSets.addEqualDistanceChamferEdgeSet([eB], V('ch'), false);
  F.chamferFeatures.add(cB);

  // C: all-edges fillet.
  const C = boxBody(root, 120, 40, 30, '120 mm', 'w', 'dd', 'h'); C.name = 'C_fillet_all';
  const allC: BRepEdge[] = [];
  for (let i = 0; i < C.edges.count; i++) allC.push(C.edges.item(i));
  const fC = F.filletFeatures.createInput();
  fC.edgeSetInputs.addConstantRadiusEdgeSet(allC, V('fr_all'), true);
  F.filletFeatures.add(fC);

  // D: a pocket cut, then its four inner vertical edges filleted (edges born by a CUT).
  const D = boxBody(root, 180, 40, 30, '180 mm', 'w', 'dd', 'h'); D.name = 'D_pocket_fillet';
  const cpIn = root.constructionPlanes.createInput();
  cpIn.setByOffset(root.xYConstructionPlane, V('h'));
  const top = root.constructionPlanes.add(cpIn)!;
  const skP = rect(root, top, 190, 9, 16, 12, '180 mm + px', '(dd - pw) / 2', 'pkl', 'pw');
  const cIn = F.extrudeFeatures.createInput(skP.profiles.item(0), adsk.fusion.FeatureOperations.CutFeatureOperation);
  cIn.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(V('pd')), adsk.fusion.ExtentDirections.NegativeExtentDirection);
  cIn.participantBodies = [D];
  F.extrudeFeatures.add(cIn);
  const keysD = [[190, 9, 17], [206, 9, 17], [206, 21, 17], [190, 21, 17]];
  const edgesD = keysD.map(k => edgeScan(D, k, [0, 0, 1])!);
  const fD = F.filletFeatures.createInput();
  fD.edgeSetInputs.addConstantRadiusEdgeSet(edgesD, V('fr'), true);
  const filD = F.filletFeatures.add(fD)!;

  const expect = (w: number, d: number, h: number, fr: number, ch: number, fa: number, pl: number, pw: number, pd: number) => {
    const a = w - 2 * fa, b = d - 2 * fa, c = h - 2 * fa;
    return {
      A: w * d * h - 4 * (1 - Math.PI / 4) * fr * fr * h,
      B: w * d * h - ch * ch / 2 * w,
      C: a * b * c + 2 * fa * (a * b + b * c + c * a) + Math.PI * fa * fa * (a + b + c) + 4 / 3 * Math.PI * fa ** 3,
      D: w * d * h - (pl * pw - 4 * (1 - Math.PI / 4) * fr * fr) * pd,
    };
  };
  const report = (e: any) => ({
    A: [vol(A), e.A], B: [vol(B), e.B], C: [vol(C), e.C], D: [vol(D), e.D],
    filletA_faces: faceKinds(filA), filletD_faces: faceKinds(filD),
  });
  out.before = report(expect(40, 30, 20, 3, 2, 2, 16, 12, 6));
  const t1 = Date.now();
  ups.itemByName('w')!.expression = '60 mm';
  ups.itemByName('h')!.expression = '25 mm';
  ups.itemByName('fr')!.expression = '4 mm';
  ups.itemByName('px')!.expression = '14 mm';
  ups.itemByName('pkl')!.expression = '24 mm';
  ups.itemByName('pw')!.expression = '16 mm';
  design.computeAll();
  out.after = report(expect(60, 30, 25, 4, 2, 2, 24, 16, 6));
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
