// 06 — shell with open faces selected by a FACE KEY (a point on the face + its outward
// normal), one open face and two open faces, measured before and after a parameter
// change.
type Design = import('@adsk/fusion').adsk.fusion.Design;
type Component = import('@adsk/fusion').adsk.fusion.Component;
type BRepBody = import('@adsk/fusion').adsk.fusion.BRepBody;
type BRepFace = import('@adsk/fusion').adsk.fusion.BRepFace;

const MM = 0.1;
function P(x: number, y: number, z = 0) { return adsk.core.Point3D.create(x * MM, y * MM, z * MM); }
function V(e: string) { return adsk.core.ValueInput.createByString(e); }
function vol(b: BRepBody) {
  return b.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy).volume * 1000;
}
// Face key: kernel point query, then the face whose OUTWARD normal at that point
// matches (BRepFace.evaluator honours the face orientation).
function faceAt(root: Component, p: number[], n: number[]): BRepFace | null {
  const pt = P(p[0], p[1], p[2]);
  const hits = root.findBRepUsingPoint(pt, adsk.fusion.BRepEntityTypes.BRepFaceEntityType, 1e-4, false);
  for (let i = 0; i < hits.count; i++) {
    const f = hits.item(i) as BRepFace;
    const [ok, nn] = f.evaluator.getNormalAtPoint(pt);
    if (ok && nn.x * n[0] + nn.y * n[1] + nn.z * n[2] > 0.9999 * Math.hypot(n[0], n[1], n[2])) return f;
  }
  return null;
}
// box(x, y, z) at (x0, 0, 0): the 04 recipe with a rectangle (corner dims + size dims).
function boxAt(root: Component, x0: number, xe: string, we: string, de: string, he: string, w: number, d: number) {
  const sk = root.sketches.add(root.xYConstructionPlane);
  const ls = sk.sketchCurves.sketchLines.addTwoPointRectangle(P(x0, 0), P(x0 + w, d));
  const gc = sk.geometricConstraints, dm = sk.sketchDimensions;
  const H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation;
  const Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation;
  let c = ls.item(0).startSketchPoint;
  for (let i = 0; i < 4; i++) {
    const l = ls.item(i);
    if (Math.abs(l.startSketchPoint.geometry.y - l.endSketchPoint.geometry.y) < 1e-12) gc.addHorizontal(l); else gc.addVertical(l);
    const p = l.startSketchPoint; if (p.geometry.x + p.geometry.y < c.geometry.x + c.geometry.y) c = p;
  }
  if (x0 === 0) gc.addVerticalPoints(sk.originPoint, c);
  else dm.addDistanceDimension(sk.originPoint, c, H, P(x0 / 2, -3))!.parameter.expression = xe;
  gc.addHorizontalPoints(sk.originPoint, c);
  for (let i = 0; i < 4; i++) {
    const l = ls.item(i);
    if (!(l.startSketchPoint.geometry.isEqualTo(c.geometry) || l.endSketchPoint.geometry.isEqualTo(c.geometry))) continue;
    const hz = Math.abs(l.startSketchPoint.geometry.y - l.endSketchPoint.geometry.y) < 1e-12;
    dm.addDistanceDimension(l.startSketchPoint, l.endSketchPoint, hz ? H : Vt,
      hz ? P(x0 + w / 2, -6) : P(x0 - 6, d / 2))!.parameter.expression = hz ? we : de;
  }
  return root.features.extrudeFeatures.addSimple(sk.profiles.item(0), V(he),
    adsk.fusion.FeatureOperations.NewBodyFeatureOperation)!.bodies.item(0);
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
  add('w', '40 mm', 'mm'); add('dd', '30 mm', 'mm'); add('h', '20 mm', 'mm'); add('wall', '2 mm', 'mm');
  const out: any = {};
  const F = root.features;

  // A: open top (key: top centre, +Z).
  const A = boxAt(root, 0, '0 mm', 'w', 'dd', 'h', 40, 30); A.name = 'A_open_top';
  const topA = faceAt(root, [20, 15, 20], [0, 0, 1]);
  const sA = F.shellFeatures.createInput([topA!], false);
  sA.insideThickness = V('wall');
  F.shellFeatures.add(sA);

  // B: open top AND the x-min side (key: (x0, d/2, h/2), -X).
  const B = boxAt(root, 60, '60 mm', 'w', 'dd', 'h', 40, 30); B.name = 'B_open_top_xmin';
  const topB = faceAt(root, [80, 15, 20], [0, 0, 1]);
  const xminB = faceAt(root, [60, 15, 10], [-1, 0, 0]);
  out.keysFound = { topA: !!topA, topB: !!topB, xminB: !!xminB };
  const sB = F.shellFeatures.createInput([topB!, xminB!], false);
  sB.insideThickness = V('wall');
  F.shellFeatures.add(sB);

  const exp = (w: number, d: number, h: number, t: number) => ({
    A: w * d * h - (w - 2 * t) * (d - 2 * t) * (h - t),
    B: w * d * h - (w - t) * (d - 2 * t) * (h - t),
  });
  const e0 = exp(40, 30, 20, 2);
  out.before = { A: [vol(A), e0.A], B: [vol(B), e0.B] };
  const t1 = Date.now();
  ups.itemByName('w')!.expression = '50 mm';
  ups.itemByName('h')!.expression = '26 mm';
  ups.itemByName('wall')!.expression = '3 mm';
  design.computeAll();
  const e1 = exp(50, 30, 26, 3);
  out.after = { A: [vol(A), e1.A], B: [vol(B), e1.B] };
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
