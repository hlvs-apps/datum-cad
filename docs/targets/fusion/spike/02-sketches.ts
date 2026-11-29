// 02 — sketches driven by user parameters: base plane, offset plane, angled plane;
// lines, three-point arc, circle; dimensions whose expression names user params;
// a polygon whose vertex coordinates are expressions (pinned by dimensions from the
// sketch origin). Then a parameter change, and the solved geometry is re-read.
// NOTE: this polygon has no two vertices sharing an x or y; when some do, draw the
// vertices slightly off their target first (04-primitives.ts `jit`), else the next
// origin dimension fails with VCS_SKETCH_OVER_CONSTRAINTS.
type Design = import('@adsk/fusion').adsk.fusion.Design;
type Sketch = import('@adsk/fusion').adsk.fusion.Sketch;
type SketchPoint = import('@adsk/fusion').adsk.fusion.SketchPoint;
type SketchLine = import('@adsk/fusion').adsk.fusion.SketchLine;

const MM = 0.1; // API lengths are centimetres: 1 mm = 0.1 cm.

function P(x_mm: number, y_mm: number) { return adsk.core.Point3D.create(x_mm * MM, y_mm * MM, 0); }

// Pin a sketch point to (xExpr, yExpr) relative to the sketch origin. The point must
// already sit at its evaluated position (xVal, yVal in mm): a distance dimension is a
// MAGNITUDE, so the side comes from the initial geometry and the expression must be
// positive there (a negative coordinate is written as -(expr)); 0 is a
// horizontal/vertical-points constraint, never a 0 dimension.
function pin(sk: Sketch, pt: SketchPoint, xExpr: string, xVal: number, yExpr: string, yVal: number) {
  const o = sk.originPoint;
  const gc = sk.geometricConstraints;
  const dims = sk.sketchDimensions;
  if (Math.abs(xVal) < 1e-9) gc.addVerticalPoints(o, pt);
  else {
    const d = dims.addDistanceDimension(o, pt, adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation,
      P(xVal / 2, yVal + 3))!;
    d.parameter.expression = xVal > 0 ? xExpr : '-(' + xExpr + ')';
  }
  if (Math.abs(yVal) < 1e-9) gc.addHorizontalPoints(o, pt);
  else {
    const d = dims.addDistanceDimension(o, pt, adsk.fusion.DimensionOrientations.VerticalDimensionOrientation,
      P(xVal + 3, yVal / 2))!;
    d.parameter.expression = yVal > 0 ? yExpr : '-(' + yExpr + ')';
  }
}

// Closed polyline through `pts` (mm, already evaluated) with each vertex pinned.
function polygon(sk: Sketch, pts: [number, number][], exprs: [string, string][]) {
  const lines = sk.sketchCurves.sketchLines;
  const first = lines.addByTwoPoints(P(pts[0][0], pts[0][1]), P(pts[1][0], pts[1][1]));
  let prev: SketchLine = first;
  const vertices: SketchPoint[] = [first.startSketchPoint, first.endSketchPoint];
  for (let i = 2; i < pts.length; i++) {
    prev = lines.addByTwoPoints(prev.endSketchPoint, P(pts[i][0], pts[i][1]));
    vertices.push(prev.endSketchPoint);
  }
  lines.addByTwoPoints(prev.endSketchPoint, first.startSketchPoint);
  for (let i = 0; i < pts.length; i++) {
    if (Math.abs(pts[i][0]) < 1e-9 && Math.abs(pts[i][1]) < 1e-9) {
      sk.geometricConstraints.addCoincident(vertices[i], sk.originPoint);
    } else {
      pin(sk, vertices[i], exprs[i][0], pts[i][0], exprs[i][1], pts[i][1]);
    }
  }
}

function profileInfo(sk: Sketch) {
  const r: any[] = [];
  for (let i = 0; i < sk.profiles.count; i++) {
    const p = sk.profiles.item(i);
    const a = p.areaProperties(adsk.fusion.CalculationAccuracy.HighCalculationAccuracy);
    const bb = p.boundingBox;
    r.push({ area_mm2: +(a.area * 100).toFixed(6),
      min: [+(bb.minPoint.x * 10).toFixed(4), +(bb.minPoint.y * 10).toFixed(4)],
      max: [+(bb.maxPoint.x * 10).toFixed(4), +(bb.maxPoint.y * 10).toFixed(4)] });
  }
  return { fully: (sk as any).isFullyConstrained, profiles: r };
}

function run() {
  const app = adsk.core.Application.get();
  app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);
  const design = app.activeProduct as Design;
  design.designType = adsk.fusion.DesignTypes.ParametricDesignType;
  const root = design.rootComponent;
  const ups = design.userParameters;
  const add = (n: string, e: string, u: string) => ups.add(n, adsk.core.ValueInput.createByString(e), u, '');
  add('w', '40 mm', 'mm'); add('h', '20 mm', 'mm'); add('off', '10 mm', 'mm');
  add('ang', '30 deg', 'deg'); add('dia', '12 mm', 'mm'); add('lean', '15 deg', 'deg');
  add('arc_r', '8 mm', 'mm');
  const out: any = {};

  // A: rectangle on XY, corner on the origin, w x h by dimensions.
  const skA = root.sketches.add(root.xYConstructionPlane);
  skA.name = 'A_rect';
  const rect = skA.sketchCurves.sketchLines.addTwoPointRectangle(P(0, 0), P(40, 20));
  const l0 = rect.item(0), l1 = rect.item(1);
  skA.geometricConstraints.addCoincident(l0.startSketchPoint, skA.originPoint);
  for (let i = 0; i < 4; i++) {
    const l = rect.item(i);
    const dx = Math.abs(l.startSketchPoint.geometry.x - l.endSketchPoint.geometry.x);
    if (dx > 1e-9) skA.geometricConstraints.addHorizontal(l); else skA.geometricConstraints.addVertical(l);
  }
  const dw = skA.sketchDimensions.addDistanceDimension(l0.startSketchPoint, l0.endSketchPoint,
    adsk.fusion.DimensionOrientations.AlignedDimensionOrientation, P(20, -4))!;
  dw.parameter.expression = 'w';
  const dh = skA.sketchDimensions.addDistanceDimension(l1.startSketchPoint, l1.endSketchPoint,
    adsk.fusion.DimensionOrientations.AlignedDimensionOrientation, P(44, 10))!;
  dh.parameter.expression = 'h';
  out.A_dimNames = [dw.parameter.name, dh.parameter.name];

  // B: offset construction plane (offset = expression), circle with diameter = dia.
  const cpIn = root.constructionPlanes.createInput();
  cpIn.setByOffset(root.xYConstructionPlane, adsk.core.ValueInput.createByString('off * 2'));
  const offPlane = root.constructionPlanes.add(cpIn)!;
  offPlane.name = 'offset_plane';
  const skB = root.sketches.add(offPlane);
  skB.name = 'B_circle';
  const c = skB.sketchCurves.sketchCircles.addByCenterRadius(P(0, 0), 6 * MM);
  skB.geometricConstraints.addCoincident(c.centerSketchPoint, skB.originPoint);
  skB.sketchDimensions.addDiameterDimension(c, P(8, 8))!.parameter.expression = 'dia';

  // C: plane at an angle about the X axis, a D shape: chord line + three-point arc,
  // radius dimensioned by arc_r and both ends pinned symmetric about the origin.
  const cpIn2 = root.constructionPlanes.createInput();
  cpIn2.setByAngle(root.xConstructionAxis, adsk.core.ValueInput.createByString('ang'), root.xYConstructionPlane);
  const angPlane = root.constructionPlanes.add(cpIn2)!;
  angPlane.name = 'angle_plane';
  const skC = root.sketches.add(angPlane);
  skC.name = 'C_arc';
  const arc = skC.sketchCurves.sketchArcs.addByThreePoints(P(-8, 0), P(0, 8), P(8, 0));
  const chord = skC.sketchCurves.sketchLines.addByTwoPoints(arc.startSketchPoint, arc.endSketchPoint);
  skC.sketchDimensions.addRadialDimension(arc, P(4, 10))!.parameter.expression = 'arc_r';
  skC.geometricConstraints.addCoincident(arc.centerSketchPoint, skC.originPoint);
  skC.geometricConstraints.addHorizontal(chord);
  skC.geometricConstraints.addCoincident(skC.originPoint, chord); // addMidPoint here is over-constrained
  out.C_planeNormal = (() => { const n = angPlane.geometry.normal; return [n.x, n.y, n.z].map(v => +v.toFixed(6)); })();

  // D: polygon whose vertices are expressions (one vertex at negative x).
  const skD = root.sketches.add(root.xYConstructionPlane);
  skD.name = 'D_polygon';
  const lean = 15 * Math.PI / 180;
  polygon(skD,
    [[0, 0], [40, 0], [40 - 20 * Math.tan(lean), 20], [-10, 10]],
    [['0 mm', '0 mm'], ['w', '0 mm'], ['w - h * tan(lean)', 'h'], ['-(w / 4)', 'h / 2']]);
  out.D_dims = [] as string[];
  for (let i = 0; i < skD.sketchDimensions.count; i++) {
    const p = skD.sketchDimensions.item(i).parameter;
    out.D_dims.push(p.name + '=' + p.expression + ' -> ' + (p.value * 10).toFixed(4) + ' mm');
  }

  // E: what does a NEGATIVE distance-dimension expression do?
  const skE = root.sketches.add(root.xYConstructionPlane);
  skE.name = 'E_negative';
  const le = skE.sketchCurves.sketchLines.addByTwoPoints(P(0, 0), P(5, 0));
  skE.geometricConstraints.addCoincident(le.startSketchPoint, skE.originPoint);
  skE.geometricConstraints.addHorizontal(le);
  const de = skE.sketchDimensions.addDistanceDimension(le.startSketchPoint, le.endSketchPoint,
    adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation, P(2, -3))!;
  try { de.parameter.expression = '-(5 mm)'; out.E_negative = 'accepted: value ' + de.parameter.value * 10 + ' mm, end x ' + le.endSketchPoint.geometry.x * 10; }
  catch (e) { out.E_negative = 'rejected: ' + String(e).slice(0, 120); }

  out.before = { A: profileInfo(skA), B: profileInfo(skB), C: profileInfo(skC), D: profileInfo(skD) };
  ups.itemByName('w')!.expression = '50 mm';
  ups.itemByName('h')!.expression = '30 mm';
  ups.itemByName('dia')!.expression = '16 mm';
  ups.itemByName('arc_r')!.expression = '10 mm';
  ups.itemByName('off')!.expression = '15 mm';
  ups.itemByName('ang')!.expression = '45 deg';
  out.after = { A: profileInfo(skA), B: profileInfo(skB), C: profileInfo(skC), D: profileInfo(skD) };
  out.offPlaneZ_mm = offPlane.geometry.origin.z * 10;
  out.angPlaneNormal = (() => { const n = angPlane.geometry.normal; return [n.x, n.y, n.z].map(v => +v.toFixed(6)); })();
  out.skCtoModel = (() => { const m = skC.transform.asArray(); return m.map(v => +v.toFixed(6)); })();
  adsk.result = JSON.stringify(out);
}

run();
