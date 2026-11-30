// 09 — Hole feature with diameter / depth as expressions: a blind simple hole (flat
// bottom = datum's bore_hole: tipAngle 180 deg; default is a 118 deg drill point), a
// through-all counterbore and a countersink, each positioned by a SKETCH POINT on a
// construction plane at the top face, pinned by expression dimensions.
type Design = import('@adsk/fusion').adsk.fusion.Design;
type Component = import('@adsk/fusion').adsk.fusion.Component;
type BRepBody = import('@adsk/fusion').adsk.fusion.BRepBody;
type Sketch = import('@adsk/fusion').adsk.fusion.Sketch;

const MM = 0.1;
function P(x: number, y: number, z = 0) { return adsk.core.Point3D.create(x * MM, y * MM, z * MM); }
function V(e: string) { return adsk.core.ValueInput.createByString(e); }
function vol(b: BRepBody) { return b.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy).volume * 1000; }
// A sketch point pinned to (xe, ye) from the sketch origin (drawn slightly off — see 04).
let jitter = 0;
function pointAt(sk: Sketch, xe: string, ye: string, x: number, y: number) {
  jitter++;
  const sp = sk.sketchPoints.add(P(x * (1 + 0.01 * jitter), y * (1 + 0.013 * jitter)));
  const H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation;
  const Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation;
  sk.sketchDimensions.addDistanceDimension(sk.originPoint, sp, H, P(x / 2, y + 3))!.parameter.expression = xe;
  sk.sketchDimensions.addDistanceDimension(sk.originPoint, sp, Vt, P(x + 3, y / 2))!.parameter.expression = ye;
  return sp;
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
  add('t', '10 mm', 'mm'); add('hole_d', '6 mm', 'mm'); add('depth', '7 mm', 'mm');
  add('cb_d', '11 mm', 'mm'); add('cb_depth', '4 mm', 'mm'); add('cs_d', '12 mm', 'mm'); add('cs_ang', '90 deg', 'deg');
  add('hx', '12 mm', 'mm');
  const out: any = {};
  const F = root.features;

  // Plate 80 x 30 x t, corner at the origin.
  const skB = root.sketches.add(root.xYConstructionPlane);
  const ls = skB.sketchCurves.sketchLines.addTwoPointRectangle(P(0, 0), P(80, 30));
  skB.geometricConstraints.addCoincident(ls.item(0).startSketchPoint, skB.originPoint);
  const plate = F.extrudeFeatures.addSimple(skB.profiles.item(0), V('t'),
    adsk.fusion.FeatureOperations.NewBodyFeatureOperation)!.bodies.item(0);
  plate.name = 'plate';

  const cpIn = root.constructionPlanes.createInput();
  cpIn.setByOffset(root.xYConstructionPlane, V('t'));
  const top = root.constructionPlanes.add(cpIn)!;
  const skH = root.sketches.add(top);
  skH.name = 'hole_points';
  const p1 = pointAt(skH, 'hx', '15 mm', 12, 15);
  const p2 = pointAt(skH, 'hx + 28 mm', '15 mm', 40, 15);
  const p3 = pointAt(skH, 'hx + 56 mm', '15 mm', 68, 15);

  // 1. Simple blind hole, flat bottom.
  const h1 = F.holeFeatures.createSimpleInput(V('hole_d'));
  h1.setPositionBySketchPoint(p1);
  h1.setDistanceExtent(V('depth'));
  h1.tipAngle = V('180 deg');
  h1.participantBodies = [plate];
  const hole1 = F.holeFeatures.add(h1)!;
  out.afterSimple = vol(plate);

  // 2. Counterbore, through all (direction: into the plate).
  const h2 = F.holeFeatures.createCounterboreInput(V('hole_d'), V('cb_d'), V('cb_depth'));
  h2.setPositionBySketchPoint(p2);
  h2.setAllExtent(adsk.fusion.ExtentDirections.PositiveExtentDirection);
  h2.participantBodies = [plate];
  F.holeFeatures.add(h2);
  out.afterCbore = vol(plate);

  // 3. Countersink, depth t, flat bottom.
  const h3 = F.holeFeatures.createCountersinkInput(V('hole_d'), V('cs_d'), V('cs_ang'));
  h3.setPositionBySketchPoint(p3);
  h3.setDistanceExtent(V('t'));
  h3.tipAngle = V('180 deg');
  h3.participantBodies = [plate];
  F.holeFeatures.add(h3);

  const expect = (t: number, d: number, dep: number, cb: number, cbd: number, cs: number, ang: number) => {
    const r = d / 2, R = cb / 2, S = cs / 2;
    const simple = Math.PI * r * r * dep;
    const cbore = Math.PI * R * R * cbd + Math.PI * r * r * (t - cbd);
    const hcs = (S - r) / Math.tan(ang / 2); // countersink cone height
    const csink = Math.PI * hcs / 3 * (S * S + S * r + r * r) + Math.PI * r * r * (t - hcs);
    return 80 * 30 * t - simple - cbore - csink;
  };
  out.before = [vol(plate), expect(10, 6, 7, 11, 4, 12, Math.PI / 2)];
  out.hole1 = { diameter: (hole1 as any).holeDiameter.expression, extent: hole1.extentDefinition ? hole1.extentDefinition.objectType : null };
  const t1 = Date.now();
  ups.itemByName('t')!.expression = '12 mm';
  ups.itemByName('hole_d')!.expression = '5 mm';
  ups.itemByName('depth')!.expression = '9 mm';
  ups.itemByName('cb_d')!.expression = '10 mm';
  ups.itemByName('cs_d')!.expression = '11 mm';
  ups.itemByName('hx')!.expression = '14 mm';
  design.computeAll();
  out.after = [vol(plate), expect(12, 5, 9, 10, 4, 11, Math.PI / 2)];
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
