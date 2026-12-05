// 08 — rectangular and circular patterns with count and spacing / angle as
// expressions. datum's linear_pattern / circular_pattern are compounds of BODY copies,
// so bodies are patterned (one new body per copy); a FEATURE pattern (a cut repeated
// on a plate — the usual bolt circle) is probed too. The counts change on recompute.
type Design = import('@adsk/fusion').adsk.fusion.Design;
type Component = import('@adsk/fusion').adsk.fusion.Component;
type BRepBody = import('@adsk/fusion').adsk.fusion.BRepBody;

const MM = 0.1;
function P(x: number, y: number, z = 0) { return adsk.core.Point3D.create(x * MM, y * MM, z * MM); }
function V(e: string) { return adsk.core.ValueInput.createByString(e); }
// Cylinder d x h with its axis at (cx, cy) (expressions), base on XY.
function cyl(root: Component, cxe: string, cye: string, de: string, he: string, cx: number, cy: number, d: number) {
  const sk = root.sketches.add(root.xYConstructionPlane);
  const c = sk.sketchCurves.sketchCircles.addByCenterRadius(P(cx * 1.01 + 0.1, cy * 1.02 + 0.1), d / 2 * MM);
  const H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation;
  const Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation;
  if (cx === 0) sk.geometricConstraints.addVerticalPoints(sk.originPoint, c.centerSketchPoint);
  else sk.sketchDimensions.addDistanceDimension(sk.originPoint, c.centerSketchPoint, H, P(cx / 2, -3))!.parameter.expression = cx > 0 ? cxe : '-(' + cxe + ')';
  if (cy === 0) sk.geometricConstraints.addHorizontalPoints(sk.originPoint, c.centerSketchPoint);
  else sk.sketchDimensions.addDistanceDimension(sk.originPoint, c.centerSketchPoint, Vt, P(-3, cy / 2))!.parameter.expression = cy > 0 ? cye : '-(' + cye + ')';
  sk.sketchDimensions.addDiameterDimension(c, P(cx + d, cy + d))!.parameter.expression = de;
  return root.features.extrudeFeatures.addSimple(sk.profiles.item(0), V(he),
    adsk.fusion.FeatureOperations.NewBodyFeatureOperation)!;
}
function bodies(root: Component) {
  const r: string[] = [];
  for (let i = 0; i < root.bRepBodies.count; i++) {
    const b = root.bRepBodies.item(i);
    const c = b.getPhysicalProperties(adsk.fusion.CalculationAccuracy.HighCalculationAccuracy).centerOfMass;
    r.push(b.name + ' @(' + (c.x * 10).toFixed(3) + ', ' + (c.y * 10).toFixed(3) + ', ' + (c.z * 10).toFixed(3) + ')');
  }
  return r;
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
  add('n_lin', '4', ''); add('pitch', '10 mm', 'mm'); add('n_cir', '6', ''); add('bc_r', '25 mm', 'mm');
  add('n_hole', '5', ''); add('sweep_ang', '360 deg', 'deg');
  const out: any = {};
  const F = root.features;

  // linear_pattern(peg, n, pitch, datum_z()): copies along +Z (datum's axis), bodies.
  const peg = cyl(root, '0 mm', '0 mm', '4 mm', '5 mm', 0, 0, 4).bodies.item(0);
  peg.name = 'lin';
  const li = F.rectangularPatternFeatures.createInput([peg], root.zConstructionAxis, V('n_lin'), V('pitch'),
    adsk.fusion.PatternDistanceType.SpacingPatternDistanceType);
  // GOTCHA: without an explicit direction two the input defaults to a SECOND direction
  // with 3 coincident copies (12 bodies for n = 4). Pin it to quantity 1.
  li.setDirectionTwo(root.yConstructionAxis, V('1'), V('0 mm'));
  const lin = F.rectangularPatternFeatures.add(li)!;

  // circular_pattern(boss, n, r, datum_z()): the boss is moved out to radius r along +X
  // (a parametric Move), then patterned about Z over 360 deg.
  const boss = cyl(root, '0 mm', '0 mm', '6 mm', '3 mm', 0, 0, 6).bodies.item(0);
  boss.name = 'cir';
  const mi = F.moveFeatures.createInput2([boss]);
  mi.defineAsTranslateXYZ(V('bc_r'), V('0 mm'), V('0 mm'), true);
  F.moveFeatures.add(mi);
  const ci = F.circularPatternFeatures.createInput([boss], root.zConstructionAxis);
  ci.quantity = V('n_cir');
  ci.totalAngle = V('sweep_ang');
  ci.isSymmetric = false;
  const cir = F.circularPatternFeatures.add(ci)!;

  // FEATURE pattern: a plate with one cut hole, the CUT feature patterned around Z.
  const skPl = root.sketches.add(root.xYConstructionPlane);
  skPl.sketchCurves.sketchCircles.addByCenterRadius(P(0, 0), 40 * MM);
  const plate = F.extrudeFeatures.addSimple(skPl.profiles.item(0), V('-4 mm'),
    adsk.fusion.FeatureOperations.NewBodyFeatureOperation)!.bodies.item(0);
  plate.name = 'plate';
  const skH = root.sketches.add(root.xYConstructionPlane);
  const hc = skH.sketchCurves.sketchCircles.addByCenterRadius(P(30, 0), 2.5 * MM);
  const hIn = F.extrudeFeatures.createInput(skH.profiles.item(0), adsk.fusion.FeatureOperations.CutFeatureOperation);
  hIn.setDistanceExtent(false, V('-4 mm'));
  hIn.participantBodies = [plate];
  const holeCut = F.extrudeFeatures.add(hIn)!;
  const fi = F.circularPatternFeatures.createInput([holeCut], root.zConstructionAxis);
  fi.quantity = V('n_hole');
  fi.totalAngle = V('360 deg');
  const fpat = F.circularPatternFeatures.add(fi)!;
  const plateVol = () => plate.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy).volume * 1000;

  out.before = { bodies: bodies(root), linCount: lin.bodies.count, cirCount: cir.bodies.count,
    plate: [plateVol(), Math.PI * 1600 * 4 - 5 * Math.PI * 6.25 * 4] };
  const t1 = Date.now();
  ups.itemByName('n_lin')!.expression = '6';
  ups.itemByName('pitch')!.expression = '7 mm';
  ups.itemByName('n_cir')!.expression = '8';
  ups.itemByName('bc_r')!.expression = '30 mm';
  ups.itemByName('n_hole')!.expression = '7';
  design.computeAll();
  out.after = { bodies: bodies(root), linCount: lin.bodies.count, cirCount: cir.bodies.count,
    plate: [plateVol(), Math.PI * 1600 * 4 - 7 * Math.PI * 6.25 * 4] };
  // A count that is not a whole number?
  try { ups.itemByName('n_lin')!.expression = '2.5'; design.computeAll(); out.fractionalCount = 'accepted, copies=' + lin.bodies.count + ' quantity=' + (lin as any).quantityOne.value; }
  catch (e) { out.fractionalCount = 'rejected: ' + String(e).slice(0, 120); }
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
