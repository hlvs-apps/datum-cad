// 14 — the remaining profile builders datum emits: fillet_profile (a sketch fillet
// whose radius dimension is an expression), offset_profile (sketch offset with the
// auto-created offset dimension set to an expression; the source curve made
// construction so only the offset forms the profile), regular_profile (an n-gon: the
// scribed-polygon API, count fixed at export, across-flats driven by a construction
// circle), and a coil (helix_path sweeps). Measured before / after a change.
type Design = import('@adsk/fusion').adsk.fusion.Design;
type Component = import('@adsk/fusion').adsk.fusion.Component;
type BRepBody = import('@adsk/fusion').adsk.fusion.BRepBody;
type SketchLine = import('@adsk/fusion').adsk.fusion.SketchLine;

const MM = 0.1;
function P(x: number, y: number, z = 0) { return adsk.core.Point3D.create(x * MM, y * MM, z * MM); }
function V(e: string) { return adsk.core.ValueInput.createByString(e); }
function vol(b: BRepBody) { return b.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy).volume * 1000; }
function ext(root: Component, prof: any, h: string) {
  return root.features.extrudeFeatures.addSimple(prof, V(h), adsk.fusion.FeatureOperations.NewBodyFeatureOperation)!.bodies.item(0);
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
  add('pr', '3 mm', 'mm'); add('off', '2 mm', 'mm'); add('af', '18 mm', 'mm'); add('coil_d', '20 mm', 'mm');
  const out: any = { notes: [] as string[] };
  const H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation;
  const Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation;

  // A: fillet_profile(rect_profile(40, 20), pr) on ONE corner.
  const skA = root.sketches.add(root.xYConstructionPlane); skA.name = 'fillet_profile';
  const ls = skA.sketchCurves.sketchLines.addTwoPointRectangle(P(0, 0), P(40, 20));
  const gc = skA.geometricConstraints;
  for (let i = 0; i < 4; i++) {
    const l = ls.item(i);
    if (Math.abs(l.startSketchPoint.geometry.y - l.endSketchPoint.geometry.y) < 1e-12) gc.addHorizontal(l); else gc.addVertical(l);
  }
  gc.addCoincident(ls.item(0).startSketchPoint, skA.originPoint);
  skA.sketchDimensions.addDistanceDimension(ls.item(0).startSketchPoint, ls.item(0).endSketchPoint, H, P(20, -4))!.parameter.expression = '40 mm';
  skA.sketchDimensions.addDistanceDimension(ls.item(1).startSketchPoint, ls.item(1).endSketchPoint, Vt, P(44, 10))!.parameter.expression = '20 mm';
  const l0: SketchLine = ls.item(0), l1: SketchLine = ls.item(1); // corner at l0.end == l1.start
  const f = skA.sketchCurves.sketchArcs.addFillet(l0, l0.endSketchPoint.geometry, l1, l1.startSketchPoint.geometry, 3 * MM)!;
  skA.sketchDimensions.addRadialDimension(f, P(36, 4))!.parameter.expression = 'pr';
  out.notes.push('fillet: fully constrained = ' + (skA as any).isFullyConstrained);
  const A = ext(root, skA.profiles.item(0), '5 mm'); A.name = 'fillet_profile';

  // B: offset_profile(circle_profile(20), off): offset outward, source -> construction.
  const skB = root.sketches.add(root.xYConstructionPlane); skB.name = 'offset_profile';
  const c = skB.sketchCurves.sketchCircles.addByCenterRadius(P(60, 0), 10 * MM);
  skB.sketchDimensions.addDiameterDimension(c, P(72, 8))!.parameter.expression = '20 mm';
  skB.sketchDimensions.addDistanceDimension(skB.originPoint, c.centerSketchPoint, H, P(30, -3))!.parameter.expression = '60 mm';
  skB.geometricConstraints.addHorizontalPoints(skB.originPoint, c.centerSketchPoint);
  const nDims = skB.sketchDimensions.count;
  const offCurves = skB.offset(adsk.core.ObjectCollection.createWithArray([c]), P(80, 0), 2 * MM);
  out.notes.push('offset curves: ' + offCurves.count + ', new dims: ' + (skB.sketchDimensions.count - nDims));
  const od = skB.sketchDimensions.item(skB.sketchDimensions.count - 1);
  out.notes.push('offset dimension: ' + od.objectType + ' = ' + od.parameter.expression);
  od.parameter.expression = 'off';
  c.isConstruction = true;
  out.notes.push('offset profiles after source -> construction: ' + skB.profiles.count);
  const B = ext(root, skB.profiles.item(0), '5 mm'); B.name = 'offset_profile';

  // C: regular_profile(6, af): addScribedPolygon (count fixed at export) creates only a
  // PolygonConstraint (no dimension, no circle). Drive it: pin its centerPoint, a
  // construction circle on that centre with diameter = af, tangent to one edge, and
  // that edge horizontal (fixes the rotation).
  const skC = root.sketches.add(root.xYConstructionPlane); skC.name = 'regular_profile';
  let C: BRepBody | null = null;
  try {
    const lines: any = skC.sketchCurves.sketchLines;
    const poly = lines.addScribedPolygon(P(0.3, 61), 6, 0.05, 9.4 * MM, false);
    const pc: any = skC.geometricConstraints.item(0);
    out.notes.push('addScribedPolygon: ' + poly.count + ' lines, constraint ' + pc.objectType);
    const centre = pc.centerPoint;
    skC.geometricConstraints.addVerticalPoints(skC.originPoint, centre);
    skC.sketchDimensions.addDistanceDimension(skC.originPoint, centre, Vt, P(-4, 30))!.parameter.expression = '60 mm';
    const circ = skC.sketchCurves.sketchCircles.addByCenterRadius(centre, 9 * MM);
    circ.isConstruction = true;
    skC.geometricConstraints.addTangent(poly.item(0), circ);
    skC.geometricConstraints.addHorizontal(poly.item(0));
    skC.sketchDimensions.addDiameterDimension(circ, P(12, 70))!.parameter.expression = 'af';
    out.notes.push('polygon: fully constrained = ' + (skC as any).isFullyConstrained);
    C = ext(root, skC.profiles.item(0), '5 mm'); C.name = 'regular_profile';
  } catch (e) { out.notes.push('regular polygon: ' + String(e).slice(0, 160)); }

  // D: coil — NOT creatable: root.features.coilFeatures has only item / itemByName /
  // count (no createInput / add) in this API; helix_path sweeps must be frozen.
  let D: BRepBody | null = null;
  try {
    const cf: any = root.features.coilFeatures;
    const ci = cf.createInput(root.xYConstructionPlane, P(0, -60), V('coil_d'),
      adsk.fusion.FeatureOperations.NewBodyFeatureOperation);
    ci.setToRevolutionAndHeight(V('3'), V('12 mm'), V('0 deg'));
    ci.sectionType = adsk.fusion.CoilFeatureSectionTypes.CircularCoilFeatureSectionType;
    ci.sectionSize = V('2 mm');
    const coil = cf.add(ci);
    D = coil.bodies.item(0); D!.name = 'coil';
    out.notes.push('coil: ok');
  } catch (e) { out.notes.push('coil: ' + String(e).slice(0, 200)); }

  const exp = (pr: number, off: number, af: number) => ({
    A: (800 - (1 - Math.PI / 4) * pr * pr) * 5,
    B: Math.PI * (10 + off) ** 2 * 5,
    C: 6 * (af / 2) ** 2 * Math.tan(Math.PI / 6) * 5, // hexagon area = 2*sqrt(3)*a^2 with a = af/2
  });
  const rep = (e: any) => ({ A: [vol(A), e.A], B: [vol(B), e.B], C: C ? [vol(C), e.C] : null, coil: D ? vol(D) : null });
  out.before = rep(exp(3, 2, 18));
  const t1 = Date.now();
  ups.itemByName('pr')!.expression = '5 mm';
  ups.itemByName('off')!.expression = '4 mm';
  ups.itemByName('af')!.expression = '24 mm';
  ups.itemByName('coil_d')!.expression = '30 mm';
  design.computeAll();
  out.after = rep(exp(5, 4, 24));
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
