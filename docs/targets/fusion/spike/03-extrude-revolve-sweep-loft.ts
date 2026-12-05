// 03 — extrude by an expression distance (new body, join, cut, intersect), revolve by
// an expression angle, sweep along a path (an arc in the XZ plane, and a 3D fitted
// spline through points — datum's point_path), loft between two profiles. Then a
// parameter change and a recompute; every body is measured before and after.
type Design = import('@adsk/fusion').adsk.fusion.Design;
type Component = import('@adsk/fusion').adsk.fusion.Component;
type BRepBody = import('@adsk/fusion').adsk.fusion.BRepBody;
type Sketch = import('@adsk/fusion').adsk.fusion.Sketch;

const MM = 0.1; // API lengths are cm
function P(x: number, y: number, z = 0) { return adsk.core.Point3D.create(x * MM, y * MM, z * MM); }
function V(e: string) { return adsk.core.ValueInput.createByString(e); }

function bodyInfo(b: BRepBody) {
  const pp = b.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy);
  const bb = b.boundingBox;
  const r = (v: number, k: number) => +(v * k).toFixed(4);
  return { name: b.name, volume_mm3: r(pp.volume, 1000), area_mm2: r(pp.area, 100),
    min: [r(bb.minPoint.x, 10), r(bb.minPoint.y, 10), r(bb.minPoint.z, 10)],
    max: [r(bb.maxPoint.x, 10), r(bb.maxPoint.y, 10), r(bb.maxPoint.z, 10)] };
}
function allBodies(root: Component) {
  const r: any[] = [];
  for (let i = 0; i < root.bRepBodies.count; i++) r.push(bodyInfo(root.bRepBodies.item(i)));
  return r;
}
// Rectangle with its min corner at (x0, y0) mm, sized by two expressions; corner pinned by
// distance dimensions from the sketch origin (see 02).
function rectSketch(root: Component, plane: any, name: string, x0: number, y0: number, w: number, h: number,
                    x0e: string, y0e: string, we: string, he: string): Sketch {
  const sk = root.sketches.add(plane);
  sk.name = name;
  const ls = sk.sketchCurves.sketchLines.addTwoPointRectangle(P(x0, y0), P(x0 + w, y0 + h));
  const gc = sk.geometricConstraints, dims = sk.sketchDimensions;
  for (let i = 0; i < 4; i++) {
    const l = ls.item(i);
    if (Math.abs(l.startSketchPoint.geometry.y - l.endSketchPoint.geometry.y) < 1e-12) gc.addHorizontal(l); else gc.addVertical(l);
  }
  // find the min corner among the 4 start points
  let c = ls.item(0).startSketchPoint;
  for (let i = 0; i < 4; i++) { const p = ls.item(i).startSketchPoint; if (p.geometry.x + p.geometry.y < c.geometry.x + c.geometry.y) c = p; }
  const H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation;
  const Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation;
  if (Math.abs(x0) < 1e-9) gc.addVerticalPoints(sk.originPoint, c);
  else dims.addDistanceDimension(sk.originPoint, c, H, P(x0 / 2, y0 - 3))!.parameter.expression = x0 > 0 ? x0e : '-(' + x0e + ')';
  if (Math.abs(y0) < 1e-9) gc.addHorizontalPoints(sk.originPoint, c);
  else dims.addDistanceDimension(sk.originPoint, c, Vt, P(x0 - 3, y0 / 2))!.parameter.expression = y0 > 0 ? y0e : '-(' + y0e + ')';
  // width along x, height along y on the lines touching the corner
  for (let i = 0; i < 4; i++) {
    const l = ls.item(i);
    const horiz = Math.abs(l.startSketchPoint.geometry.y - l.endSketchPoint.geometry.y) < 1e-12;
    const touches = l.startSketchPoint === c || l.endSketchPoint === c ||
      (l.startSketchPoint.geometry.isEqualTo(c.geometry) || l.endSketchPoint.geometry.isEqualTo(c.geometry));
    if (!touches) continue;
    dims.addDistanceDimension(l.startSketchPoint, l.endSketchPoint, horiz ? H : Vt,
      horiz ? P(x0 + w / 2, y0 - 6) : P(x0 - 6, y0 + h / 2))!.parameter.expression = horiz ? we : he;
  }
  return sk;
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
  add('w', '40 mm', 'mm'); add('dd', '30 mm', 'mm'); add('t', '10 mm', 'mm');
  add('boss', '6 mm', 'mm'); add('pocket', '4 mm', 'mm'); add('ang', '270 deg', 'deg');
  add('pipe_d', '6 mm', 'mm'); add('bend_r', '30 mm', 'mm'); add('loft_h', '25 mm', 'mm');
  const out: any = {};
  const F = root.features;

  // 1. NewBody: w x dd rectangle, extruded t.
  const skBase = rectSketch(root, root.xYConstructionPlane, 'base', 0, 0, 40, 30, '0 mm', '0 mm', 'w', 'dd');
  const ext1In = F.extrudeFeatures.createInput(skBase.profiles.item(0), adsk.fusion.FeatureOperations.NewBodyFeatureOperation);
  ext1In.setDistanceExtent(false, V('t'));
  const ext1 = F.extrudeFeatures.add(ext1In)!;
  const plate = ext1.bodies.item(0);
  plate.name = 'plate';

  // 2. Join: a boss on a plane offset by t (sketch on a CONSTRUCTION plane, not a face).
  const cpIn = root.constructionPlanes.createInput();
  cpIn.setByOffset(root.xYConstructionPlane, V('t'));
  const top = root.constructionPlanes.add(cpIn)!;
  top.name = 'top_plane';
  const skBoss = rectSketch(root, top, 'boss', 5, 5, 10, 10, '5 mm', '5 mm', '10 mm', '10 mm');
  const ext2In = F.extrudeFeatures.createInput(skBoss.profiles.item(0), adsk.fusion.FeatureOperations.JoinFeatureOperation);
  ext2In.setDistanceExtent(false, V('boss'));
  ext2In.participantBodies = [plate];
  F.extrudeFeatures.add(ext2In);

  // 3. Cut: a pocket from the top plane DOWN (negative direction), depth = pocket.
  const skPocket = rectSketch(root, top, 'pocket', 22, 8, 12, 14, '22 mm', '8 mm', '12 mm', '14 mm');
  const ext3In = F.extrudeFeatures.createInput(skPocket.profiles.item(0), adsk.fusion.FeatureOperations.CutFeatureOperation);
  ext3In.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(V('pocket')),
    adsk.fusion.ExtentDirections.NegativeExtentDirection);
  ext3In.participantBodies = [plate];
  F.extrudeFeatures.add(ext3In);
  out.plate_built = bodyInfo(plate);

  // 4. Intersect: a second body (new) intersected with a cylinder extrude.
  const skB2 = rectSketch(root, root.xYConstructionPlane, 'cube2', 60, 0, 20, 20, '60 mm', '0 mm', '20 mm', '20 mm');
  const e4 = F.extrudeFeatures.addSimple(skB2.profiles.item(0), V('20 mm'), adsk.fusion.FeatureOperations.NewBodyFeatureOperation)!;
  const cube2 = e4.bodies.item(0); cube2.name = 'intersected';
  const skCyl = root.sketches.add(root.xYConstructionPlane); skCyl.name = 'cyl';
  skCyl.sketchCurves.sketchCircles.addByCenterRadius(P(70, 10), 12 * MM);
  const e5In = F.extrudeFeatures.createInput(skCyl.profiles.item(0), adsk.fusion.FeatureOperations.IntersectFeatureOperation);
  e5In.setDistanceExtent(false, V('20 mm'));
  e5In.participantBodies = [cube2];
  F.extrudeFeatures.add(e5In);

  // 5. Revolve by an expression angle: an L-shaped profile on XZ about the Z axis.
  const skRev = root.sketches.add(root.xZConstructionPlane); skRev.name = 'rev';
  // XZ sketch: sketch x = model X, sketch y = model -Z (check skRev.transform)
  const rl = skRev.sketchCurves.sketchLines;
  const pts = [P(-100, 0), P(-110, 0), P(-110, -8), P(-100, -8)];
  for (let i = 0; i < 4; i++) rl.addByTwoPoints(pts[i], pts[(i + 1) % 4]);
  const revIn = F.revolveFeatures.createInput(skRev.profiles.item(0), root.zConstructionAxis, adsk.fusion.FeatureOperations.NewBodyFeatureOperation);
  revIn.setAngleExtent(false, V('ang'));
  const rev = F.revolveFeatures.add(revIn)!;
  rev.bodies.item(0).name = 'revolved';
  out.xzSketchTransform = skRev.transform.asArray().map(v => +v.toFixed(6));

  // 6. Sweep a circle along an arc path (path sketch on XZ, profile on a plane normal to
  // the path start).
  const skPath = root.sketches.add(root.xZConstructionPlane); skPath.name = 'path';
  const arc = skPath.sketchCurves.sketchArcs.addByCenterStartSweep(P(0, 0), P(30, 0), Math.PI / 2);
  skPath.geometricConstraints.addCoincident(arc.centerSketchPoint, skPath.originPoint);
  skPath.sketchDimensions.addRadialDimension(arc, P(20, 10))!.parameter.expression = 'bend_r';
  const path = F.createPath(arc);
  const sp = arc.startSketchPoint.worldGeometry;
  const cpIn3 = root.constructionPlanes.createInput();
  cpIn3.setByDistanceOnPath(path, V('0'));
  const pathPlane = root.constructionPlanes.add(cpIn3)!;
  const skProf = root.sketches.add(pathPlane); skProf.name = 'sweep_profile';
  const c0 = skProf.modelToSketchSpace(sp);
  const circ = skProf.sketchCurves.sketchCircles.addByCenterRadius(c0, 3 * MM);
  skProf.sketchDimensions.addDiameterDimension(circ, adsk.core.Point3D.create(c0.x + 0.5, c0.y + 0.5, 0))!.parameter.expression = 'pipe_d';
  const swIn = F.sweepFeatures.createInput(skProf.profiles.item(0), path, adsk.fusion.FeatureOperations.NewBodyFeatureOperation);
  const sw = F.sweepFeatures.add(swIn)!;
  sw.bodies.item(0).name = 'swept_arc';

  // 7. Sweep along a 3D fitted spline through points (datum point_path).
  const sk3 = root.sketches.add(root.xYConstructionPlane); sk3.name = 'spline_path';
  const pc = adsk.core.ObjectCollection.create();
  for (let i = 0; i <= 8; i++) {
    const a = i * Math.PI / 8;
    pc.add(P(-60 + 20 * Math.cos(a), -60 + 20 * Math.sin(a), i * 4));
  }
  const spl = sk3.sketchCurves.sketchFittedSplines.add(pc);
  const path2 = F.createPath(spl);
  const cpIn4 = root.constructionPlanes.createInput();
  cpIn4.setByDistanceOnPath(path2, V('0'));
  const pl2 = root.constructionPlanes.add(cpIn4)!;
  const skProf2 = root.sketches.add(pl2); skProf2.name = 'spline_profile';
  const c2 = skProf2.modelToSketchSpace(spl.startSketchPoint.worldGeometry);
  skProf2.sketchCurves.sketchCircles.addByCenterRadius(c2, 2 * MM);
  const sw2 = F.sweepFeatures.add(F.sweepFeatures.createInput(skProf2.profiles.item(0), path2, adsk.fusion.FeatureOperations.NewBodyFeatureOperation))!;
  sw2.bodies.item(0).name = 'swept_spline';

  // 8. Loft: rectangle at z=0 to circle at z=loft_h.
  const skL1 = rectSketch(root, root.xYConstructionPlane, 'loft_a', 100, -10, 20, 20, '100 mm', '-10 mm', '20 mm', '20 mm');
  const cpIn5 = root.constructionPlanes.createInput();
  cpIn5.setByOffset(root.xYConstructionPlane, V('loft_h'));
  const lp = root.constructionPlanes.add(cpIn5)!;
  const skL2 = root.sketches.add(lp); skL2.name = 'loft_b';
  skL2.sketchCurves.sketchCircles.addByCenterRadius(P(110, 0), 7 * MM);
  const loIn = F.loftFeatures.createInput(adsk.fusion.FeatureOperations.NewBodyFeatureOperation);
  loIn.loftSections.add(skL1.profiles.item(0));
  loIn.loftSections.add(skL2.profiles.item(0));
  const lo = F.loftFeatures.add(loIn)!;
  lo.bodies.item(0).name = 'lofted';

  out.before = allBodies(root);
  const t1 = Date.now();
  ups.itemByName('w')!.expression = '50 mm';
  ups.itemByName('t')!.expression = '12 mm';
  ups.itemByName('pocket')!.expression = '6 mm';
  ups.itemByName('ang')!.expression = '180 deg';
  ups.itemByName('pipe_d')!.expression = '8 mm';
  ups.itemByName('bend_r')!.expression = '40 mm';
  ups.itemByName('loft_h')!.expression = '35 mm';
  design.computeAll();
  out.after = allBodies(root);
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
