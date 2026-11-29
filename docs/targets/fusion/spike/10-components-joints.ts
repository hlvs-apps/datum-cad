// 10 — components + occurrences with transforms, and joints (rigid with an expression
// offset; revolute with an expression angle) between two occurrences. Checks whether a
// user-parameter change moves the jointed occurrence.
type Design = import('@adsk/fusion').adsk.fusion.Design;
type Component = import('@adsk/fusion').adsk.fusion.Component;
type Occurrence = import('@adsk/fusion').adsk.fusion.Occurrence;
type BRepFace = import('@adsk/fusion').adsk.fusion.BRepFace;

const MM = 0.1;
function P(x: number, y: number, z = 0) { return adsk.core.Point3D.create(x * MM, y * MM, z * MM); }
function V(e: string) { return adsk.core.ValueInput.createByString(e); }
// A centred w x w x h block inside component `comp` (its own sketch + extrude; the user
// parameters are design-wide, so expressions work in every component).
function block(comp: Component, we: string, he: string, w: number) {
  const sk = comp.sketches.add(comp.xYConstructionPlane);
  const ls = sk.sketchCurves.sketchLines.addCenterPointRectangle(P(0, 0), P(w / 2, w / 2));
  const gc = sk.geometricConstraints;
  for (let i = 0; i < 4; i++) {
    const l = ls.item(i);
    if (Math.abs(l.startSketchPoint.geometry.y - l.endSketchPoint.geometry.y) < 1e-12) gc.addHorizontal(l); else gc.addVertical(l);
  }
  const H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation;
  const Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation;
  // centre on the origin: midpoint of a diagonal construction line
  const diag = sk.sketchCurves.sketchLines.addByTwoPoints(ls.item(0).startSketchPoint, ls.item(1).endSketchPoint);
  diag.isConstruction = true;
  gc.addMidPoint(sk.originPoint, diag);
  sk.sketchDimensions.addDistanceDimension(ls.item(0).startSketchPoint, ls.item(0).endSketchPoint,
    Math.abs(ls.item(0).startSketchPoint.geometry.y - ls.item(0).endSketchPoint.geometry.y) < 1e-12 ? H : Vt, P(0, -w))!.parameter.expression = we;
  sk.sketchDimensions.addDistanceDimension(ls.item(1).startSketchPoint, ls.item(1).endSketchPoint,
    Math.abs(ls.item(1).startSketchPoint.geometry.y - ls.item(1).endSketchPoint.geometry.y) < 1e-12 ? H : Vt, P(w, 0))!.parameter.expression = we;
  comp.features.extrudeFeatures.addSimple(sk.profiles.item(0), V(he), adsk.fusion.FeatureOperations.NewBodyFeatureOperation);
}
// Planar face of an occurrence's first body whose outward normal is n (assembly-context proxy).
function faceByNormal(occ: Occurrence, n: number[]): BRepFace {
  const b = occ.bRepBodies.item(0);
  for (let i = 0; i < b.faces.count; i++) {
    const f = b.faces.item(i);
    const [ok, nn] = f.evaluator.getNormalAtPoint(f.pointOnFace);
    if (ok && nn.x * n[0] + nn.y * n[1] + nn.z * n[2] > 0.9999) return f;
  }
  throw new Error('no face with normal ' + n);
}
function pose(o: Occurrence) {
  const m = o.transform2;
  const t = m.translation;
  const xa = adsk.core.Vector3D.create(1, 0, 0); xa.transformBy(m);
  return { t_mm: [t.x * 10, t.y * 10, t.z * 10].map(v => +v.toFixed(4)), x_axis: [xa.x, xa.y, xa.z].map(v => +v.toFixed(4)) };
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
  add('base_w', '40 mm', 'mm'); add('base_h', '10 mm', 'mm'); add('top_w', '20 mm', 'mm'); add('top_h', '8 mm', 'mm');
  add('gap', '2 mm', 'mm'); add('swing', '30 deg', 'deg');
  const out: any = { notes: [] as string[] };

  // Components: 'base' and 'cap'; occurrences placed by a transform (translation).
  const m0 = adsk.core.Matrix3D.create();
  const baseOcc = root.occurrences.addNewComponent(m0)!;
  baseOcc.component.name = 'base';
  block(baseOcc.component, 'base_w', 'base_h', 40);
  const m1 = adsk.core.Matrix3D.create();
  m1.translation = adsk.core.Vector3D.create(10, 0, 0); // 100 mm along X
  const capOcc = root.occurrences.addNewComponent(m1)!;
  capOcc.component.name = 'cap';
  block(capOcc.component, 'top_w', 'top_h', 20);
  // A second occurrence of the same component, rotated 90 deg about Z and moved.
  const m2 = adsk.core.Matrix3D.create();
  m2.setToRotation(Math.PI / 2, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0));
  m2.translation = adsk.core.Vector3D.create(-10, 0, 0);
  const cap2 = root.occurrences.addExistingComponent(capOcc.component, m2)!;
  out.placed = { cap: pose(capOcc), cap2: pose(cap2) };

  // Rigid joint: cap's bottom face centre onto base's top face centre, offset = gap.
  const jg1 = adsk.fusion.JointGeometry.createByPlanarFace(faceByNormal(capOcc, [0, 0, -1]), null,
    adsk.fusion.JointKeyPointTypes.CenterKeyPoint);
  const jg2 = adsk.fusion.JointGeometry.createByPlanarFace(faceByNormal(baseOcc, [0, 0, 1]), null,
    adsk.fusion.JointKeyPointTypes.CenterKeyPoint);
  const ji = root.joints.createInput(jg1, jg2);
  ji.setAsRigidJointMotion();
  ji.offset = V('gap');
  let rigid: any = null;
  try { rigid = root.joints.add(ji); out.notes.push('rigid joint: ok'); } catch (e) { out.notes.push('rigid joint: ' + String(e).slice(0, 160)); }
  out.rigid = pose(capOcc);

  // Revolute joint: cap2's bottom centre onto base's top centre, about Z, angle = swing.
  const jg3 = adsk.fusion.JointGeometry.createByPlanarFace(faceByNormal(cap2, [0, 0, -1]), null,
    adsk.fusion.JointKeyPointTypes.CenterKeyPoint);
  const jg4 = adsk.fusion.JointGeometry.createByPlanarFace(faceByNormal(baseOcc, [0, 0, 1]), null,
    adsk.fusion.JointKeyPointTypes.CenterKeyPoint);
  const ri = root.joints.createInput(jg3, jg4);
  ri.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection);
  ri.angle = V('swing');
  ri.offset = V('gap * 6');
  let rev: any = null;
  try { rev = root.joints.add(ri); out.notes.push('revolute joint: ok'); } catch (e) { out.notes.push('revolute joint: ' + String(e).slice(0, 160)); }
  out.revolute = pose(cap2);
  if (rev) {
    const jm = rev.jointMotion as any;
    out.revoluteMotion = { rotation: jm.rotationValue, limits: !!jm.rotationLimits };
  }

  const t1 = Date.now();
  ups.itemByName('gap')!.expression = '5 mm';
  ups.itemByName('base_h')!.expression = '15 mm';
  ups.itemByName('swing')!.expression = '45 deg';
  design.computeAll();
  out.afterChange = { cap: pose(capOcc), cap2: pose(cap2) };
  out.health = [] as string[];
  for (let i = 0; i < design.timeline.count; i++) {
    const it = design.timeline.item(i);
    if (it.healthState !== adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState)
      out.health.push(it.name + ': ' + it.healthState + ' ' + it.errorOrWarningMessage);
  }
  out.components = root.allOccurrences.count;
  out.ms = { build: t1 - t0, recompute: Date.now() - t1 };
  adsk.result = JSON.stringify(out);
}

run();
