// 15 — joint origins with EXPRESSION offsets, and the joint conventions the writer relies on
// (Phase 6, docs/targets/JOINTS.md): where a joint puts occurrence one against occurrence two
// (do the two joint frames coincide, or are their Z axes opposed?), the sign of a rigid
// joint's angle / offset, a joint origin turned onto another axis, a revolute joint's
// rotation value and limits, a joint between NESTED occurrences, and whether a
// user-parameter change moves the jointed occurrence. Every component A sits at the
// identity (grounded), so B's transform2 IS B's pose in A.
//
// Measured (engine Latest 2706, FUSION.md §6.1): rigid → B at (10, 0, 3), frames coincide;
// jflip → B turned 180° about x (z opposed); angle30 → B turned +30° about z; offset3 → B 3 mm
// up z; slider slideValue 0.4 cm → 4 mm up; revolute rotationValue applies at once but
// computeAll resets it to 0 (keep the pose in `angle`); zOnX (z on +X) → offsets (10, 0, 5)
// act along the turned axes: origin (5, 0, 10); a flip keeps x; nested → B2's proxy at
// (10, 0, 3); px 10 → 15 mm moves every jointed B (the zOnX ones along their z); all healthy.
type Design = import('@adsk/fusion').adsk.fusion.Design;
type Component = import('@adsk/fusion').adsk.fusion.Component;
type Occurrence = import('@adsk/fusion').adsk.fusion.Occurrence;
type JointOrigin = import('@adsk/fusion').adsk.fusion.JointOrigin;

function V(e: string) { return adsk.core.ValueInput.createByString(e); }
function box(comp: Component, x: number, y: number, z: number) {
  const sk = comp.sketches.add(comp.xYConstructionPlane);
  sk.sketchCurves.sketchLines.addTwoPointRectangle(adsk.core.Point3D.create(0, 0, 0), adsk.core.Point3D.create(x, y, 0));
  comp.features.extrudeFeatures.addSimple(sk.profiles.item(0), V(z + ' cm'), adsk.fusion.FeatureOperations.NewBodyFeatureOperation);
}
// transform2 as mm, rounded: rows of [R | t].
function pose(o: Occurrence) {
  const a = o.transform2.asArray();
  const r = (v: number) => +v.toFixed(6);
  return [[r(a[0]), r(a[1]), r(a[2]), r(a[3] * 10)], [r(a[4]), r(a[5]), r(a[6]), r(a[7] * 10)], [r(a[8]), r(a[9]), r(a[10]), r(a[11] * 10)]];
}
function frame(j: JointOrigin) {
  try {
    const g = j.geometry as any;
    const v = (p: any) => [p.x, p.y, p.z].map((x: number) => +x.toFixed(6));
    return { o: v(g.origin).map((x: number) => x * 10), z: v(g.primaryAxisVector), x: v(g.secondaryAxisVector), y: v(g.thirdAxisVector) };
  } catch (e) { return 'ERR ' + String(e).slice(0, 120); }
}
function jointOrigin(comp: Component, ox: string, oy: string, oz: string, opts: any = {}) {
  const g = adsk.fusion.JointGeometry.createByPoint(comp.originConstructionPoint)!;
  const inp = comp.jointOrigins.createInput(g);
  inp.offsetX = V(ox); inp.offsetY = V(oy); inp.offsetZ = V(oz);
  if (opts.z) inp.zAxisEntity = opts.z;
  if (opts.x) inp.xAxisEntity = opts.x;
  if (opts.flip) inp.isFlipped = true;
  if (opts.angle) inp.angle = V(opts.angle);
  return comp.jointOrigins.add(inp)!;
}

function run() {
  const app = adsk.core.Application.get();
  app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);
  const design = app.activeProduct as Design;
  design.designType = adsk.fusion.DesignTypes.ParametricDesignType;
  const root = design.rootComponent;
  design.userParameters.add('px', V('10 mm'), 'mm', '');
  const out: any = {};
  const cases: any[] = [
    { name: 'rigid' },
    { name: 'jflip', jflip: true },
    { name: 'angle30', angle: '30 deg' },
    { name: 'offset3', offset: '3 mm' },
    { name: 'revolute', rev: true },
    { name: 'slider', slide: true },
    { name: 'zOnX', zx: true },
    { name: 'zOnXflip', zx: true, oflip: true },
    { name: 'zOnXangle', zx: true, oangle: '90 deg' },
    { name: 'xOnY', xy: true },
  ];
  const Bs: [string, Occurrence][] = [];
  for (const c of cases) {
    try {
      const oA = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())!;
      oA.component.name = 'A_' + c.name; box(oA.component, 4, 3, 1);
      const m2 = adsk.core.Matrix3D.create(); m2.translation = adsk.core.Vector3D.create(0, 10, 0);
      const oB = root.occurrences.addNewComponent(m2)!;
      oB.component.name = 'B_' + c.name; box(oB.component, 2, 2, 1);
      oA.isGrounded = true;
      const optsA: any = {};
      if (c.zx) optsA.z = oA.component.xConstructionAxis;
      if (c.xy) optsA.x = oA.component.yConstructionAxis;
      if (c.oflip) optsA.flip = true;
      if (c.oangle) optsA.angle = c.oangle;
      const jA = jointOrigin(oA.component, 'px', '0 mm', '5 mm', optsA);
      const jB = jointOrigin(oB.component, '0 mm', '0 mm', '2 mm');
      const ji = root.joints.createInput(jB.createForAssemblyContext(oB), jA.createForAssemblyContext(oA));
      if (c.rev) ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection);
      else if (c.slide) ji.setAsSliderJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection);
      else ji.setAsRigidJointMotion();
      if (c.jflip) ji.isFlipped = true;
      if (c.angle) ji.angle = V(c.angle);
      if (c.offset) ji.offset = V(c.offset);
      const j = root.joints.add(ji)!;
      const res: any = { frameA: frame(jA), frameB: frame(jB), B: pose(oB) };
      if (c.rev) {
        const jm = j.jointMotion as any;
        jm.rotationValue = 30 * Math.PI / 180;
        const L = jm.rotationLimits;
        L.isMinimumValueEnabled = true; L.minimumValue = -Math.PI / 6;
        L.isMaximumValueEnabled = true; L.maximumValue = Math.PI / 3;
        res.B30 = pose(oB);
        res.limits = [L.minimumValue, L.maximumValue, L.isMinimumValueEnabled, L.isMaximumValueEnabled];
      }
      if (c.slide) {
        const jm = j.jointMotion as any;
        jm.slideValue = 0.4;
        res.B4mm = pose(oB);
      }
      out[c.name] = res;
      Bs.push([c.name, oB]);
    } catch (e) { out[c.name] = 'ERR ' + String(e).slice(0, 240); }
  }
  // Nested: a sub-assembly S holding A2 and B2; the joint in the root between proxies.
  try {
    const oS = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())!;
    oS.component.name = 'S';
    const oA2 = oS.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())!;
    oA2.component.name = 'A2'; box(oA2.component, 4, 3, 1);
    const oB2 = oS.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())!;
    oB2.component.name = 'B2'; box(oB2.component, 2, 2, 1);
    oS.isGrounded = true;
    const pA2 = oA2.createForAssemblyContext(oS); const pB2 = oB2.createForAssemblyContext(oS);
    pA2.isGrounded = true;
    const jA = jointOrigin(oA2.component, 'px', '0 mm', '5 mm');
    const jB = jointOrigin(oB2.component, '0 mm', '0 mm', '2 mm');
    const ji = root.joints.createInput(jB.createForAssemblyContext(pB2), jA.createForAssemblyContext(pA2));
    ji.setAsRigidJointMotion();
    root.joints.add(ji);
    out.nested = { B2: pose(pB2), B2local: pose(oB2) };
    Bs.push(['nested', pB2]);
  } catch (e) { out.nested = 'ERR ' + String(e).slice(0, 240); }
  design.userParameters.itemByName('px')!.expression = '15 mm';
  design.computeAll();
  out.after = {};
  for (const [n, o] of Bs) out.after[n] = pose(o)[0][3];
  const bad: string[] = [];
  for (let i = 0; i < design.timeline.count; i++) {
    const it = design.timeline.item(i);
    if (it.healthState !== adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState) bad.push(it.name + ': ' + it.errorOrWarningMessage);
  }
  out.health = bad;
  adsk.result = JSON.stringify(out);
}

run();
