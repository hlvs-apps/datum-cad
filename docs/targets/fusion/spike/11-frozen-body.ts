// 11 — frozen (non-parametric) geometry inside the parametric timeline.
//
// File routes are CLOSED in the cloud session (engine 2706.1.14), see FUSION.md:
//   * MCP.IO mode=import fails for every URL: "UNKNOWN: Invalid path, access restricted
//     to . path." (also with a signed URL of Fusion's own STEP export);
//   * data: URLs are refused ("downloadUrl must be an http(s) URL");
//   * the inline runtime's only file API is fs.promises — ANY call hangs/crashes the
//     engine (twice reproduced, session lost), so no temp file for
//     TemporaryBRepManager.createFromFile / importManager.
// What works without a file: build the exact B-rep in the script with
// BRepBodyDefinition (vertices, edges with curves, faces with surfaces, loops of
// coedges) and add it to a BaseFeature; or a mesh body from triangle arrays.
// Here: the frozen.datum block (12 x 8 x 5 at (3, 4, 0)) and a 6 x 5 cylinder as exact
// B-rep, joined to a parametric plate; and the same block as a mesh body.
type Design = import('@adsk/fusion').adsk.fusion.Design;
type BRepBody = import('@adsk/fusion').adsk.fusion.BRepBody;
type BRepBodyDefinition = import('@adsk/fusion').adsk.fusion.BRepBodyDefinition;
type BRepVertexDefinition = import('@adsk/fusion').adsk.fusion.BRepVertexDefinition;
type BRepEdgeDefinition = import('@adsk/fusion').adsk.fusion.BRepEdgeDefinition;

const MM = 0.1;
function P(x: number, y: number, z = 0) { return adsk.core.Point3D.create(x * MM, y * MM, z * MM); }
function V(e: string) { return adsk.core.ValueInput.createByString(e); }
function info(b: any) {
  const pp = b.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy);
  const bb = b.boundingBox;
  const r = (v: number) => +(v * 10).toFixed(4);
  return { name: b.name, volume_mm3: +(pp.volume * 1000).toFixed(4), area_mm2: +(pp.area * 100).toFixed(4),
    faces: b.faces ? b.faces.count : null,
    min: [r(bb.minPoint.x), r(bb.minPoint.y), r(bb.minPoint.z)], max: [r(bb.maxPoint.x), r(bb.maxPoint.y), r(bb.maxPoint.z)] };
}

// Exact box B-rep: 8 vertices, 12 line edges, 6 planar faces (outward normals), each
// loop counter-clockwise seen from outside; a coedge is opposed when it runs against
// its edge's start -> end.
function boxDef(x0: number, y0: number, z0: number, x1: number, y1: number, z1: number): BRepBodyDefinition {
  const def = adsk.fusion.BRepBodyDefinition.create();
  const shell = def.lumpDefinitions.add().shellDefinitions.add();
  const pts: number[][] = [];
  for (let k = 0; k < 8; k++) pts.push([(k & 1) ? x1 : x0, (k & 2) ? y1 : y0, (k & 4) ? z1 : z0]);
  const vs: BRepVertexDefinition[] = pts.map(p => def.createVertexDefinition(P(p[0], p[1], p[2]))!);
  const edges = new Map<string, { e: BRepEdgeDefinition, a: number }>();
  const edge = (a: number, b: number) => {
    const key = Math.min(a, b) + '-' + Math.max(a, b);
    if (!edges.has(key)) {
      const lo = Math.min(a, b), hi = Math.max(a, b);
      const line = adsk.core.Line3D.create(P(pts[lo][0], pts[lo][1], pts[lo][2]), P(pts[hi][0], pts[hi][1], pts[hi][2]));
      edges.set(key, { e: def.createEdgeDefinitionByCurve(vs[lo], vs[hi], line)!, a: lo });
    }
    const r = edges.get(key)!;
    return { e: r.e, opposed: r.a !== a };
  };
  const faces: [number[], number[]][] = [
    [[0, 2, 3, 1], [0, 0, -1]], [[4, 5, 7, 6], [0, 0, 1]], [[0, 1, 5, 4], [0, -1, 0]],
    [[2, 6, 7, 3], [0, 1, 0]], [[0, 4, 6, 2], [-1, 0, 0]], [[1, 3, 7, 5], [1, 0, 0]],
  ];
  for (const [loop, n] of faces) {
    const o = pts[loop[0]];
    const plane = adsk.core.Plane.create(P(o[0], o[1], o[2]), adsk.core.Vector3D.create(n[0], n[1], n[2]));
    const fd = shell.faceDefinitions.add(plane, false);
    const ld = fd.loopDefinitions.add();
    for (let i = 0; i < 4; i++) {
      const { e, opposed } = edge(loop[i], loop[(i + 1) % 4]);
      ld.bRepCoEdgeDefinitions.add(e, opposed);
    }
  }
  return def;
}
// Exact cylinder B-rep (axis +Z through (cx, cy), radius r, z0..z1): two planar caps
// with one circular edge each, one periodic cylindrical face bounded by both circles.
function cylDef(cx: number, cy: number, r: number, z0: number, z1: number): BRepBodyDefinition {
  const def = adsk.fusion.BRepBodyDefinition.create();
  const shell = def.lumpDefinitions.add().shellDefinitions.add();
  const up = adsk.core.Vector3D.create(0, 0, 1);
  const vb = def.createVertexDefinition(P(cx + r, cy, z0))!;
  const vt = def.createVertexDefinition(P(cx + r, cy, z1))!;
  const cb = def.createEdgeDefinitionByCurve(vb, vb, adsk.core.Circle3D.createByCenter(P(cx, cy, z0), up, r * MM))!;
  const ct = def.createEdgeDefinitionByCurve(vt, vt, adsk.core.Circle3D.createByCenter(P(cx, cy, z1), up, r * MM))!;
  const bottom = shell.faceDefinitions.add(adsk.core.Plane.create(P(cx, cy, z0), adsk.core.Vector3D.create(0, 0, -1)), false);
  bottom.loopDefinitions.add().bRepCoEdgeDefinitions.add(cb, true);
  const top = shell.faceDefinitions.add(adsk.core.Plane.create(P(cx, cy, z1), up), false);
  top.loopDefinitions.add().bRepCoEdgeDefinitions.add(ct, false);
  const side = shell.faceDefinitions.add(adsk.core.Cylinder.create(P(cx, cy, z0), up, r * MM), false);
  side.loopDefinitions.add().bRepCoEdgeDefinitions.add(cb, false);
  side.loopDefinitions.add().bRepCoEdgeDefinitions.add(ct, true);
  def.doFullHealing = true;
  return def;
}

function run() {
  const t0 = Date.now();
  const app = adsk.core.Application.get();
  app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);
  const design = app.activeProduct as Design;
  design.designType = adsk.fusion.DesignTypes.ParametricDesignType;
  const root = design.rootComponent;
  design.userParameters.add('plate_t', V('3 mm'), 'mm', '');
  const out: any = { notes: [] as string[] };

  // Parametric plate 30 x 20, z = -plate_t .. 0.
  const sk = root.sketches.add(root.xYConstructionPlane);
  sk.sketchCurves.sketchLines.addTwoPointRectangle(P(0, 0), P(30, 20));
  const plate = root.features.extrudeFeatures.addSimple(sk.profiles.item(0), V('-plate_t'),
    adsk.fusion.FeatureOperations.NewBodyFeatureOperation)!.bodies.item(0);
  plate.name = 'plate';

  // Frozen exact B-rep bodies in ONE base feature.
  const box = boxDef(3, 4, 0, 15, 12, 5).createBody();
  out.notes.push('box BRepBodyDefinition: ' + (box ? 'body, solid=' + box.isSolid : 'null'));
  let cyl: BRepBody | null = null;
  try { cyl = cylDef(22, 10, 3, 0, 5).createBody(); out.notes.push('cylinder BRepBodyDefinition: ' + (cyl ? 'body, solid=' + cyl.isSolid : 'null')); }
  catch (e) { out.notes.push('cylinder BRepBodyDefinition: ' + String(e).slice(0, 160)); }
  const bf = root.features.baseFeatures.add()!;
  bf.name = 'frozen_frozen_block';
  bf.startEdit();
  root.bRepBodies.add(box!, bf)!.name = 'frozen_block';
  if (cyl) root.bRepBodies.add(cyl, bf)!.name = 'frozen_cyl';
  bf.finishEdit();
  // GOTCHA: the BRepBody returned by bRepBodies.add inside startEdit/finishEdit is
  // stale afterwards (a Combine on it fails ALL_TOOL_BODY_REFERENCE_LOST): re-read the
  // bodies from the base feature after finishEdit.
  const frozen: BRepBody[] = [];
  for (let i = 0; i < bf.bodies.count; i++) frozen.push(bf.bodies.item(i));
  const frozenBox = frozen.filter(b => b.name === 'frozen_block')[0];
  out.frozen = frozen.map(info);

  // A parametric feature AFTER the frozen one: join the frozen block onto the plate.
  const ci = root.features.combineFeatures.createInput(plate, adsk.core.ObjectCollection.createWithArray([frozenBox]));
  ci.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation;
  root.features.combineFeatures.add(ci);
  out.joined = info(plate);

  // The same block as a MESH body (12 triangles, per-vertex normals left empty).
  const c = [3, 4, 0, 15, 12, 5].map(v => v * MM);
  const X = [c[0], c[3]], Y = [c[1], c[4]], Z = [c[2], c[5]];
  const coords: number[] = [];
  for (let k = 0; k < 8; k++) coords.push(X[k & 1] + 4, Y[(k >> 1) & 1], Z[(k >> 2) & 1]); // shifted +40 mm in x
  const quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
  const idx: number[] = [];
  for (const q of quads) idx.push(q[0], q[1], q[2], q[0], q[2], q[3]);
  try {
    const bf2 = root.features.baseFeatures.add()!;
    bf2.startEdit();
    const mesh = root.meshBodies.addByTriangleMeshData(coords, idx, [], []);
    bf2.finishEdit();
    out.notes.push('mesh body: ' + (mesh ? 'ok, triangles=' + mesh.mesh.triangleCount : 'null'));
  } catch (e) { out.notes.push('mesh body: ' + String(e).slice(0, 160)); }

  const t1 = Date.now();
  design.userParameters.itemByName('plate_t')!.expression = '6 mm';
  design.computeAll();
  out.afterChange = { plate: info(plate), expected_mm3: 30 * 20 * 6 + 12 * 8 * 5 };
  out.health = [] as string[];
  for (let i = 0; i < design.timeline.count; i++) {
    const it = design.timeline.item(i);
    if (it.healthState !== adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState)
      out.health.push(it.name + ': ' + it.healthState + ' ' + it.errorOrWarningMessage);
  }
  out.timeline = [] as string[];
  for (let i = 0; i < design.timeline.count; i++) out.timeline.push(design.timeline.item(i).name);
  out.ms = { build: t1 - t0, recompute: Date.now() - t1 };
  adsk.result = JSON.stringify(out);
}

run();
