//! DOCUMENTS: an assembly as one Fusion document per distinct part plus an assembly
//! document that inserts them ([`part_documents`], [`assembly_scripts`]).
//!
//! One parametric timeline for a whole machine gets slower with every feature in cloud
//! Fusion (each later call takes longer; one over 300 s restarts the engine). With one
//! document per part every timeline stays the part's own: each part is built alone in a new
//! document by its own `--part`-scoped script (its parameters as that document's user
//! parameters) and saved under its component name into a target folder; then the assembly
//! script opens a new document and inserts every leaf occurrence of the model as a
//! REFERENCED component of the saved part document at its solved pose, grounded.
//!
//! The folder is known only when the scripts run: the assembly scripts carry
//! [`FOLDER_MARK`] where the runner (`datum fusion-push`) puts the folder's id — or, for a push
//! into a folder TREE (docs/targets/FUSION.md §15), the ids of every folder the export's
//! documents lie in, separated by spaces (a document is found by its name in any of them). A model whose
//! inserts do not fit one call is split into several assembly scripts that add to the same
//! (active) document, each checking that the document is this export's.

use std::collections::BTreeMap;

use crate::model::{walk_occurrences, ComponentId, ParamModel, MAX_OCCURRENCES};
use crate::target::EmitError;

/// Where the runner puts the target folder's id (a `DataFolder.id`, a URN) in the assembly
/// scripts.
pub const FOLDER_MARK: &str = "@datum-target-folder@";

/// The parts that become documents: every component with a timeline that some occurrence
/// places (a sub-assembly — child occurrences, no features — is flattened into its leaves;
/// a purchased part without an envelope has nothing to build), in component order, each
/// with its document name (the component name).
pub fn part_documents(model: &ParamModel) -> Vec<(ComponentId, String)> {
    let mut placed = vec![false; model.components.len()];
    for (_, _, o) in walk_occurrences(model, MAX_OCCURRENCES) {
        if let Some(p) = placed.get_mut(o.component.0) {
            *p = true;
        }
    }
    model
        .components
        .iter()
        .enumerate()
        .filter(|(i, c)| placed[*i] && !c.features.is_empty())
        .map(|(i, c)| (ComponentId(i), c.name.clone()))
        .collect()
}

/// The distinct frozen data `(key, packed)` of the part documents' timelines, in order of
/// first use (every frozen body and every surface patch's sheet — the data the writer's
/// `D_<key>()` reads in library mode): what [`super::brep::library_scripts`] stores once.
pub fn library_data(model: &ParamModel, parts: &[(ComponentId, String)]) -> Vec<(String, String)> {
    use crate::model::FeatureKind;
    let mut out: Vec<(String, String)> = Vec::new();
    for (c, _) in parts {
        let Some(comp) = model.components.get(c.0) else {
            continue;
        };
        for f in &comp.features {
            let desc = match &f.kind {
                FeatureKind::Frozen(fz) => fz.geometry.brep.as_deref(),
                FeatureKind::SurfacePatch { default_sheet, .. } => Some(&**default_sheet),
                _ => None,
            };
            let Some(packed) = desc.and_then(|d| super::brep::packed_data(d, "library").ok())
            else {
                continue;
            };
            let key = super::brep::data_key(&packed);
            if !out.iter().any(|(k, _)| *k == key) {
                out.push((key, packed));
            }
        }
    }
    out
}

/// One joint frame of a part document: where the assembly's joints attach (a named
/// `JointOrigin` the part script creates on the part's own geometry, `docs/targets/JOINTS.md`
/// §5).
#[derive(Clone, Debug, PartialEq)]
pub struct JointSite {
    /// The component.
    pub component: usize,
    /// Its `JointOrigin`'s name in the part document: `datum:<key>` ([`JointSite::key`]).
    pub name: String,
    /// The frame in the component's own (datum) frame, at the export values: origin, z, x.
    pub frame: [[f64; 3]; 3],
    /// The frame origin's expressions (the component's own frame): what a joint origin's
    /// position follows where no rim carries it (on a face, in the plane; on the component
    /// origin, entirely).
    pub origin: crate::model::V3,
    /// The entity it sits on.
    pub anchor: Option<crate::model::Anchor>,
    /// Its STABLE key, from datum's source ([`site_label`]): the face its interface is provided
    /// on with the interface's index where the face carries several (`auflage_3`,
    /// `trichtersitz_2`, `bohrung0`), unique in the component (else the connector kind, then a
    /// counter appended). Stamped on the joint origin (`datum` / `site`); a rebuild or update
    /// in place (`datum fusion-push` into an existing folder) finds the joint origin by it —
    /// so its name never moves to another frame when connectors are added or removed.
    pub key: String,
    /// The key an export before source-named joint origins stamped (`<joint>#base` /
    /// `<joint>#placed`, the first joint that uses the frame) and the name it gave
    /// (`datum:<k>`, `k` the site's index in the component): how a document pushed then is
    /// found and renamed in place (its entity kept).
    pub legacy: [String; 2],
}

/// A site key: `label` with every character but a letter, a digit or `_` written `_` (runs
/// collapsed, none at the ends).
pub fn site_label(label: &str) -> String {
    let mut out = String::new();
    for c in label.chars() {
        let c = if c.is_alphanumeric() || c == '_' {
            c
        } else {
            '_'
        };
        if c == '_' && (out.is_empty() || out.ends_with('_')) {
            continue;
        }
        out.push(c);
    }
    while out.ends_with('_') {
        out.pop();
    }
    out
}

/// The joint frames of every joint (placing, then loop joints; base then placed side), one
/// [`JointSite`] per distinct frame of a component, in first-use order.
pub fn joint_sites(model: &ParamModel) -> Vec<JointSite> {
    let val = |v: crate::model::V3| v.map(|id| model.arena.value(id).map_or(f64::NAN, |q| q.value));
    let mut out: Vec<JointSite> = Vec::new();
    for j in model.joints.iter().chain(&model.loop_joints) {
        for (side, (path, f)) in [(&j.base, &j.frame_base), (&j.placed, &j.frame_placed)]
            .into_iter()
            .enumerate()
        {
            let Some(occ) = model.occurrence(path) else {
                continue;
            };
            let c = occ.component.0;
            let frame = [val(f.origin), val(f.z), val(f.x)];
            if site_of(&out, c, &frame).is_some() {
                continue;
            }
            let k = out.iter().filter(|s| s.component == c).count();
            let taken = |key: &str| out.iter().any(|s| s.component == c && s.key == key);
            let side_word = if side == 0 { "base" } else { "placed" };
            let label = &j.labels[side];
            let mut key = site_label(label);
            // `role#` (a printed screw's hole / thread): numbered within the part.
            if let Some(role) = label.strip_suffix('#').map(site_label) {
                let mut n = 1;
                while taken(&format!("{role}_{n}")) {
                    n += 1;
                }
                key = format!("{role}_{n}");
            }
            if key.is_empty() {
                key = site_label(&format!("{} {side_word}", j.name));
            }
            if taken(&key) {
                key = format!("{key}_{}", j.kind.name());
            }
            if taken(&key) {
                let stem = key.clone();
                let mut n = 2;
                while taken(&format!("{stem}_{n}")) {
                    n += 1;
                }
                key = format!("{stem}_{n}");
            }
            out.push(JointSite {
                component: c,
                name: format!("datum:{key}"),
                frame,
                origin: f.origin,
                anchor: j.anchors[side],
                key,
                legacy: [format!("{}#{side_word}", j.name), format!("datum:{k}")],
            });
        }
    }
    out
}

/// The site of component `c` with frame `frame` (equal to 1e-9).
pub fn site_of<'s>(
    sites: &'s [JointSite],
    c: usize,
    frame: &[[f64; 3]; 3],
) -> Option<&'s JointSite> {
    sites.iter().find(|s| {
        s.component == c
            && s.frame
                .iter()
                .flatten()
                .zip(frame.iter().flatten())
                .all(|(a, b)| (a - b).abs() <= 1e-9 || (a.is_nan() && b.is_nan()))
    })
}

/// A unit vector (a frame axis) normalized; `[0, 0, 0]` stays.
fn unit(v: [f64; 3]) -> [f64; 3] {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if n > 1e-12 {
        v.map(|c| c / n)
    } else {
        v
    }
}

/// The `jointOrigins` rows of component `c` (the prelude's helper): `[name, kind, point(3),
/// normal(3), radius, origin(3), z(3), x(3), ox, oy, oz, key]` in Fusion's frame (`writer::up`;
/// mm), `ox` / `oy` / `oz` the frame origin's coordinates along the frame's own x, y, z as
/// expression templates (`offsets`, the writer's printer): a joint origin on a FACE takes
/// its in-plane position from them (the face fixes only the height along its normal, its
/// centre does not move with the frame), one on the component origin all three
/// (docs/targets/JOINTS.md §5).
pub fn site_rows(
    sites: &[JointSite],
    c: usize,
    mut offsets: impl FnMut(&JointSite, [[f64; 3]; 3]) -> [String; 3],
) -> Vec<String> {
    use crate::model::AnchorKind;
    let up = super::writer::up;
    sites
        .iter()
        .filter(|s| s.component == c)
        .map(|s| {
            let (k, p, n, r) = match s.anchor {
                Some(a) => match a.kind {
                    AnchorKind::Circle { radius, .. } => (1, up(a.point), up(a.normal), radius),
                    AnchorKind::Plane => (2, up(a.point), up(a.normal), 0.0),
                },
                None => (0, [0.0; 3], [0.0; 3], 0.0),
            };
            let (z, x) = (unit(s.frame[1]), unit(s.frame[2]));
            let y = [
                z[1] * x[2] - z[2] * x[1],
                z[2] * x[0] - z[0] * x[2],
                z[0] * x[1] - z[1] * x[0],
            ];
            let nums: Vec<String> = p
                .iter()
                .chain(&n)
                .chain(&[r])
                .chain(&up(s.frame[0]))
                .chain(&up(z))
                .chain(&up(x))
                .map(|&v| num(v))
                .collect();
            let ex: Vec<String> = offsets(s, [x, y, z])
                .iter()
                .map(|e| super::writer::js(e))
                .collect();
            format!(
                "[{}, {k}, {}, {}, {}, {}, {}]",
                super::writer::js(&s.name),
                nums.join(", "),
                ex.join(", "),
                super::writer::js(&s.key),
                super::writer::js(&s.legacy[0]),
                super::writer::js(&s.legacy[1])
            )
        })
        .collect()
}

/// A length (mm) as short as it stays exact to 1e-9.
fn num(v: f64) -> String {
    let r = (v * 1e9).round() / 1e9;
    let r = if r == 0.0 { 0.0 } else { r };
    format!("{r}")
}

/// The assembly scripts (in run order), each at most about `max_bytes`:
///
/// 1. INSERT: every leaf occurrence of `model` as a referenced component of its part's saved
///    document (`parts`: component → document name) at its solved pose (the model's default
///    point), tagged with its row; an occurrence no joint places (the ground, a part with no
///    connector path) grounded;
/// 2. JOINTS: every joint of the model ([`ParamModel::joints`], then the loop joints) between
///    the occurrences' `JointOrigin`s that the part scripts created on their geometry
///    ([`joint_sites`]) — the motion kind, the twist at the pose, the limits;
/// 3. CHECK: after the recompute, every occurrence where datum places it — its transform to
///    1e-4 mm (rotation entries 1e-6) and its bodies, boxed along its pose's axes, its part's
///    box moved by the pose to 1e-4 mm (`E0926` on a mismatch).
///
/// `identity` is the export's identity (every script after the first checks the document is
/// it).
pub fn assembly_scripts(
    model: &ParamModel,
    identity: &str,
    parts: &[(ComponentId, String)],
    max_bytes: usize,
) -> Result<Vec<String>, EmitError> {
    let eval = model.evaluate(&BTreeMap::new());
    if !eval.is_valid() {
        return Err(EmitError::Options(format!(
            "the model does not evaluate at its defaults: {:?}",
            eval.issues
        )));
    }
    let doc_of: BTreeMap<usize, usize> = parts
        .iter()
        .enumerate()
        .map(|(k, (c, _))| (c.0, k))
        .collect();
    let walked = walk_occurrences(model, MAX_OCCURRENCES);
    let placed: std::collections::BTreeSet<&[usize]> =
        model.joints.iter().map(|j| j.placed.0.as_slice()).collect();
    // One row per leaf occurrence: [document index, 9 rotation entries, 3 translations (mm),
    // grounded]; its label; its path.
    let mut rows: Vec<(String, String)> = Vec::new();
    let mut row_of: BTreeMap<Vec<usize>, usize> = BTreeMap::new();
    for (path, name, occ) in &walked {
        let Some(&doc) = doc_of.get(&occ.component.0) else {
            continue;
        };
        let pose = eval
            .poses
            .iter()
            .find(|p| p.path == *path)
            .ok_or_else(|| EmitError::Options(format!("no pose for `{name}`")))?;
        row_of.insert(path.0.clone(), rows.len());
        rows.push((
            format!(
                "[{doc}, {}, {}]",
                pose_nums(&pose.pose),
                u8::from(!placed.contains(path.0.as_slice()))
            ),
            super::writer::js(name),
        ));
    }
    let names: Vec<String> = parts.iter().map(|(_, n)| super::writer::js(n)).collect();
    // Each part's tight box in its own frame, in Fusion's frame (`[]`: not measured): where
    // its occurrences' bodies must lie in their pose frames.
    let boxes: Vec<String> = parts
        .iter()
        .map(
            |(c, _)| match model.components.get(c.0).and_then(|c| c.expect.as_ref()) {
                Some(e) => {
                    let (lo, hi) = (e.min, e.max);
                    let b = [lo[0], lo[2], -hi[1], hi[0], hi[2], -lo[1]];
                    let v: Vec<String> = b.iter().map(|&v| num(v)).collect();
                    format!("[{}]", v.join(", "))
                }
                None => "[]".to_string(),
            },
        )
        .collect();
    let joints = joint_rows(model, &row_of)?;

    let id = super::writer::js(identity);
    let open_doc = format!(
        "  app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);\n  const d = \
         app.activeProduct as Design;\n  d.designType = \
         adsk.fusion.DesignTypes.ParametricDesignType;\n  d.attributes.add('datum', 'export', \
         {id});\n"
    );
    let same_doc = format!(
        "  const d = app.activeProduct as Design;\n  const a = d.attributes.itemByName('datum', \
         'export');\n  if (!a || a.value !== {id}) throw new Error('the active document is not \
         this export: run its scripts in order, in one session');\n"
    );
    // Every inserted occurrence by its row.
    const OCCS: &str = "  const root = d.rootComponent, occ: any[] = [];\n  for (let i = 0; i < \
         root.occurrences.count; i++) { const o = root.occurrences.item(i)!, t = \
         o.attributes.itemByName('datum', 'row'); if (t) occ[+t.value] = o; }\n";
    let head =
        "// Generated by datum-param (Fusion 360 target, DOCUMENTS). Do not edit: re-export \
                instead.\n";
    let mut scripts: Vec<String> = Vec::new();
    // 1. INSERT.
    let insert = |first: bool, from: usize, part: &[(String, String)]| -> String {
        let data: Vec<&str> = part.iter().map(|(r, _)| r.as_str()).collect();
        let labels: Vec<&str> = part.iter().map(|(_, l)| l.as_str()).collect();
        format!(
            "{head}// Assembly: inserts the saved part documents (folder set by the runner) as \
             referenced components at datum's solved poses (rows {from}..).\n\
             type Design = import('@adsk/fusion').adsk.fusion.Design;\n\
             const DOCS: string[] = [{docs}];\n\
             const ROWS: number[][] = [{data}];\n\
             const LABELS: string[] = [{labels}];\n\
             function run() {{\n  const app = adsk.core.Application.get();\n{open}\
             \x20 const files: any = Object.create(null);\n\
             \x20 for (const fid of '{FOLDER_MARK}'.split(' ')) {{\n\
             \x20   const folder = app.data.findFolderById(fid);\n\
             \x20   if (!folder) throw new Error('no target folder ' + fid);\n\
             \x20   for (let i = 0; i < folder.dataFiles.count; i++) {{ const f = \
             folder.dataFiles.item(i); if (f.fileExtension === 'f3d') files[f.name] = f; }}\n\
             \x20 }}\n\
             \x20 const root = d.rootComponent;\n\
             \x20 for (let i = 0; i < ROWS.length; i++) {{\n\
             \x20   const r = ROWS[i];\n\
             \x20   const f = files[DOCS[r[0]]];\n\
             \x20   if (!f) throw new Error('part document ' + DOCS[r[0]] + ' is not in the target \
             folder (run and save the part scripts first)');\n\
             \x20   const m = adsk.core.Matrix3D.create();\n\
             \x20   m.setWithArray([r[1], r[2], r[3], r[10] / 10, r[4], r[5], r[6], r[11] / 10, \
             r[7], r[8], r[9], r[12] / 10, 0, 0, 0, 1]);\n\
             \x20   const o = root.occurrences.addByInsert(f, m, true);\n\
             \x20   if (!o) throw new Error('could not insert ' + LABELS[i]);\n\
             \x20   o.attributes.add('datum', 'row', String({from} + i));\n\
             \x20   if (r[13]) o.isGrounded = true;\n\
             \x20 }}\n\
             \x20 adsk.result = JSON.stringify({{ ok: true, inserted: ROWS.length, occurrences: \
             root.occurrences.count }});\n}}\n\nrun();\n",
            docs = names.join(", "),
            data = data.join(", "),
            labels = labels.join(", "),
            open = if first { &open_doc } else { &same_doc },
        )
    };
    for (from, to) in chunk(&rows, max_bytes, |f, p| insert(f == 0, f, p).len()) {
        scripts.push(insert(from == 0, from, &rows[from..to]));
    }
    // 2. JOINTS.
    let joint_script = |part: &[(String, String)]| -> String {
        let data: Vec<&str> = part.iter().map(|(r, _)| r.as_str()).collect();
        let labels: Vec<&str> = part.iter().map(|(_, l)| l.as_str()).collect();
        format!(
            "{head}// Assembly: the joints (docs/targets/JOINTS.md) between the joint origins the \
             part documents carry on their geometry.\n\
             type Design = import('@adsk/fusion').adsk.fusion.Design;\n\
             // [placed row, base row, kind (0 rigid 1 revolute 2 slider 3 cylindrical 4 planar 5 \
             ball), axis (0 x 1 y 2 z), angle (deg), offset (mm), limits lo, hi (rad | mm; none: \
             equal)]\n\
             const JOINTS: number[][] = [{data}];\n\
             // [placed joint origin, base joint origin, joint name]\n\
             const NAMES: string[][] = [{labels}];\n\
             function run() {{\n  const app = adsk.core.Application.get();\n{same_doc}{OCCS}\
             \x20 const D = [adsk.fusion.JointDirections.XAxisJointDirection, \
             adsk.fusion.JointDirections.YAxisJointDirection, \
             adsk.fusion.JointDirections.ZAxisJointDirection];\n\
             \x20 const jo = (o: any, n: string, w: string) => {{ const j = \
             o.component.jointOrigins.itemByName(n); if (!j) throw new Error('joint ' + w + ': \
             no joint origin ' + n + ' in ' + o.component.name); return \
             j.createForAssemblyContext(o); }};\n\
             \x20 for (let i = 0; i < JOINTS.length; i++) {{\n\
             \x20   const r = JOINTS[i], n = NAMES[i], op = occ[r[0]], ob = occ[r[1]];\n\
             \x20   if (!op || !ob) throw new Error('joint ' + n[2] + ': an occurrence is not \
             inserted');\n\
             \x20   const ji = root.joints.createInput(jo(op, n[0], n[2]), jo(ob, n[1], n[2]));\n\
             \x20   const k = r[2], ax = D[r[3]];\n\
             \x20   if (k === 0) ji.setAsRigidJointMotion(); else if (k === 1) \
             ji.setAsRevoluteJointMotion(ax); else if (k === 2) ji.setAsSliderJointMotion(ax); \
             else if (k === 3) ji.setAsCylindricalJointMotion(ax); else if (k === 4) \
             ji.setAsPlanarJointMotion(ax); else ji.setAsBallJointMotion(D[2], D[0]);\n\
             \x20   if (r[4]) ji.angle = adsk.core.ValueInput.createByString(r[4] + ' deg');\n\
             \x20   if (r[5]) ji.offset = adsk.core.ValueInput.createByString(r[5] + ' mm');\n\
             \x20   const j = root.joints.add(ji);\n\
             \x20   if (!j) throw new Error('joint ' + n[2] + ' was refused');\n\
             \x20   j.name = n[2];\n\
             \x20   if (r[6] !== r[7]) {{ const L = (j.jointMotion as any)[k === 1 ? \
             'rotationLimits' : 'slideLimits']; L.isMinimumValueEnabled = true; L.minimumValue \
             = r[6]; L.isMaximumValueEnabled = true; L.maximumValue = r[7]; }}\n\
             \x20 }}\n\
             \x20 adsk.result = JSON.stringify({{ ok: true, joints: JOINTS.length, total: \
             root.joints.count }});\n}}\n\nrun();\n",
            data = data.join(", "),
            labels = labels.join(", "),
        )
    };
    for (from, to) in chunk(&joints, max_bytes, |_, p| joint_script(p).len()) {
        scripts.push(joint_script(&joints[from..to]));
    }
    // 3. CHECK.
    let check = |from: usize, part: &[(String, String)]| -> String {
        let data: Vec<&str> = part.iter().map(|(r, _)| r.as_str()).collect();
        let labels: Vec<&str> = part.iter().map(|(_, l)| l.as_str()).collect();
        format!(
            "{head}// Assembly: the datum check (FUSION.md §12) after the recompute — every \
             occurrence (rows {from}..) where datum's solve places it.\n\
             type Design = import('@adsk/fusion').adsk.fusion.Design;\n\
             const DOCS: string[] = [{docs}];\n\
             const BOXES: number[][] = [{boxes}];\n\
             const ROWS: number[][] = [{data}];\n\
             const LABELS: string[] = [{labels}];\n\
             function run() {{\n  const app = adsk.core.Application.get();\n{same_doc}{OCCS}\
             \x20 d.computeAll();\n\
             \x20 const mm = app.measureManager, bad: string[] = [];\n\
             \x20 let worst = 0;\n\
             \x20 for (let i = 0; i < ROWS.length; i++) {{\n\
             \x20   const r = ROWS[i], o = occ[{from} + i], e = BOXES[r[0]];\n\
             \x20   if (!o) {{ bad.push(LABELS[i] + ': not inserted'); continue; }}\n\
             \x20   // its transform: datum's pose (rotation entries to 1e-6, positions to 1e-4 mm)\n\
             \x20   const t = o.transform2.asArray(), want = [r[1], r[2], r[3], r[10], r[4], r[5], \
             r[6], r[11], r[7], r[8], r[9], r[12]];\n\
             \x20   let off = 0;\n\
             \x20   for (let k = 0; k < 12; k++) {{ const v = k % 4 === 3 ? t[k] * 10 : t[k], dv = \
             Math.abs(v - want[k]); if (k % 4 === 3) off = Math.max(off, dv); if (dv > (k % 4 \
             === 3 ? 1e-4 : 1e-6)) {{ bad.push(LABELS[i] + ' (' + DOCS[r[0]] + '): transform ' + \
             JSON.stringify(t) + ', datum ' + JSON.stringify(want)); break; }} }}\n\
             \x20   worst = Math.max(worst, off);\n\
             \x20   if (!e.length) continue;\n\
             \x20   // its bodies boxed along the pose's own axes: the part's box moved by the pose\n\
             \x20   const p = [r[10], r[11], r[12]], ax = [[r[1], r[4], r[7]], [r[2], r[5], r[8]], \
             [r[3], r[6], r[9]]];\n\
             \x20   const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];\n\
             \x20   const bs = o.bRepBodies;\n\
             \x20   for (let j = 0; j < bs.count; j++) {{\n\
             \x20     const ob = mm.getOrientedBoundingBox(bs.item(j), adsk.core.Vector3D.create(ax[0][0], \
             ax[0][1], ax[0][2]), adsk.core.Vector3D.create(ax[1][0], ax[1][1], ax[1][2]));\n\
             \x20     const c = ob.centerPoint, q = [c.x * 10 - p[0], c.y * 10 - p[1], c.z * 10 - p[2]], ext = \
             [ob.length * 10, ob.width * 10, ob.height * 10];\n\
             \x20     for (let k = 0; k < 3; k++) {{ const u = q[0] * ax[k][0] + q[1] * ax[k][1] + q[2] * \
             ax[k][2]; lo[k] = Math.min(lo[k], u - ext[k] / 2); hi[k] = Math.max(hi[k], u + ext[k] / 2); }}\n\
             \x20   }}\n\
             \x20   for (let k = 0; k < 3; k++) if (!(Math.abs(lo[k] - e[k]) <= 1e-4 && Math.abs(hi[k] - \
             e[3 + k]) <= 1e-4)) {{ bad.push(LABELS[i] + ' (' + DOCS[r[0]] + '): box ' + \
             JSON.stringify(lo) + ' .. ' + JSON.stringify(hi) + ' in its pose frame, datum ' + \
             JSON.stringify(e)); break; }}\n\
             \x20 }}\n\
             \x20 if (bad.length) throw new Error('datum check: assembly: ' + bad.length + ' \
             occurrence(s) are not where datum places them: ' + bad.join('; '));\n\
             \x20 adsk.result = JSON.stringify({{ ok: true, checked: ROWS.length, \
             worst_offset_mm: worst, joints: root.joints.count, occurrences: \
             root.occurrences.count }});\n}}\n\nrun();\n",
            docs = names.join(", "),
            boxes = boxes.join(", "),
            data = data.join(", "),
            labels = labels.join(", "),
        )
    };
    for (from, to) in chunk(&rows, max_bytes, |f, p| check(f, p).len()) {
        scripts.push(check(from, &rows[from..to]));
    }
    Ok(scripts)
}

/// The MOTION scripts (`docs/targets/JOINTS.md` §6), run on the finished assembly document:
/// per [`crate::model::MotionCheck`], set the driving joints' motion values (Fusion's joint
/// solver moves the rest and closes the loops), check every occurrence against datum's solve
/// at that parameter value — its transform to 1e-4 mm, rotation entries to 1e-6 — then set
/// them back and recompute (the document stays at the exported pose). At most about
/// `max_bytes` each (a check's occurrences over several scripts, each moving and resetting).
pub fn motion_scripts(
    model: &ParamModel,
    identity: &str,
    parts: &[(ComponentId, String)],
    max_bytes: usize,
) -> Vec<String> {
    let doc_of: std::collections::BTreeSet<usize> = parts.iter().map(|(c, _)| c.0).collect();
    let walked = walk_occurrences(model, MAX_OCCURRENCES);
    // The rows of the insert scripts (the same walk, the same filter).
    let rows: Vec<(crate::model::OccPath, String)> = walked
        .iter()
        .filter(|(_, _, o)| doc_of.contains(&o.component.0))
        .map(|(p, n, _)| (p.clone(), n.clone()))
        .collect();
    let id = super::writer::js(identity);
    let mut out = Vec::new();
    for m in &model.motions {
        let drives: Vec<String> = m
            .drives
            .iter()
            .map(|(n, v)| format!("[{}, {}]", super::writer::js(n), num(*v)))
            .collect();
        let items: Vec<(String, String)> = rows
            .iter()
            .enumerate()
            .filter_map(|(k, (p, n))| {
                let t = m.poses.iter().find(|(q, _)| q == p)?.1;
                Some((format!("[{k}, {}]", pose_nums(&t)), super::writer::js(n)))
            })
            .collect();
        let what = format!(
            "{} = {}",
            m.param,
            datum_core::ir::format_quantity(&m.value)
        );
        let script = |part: &[(String, String)]| -> String {
            let data: Vec<&str> = part.iter().map(|(r, _)| r.as_str()).collect();
            let labels: Vec<&str> = part.iter().map(|(_, l)| l.as_str()).collect();
            format!(
                "// Generated by datum-param (Fusion 360 target, DOCUMENTS). Do not edit: re-export \
                 instead.\n\
                 // Motion check {what}: the driving joints moved, every occurrence where datum's solve \
                 at that value places it (docs/targets/JOINTS.md §6).\n\
                 type Design = import('@adsk/fusion').adsk.fusion.Design;\n\
                 const WHAT = {w};\n\
                 // [joint, motion value (mm | rad) from the exported pose]\n\
                 const DRIVES: any[][] = [{drives}];\n\
                 // [row, 9 rotation entries, 3 translations (mm)] — datum's pose there\n\
                 const ROWS: number[][] = [{data}];\n\
                 const LABELS: string[] = [{labels}];\n\
                 function run() {{\n  const app = adsk.core.Application.get();\n\
                 \x20 const d = app.activeProduct as Design;\n\
                 \x20 const a = d.attributes.itemByName('datum', 'export');\n\
                 \x20 if (!a || a.value !== {id}) throw new Error('the active document is not this \
                 export: run its scripts in order, in one session');\n\
                 \x20 const root = d.rootComponent, occ: any[] = [];\n\
                 \x20 for (let i = 0; i < root.occurrences.count; i++) {{ const o = \
                 root.occurrences.item(i)!, t = o.attributes.itemByName('datum', 'row'); if (t) \
                 occ[+t.value] = o; }}\n\
                 \x20 const set = (back: boolean) => {{ for (const [n, v] of DRIVES) {{ const j = \
                 root.joints.itemByName(n); if (!j) throw new Error('motion ' + WHAT + ': no joint ' \
                 + n); const m: any = j.jointMotion, x = back ? 0 : v; if (m.jointType === \
                 adsk.fusion.JointTypes.RevoluteJointType) m.rotationValue = x; else m.slideValue = \
                 x / 10; }} }};\n\
                 \x20 set(false);\n\
                 \x20 const bad: string[] = [];\n\
                 \x20 let worst = 0, rot = 0;\n\
                 \x20 for (let i = 0; i < ROWS.length; i++) {{\n\
                 \x20   const r = ROWS[i], o = occ[r[0]];\n\
                 \x20   if (!o) {{ bad.push(LABELS[i] + ': not inserted'); continue; }}\n\
                 \x20   const t = o.transform2.asArray(), want = [r[1], r[2], r[3], r[10], r[4], r[5], \
                 r[6], r[11], r[7], r[8], r[9], r[12]];\n\
                 \x20   let off = 0, ro = 0;\n\
                 \x20   for (let k = 0; k < 12; k++) {{ const v = k % 4 === 3 ? t[k] * 10 : t[k], dv = \
                 Math.abs(v - want[k]); if (k % 4 === 3) off = Math.max(off, dv); else ro = \
                 Math.max(ro, dv); }}\n\
                 \x20   worst = Math.max(worst, off); rot = Math.max(rot, ro);\n\
                 \x20   if (off > 1e-4 || ro > 1e-6) bad.push(LABELS[i] + ' ' + off.toExponential(2) + ' \
                 mm off');\n\
                 \x20 }}\n\
                 \x20 set(true);\n\
                 \x20 d.computeAll();\n\
                 \x20 if (bad.length) throw new Error('datum check: motion ' + WHAT + ': ' + \
                 bad.length + ' occurrence(s) are not where datum solves them (worst ' + worst + ' \
                 mm): ' + bad.slice(0, 40).join('; '));\n\
                 \x20 adsk.result = JSON.stringify({{ ok: true, motion: WHAT, checked: ROWS.length, \
                 worst_offset_mm: worst, worst_rotation: rot }});\n}}\n\nrun();\n",
                w = super::writer::js(&what),
                drives = drives.join(", "),
                data = data.join(", "),
                labels = labels.join(", "),
            )
        };
        for (from, to) in chunk(&items, max_bytes, |_, p| script(p).len()) {
            out.push(script(&items[from..to]));
        }
    }
    out
}

/// Where the runner puts the name of the saved PARAMETERS document in the parameter-check
/// scripts ([`parameter_check_scripts`]).
pub const PARAMETERS_DOC_MARK: &str = "@datum-parameters-doc@";
/// Where the runner puts the name of the saved ASSEMBLY document in the parameter-check
/// scripts.
pub const ASSEMBLY_DOC_MARK: &str = "@datum-assembly-doc@";

/// The PARAMETERS document of a documents export (FUSION.md §13.6): one document holding
/// every free parameter as a FAVOURITE user parameter, stamped `datum` / `parameters` =
/// `identity`; every part document derives them (`deriveParams`) and its free parameters
/// read the derived `<name>_Ref`. `None` when the model has no free parameter.
pub fn parameters_script(model: &ParamModel, identity: &str) -> Option<String> {
    let rows = super::writer::free_param_rows(model);
    if rows.is_empty() {
        return None;
    }
    let comments = super::describe::param_comments(model);
    let data: Vec<String> = rows
        .iter()
        .map(|(d, f, t, u, e)| {
            use super::writer::js;
            let c = comments.get(d).map_or("", String::as_str);
            format!(
                "[{}, {}, {}, {}, {}, {}]",
                js(d),
                js(f),
                js(t),
                js(u),
                num(*e),
                js(c)
            )
        })
        .collect();
    Some(format!(
        "// Generated by datum-param (Fusion 360 target, DOCUMENTS). Do not edit: re-export \
         instead.\n\
         // The PARAMETERS document: every free parameter as a favourite user parameter, the one \
         place to change it — every part document derives them (docs/targets/FUSION.md §13.6).\n\
         type Design = import('@adsk/fusion').adsk.fusion.Design;\n\
         // [datum name, Fusion name, value, unit, expected internal value, comment]\n\
         const ROWS: any[][] = [{data}];\n\
         function run() {{\n\
         \x20 const app = adsk.core.Application.get();\n\
         \x20 app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);\n\
         \x20 const d = app.activeProduct as Design;\n\
         \x20 d.designType = adsk.fusion.DesignTypes.ParametricDesignType;\n\
         \x20 d.attributes.add('datum', 'parameters', {id});\n\
         \x20 const out: any[] = [];\n\
         \x20 for (const [datum, fusion, e, unit, expect, note] of ROWS) {{\n\
         \x20   let made: any = null;\n\
         \x20   for (const cand of [fusion, fusion + '_', fusion + '__']) {{\n\
         \x20     if (d.userParameters.itemByName(cand)) continue;\n\
         \x20     try {{ made = d.userParameters.add(cand, adsk.core.ValueInput.createByString(e), \
         unit, note); }}\n\
         \x20     catch (err) {{ if (String(err).indexOf('param name is not valid') < 0) throw err; \
         continue; }}\n\
         \x20     if (made) break;\n\
         \x20   }}\n\
         \x20   if (!made) throw new Error('parameter ' + datum + ': no valid Fusion name');\n\
         \x20   made.isFavorite = true;\n\
         \x20   made.attributes.add('datum', 'name', datum);\n\
         \x20   if (Math.abs(made.value - expect) > 1e-9 * Math.max(1, Math.abs(expect))) throw new \
         Error('parameter ' + datum + ' = ' + made.value + ', expected ' + expect);\n\
         \x20   out.push({{ datum, fusion: made.name, expression: made.expression }});\n\
         \x20 }}\n\
         \x20 adsk.result = JSON.stringify({{ ok: true, parameters: out }});\n\
         }}\n\nrun();\n",
        data = data.join(", "),
        id = super::writer::js(identity),
    ))
}

/// Whether part document `c` reads parameter `param`: one of its features' expressions or one
/// of its joint sites' origins ([`joint_sites`]) depends on it, directly or through a derived
/// parameter.
pub(crate) fn component_reads(
    model: &ParamModel,
    sites: &[JointSite],
    c: usize,
    param: &str,
) -> bool {
    let Some(comp) = model.components.get(c) else {
        return false;
    };
    let mut ids: Vec<crate::model::ExprId> = comp
        .features
        .iter()
        .flat_map(|f| crate::model::feature_exprs(&f.kind))
        .map(|(_, id, _)| id)
        .collect();
    ids.extend(
        sites
            .iter()
            .filter(|s| s.component == c)
            .flat_map(|s| s.origin),
    );
    let mut names: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    for id in ids {
        names.extend(model.arena.reads(id));
    }
    // Through the derived parameters (each reads only free ones, or earlier derived ones).
    let mut todo: Vec<String> = names.iter().cloned().collect();
    while let Some(n) = todo.pop() {
        let Some(p) = model.params.iter().find(|p| p.name == n) else {
            continue;
        };
        if let crate::model::ParamRole::Derived { expr } = p.role {
            for r in model.arena.reads(expr) {
                if names.insert(r.clone()) {
                    todo.push(r);
                }
            }
        }
    }
    names.contains(param)
}

/// One step of a PARAMETER CHECK ([`parameter_check_scripts`]): a label (`set`, `part
/// <name>`, `assembly`, `reset`, `part <name> back`, `assembly back`) and its script.
pub type CheckStep = (String, String);

/// The PARAMETER CHECK of `param` = `value` on a saved documents export (`datum fusion-push`
/// runs it after the assembly): `moved` is the model lowered at that value (datum's own build
/// and solve there). The steps, in order:
///
/// 1. `set`: the parameter set in the PARAMETERS document, saved, closed;
/// 2. `part <name>`, for every part that reads the parameter (a feature's or a joint
///    origin's expression: a part whose holes only move keeps its volume and box) or whose
///    geometry (its measurements, or the exact geometry of a frozen body in it) datum builds
///    differently there: the part
///    document opened, its references updated (the derived `<name>_Ref` must carry the new
///    value — `datum: reference not updated` otherwise, the runner retries), recomputed,
///    checked against datum's build there (`checkPart`, the 1e-4 mm surface tolerance, and a
///    frozen body datum builds differently there by its stamp, `checkFrozen`: no parameter
///    moves it, and a hole moved inside it keeps every measurement),
///    saved, closed — a part datum has no measurement of there is updated and saved all the
///    same, its step reporting `followed: null` and why (`not_checked`), never left out;
/// 3. `assembly`: the assembly document opened, its references updated, recomputed — its
///    joints sit on the parts' geometry — and every occurrence compared with datum's solve
///    there (1e-4 mm, rotation entries 1e-6), closed unsaved;
/// 4. `reset`, `part <name> back`, `assembly back`: the same back at the exported value (the
///    assembly saved there).
///
/// `Err`: the moved model has another occurrence structure (its insert rows differ), or a part of
/// it with a frozen body cannot be written.
pub fn parameter_check_scripts(
    model: &ParamModel,
    moved: &ParamModel,
    parts: &[(ComponentId, String)],
    param: &str,
    value: datum_core::units::Quantity,
) -> Result<Vec<CheckStep>, String> {
    use super::writer::{expect_row, js};
    let rows = |m: &ParamModel| -> Result<Vec<(String, String)>, String> {
        let doc_of: std::collections::BTreeSet<usize> = parts.iter().map(|(c, _)| c.0).collect();
        let eval = m.evaluate(&BTreeMap::new());
        let poses: BTreeMap<_, _> = eval.poses.iter().map(|p| (&p.path, p)).collect();
        let mut out = Vec::new();
        for (path, name, o) in walk_occurrences(m, MAX_OCCURRENCES) {
            if !doc_of.contains(&o.component.0) {
                continue;
            }
            let pose = poses
                .get(&path)
                .ok_or_else(|| format!("no pose for `{name}`"))?;
            out.push((name, pose_nums(&pose.pose)));
        }
        Ok(out)
    };
    let (r0, r1) = (rows(model)?, rows(moved)?);
    if r0.len() != r1.len() || r0.iter().zip(&r1).any(|(a, b)| a.0 != b.0) {
        return Err(format!(
            "at {param} = {} the assembly has another structure (its occurrences differ)",
            datum_core::ir::format_quantity(&value)
        ));
    }
    let decl = model
        .params
        .iter()
        .find(|p| p.name == param)
        .ok_or_else(|| format!("`{param}` is no parameter of the export"))?;
    let (unit, factor) =
        super::expr::param_unit(decl.dim).ok_or_else(|| format!("no Fusion unit for `{param}`"))?;
    let lit = |q: datum_core::units::Quantity| -> Result<String, String> {
        super::expr::literal(q)
            .map(|l| l.0)
            .map_err(|e| e.message())
    };
    let (v1, v0) = (lit(value)?, lit(decl.default)?);
    let fusion = super::names::fusion_names(model.params.iter().map(|p| p.name.as_str()));
    let fname = fusion
        .get(param)
        .cloned()
        .unwrap_or_else(|| param.to_string());
    let what = format!("{param} = {v1}");
    // The parts datum builds differently at the moved value, and every part that READS the
    // parameter (a feature's or a joint origin's expression): a hole that only moves leaves
    // its part's volume and box as they were, but the joint origin on its rim must move.
    // A part datum has no measurement of (at either value) is still updated there — its
    // references follow the parameter — but NOT CHECKED (`followed: null`, the step says so):
    // never left out.
    let sites = joint_sites(model);
    struct Changed {
        name: String,
        /// The check rows at the moved value and at the exported one.
        there: Option<String>,
        back: Option<String>,
        /// The stamps of its frozen bodies there, when one is another than at the export.
        frozen: Option<Vec<String>>,
    }
    let mut changed: Vec<Changed> = Vec::new();
    let mut moved_components = BTreeMap::new();
    for (i, component) in moved.components.iter().enumerate() {
        let at = (ComponentId(i), component);
        moved_components.entry(&component.name).or_insert(at);
    }
    let exact = |m: &ParamModel, c: ComponentId, name: &str| {
        super::writer::frozen_numbers(m, c)
            .map_err(|e| format!("part `{name}`, for the check of {param}: {e:?}"))
    };
    for (c, name) in parts {
        let reads = component_reads(model, &sites, c.0, param);
        let ra = model
            .components
            .get(c.0)
            .and_then(|c| c.expect.as_ref())
            .map(expect_row);
        let rb = moved_components
            .get(name)
            .and_then(|(_, m)| m.expect.as_ref())
            .map(expect_row);
        let frozen = match moved_components.get(name) {
            Some((id, _)) => other_frozen(&exact(model, *c, name)?, &exact(moved, *id, name)?),
            None => None,
        };
        if reads || ra != rb || frozen.is_some() {
            changed.push(Changed {
                name: name.clone(),
                there: rb,
                back: ra,
                frozen,
            });
        }
    }
    let head =
        "// Generated by datum-param (Fusion 360 target, DOCUMENTS). Do not edit: re-export \
                instead.\n";
    // Open a saved document of the target folder by name (a copy already open is closed, but
    // never one with someone's unsaved changes: refused before anything is closed).
    let open = format!(
        "function openDoc(name: string) {{\n\
         \x20 const app = adsk.core.Application.get();\n\
         \x20 let file: any = null;\n\
         \x20 for (const fid of '{FOLDER_MARK}'.split(' ')) {{\n\
         \x20   const folder = app.data.findFolderById(fid);\n\
         \x20   if (!folder) throw new Error('no target folder ' + fid);\n\
         \x20   for (let i = 0; i < folder.dataFiles.count; i++) {{ const f = \
         folder.dataFiles.item(i); if (f.name === name && f.fileExtension === 'f3d') file = f; }}\n\
         \x20 }}\n\
         \x20 if (!file) throw new Error('no document ' + name + ' in the target folder');\n\
         \x20 const mine = (x: any) => x.dataFile && x.dataFile.id === file.id;\n\
         \x20 for (let i = 0; i < app.documents.count; i++) {{ const x = app.documents.item(i); if \
         (mine(x) && x.isModified && !datumLeftover(x)) throw new Error('{unsaved}`' + name + '` \
         has unsaved changes in Fusion — save or close it, then run the same command again'); }}\n\
         \x20 for (let i = app.documents.count - 1; i >= 0; i--) {{ if (i >= app.documents.count) \
         continue; const x = app.documents.item(i); if (mine(x)) x.close(false); }}\n\
         \x20 const doc = app.documents.open(file, true);\n\
         \x20 if (!doc) throw new Error('cannot open ' + name);\n\
         \x20 doc.activate();\n\
         \x20 return doc;\n}}\n\
         // Every reference brought to its latest version, one by one (`updateAllReferences` of\
         // an ASSEMBLY throws once a referenced part was reloaded; a part's one reference — the\
         // parameters document — updates fine with it).\n\
         function updateRefs(doc: any) {{\n\
         \x20 for (let pass = 0; pass < 4; pass++) {{\n\
         \x20   let left = 0;\n\
         \x20   for (let i = 0; i < doc.documentReferences.count; i++) {{ const r = \
         doc.documentReferences.item(i); if (!r.isOutOfDate) continue; left++; try {{ \
         r.getLatestVersion(); }} catch (err) {{ /* tried again in the next pass */ }} }}\n\
         \x20   if (!left) return;\n\
         \x20 }}\n\
         \x20 throw new Error('datum: reference not updated: ' + doc.name);\n}}\n{work}{left}",
        work = super::sync::WORK_FN,
        left = super::sync::LEFTOVER_FN,
        unsaved = super::sync::UNSAVED_MARK,
    );
    let set = |text: &str, expect: f64, tag: &str| -> String {
        format!(
            "{head}// Parameter check {w}: {tag} — the PARAMETERS document.\n\
             type Design = import('@adsk/fusion').adsk.fusion.Design;\n{open}{nf}\
             function run() {{\n\
             \x20 const doc = openDoc('{PARAMETERS_DOC_MARK}');\n\
             \x20 datumWork(doc);\n\
             \x20 const d = doc.products.itemByProductType('DesignProductType') as Design;\n\
             \x20 let p: any = null;\n\
             \x20 for (let i = 0; i < d.userParameters.count; i++) {{ const u = \
             d.userParameters.item(i); if (datumName(u) === {dn}) p = u; }}\n\
             \x20 if (!p) throw new Error('no parameter ' + {dn} + ' in the parameters document');\n\
             \x20 p.expression = {t};\n\
             \x20 if (Math.abs(p.value - {e}) > 1e-9 * Math.max(1, Math.abs({e}))) throw new \
             Error('parameter ' + {dn} + ' = ' + p.value + ', expected {e}');\n\
             \x20 if (!doc.save('datum: ' + {w})) throw new Error('cannot save the parameters \
             document');\n\
             \x20 doc.close(false);\n\
             \x20 adsk.result = JSON.stringify({{ ok: true, set: {w} }});\n}}\n\nrun();\n",
            w = js(&format!("{param} = {text}")),
            dn = js(param),
            nf = super::prelude::DATUM_NAME_FN,
            t = js(text),
            e = num(expect),
        )
    };
    let part = |name: &str,
                row: Option<&str>,
                frozen: Option<&[String]>,
                expect: f64,
                tag: &str|
     -> String {
        let frozen = frozen.map_or(String::new(), |stamps| {
            let stamps: Vec<String> = stamps.iter().map(|s| js(s)).collect();
            format!(" checkFrozen({}, [{}]);", js(name), stamps.join(", "))
        });
        let check = match row {
            Some(row) => format!(
                "\x20 let check: any = null, followed = true;\n\
                 \x20 try {{ check = {f}({n}, d.rootComponent, {row});{frozen} }} catch (err) {{ followed = \
                 false; check = {{ part: {n}, mismatch: String(err) }}; }}\n\
                 \x20 if (!doc.save('datum: ' + {w})) throw new Error('cannot save ' + {n});\n\
                 \x20 doc.close(false);\n\
                 \x20 adsk.result = JSON.stringify({{ ok: true, followed, part: {n}, checks: followed ? \
                 [check] : [], mismatch: followed ? null : check.mismatch }});\n",
                n = js(name),
                f = super::writer::check_call(row),
                w = js(&format!("{what}: {tag}")),
            ),
            // No measurement of it here: updated, saved, reported NOT CHECKED.
            None => format!(
                "\x20 // NOT CHECKED: datum has no measurement of this part here\n\
                 \x20 if (!doc.save('datum: ' + {w})) throw new Error('cannot save ' + {n});\n\
                 \x20 doc.close(false);\n\
                 \x20 adsk.result = JSON.stringify({{ ok: true, followed: null, part: {n}, checks: [], \
                 not_checked: {why} }});\n",
                n = js(name),
                w = js(&format!("{what}: {tag}")),
                why = js(&format!(
                    "datum has no measurement of part {name} at {what} ({tag}): updated, not checked"
                )),
            ),
        };
        let body = format!(
            "{open}function run() {{\n\
             \x20 const opened = openDoc({n});\n\
             \x20 datumWork(opened);\n\
             \x20 opened.updateAllReferences();\n\
             \x20 // the update may reload the document: take it (and its design) again\n\
             \x20 const doc = adsk.core.Application.get().activeDocument;\n\
             \x20 datumWork(doc);\n\
             \x20 const d = doc.products.itemByProductType('DesignProductType') as Design;\n\
             \x20 DESIGN = d;\n\
             \x20 let ref: any = null;\n\
             \x20 for (const cand of [{f} + '_Ref', {f} + '__Ref', {f} + '___Ref']) if (!ref) ref = \
             d.allParameters.itemByName(cand);\n\
             \x20 if (!ref) throw new Error('part ' + {n} + ' derives no parameter ' + {dn});\n\
             \x20 if (Math.abs(ref.value - {e}) > 1e-9 * Math.max(1, Math.abs({e}))) {{ \
             doc.close(false); throw new Error('datum: reference not updated: ' + {n} + ' reads ' \
             + ref.expression); }}\n\
             \x20 d.computeAll();\n\
             {check}}}\n\nrun();\n",
            n = js(name),
            f = js(&fname),
            dn = js(param),
            e = num(expect),
        );
        format!(
            "{head}// Parameter check {what}: {tag} — part `{name}` updated and {}.\n{}{body}",
            if row.is_some() {
                "checked against datum's build"
            } else {
                "NOT CHECKED (datum has no measurement of it here)"
            },
            super::prelude::prelude_for(&body)
        )
    };
    let assembly = |poses: &[(String, String)], save: bool, tag: &str| -> String {
        let data: Vec<String> = poses
            .iter()
            .enumerate()
            .map(|(k, (_, p))| format!("[{k}, {p}]"))
            .collect();
        let labels: Vec<String> = poses.iter().map(|(n, _)| js(n)).collect();
        let fin = if save {
            format!(
                "  if (!doc.save('datum: ' + {})) throw new Error('cannot save the assembly');\n",
                js(&format!("{what}: {tag}"))
            )
        } else {
            String::new()
        };
        format!(
            "{head}// Parameter check {what}: {tag} — the assembly updated, every occurrence \
             against datum's solve.\n\
             type Design = import('@adsk/fusion').adsk.fusion.Design;\n\
             const WHAT = {w};\n\
             const ROWS: number[][] = [{data}];\n\
             const LABELS: string[] = [{labels}];\n{open}\
             function run() {{\n\
             \x20 const opened = openDoc('{ASSEMBLY_DOC_MARK}');\n\
             \x20 datumWork(opened);\n\
             \x20 updateRefs(opened);\n\
             \x20 // the update reloads the referenced parts: take the document (and its design) again\n\
             \x20 const doc = adsk.core.Application.get().activeDocument;\n\
             \x20 datumWork(doc);\n\
             \x20 const d = doc.products.itemByProductType('DesignProductType') as Design;\n\
             \x20 d.computeAll();\n\
             \x20 const root = d.rootComponent, occ: any[] = [];\n\
             \x20 for (let i = 0; i < root.occurrences.count; i++) {{ const o = \
             root.occurrences.item(i)!, t = o.attributes.itemByName('datum', 'row'); if (t) \
             occ[+t.value] = o; }}\n\
             \x20 const bad: string[] = [];\n\
             \x20 let worst = 0, rot = 0;\n\
             \x20 for (let i = 0; i < ROWS.length; i++) {{\n\
             \x20   const r = ROWS[i], o = occ[r[0]];\n\
             \x20   if (!o) {{ bad.push(LABELS[i] + ': not inserted'); continue; }}\n\
             \x20   const t = o.transform2.asArray(), want = [r[1], r[2], r[3], r[10], r[4], r[5], \
             r[6], r[11], r[7], r[8], r[9], r[12]];\n\
             \x20   let off = 0, ro = 0;\n\
             \x20   for (let k = 0; k < 12; k++) {{ const v = k % 4 === 3 ? t[k] * 10 : t[k], dv = \
             Math.abs(v - want[k]); if (k % 4 === 3) off = Math.max(off, dv); else ro = \
             Math.max(ro, dv); }}\n\
             \x20   worst = Math.max(worst, off); rot = Math.max(rot, ro);\n\
             \x20   if (off > 1e-4 || ro > 1e-6) bad.push(LABELS[i] + ' ' + off.toExponential(2) + ' \
             mm off');\n\
             \x20 }}\n{fin}\
             \x20 doc.close(false);\n\
             \x20 adsk.result = JSON.stringify({{ ok: true, parameter: WHAT, followed: bad.length === \
             0, checked: ROWS.length, not_following: bad.length, worst_offset_mm: worst, \
             worst_rotation: rot, examples: bad.slice(0, 12) }});\n}}\n\nrun();\n",
            w = js(&format!("{what} ({tag})")),
            data = data.join(", "),
            labels = labels.join(", "),
        )
    };
    let (e1, e0) = (value.value * factor, decl.default.value * factor);
    let _ = unit;
    let mut out: Vec<CheckStep> = vec![("set".into(), set(&v1, e1, "set"))];
    for c in &changed {
        let script = part(
            &c.name,
            c.there.as_deref(),
            c.frozen.as_deref(),
            e1,
            "moved",
        );
        out.push((format!("part {}", c.name), script));
    }
    out.push(("assembly".into(), assembly(&r1, false, "moved")));
    out.push(("reset".into(), set(&v0, e0, "reset")));
    for c in &changed {
        let script = part(&c.name, c.back.as_deref(), None, e0, "back");
        out.push((format!("part {} back", c.name), script));
    }
    out.push(("assembly back".into(), assembly(&r0, true, "back")));
    Ok(out)
}

/// The stamps of the frozen bodies `there` (their numbers, `writer::frozen_numbers`) when one is
/// another body than `here`, to 1e-9 of each number (a build at another value may round
/// differently: such a body keeps the stamp of `here`, the one the document carries).
fn other_frozen(here: &[Vec<f64>], there: &[Vec<f64>]) -> Option<Vec<String>> {
    let same = |a: &Vec<f64>, b: &Vec<f64>| {
        a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() <= 1e-9)
    };
    let kept = |(i, b): (usize, &Vec<f64>)| here.get(i).filter(|a| same(a, b));
    if here.len() == there.len() && there.iter().enumerate().all(|t| kept(t).is_some()) {
        return None;
    }
    let stamp = |t: (usize, &Vec<f64>)| {
        super::brep::frozen_stamp(kept(t).map_or(t.1.as_slice(), Vec::as_slice), None)
    };
    Some(there.iter().enumerate().map(stamp).collect())
}

/// A pose in Fusion's frame (`writer::up`: `U · [r | t] · Uᵀ`): 9 rotation entries (full
/// precision — Fusion refuses a matrix that is not orthonormal to its tolerance, as a rounded
/// 45° turn is not; round-off below 1e-15 an exact 0) and 3 translations (mm).
fn pose_nums(pose: &datum_core::assembly::Transform) -> String {
    let r = super::writer::up_rot(pose.rot);
    let t = super::writer::up(pose.trans);
    let v: Vec<String> = r
        .iter()
        .flatten()
        .map(|&v| {
            if v.abs() < 1e-15 {
                "0".to_string()
            } else {
                format!("{v}")
            }
        })
        .chain(t.iter().map(|&v| num(v)))
        .collect();
    v.join(", ")
}

/// `[from, to)` ranges of `items` packed greedily so that `render(from, items[from..to])`
/// stays within `max` bytes (at least one item each).
fn chunk<T>(items: &[T], max: usize, render: impl Fn(usize, &[T]) -> usize) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    let mut from = 0;
    while from < items.len() {
        let mut to = from + 1;
        while to < items.len() && render(from, &items[from..to + 1]) <= max {
            to += 1;
        }
        out.push((from, to));
        from = to;
    }
    out
}

/// The joint rows of the JOINTS scripts: `[placed row, base row, kind, axis, angle (deg),
/// offset (mm), lo, hi]` and `[placed site, base site, joint name]` — every placing joint,
/// then every loop joint, whose two occurrences are inserted rows.
fn joint_rows(
    model: &ParamModel,
    row_of: &BTreeMap<Vec<usize>, usize>,
) -> Result<Vec<(String, String)>, EmitError> {
    use crate::model::{Axis, JointKind};
    let sites = joint_sites(model);
    let val = |id: crate::model::ExprId| model.arena.value(id).map_or(f64::NAN, |q| q.value);
    let v3 = |v: crate::model::V3| v.map(val);
    let mut out = Vec::new();
    for j in model.joints.iter().chain(&model.loop_joints) {
        let (Some(&rp), Some(&rb)) = (row_of.get(&j.placed.0), row_of.get(&j.base.0)) else {
            continue;
        };
        let site = |path: &crate::model::OccPath, f: &crate::model::MateFrame| {
            let c = model.occurrence(path)?.component.0;
            site_of(&sites, c, &[v3(f.origin), v3(f.z), v3(f.x)]).map(|s| s.name.clone())
        };
        let (Some(sp), Some(sb)) = (
            site(&j.placed, &j.frame_placed),
            site(&j.base, &j.frame_base),
        ) else {
            return Err(EmitError::Options(format!(
                "joint `{}` has no joint origin",
                j.name
            )));
        };
        let (kind, axis) = match j.kind {
            JointKind::Rigid => (0, Axis::Z),
            JointKind::Revolute { axis } => (1, axis),
            JointKind::Slider { axis } => (2, axis),
            JointKind::Cylindrical { axis } => (3, axis),
            JointKind::Planar { normal } => (4, normal),
            JointKind::Ball => (5, Axis::Z),
        };
        let (ang, off) = (val(j.angle), val(j.offset));
        if j.kind.axis() != Axis::Z && (ang != 0.0 || off != 0.0) {
            return Err(EmitError::Options(format!(
                "joint `{}`: a twist about an axis other than the frames' z",
                j.name
            )));
        }
        // Fusion's motion is 0 at the exported pose: the range relative to it (rad / cm).
        let (lo, hi) = match j.limits {
            Some(l) => {
                let (lo, hi) = (val(l.lo), val(l.hi));
                match j.kind {
                    JointKind::Revolute { .. } => {
                        let at = crate::model::turn_within(ang, lo, hi);
                        (lo - at, hi - at)
                    }
                    _ => ((lo - off) / 10.0, (hi - off) / 10.0),
                }
            }
            None => (0.0, 0.0),
        };
        let axis = match axis {
            Axis::X => 0,
            Axis::Y => 1,
            Axis::Z => 2,
        };
        out.push((
            format!(
                "[{rp}, {rb}, {kind}, {axis}, {}, {}, {}, {}]",
                num(ang.to_degrees()),
                num(off),
                num(lo),
                num(hi)
            ),
            format!(
                "[{}, {}, {}]",
                super::writer::js(&sp),
                super::writer::js(&sb),
                super::writer::js(&j.name)
            ),
        ));
    }
    Ok(out)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::model::*;

    /// A base and two copies of a peg, the second turned 90° about Z.
    fn pegs() -> ParamModel {
        let mut b = ModelBuilder::new("pegs");
        b.param("w", Quantity::mm(20.0)).unwrap();
        let base = b.component("base", ComponentRole::Made);
        let body = b.body(base, "base");
        let shape = Primitive::Box {
            x: b.e("w").unwrap(),
            y: b.e("w").unwrap(),
            z: b.e("2mm").unwrap(),
        };
        b.feature(base, "plate", FeatureKind::Primitive { shape, body });
        let peg = b.component("peg", ComponentRole::Made);
        let pin = b.body(peg, "peg");
        let shape = Primitive::Cylinder {
            diameter: b.e("3mm").unwrap(),
            height: b.e("5mm").unwrap(),
        };
        b.feature(peg, "pin", FeatureKind::Primitive { shape, body: pin });
        let empty = b.component("asm", ComponentRole::Made);
        let id = b.identity().unwrap();
        b.occurrence(None, "b", base, id);
        let at = b.at("5mm", "5mm", "2mm").unwrap();
        b.occurrence(Some(empty), "p1", peg, at);
        b.occurrence(None, "asm", empty, id);
        let at2 = b.at("15mm", "5mm", "2mm").unwrap();
        b.occurrence(None, "p2", peg, at2);
        b.finish().unwrap()
    }

    #[test]
    fn every_part_with_a_timeline_is_one_document() {
        let m = pegs();
        let parts: Vec<String> = part_documents(&m).into_iter().map(|(_, n)| n).collect();
        assert_eq!(parts, ["base", "peg"], "the sub-assembly is no document");
    }

    #[test]
    fn the_assembly_inserts_every_leaf_at_its_pose() {
        let m = pegs();
        let parts = part_documents(&m);
        let s = assembly_scripts(&m, "pegs.fusion (assembly) 0", &parts, 1 << 20).unwrap();
        // One insert script and one check script (no joint).
        assert_eq!(s.len(), 2);
        let ins = &s[0];
        assert!(
            ins.contains("const DOCS: string[] = ['base', 'peg'];"),
            "{ins}"
        );
        // base at the origin, the nested peg at datum (5, 5, 2), the other at (15, 5, 2) —
        // in Fusion's Y-up frame (x, z, −y); every one grounded (no joint places it).
        assert!(
            ins.contains("[0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1]"),
            "{ins}"
        );
        assert!(
            ins.contains("[1, 1, 0, 0, 0, 1, 0, 0, 0, 1, 5, 2, -5, 1]"),
            "{ins}"
        );
        assert!(
            ins.contains("[1, 1, 0, 0, 0, 1, 0, 0, 0, 1, 15, 2, -5, 1]"),
            "{ins}"
        );
        assert!(ins.contains(FOLDER_MARK));
        assert!(
            ins.contains("'asm/p1'"),
            "members are labelled by their path"
        );
        assert!(s[1].contains("datum check: assembly"), "{}", s[1]);
        assert!(s[1].contains("d.computeAll()"));
    }

    #[test]
    fn many_inserts_split_into_several_scripts() {
        let m = pegs();
        let parts = part_documents(&m);
        let one = assembly_scripts(&m, "x", &parts, 1 << 20).unwrap()[0].len();
        let s = assembly_scripts(&m, "x", &parts, one - 60).unwrap();
        assert!(s.len() >= 3, "{}", s.len());
        assert!(s[0].contains("app.documents.add("));
        assert!(s[1..].iter().all(|x| x.contains("is not this export")));
    }

    /// A plate with a lever on a pivot (placing joint, anchored on a rim of the plate) and a
    /// link that closes a loop back to the plate (a loop joint).
    pub(crate) fn levers() -> ParamModel {
        let mut b = ModelBuilder::new("levers");
        let part = |b: &mut ModelBuilder, n: &str| {
            let c = b.component(n, ComponentRole::Made);
            let body = b.body(c, n);
            let shape = Primitive::Box {
                x: b.e("10mm").unwrap(),
                y: b.e("10mm").unwrap(),
                z: b.e("2mm").unwrap(),
            };
            b.feature(c, n, FeatureKind::Primitive { shape, body });
            c
        };
        let (plate, lever) = (part(&mut b, "plate"), part(&mut b, "lever"));
        let id = b.identity().unwrap();
        b.occurrence(None, "plate", plate, id);
        let at = b.at("0mm", "0mm", "2mm").unwrap();
        b.occurrence(None, "lever", lever, at);
        b.occurrence(None, "link", lever, at);
        let frame = |b: &mut ModelBuilder, z: &str| MateFrame {
            origin: b.v3("5mm", "5mm", z).unwrap(),
            z: b.v3("0", "0", "1").unwrap(),
            x: b.v3("1", "0", "0").unwrap(),
        };
        let (top, bottom) = (frame(&mut b, "2mm"), frame(&mut b, "0mm"));
        let zero = b.e("0deg").unwrap();
        let zl = b.e("0mm").unwrap();
        let rim = Anchor {
            kind: AnchorKind::Circle {
                radius: 1.5,
                along: 0.0,
            },
            point: [5.0, 5.0, 2.0],
            normal: [0.0, 0.0, 1.0],
        };
        let (lo, hi) = (b.e("-10deg").unwrap(), b.e("30deg").unwrap());
        let joint = |name: &str, kind, placed: usize, limits, anchors| Joint {
            name: name.into(),
            kind,
            base: OccPath(vec![0]),
            placed: OccPath(vec![placed]),
            frame_base: top,
            frame_placed: bottom,
            angle: zero,
            offset: zl,
            limits,
            connector: None,
            note: String::new(),
            anchors,
            labels: ["achse".into(), "bohrung".into()],
        };
        b.joint(joint(
            "lever",
            JointKind::Revolute { axis: Axis::Z },
            1,
            Some(JointLimits { lo, hi }),
            [Some(rim), None],
        ));
        b.joint(joint("link", JointKind::Rigid, 2, None, [Some(rim), None]));
        b.loop_joint(Joint {
            base: OccPath(vec![1]),
            frame_base: bottom,
            ..joint(
                "link (loop 3)",
                JointKind::Revolute { axis: Axis::Z },
                2,
                None,
                [None, None],
            )
        });
        b.finish().unwrap()
    }

    #[test]
    fn every_distinct_frame_of_a_part_is_one_named_joint_origin_on_its_anchor() {
        let m = levers();
        let sites = joint_sites(&m);
        // The plate's top frame (on its rim) once although two joints use it; the lever's
        // bottom frame once although three joint sides use it.
        let names: Vec<(usize, &str)> = sites
            .iter()
            .map(|s| (s.component, s.name.as_str()))
            .collect();
        // Named after the faces their interfaces are provided on, the key the same; the
        // names an export before gave (`datum:<k>`) and its keys kept for the migration.
        assert_eq!(names, [(0, "datum:achse"), (1, "datum:bohrung")]);
        assert_eq!(sites[0].key, "achse");
        assert_eq!(
            sites[0].legacy,
            ["lever#base".to_string(), "datum:0".to_string()]
        );
        // The offsets' expressions: here the origin's ids and the axes they are taken along.
        let mut seen = Vec::new();
        let mut offsets = |s: &JointSite, axes: [[f64; 3]; 3]| {
            seen.push((s.origin, axes));
            ["ox".to_string(), "oy".to_string(), "oz".to_string()]
        };
        let plate = site_rows(&sites, 0, &mut offsets);
        // A circle (1) at datum (5, 5, 2) → Fusion (5, 2, −5), normal +Y, radius 1.5; the frame
        // origin the same, z +Y, x +X; then the offsets along datum's x, y, z.
        assert_eq!(
            plate,
            ["['datum:achse', 1, 5, 2, -5, 0, 1, 0, 1.5, 5, 2, -5, 0, 1, 0, 1, 0, 0, 'ox', 'oy', 'oz', 'achse', 'lever#base', 'datum:0']"]
        );
        // No anchor: on the component origin (0), the frame's expressions carry it.
        assert!(site_rows(&sites, 1, &mut offsets)[0]
            .starts_with("['datum:bohrung', 0, 0, 0, 0, 0, 0, 0, 0, 5, 0, -5,"));
        assert_eq!(seen[0].0, m.joints[0].frame_base.origin);
        assert_eq!(
            seen[0].1,
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        );
    }

    #[test]
    fn a_site_key_is_its_source_name_unique_in_its_part() {
        assert_eq!(site_label("auflage_3"), "auflage_3");
        assert_eq!(site_label(" Brett-A  #3 "), "Brett_A_3");
        assert_eq!(site_label("Fu\u{df}platte"), "Fu\u{df}platte");
        // Another frame of the lever with the label its first frame has: the joint kind
        // appended.
        let mut m = levers();
        m.loop_joints[0].frame_base = m.joints[0].frame_base;
        m.loop_joints[0].labels = ["bohrung".into(), "bohrung".into()];
        let sites = joint_sites(&m);
        let lever: Vec<&str> = sites
            .iter()
            .filter(|s| s.component == 1)
            .map(|s| s.key.as_str())
            .collect();
        assert_eq!(lever, ["bohrung", "bohrung_revolute"]);
    }

    #[test]
    fn the_joints_script_joins_the_named_origins_with_their_kinds_and_limits() {
        let m = levers();
        let parts = part_documents(&m);
        let s = assembly_scripts(&m, "x", &parts, 1 << 20).unwrap();
        assert_eq!(s.len(), 3, "insert, joints, check");
        // Only the plate is grounded: the lever and the link are placed by joints.
        assert!(
            s[0].contains("[0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1]"),
            "{}",
            s[0]
        );
        assert!(
            s[0].contains("[1, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 2, 0, 0]"),
            "{}",
            s[0]
        );
        let j = &s[1];
        // The revolute: placed row 1 on row 0, kind 1 about z, limits −10° … 30° in rad.
        assert!(
            j.contains("[1, 0, 1, 2, 0, 0, -0.174532925, 0.523598776]"),
            "{j}"
        );
        // The rigid one and the LOOP joint (link on lever) after the placing joints.
        assert!(j.contains("[2, 0, 0, 2, 0, 0, 0, 0]"), "{j}");
        assert!(j.contains("[2, 1, 1, 2, 0, 0, 0, 0]"), "{j}");
        assert!(
            j.contains("['datum:bohrung', 'datum:bohrung', 'link (loop 3)']"),
            "{j}"
        );
        assert!(j.find("'lever']").unwrap() < j.find("(loop 3)").unwrap());
    }

    /// The assembly document's STRUCTURE as the documents export stamps it (FUSION.md §14.1):
    /// its insert / joints / check scripts and motion checks, the joint-origin names masked.
    fn assembly_structure(m: &ParamModel) -> String {
        let id = "levers.fusion (assembly) 0123456789abcdef";
        let parts = part_documents(m);
        let mut texts = assembly_scripts(m, id, &parts, 1 << 20).unwrap();
        texts.extend(motion_scripts(m, id, &parts, 1 << 20));
        let t: Vec<&str> = texts.iter().map(String::as_str).collect();
        crate::targets::fusion::sync::structure_masking(
            &t,
            &[id],
            &crate::targets::fusion::sync::site_strings(m, None),
        )
    }

    // Value: protects=a joint changed in datum — its kind (bolted → pivot), axis, limits,
    // twist — is an assembly REBUILD (an update never reruns the JOINTS scripts: the saved
    // assembly would keep the old joint, stamped up to date); a pose, a renamed joint origin
    // stay an update; fails_when=the JOINTS rows (all numbers) are masked or left out of the
    // structure again; why_new=the tables above `run()` were no structure; seam=documents +
    // sync::structure_masking; no_claim=Fusion
    #[test]
    fn a_changed_joint_is_another_assembly_structure() {
        let s0 = assembly_structure(&levers());
        let changed = |f: &dyn Fn(&mut ParamModel)| {
            let mut m = levers();
            f(&mut m);
            assembly_structure(&m)
        };
        // revolute → slider
        assert_ne!(
            s0,
            changed(&|m| m.joints[0].kind = JointKind::Slider { axis: Axis::Z })
        );
        // rigid → revolute (a bolted joint becomes a pivot)
        assert_ne!(
            s0,
            changed(&|m| m.joints[1].kind = JointKind::Revolute { axis: Axis::Z })
        );
        // another axis
        assert_ne!(
            s0,
            changed(&|m| m.loop_joints[0].kind = JointKind::Revolute { axis: Axis::X })
        );
        // other limits (−10° … 30° → −10° … 0°)
        assert_ne!(
            s0,
            changed(&|m| {
                let zero = m.joints[0].angle;
                if let Some(l) = m.joints[0].limits.as_mut() {
                    l.hi = zero;
                }
            })
        );
        // another twist at the pose (the rigid link turned 30°)
        assert_ne!(
            s0,
            changed(&|m| {
                if let Some(l) = m.joints[0].limits {
                    m.joints[1].angle = l.hi;
                }
            })
        );
        // The same joints, the parts elsewhere (a pose: checked by every update) or a joint
        // origin renamed (renamed in place by the part's update): the same structure.
        assert_eq!(
            s0,
            changed(&|m| m.occurrences[0].placement = m.occurrences[1].placement)
        );
        assert_eq!(
            s0,
            changed(&|m| m.joints[0].labels = ["drehachse".into(), "bohrung".into()])
        );
    }

    // Value: protects=a part that reads the checked parameter but has no measurement is still
    // a parameter-check step (updated, saved, reported `followed: null` with why), never left
    // out silently; fails_when=the step is skipped again or claims a check it did not make;
    // why_new=such a part was dropped by a let-else; seam=documents::parameter_check_scripts;
    // no_claim=Fusion
    #[test]
    fn a_part_without_a_measurement_is_updated_and_reported_not_checked() {
        let m = pegs();
        let parts = part_documents(&m);
        assert!(m.components.iter().all(|c| c.expect.is_none()));
        let steps = parameter_check_scripts(&m, &m, &parts, "w", Quantity::mm(30.0)).unwrap();
        let labels: Vec<&str> = steps.iter().map(|(l, _)| l.as_str()).collect();
        // `base` reads w; `peg` does not (and has no measurement either): no step of its own.
        assert_eq!(
            labels,
            [
                "set",
                "part base",
                "assembly",
                "reset",
                "part base back",
                "assembly back"
            ]
        );
        for (_, s) in steps.iter().filter(|(l, _)| l.starts_with("part ")) {
            assert!(s.contains("NOT CHECKED"), "{s}");
            assert!(
                s.contains("followed: null") && s.contains("not_checked:"),
                "{s}"
            );
            assert!(!s.contains("checkPart('base'"), "{s}");
            assert!(s.contains("doc.save("), "{s}");
        }
    }

    // Value: protects=every parameter-check step marks the saved document it changes as datum's
    // work (`datum` / `work` = the version it opened, `sync::WORK_FN`) right after opening it and
    // again after bringing its references up to date — a step that fails leaves datum's own copy, which the
    // next run closes unsaved instead of refusing it (E0929); fails_when=a step changes a
    // document unmarked, or marks it before its references are updated (that may reload it);
    // why_new=fix-check review (a failed check step blocked the rerun); seam=documents::
    // parameter_check_scripts; no_claim=Fusion
    #[test]
    fn every_parameter_check_step_marks_what_it_changes_as_datums_work() {
        let m = pegs();
        let parts = part_documents(&m);
        let steps = parameter_check_scripts(&m, &m, &parts, "w", Quantity::mm(30.0)).unwrap();
        assert!(steps.len() >= 6);
        for (label, s) in &steps {
            assert!(s.contains(super::super::sync::WORK_FN), "{label}: {s}");
            let run = &s[s.find("function run()").expect("run")..];
            let mark = run
                .find("datumWork(doc);")
                .unwrap_or_else(|| panic!("{label}: unmarked\n{run}"));
            for before in ["openDoc(", "updateAllReferences()", "updateRefs("] {
                if let Some(i) = run.find(before) {
                    assert!(i < mark, "{label}: `{before}` after the mark\n{run}");
                    // an update that stops halfway leaves datum's own copy too
                    let first = run.find("datumWork(").expect("mark");
                    assert!(before == "openDoc(" || first < i, "{label}: {run}");
                }
            }
            // someone's unsaved changes stop the step before it closes anything
            let open = &s[s.find("function openDoc(").expect("openDoc")..];
            let (stop, close) = (open.find("!datumLeftover(x)"), open.find("x.close(false)"));
            assert!(stop.is_some() && stop < close, "{label}: {open}");
            for after in ["p.expression = ", "computeAll()", "doc.save("] {
                if let Some(i) = run.find(after) {
                    assert!(i > mark, "{label}: `{after}` before the mark\n{run}");
                }
            }
        }
    }

    #[test]
    fn a_motion_check_moves_its_driving_joints_and_checks_every_pose() {
        let mut m = levers();
        let mut moved = datum_core::assembly::Transform::IDENTITY;
        moved.trans = [0.0, 0.0, 2.0];
        m.motions.push(MotionCheck {
            param: "hub".into(),
            value: Quantity::mm(3.0),
            drives: vec![("lever".into(), 0.25)],
            poses: vec![
                (OccPath(vec![0]), datum_core::assembly::Transform::IDENTITY),
                (OccPath(vec![1]), moved),
            ],
        });
        let parts = part_documents(&m);
        let s = motion_scripts(&m, "x", &parts, 1 << 20);
        assert_eq!(s.len(), 1);
        assert!(
            s[0].contains("const DRIVES: any[][] = [['lever', 0.25]];"),
            "{}",
            s[0]
        );
        // Only the occurrences datum solved there (the link has no pose in this check).
        assert!(
            s[0].contains(
                "[0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0], [1, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 2, 0]"
            ),
            "{}",
            s[0]
        );
        assert!(s[0].contains("datum check: motion"));
        assert!(s[0].contains("set(true);"), "the joints are set back");
    }
}
