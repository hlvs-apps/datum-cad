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
//! [`FOLDER_MARK`] where the runner (`datum fusion-push`) puts the folder's id. A model whose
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
            let Some(packed) = desc.and_then(|d| super::brep::packed_data(d, "library").ok()) else {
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

/// A length (mm) as short as it stays exact to 1e-9.
fn num(v: f64) -> String {
    let r = (v * 1e9).round() / 1e9;
    let r = if r == 0.0 { 0.0 } else { r };
    format!("{r}")
}

/// The assembly scripts (in run order): every leaf occurrence of `model` placed as a
/// referenced component of its part's saved document (`parts`: component → document name)
/// at its solved pose (the model's default point), grounded — at most about `max_bytes` per
/// script. `identity` is the export's identity (every script checks the document is it).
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
    // One row per leaf occurrence: [document index, 9 rotation entries, 3 translations (mm)].
    // With it, datum's pose for the check, computed apart from the matrix (so a wrong matrix
    // is caught): the origin and the images of the part's own Fusion x and y axes (datum's x
    // and z) in Fusion's world, `[o, x, y]` (mm / unit, 9 numbers).
    let mut rows: Vec<(String, String, String)> = Vec::new();
    for (path, name, occ) in &walked {
        let Some(&doc) = doc_of.get(&occ.component.0) else {
            continue;
        };
        let pose = eval
            .poses
            .iter()
            .find(|p| p.path == *path)
            .ok_or_else(|| EmitError::Options(format!("no pose for `{name}`")))?;
        // The pose in Fusion's frame (datum Z-up turned Y-up, `writer::up`): U · [r | t] · Uᵀ.
        let r = super::writer::up_rot(pose.pose.rot);
        let t = super::writer::up(pose.pose.trans);
        // Rotation entries in full precision: Fusion refuses (`invalid argument transform`)
        // a matrix that is not orthonormal to its tolerance, as a rounded 45° turn is not.
        // Round-off below 1e-15 (a 90° turn's cos) is an exact 0.
        let nums: Vec<String> = r
            .iter()
            .flatten()
            .map(|&v| if v.abs() < 1e-15 { "0".to_string() } else { format!("{v}") })
            .chain(t.iter().map(|&v| num(v)))
            .collect();
        let rot = &pose.pose.rot;
        let col = |c: usize| super::writer::up([rot[0][c], rot[1][c], rot[2][c]]);
        let expect: Vec<String> = super::writer::up(pose.pose.trans)
            .into_iter()
            .chain(col(0))
            .chain(col(2))
            .map(num)
            .collect();
        rows.push((
            format!("[{doc}, {}]", nums.join(", ")),
            super::writer::js(name),
            format!("[{}]", expect.join(", ")),
        ));
    }
    let names: Vec<String> = parts.iter().map(|(_, n)| super::writer::js(n)).collect();
    // Each part's tight box in its own frame, in Fusion's frame (`[]`: not measured): where
    // its occurrences' bodies must lie in their pose frames.
    let boxes: Vec<String> = parts
        .iter()
        .map(|(c, _)| match model.components.get(c.0).and_then(|c| c.expect.as_ref()) {
            Some(e) => {
                let (lo, hi) = (e.min, e.max);
                let b = [lo[0], lo[2], -hi[1], hi[0], hi[2], -lo[1]];
                let v: Vec<String> = b.iter().map(|&v| num(v)).collect();
                format!("[{}]", v.join(", "))
            }
            None => "[]".to_string(),
        })
        .collect();
    let head = |k: usize, n: usize| -> String {
        let mut s = String::from(
            "// Generated by datum-param (Fusion 360 target, DOCUMENTS). Do not edit: re-export \
             instead.\n",
        );
        s.push_str(&format!(
            "// Assembly script {} of {n}: inserts the saved part documents (folder set by the \
             runner) as referenced components at datum's solved poses, grounded.\n",
            k + 1
        ));
        s
    };
    let body = |k: usize, rows: &[(String, String, String)]| -> String {
        let data: Vec<&str> = rows.iter().map(|(r, _, _)| r.as_str()).collect();
        let labels: Vec<&str> = rows.iter().map(|(_, l, _)| l.as_str()).collect();
        let poses: Vec<&str> = rows.iter().map(|(_, _, p)| p.as_str()).collect();
        let open = if k == 0 {
            format!(
                "  app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);\n  const \
                 d = app.activeProduct as Design;\n  d.designType = \
                 adsk.fusion.DesignTypes.ParametricDesignType;\n  d.attributes.add('datum', \
                 'export', {id});\n",
                id = super::writer::js(identity)
            )
        } else {
            format!(
                "  const d = app.activeProduct as Design;\n  const a = \
                 d.attributes.itemByName('datum', 'export');\n  if (!a || a.value !== {id}) \
                 throw new Error('the active document is not this export: run its scripts in \
                 order, in one session');\n",
                id = super::writer::js(identity)
            )
        };
        format!(
            "type Design = import('@adsk/fusion').adsk.fusion.Design;\n\
             const DOCS: string[] = [{docs}];\n\
             const BOXES: number[][] = [{boxes}];\n\
             const ROWS: number[][] = [{data}];\n\
             const LABELS: string[] = [{labels}];\n\
             const POSES: number[][] = [{poses}];\n\
             function run() {{\n  const app = adsk.core.Application.get();\n{open}\
             \x20 const folder = app.data.findFolderById('{FOLDER_MARK}');\n\
             \x20 if (!folder) throw new Error('no target folder');\n\
             \x20 const files: any = Object.create(null);\n\
             \x20 for (let i = 0; i < folder.dataFiles.count; i++) {{ const f = \
             folder.dataFiles.item(i); files[f.name] = f; }}\n\
             \x20 const root = d.rootComponent;\n\
             \x20 const occs: any[] = [];\n\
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
             \x20   o.isGrounded = true;\n\
             \x20   occs.push(o);\n\
             \x20 }}\n\
             \x20 d.computeAll();\n\
             \x20 // datum check (FUSION.md §12): every occurrence's bodies, boxed along its pose's own \
             axes, must fill its part's box (datum's build) moved by datum's solved pose, to 1e-4 mm.\n\
             \x20 const mm = app.measureManager, bad: string[] = [];\n\
             \x20 for (let i = 0; i < ROWS.length; i++) {{\n\
             \x20   const r = ROWS[i], e = BOXES[r[0]];\n\
             \x20   if (!e.length) continue;\n\
             \x20   const p = POSES[i], ax = [p.slice(3, 6), p.slice(6, 9), [p[4] * p[8] - p[5] * p[7], p[5] * \
             p[6] - p[3] * p[8], p[3] * p[7] - p[4] * p[6]]];\n\
             \x20   const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];\n\
             \x20   const bs = occs[i].bRepBodies;\n\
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
             \x20 if (bad.length) throw new Error('datum check: assembly script {k1}: ' + bad.length + ' \
             occurrence(s) are not where datum places them: ' + bad.join('; '));\n\
             \x20 adsk.result = JSON.stringify({{ ok: true, script: {k1}, inserted: ROWS.length, \
             checked: ROWS.filter((r) => BOXES[r[0]].length > 0).length, occurrences: \
             root.occurrences.count }});\n}}\n\nrun();\n",
            docs = names.join(", "),
            boxes = boxes.join(", "),
            data = data.join(", "),
            labels = labels.join(", "),
            poses = poses.join(", "),
            k1 = k + 1,
        )
    };
    // Pack the rows greedily (the header names the count, so render twice).
    let mut chunks: Vec<(usize, usize)> = Vec::new();
    let mut from = 0;
    while from < rows.len() || chunks.is_empty() {
        let k = chunks.len();
        let mut to = from;
        while to < rows.len() {
            let trial = head(k, 99) + &body(k, &rows[from..to + 1]);
            if trial.len() > max_bytes && to > from {
                break;
            }
            to += 1;
        }
        chunks.push((from, to));
        from = to;
        if from >= rows.len() {
            break;
        }
    }
    let n = chunks.len();
    Ok(chunks
        .iter()
        .enumerate()
        .map(|(k, &(f, t))| head(k, n) + &body(k, &rows[f..t]))
        .collect())
}

#[cfg(test)]
mod tests {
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
        assert_eq!(s.len(), 1);
        let s = &s[0];
        assert!(s.contains("const DOCS: string[] = ['base', 'peg'];"), "{s}");
        // base at the origin, the nested peg at datum (5, 5, 2), the other at (15, 5, 2) —
        // in Fusion's Y-up frame (x, z, −y).
        assert!(s.contains("[0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0]"), "{s}");
        assert!(s.contains("[1, 1, 0, 0, 0, 1, 0, 0, 0, 1, 5, 2, -5]"), "{s}");
        assert!(s.contains("[1, 1, 0, 0, 0, 1, 0, 0, 0, 1, 15, 2, -5]"), "{s}");
        assert!(s.contains("datum check: assembly"), "{s}");
        assert!(s.contains(FOLDER_MARK));
        assert!(s.contains("'asm/p1'"), "members are labelled by their path");
    }

    #[test]
    fn many_inserts_split_into_several_scripts() {
        let m = pegs();
        let parts = part_documents(&m);
        let one = assembly_scripts(&m, "x", &parts, 1 << 20).unwrap()[0].len();
        let s = assembly_scripts(&m, "x", &parts, one - 60).unwrap();
        assert!(s.len() >= 2, "{}", s.len());
        assert!(s[0].contains("app.documents.add("));
        assert!(s[1..].iter().all(|x| x.contains("is not this export")));
    }
}
