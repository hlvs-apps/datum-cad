//! Shared by the STEP product-tree tests: a generator of nested, shared STEP assemblies. Shared
//! by the tests over every example: [`NO_DESIGN`], and [`observe`] for building one in several
//! ways.
#![allow(dead_code)]

pub mod bolts;
pub mod letters;
pub mod observe;
pub mod prefilter;
pub mod splines;
pub mod tessellated;

/// The examples (below `examples/`) that are no design: a library module and its directory. A
/// loop over every example that finds another one without a design has compared nothing there.
pub const NO_DESIGN: [&str; 2] = ["drivetrain", "drivetrain/gears.datum"];

use std::path::{Path, PathBuf};

use datum_core::geom::GeometryBackend;
use datum_occt::OcctBackend;

/// A fresh, process-unique scratch directory (pid + counter).
pub fn scratch(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir =
        std::env::temp_dir().join(format!("datum_step_tree_{stem}_{}_{n}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create scratch dir");
    dir
}

/// The id `#N` of the first entity of type `kind` in the STEP text.
fn entity_id(text: &str, kind: &str) -> usize {
    let at = text
        .find(&format!(" = {kind}("))
        .unwrap_or_else(|| panic!("no {kind} in the leaf STEP"));
    let hash = text[..at].rfind('#').expect("an entity id");
    text[hash + 1..at].parse().expect("a numeric entity id")
}

/// The `#k` references inside the first `kind(...)` entity, in order.
fn entity_refs(text: &str, kind: &str) -> Vec<usize> {
    let head = format!(" = {kind}(");
    let at = text.find(&head).expect("entity") + head.len();
    let end = at + text[at..].find(';').expect("entity end");
    text[at..end]
        .split('#')
        .skip(1)
        .map(|r| {
            r.chars()
                .take_while(char::is_ascii_digit)
                .collect::<String>()
                .parse()
                .expect("a reference")
        })
        .collect()
}

/// Write a STEP file whose product tree is `depth` assembly levels `L1`..`L<depth>` above
/// a 1 mm box product `leaf`, every level instancing the level below `copies` times
/// (`copies^depth` leaf instances); with `shallow`, the top level also holds one leaf
/// instance directly.
pub fn nested_step(dir: &Path, depth: usize, copies: usize, shallow: bool) -> PathBuf {
    let mut b = OcctBackend::new();
    let leaf_path = dir.join("leaf.step");
    let cube = b.box3(1.0, 1.0, 1.0).expect("box");
    b.write_step(cube, &leaf_path).expect("write the leaf STEP");
    let text = std::fs::read_to_string(&leaf_path).expect("read the leaf STEP");
    let data_end = text.rfind("ENDSEC;").expect("the DATA section end");
    let leaf_pd = entity_id(&text, "PRODUCT_DEFINITION");
    let leaf_rep = entity_id(&text, "ADVANCED_BREP_SHAPE_REPRESENTATION");
    let leaf_refs = entity_refs(&text, "ADVANCED_BREP_SHAPE_REPRESENTATION");
    let leaf_origin = leaf_refs[0];
    let context = *leaf_refs.last().expect("the representation context");
    let product_ctx = entity_id(&text, "PRODUCT_CONTEXT");
    let pd_ctx = entity_id(&text, "PRODUCT_DEFINITION_CONTEXT");
    let mut next = text
        .match_indices("\n#")
        .filter_map(|(i, _)| {
            text[i + 2..]
                .split(' ')
                .next()
                .and_then(|n| n.parse::<usize>().ok())
        })
        .max()
        .expect("entity ids")
        + 1;
    let mut id = || {
        next += 1;
        next - 1
    };
    let mut out = String::new();
    let dz = id();
    let dx = id();
    out += &format!("#{dz} = DIRECTION('',(0.,0.,1.));\n#{dx} = DIRECTION('',(1.,0.,0.));\n");
    let (mut child_pd, mut child_rep, mut child_origin) = (leaf_pd, leaf_rep, leaf_origin);
    for level in 1..=depth {
        let name = format!("L{level}");
        let (p, pdf, pd, pds, sr, sdr) = (id(), id(), id(), id(), id(), id());
        out += &format!("#{p} = PRODUCT('{name}','{name}','',(#{product_ctx}));\n");
        out += &format!("#{pdf} = PRODUCT_DEFINITION_FORMATION('','',#{p});\n");
        out += &format!("#{pd} = PRODUCT_DEFINITION('design','',#{pdf},#{pd_ctx});\n");
        out += &format!("#{pds} = PRODUCT_DEFINITION_SHAPE('','',#{pd});\n");
        let origin = id();
        let o_pt = id();
        out += &format!("#{o_pt} = CARTESIAN_POINT('',(0.,0.,0.));\n");
        out += &format!("#{origin} = AXIS2_PLACEMENT_3D('',#{o_pt},#{dz},#{dx});\n");
        // The instances below: (child product definition, child rep, child origin).
        let mut below = vec![(child_pd, child_rep, child_origin); copies];
        if shallow && level == depth {
            below.push((leaf_pd, leaf_rep, leaf_origin));
        }
        let mut items = vec![origin];
        for (i, &(cpd, crep, corigin)) in below.iter().enumerate() {
            let (pt, ax) = (id(), id());
            let x = (i as f64) * 2f64.powi(level as i32 + 1);
            out += &format!("#{pt} = CARTESIAN_POINT('',({x:.1},0.,0.));\n");
            out += &format!("#{ax} = AXIS2_PLACEMENT_3D('',#{pt},#{dz},#{dx});\n");
            items.push(ax);
            let (nauo, ipds, idt, rr, cdsr) = (id(), id(), id(), id(), id());
            out += &format!(
                "#{nauo} = NEXT_ASSEMBLY_USAGE_OCCURRENCE('{level}.{i}','{name}.{i}','',#{pd},\
                 #{cpd},$);\n"
            );
            out += &format!("#{ipds} = PRODUCT_DEFINITION_SHAPE('','',#{nauo});\n");
            out += &format!("#{idt} = ITEM_DEFINED_TRANSFORMATION('','',#{corigin},#{ax});\n");
            out += &format!(
                "#{rr} = ( REPRESENTATION_RELATIONSHIP('','',#{crep},#{sr}) \
                 REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{idt}) \
                 SHAPE_REPRESENTATION_RELATIONSHIP() );\n"
            );
            out += &format!("#{cdsr} = CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{rr},#{ipds});\n");
        }
        let list = items
            .iter()
            .map(|i| format!("#{i}"))
            .collect::<Vec<_>>()
            .join(",");
        out += &format!("#{sr} = SHAPE_REPRESENTATION('',({list}),#{context});\n");
        out += &format!("#{sdr} = SHAPE_DEFINITION_REPRESENTATION(#{pds},#{sr});\n");
        (child_pd, child_rep, child_origin) = (pd, sr, origin);
    }
    let path = dir.join(format!("tree_{depth}_{copies}_{shallow}.step"));
    let mut all = text[..data_end].to_string();
    all += &out;
    all += &text[data_end..];
    std::fs::write(&path, all).expect("write the nested STEP");
    path
}

/// Numbers from -1 to 1 that are the same on every run.
pub struct Numbers(pub u64);

impl Numbers {
    pub fn next(&mut self) -> f64 {
        self.0 = (self.0.wrapping_mul(6364136223846793005)).wrapping_add(1442695040888963407);
        (self.0 >> 33) as f64 / (1u64 << 30) as f64 - 1.0
    }

    pub fn three(&mut self, size: f64) -> [f64; 3] {
        [(); 3].map(|()| self.next() * size)
    }
}

/// The seconds that `work` takes this thread, whatever else the machine does (where that is told).
pub fn seconds<T>(work: impl FnOnce() -> T) -> (f64, T) {
    let on_cpu = || -> Option<f64> {
        let told = std::fs::read_to_string("/proc/thread-self/schedstat").ok()?;
        Some(told.split(' ').next()?.parse::<f64>().ok()? * 1e-9)
    };
    let (start, before) = (std::time::Instant::now(), on_cpu());
    let out = work();
    let took = match (before, on_cpu()) {
        (Some(before), Some(after)) => after - before,
        _ => start.elapsed().as_secs_f64(),
    };
    (took, out)
}

/// A face with four corners, counterclockwise seen from outside.
pub type Quad = [[f64; 3]; 4];

/// The faces of boxes: corner, size, and whether they face inwards.
pub fn quads_of_boxes(boxes: &[([f64; 3], [f64; 3], bool)]) -> Vec<Quad> {
    let mut quads = Vec::new();
    for (at, size, inwards) in boxes {
        let corner = |k: usize| [0, 1, 2].map(|c| at[c] + size[c] * f64::from(k as u8 >> c & 1));
        for mut quad in [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ] {
            if *inwards {
                quad.reverse();
            }
            quads.push(quad.map(corner));
        }
    }
    quads
}

/// Faces as the text of one STL.
pub fn stl_of_quads(quads: &[Quad]) -> String {
    let mut text = String::from("solid s\n");
    for [p, q, r, s] in quads {
        for t in [[p, q, r], [p, r, s]] {
            text += "facet normal 0 0 0\nouter loop\n";
            for [x, y, z] in t {
                text += &format!("vertex {x} {y} {z}\n");
            }
            text += "endloop\nendfacet\n";
        }
    }
    text + "endsolid s\n"
}
