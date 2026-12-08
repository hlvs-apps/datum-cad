#![cfg_attr(not(feature = "occt"), allow(dead_code))]
//! The 3MF PRINT FILE of `datum export`: every 3-D printed part of one deliverable in one
//! `<stem>.3mf` ([`datum_core::part_plan::PlannedPrintSet`]), for a slicer to load and
//! arrange on its beds.
//!
//! - **Objects and copies.** Each print file of the export (a distinct print) is ONE 3MF
//!   object, named by the part; its copy count is that many BUILD ITEMS referencing it, so a
//!   slicer loads one object with N instances.
//! - **Print orientation.** The mesh is the part's STL mesh — the same kernel triangulation
//!   at the same `--deflection`, already turned so its `print_up` points `+Z` — moved so it
//!   rests on `z = 0`, centred on the object's origin.
//! - **A valid 3MF mesh.** The kernel meshes every face on its own, so a vertex on a shared
//!   edge appears once per face: vertices that round to the same [`WELD_MM`] grid point
//!   (the kernel repeats a shared node exactly) are WELDED into one and
//!   triangles that collapse are dropped (3MF requires shared vertices). Every edge must
//!   then be used once in each direction (a closed, consistently oriented surface);
//!   [`PrintMesh::defects`] counts the edges that are not.
//! - **Layout.** The copies are laid out in rows on the `z = 0` plane from the origin,
//!   [`GAP_MM`] apart, so nothing overlaps on load; the slicer's arrange packs them for its
//!   bed.
//! - **Determinism.** Coordinates are written as whole multiples of [`WELD_MM`] (exact
//!   decimals), the archive has fixed entry order and timestamps — the file is
//!   byte-deterministic for a given source and deflection.
//! - **Ownership.** A slicer saves its project (supports, modifiers, plates) INTO the 3MF it
//!   opened, so an existing `<stem>.3mf` is replaced only when [`written_by_datum`] says datum
//!   wrote it — its model names `datum` as the `Application`.

use datum_core::geom::TriMesh;
use std::fmt::Write as _;

/// The weld grid (mm): vertices that round to the same multiple of it are one vertex; also
/// the resolution of the written coordinates (each is a whole multiple of it).
pub const WELD_MM: f64 = 1.0e-6;

/// The free space (mm) between two laid-out copies.
pub const GAP_MM: f64 = 5.0;

/// One part's mesh as a 3MF object: welded, resting on `z = 0`, centred on the origin in X
/// and Y, coordinates in units of [`WELD_MM`].
#[derive(Clone, Debug, PartialEq)]
pub struct PrintMesh {
    vertices: Vec<[i64; 3]>,
    triangles: Vec<[u32; 3]>,
    /// The extent (mm) along X, Y, Z.
    size: [f64; 3],
    defects: usize,
}

impl PrintMesh {
    /// Weld `mesh` (per-face triangles, wound counter-clockwise seen from outside) into a
    /// 3MF object mesh. `Err` for an empty mesh, a non-finite coordinate or an index out of
    /// range.
    pub fn new(mesh: &TriMesh) -> Result<PrintMesh, String> {
        if mesh.tris.is_empty() {
            return Err("the mesh has no triangles".into());
        }
        let n = mesh.positions.len();
        if mesh.tris.iter().flatten().any(|&i| i as usize >= n) {
            return Err("a triangle names a vertex that does not exist".into());
        }
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for &i in mesh.tris.iter().flatten() {
            let p = mesh.positions[i as usize];
            if p.iter().any(|c| !c.is_finite()) {
                return Err("the mesh has a non-finite coordinate".into());
            }
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        // Rest on z = 0, centred in X and Y.
        let origin = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, lo[2]];
        let key = |p: &[f64; 3]| -> [i64; 3] {
            std::array::from_fn(|k| ((p[k] - origin[k]) / WELD_MM).round() as i64)
        };
        let keys: Vec<[i64; 3]> = mesh.positions.iter().map(key).collect();
        // Weld: equal keys are one vertex, numbered in the order the input first uses them.
        let mut order: Vec<u32> = (0..n as u32).collect();
        order.sort_by(|&a, &b| keys[a as usize].cmp(&keys[b as usize]).then(a.cmp(&b)));
        let mut first = vec![0u32; n];
        let mut k = 0;
        while k < order.len() {
            let head = order[k];
            while k < order.len() && keys[order[k] as usize] == keys[head as usize] {
                first[order[k] as usize] = head;
                k += 1;
            }
        }
        let mut id = vec![u32::MAX; n];
        let mut vertices: Vec<[i64; 3]> = Vec::new();
        let mut triangles: Vec<[u32; 3]> = Vec::with_capacity(mesh.tris.len());
        for t in &mesh.tris {
            let w = t.map(|i| {
                let f = first[i as usize] as usize;
                if id[f] == u32::MAX {
                    id[f] = vertices.len() as u32;
                    vertices.push(keys[f]);
                }
                id[f]
            });
            if w[0] != w[1] && w[1] != w[2] && w[0] != w[2] {
                triangles.push(w);
            }
        }
        if triangles.is_empty() {
            return Err("every triangle of the mesh is degenerate".into());
        }
        let defects = defects(&triangles);
        Ok(PrintMesh {
            vertices,
            triangles,
            size: std::array::from_fn(|k| hi[k] - lo[k]),
            defects,
        })
    }

    /// How many edges are not used exactly once in each direction — open (a hole in the
    /// surface), non-manifold (more than two triangles) or inconsistently wound. `0` for a
    /// closed, consistently oriented surface (what 3MF requires).
    pub fn defects(&self) -> usize {
        self.defects
    }
}

/// The edges of `triangles` not used exactly once in each direction.
fn defects(triangles: &[[u32; 3]]) -> usize {
    let mut edges: Vec<(u32, u32, bool)> = Vec::with_capacity(3 * triangles.len());
    for t in triangles {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            edges.push((a.min(b), a.max(b), a < b));
        }
    }
    edges.sort_unstable();
    let mut bad = 0;
    let mut k = 0;
    while k < edges.len() {
        let (a, b) = (edges[k].0, edges[k].1);
        let (mut forward, mut backward) = (0usize, 0usize);
        while k < edges.len() && (edges[k].0, edges[k].1) == (a, b) {
            if edges[k].2 {
                forward += 1;
            } else {
                backward += 1;
            }
            k += 1;
        }
        if forward != 1 || backward != 1 {
            bad += 1;
        }
    }
    bad
}

/// One object of a print file: a part's mesh and how many copies to print.
pub struct PrintObject<'a> {
    /// The object's name in the slicer (the print file's stem).
    pub name: &'a str,
    /// Its mesh.
    pub mesh: &'a PrintMesh,
    /// How many copies (build items).
    pub count: usize,
}

/// Where each copy goes: `(object index, x, y)` of its centre on the `z = 0` plane, laid out
/// in rows from the origin (deepest first, [`GAP_MM`] apart) about as wide as deep.
fn layout(objects: &[PrintObject<'_>]) -> Vec<(usize, f64, f64)> {
    let mut copies: Vec<(usize, f64, f64)> = objects
        .iter()
        .enumerate()
        .flat_map(|(i, o)| std::iter::repeat_n((i, o.mesh.size[0], o.mesh.size[1]), o.count))
        .collect();
    let area: f64 = copies
        .iter()
        .map(|(_, w, d)| (w + GAP_MM) * (d + GAP_MM))
        .sum();
    let widest = copies.iter().map(|c| c.1).fold(0.0, f64::max);
    let width = widest.max(area.sqrt());
    // Deepest first (stable: equal depths keep the plan order) — each row as deep as its
    // first copy.
    copies.sort_by(|a, b| b.2.total_cmp(&a.2));
    let (mut x, mut y, mut row) = (0.0, 0.0, 0.0f64);
    let mut out = Vec::with_capacity(copies.len());
    for (i, w, d) in copies {
        if x > 0.0 && x + w > width {
            x = 0.0;
            y += row + GAP_MM;
            row = 0.0;
        }
        out.push((i, x + w / 2.0, y + d / 2.0));
        x += w + GAP_MM;
        row = row.max(d);
    }
    out
}

/// A length in units of [`WELD_MM`] as an exact decimal (mm): `-1500000` → `-1.5`.
fn micro(v: i64) -> String {
    let sign = if v < 0 { "-" } else { "" };
    let a = v.unsigned_abs();
    let (whole, frac) = (a / 1_000_000, a % 1_000_000);
    if frac == 0 {
        format!("{sign}{whole}")
    } else {
        let f = format!("{frac:06}");
        format!("{sign}{whole}.{}", f.trim_end_matches('0'))
    }
}

/// A length in mm rounded to [`WELD_MM`], as [`micro`] writes it.
fn mm(v: f64) -> String {
    micro((v / WELD_MM).round() as i64)
}

/// `s` with the five XML special characters escaped (attribute and text safe).
fn xml_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            c if (c as u32) < 0x20 && !matches!(c, '\t' | '\n' | '\r') => out.push(' '),
            c => out.push(c),
        }
    }
    out
}

/// The 3MF model part (`3D/3dmodel.model`): the objects and one build item per copy.
fn model_xml(title: &str, objects: &[PrintObject<'_>]) -> String {
    let mut x = String::new();
    x.push_str(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<model unit=\"millimeter\" \
         xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n",
    );
    // The Application line first: [`written_by_datum`] reads only the model's start.
    let _ = writeln!(x, " {APPLICATION}");
    let _ = writeln!(
        x,
        " <metadata name=\"Title\">{}</metadata>",
        xml_escape(title)
    );
    x.push_str(" <resources>\n");
    for (i, o) in objects.iter().enumerate() {
        let _ = writeln!(
            x,
            "  <object id=\"{}\" type=\"model\" name=\"{}\">\n   <mesh>\n    <vertices>",
            i + 1,
            xml_escape(o.name)
        );
        for v in &o.mesh.vertices {
            let _ = writeln!(
                x,
                "     <vertex x=\"{}\" y=\"{}\" z=\"{}\"/>",
                micro(v[0]),
                micro(v[1]),
                micro(v[2])
            );
        }
        x.push_str("    </vertices>\n    <triangles>\n");
        for t in &o.mesh.triangles {
            let _ = writeln!(
                x,
                "     <triangle v1=\"{}\" v2=\"{}\" v3=\"{}\"/>",
                t[0], t[1], t[2]
            );
        }
        x.push_str("    </triangles>\n   </mesh>\n  </object>\n");
    }
    x.push_str(" </resources>\n <build>\n");
    for (i, cx, cy) in layout(objects) {
        let _ = writeln!(
            x,
            "  <item objectid=\"{}\" transform=\"1 0 0 0 1 0 0 0 1 {} {} 0\"/>",
            i + 1,
            mm(cx),
            mm(cy)
        );
    }
    x.push_str(" </build>\n</model>\n");
    x
}

/// The model's `Application` metadata element: how [`written_by_datum`] recognizes a 3MF
/// datum wrote (a slicer that saves its project into the file writes its own).
const APPLICATION: &str = "<metadata name=\"Application\">datum</metadata>";

/// The model part's ZIP entry name.
const MODEL_ENTRY: &str = "3D/3dmodel.model";

const CONTENT_TYPES: &str = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Types \
xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">\n <Default \
Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>\n \
<Default Extension=\"model\" \
ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/>\n</Types>\n";

const RELS: &str = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Relationships \
xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n <Relationship \
Target=\"/3D/3dmodel.model\" Id=\"rel0\" \
Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>\n</Relationships>\n";

/// The bytes of a 3MF package titled `title` holding `objects` (see the module docs). `Err`
/// when the package would need ZIP64 (an entry or the archive over 4 GiB).
pub fn package(title: &str, objects: &[PrintObject<'_>]) -> Result<Vec<u8>, String> {
    let model = model_xml(title, objects);
    zip(&[
        ("[Content_Types].xml", CONTENT_TYPES.as_bytes()),
        ("_rels/.rels", RELS.as_bytes()),
        (MODEL_ENTRY, model.as_bytes()),
    ])
}

/// A ZIP archive of `entries` (name, contents), each DEFLATE-compressed, in the given order,
/// every timestamp 1980-01-01 00:00 — deterministic bytes. `Err` past the 4 GiB limits of a
/// plain (non-ZIP64) archive.
fn zip(entries: &[(&str, &[u8])]) -> Result<Vec<u8>, String> {
    use std::io::Write as _;
    const DOS_DATE: u16 = (1 << 5) | 1; // 1980-01-01
    let too_big = || "the 3MF would exceed 4 GiB (ZIP64 is not written)".to_string();
    // 0xFFFF_FFFF itself means "see the ZIP64 record" to a reader, so it is too big as well.
    let u32_of = |n: usize| {
        u32::try_from(n)
            .ok()
            .filter(|&v| v != u32::MAX)
            .ok_or_else(too_big)
    };
    let mut out: Vec<u8> = Vec::new();
    let mut central: Vec<u8> = Vec::new();
    for (name, data) in entries {
        let mut enc =
            flate2::write::DeflateEncoder::new(Vec::new(), flate2::Compression::default());
        let packed = enc
            .write_all(data)
            .and_then(|()| enc.finish())
            .map_err(|e| format!("could not compress `{name}`: {e}"))?;
        let mut crc = flate2::Crc::new();
        crc.update(data);
        let offset = u32_of(out.len())?;
        let (csize, usize_) = (u32_of(packed.len())?, u32_of(data.len())?);
        let name_len = u16::try_from(name.len()).map_err(|_| "entry name too long".to_string())?;
        // The fields both headers share: version needed 2.0, no flags, DEFLATE, time, date,
        // CRC-32, sizes, name length.
        let mut common: Vec<u8> = Vec::with_capacity(26);
        for v in [20u16, 0, 8, 0, DOS_DATE] {
            common.extend_from_slice(&v.to_le_bytes());
        }
        for v in [crc.sum(), csize, usize_] {
            common.extend_from_slice(&v.to_le_bytes());
        }
        common.extend_from_slice(&name_len.to_le_bytes());
        // Local file header.
        out.extend_from_slice(&0x0403_4b50u32.to_le_bytes());
        out.extend_from_slice(&common);
        out.extend_from_slice(&0u16.to_le_bytes()); // extra field length
        out.extend_from_slice(name.as_bytes());
        out.extend_from_slice(&packed);
        // Central directory entry: made by 2.0 (MS-DOS), no extra / comment, disk 0, no
        // attributes, the local header's offset.
        central.extend_from_slice(&0x0201_4b50u32.to_le_bytes());
        central.extend_from_slice(&20u16.to_le_bytes());
        central.extend_from_slice(&common);
        for v in [0u16, 0, 0, 0] {
            central.extend_from_slice(&v.to_le_bytes());
        }
        central.extend_from_slice(&0u32.to_le_bytes());
        central.extend_from_slice(&offset.to_le_bytes());
        central.extend_from_slice(name.as_bytes());
    }
    let cd_offset = u32_of(out.len())?;
    let cd_size = u32_of(central.len())?;
    let count = u16::try_from(entries.len()).map_err(|_| too_big())?;
    out.extend_from_slice(&central);
    out.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
    for v in [0u16, 0, count, count] {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // comment length
    Ok(out)
}

/// Whether `bytes` is a 3MF datum wrote: a ZIP of exactly datum's three parts (content types,
/// relationships, model — a slicer project adds its own: settings, plates, thumbnails) whose
/// model (stored or DEFLATE) names `datum` as its `Application` before its resources.
/// Anything else — a slicer's project saved into the file, another program's 3MF, not a ZIP
/// at all — is not, and the export does not replace it. Reads only through the central
/// directory, at most the model's first 64 KiB, never panics on a malformed archive.
pub fn written_by_datum(bytes: &[u8]) -> bool {
    use std::io::Read as _;
    let u16_at = |o: usize| -> Option<usize> {
        Some(u16::from_le_bytes(bytes.get(o..o + 2)?.try_into().ok()?) as usize)
    };
    let u32_at = |o: usize| -> Option<usize> {
        Some(u32::from_le_bytes(bytes.get(o..o + 4)?.try_into().ok()?) as usize)
    };
    let model = || -> Option<Vec<u8>> {
        // The end of central directory record: the last signature within the 64 KiB comment
        // limit of the end.
        let lowest = bytes.len().saturating_sub(22 + 0xFFFF);
        let end = (lowest..=bytes.len().checked_sub(22)?)
            .rev()
            .find(|&o| u32_at(o) == Some(0x0605_4b50))?;
        let (count, mut cd) = (u16_at(end + 10)?, u32_at(end + 16)?);
        // Exactly datum's parts, in any order.
        if count != 3 {
            return None;
        }
        let mut names: Vec<&[u8]> = Vec::with_capacity(3);
        let mut model = None;
        for _ in 0..count {
            if u32_at(cd)? != 0x0201_4b50 {
                return None;
            }
            let (method, csize) = (u16_at(cd + 10)?, u32_at(cd + 20)?);
            let (name_len, extra_len, comment_len) =
                (u16_at(cd + 28)?, u16_at(cd + 30)?, u16_at(cd + 32)?);
            let local = u32_at(cd + 42)?;
            let name = bytes.get(cd + 46..cd + 46 + name_len)?;
            names.push(name);
            if name == MODEL_ENTRY.as_bytes() {
                if u32_at(local)? != 0x0403_4b50 {
                    return None;
                }
                let data = local + 30 + u16_at(local + 26)? + u16_at(local + 28)?;
                let packed = bytes.get(data..data.checked_add(csize)?)?;
                let mut head = Vec::new();
                match method {
                    0 => head.extend_from_slice(&packed[..packed.len().min(1 << 16)]),
                    8 => {
                        flate2::read::DeflateDecoder::new(packed)
                            .take(1 << 16)
                            .read_to_end(&mut head)
                            .ok()?;
                    }
                    _ => return None,
                }
                model = Some(head);
            }
            cd += 46 + name_len + extra_len + comment_len;
        }
        names.sort_unstable();
        let ours: [&[u8]; 3] = [
            MODEL_ENTRY.as_bytes(),
            b"[Content_Types].xml",
            b"_rels/.rels",
        ];
        if names != ours {
            return None;
        }
        model
    };
    model().is_some_and(|head| {
        String::from_utf8_lossy(&head)
            .lines()
            .take_while(|l| !l.contains("<resources"))
            .any(|l| l.trim() == APPLICATION)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An axis-aligned box from `lo` to `hi` the way the kernel meshes it: six faces, each
    /// with its OWN four vertices (shared edges duplicated), wound outward.
    fn box_mesh(lo: [f64; 3], hi: [f64; 3]) -> TriMesh {
        let c = |i: usize| -> [f64; 3] {
            [
                if i & 1 == 0 { lo[0] } else { hi[0] },
                if i & 2 == 0 { lo[1] } else { hi[1] },
                if i & 4 == 0 { lo[2] } else { hi[2] },
            ]
        };
        // Each face's corners, counter-clockwise seen from outside.
        let faces = [
            [0, 2, 3, 1], // -z
            [4, 5, 7, 6], // +z
            [0, 1, 5, 4], // -y
            [2, 6, 7, 3], // +y
            [0, 4, 6, 2], // -x
            [1, 3, 7, 5], // +x
        ];
        let mut m = TriMesh::default();
        for f in faces {
            let base = m.positions.len() as u32;
            m.positions.extend(f.iter().map(|&i| c(i)));
            m.tris.push([base, base + 1, base + 2]);
            m.tris.push([base, base + 2, base + 3]);
        }
        m
    }

    /// The entries of a ZIP archive written by [`zip`]: (name, inflated contents), read
    /// through the central directory, every CRC checked.
    fn unzip(bytes: &[u8]) -> Vec<(String, Vec<u8>)> {
        use std::io::Read as _;
        let u16_at = |o: usize| u16::from_le_bytes([bytes[o], bytes[o + 1]]) as usize;
        let u32_at = |o: usize| u32::from_le_bytes(bytes[o..o + 4].try_into().unwrap()) as usize;
        let end = bytes.len() - 22;
        assert_eq!(u32_at(end), 0x0605_4b50, "end of central directory");
        let (count, mut cd) = (u16_at(end + 10), u32_at(end + 16));
        let mut out = Vec::new();
        for _ in 0..count {
            assert_eq!(u32_at(cd), 0x0201_4b50, "central directory entry");
            let (crc, csize, size) = (u32_at(cd + 16), u32_at(cd + 20), u32_at(cd + 24));
            let name_len = u16_at(cd + 28);
            let local = u32_at(cd + 42);
            let name = String::from_utf8(bytes[cd + 46..cd + 46 + name_len].to_vec()).unwrap();
            assert_eq!(u32_at(local), 0x0403_4b50, "local header of {name}");
            let data = local + 30 + u16_at(local + 26) + u16_at(local + 28);
            let mut inflated = Vec::new();
            flate2::read::DeflateDecoder::new(&bytes[data..data + csize])
                .read_to_end(&mut inflated)
                .unwrap();
            assert_eq!(inflated.len(), size, "{name}");
            let mut c = flate2::Crc::new();
            c.update(&inflated);
            assert_eq!(c.sum() as usize, crc, "{name}");
            out.push((name, inflated));
            cd += 46 + name_len;
        }
        out
    }

    // Value: protects=a 3MF object is ONE closed surface with shared vertices — the per-face
    // kernel mesh welded, resting on z = 0 and centred; fails_when=vertices stay per face (a
    // slicer sees 6 loose faces / open edges), the weld drops a triangle, or the mesh keeps the
    // modeling position; why_new=the 3MF writer is new; seam=PrintMesh::new.
    #[test]
    fn a_per_face_box_mesh_is_welded_into_one_closed_surface_resting_on_the_bed() {
        let m = PrintMesh::new(&box_mesh([10.0, 20.0, 5.0], [14.0, 23.0, 7.5])).unwrap();
        assert_eq!(m.vertices.len(), 8, "24 per-face corners are 8 vertices");
        assert_eq!(m.triangles.len(), 12);
        assert_eq!(m.defects(), 0);
        assert_eq!(m.size, [4.0, 3.0, 2.5]);
        let micro = |v: f64| (v / WELD_MM).round() as i64;
        let lo: [i64; 3] = std::array::from_fn(|k| m.vertices.iter().map(|v| v[k]).min().unwrap());
        let hi: [i64; 3] = std::array::from_fn(|k| m.vertices.iter().map(|v| v[k]).max().unwrap());
        assert_eq!(lo, [micro(-2.0), micro(-1.5), 0]);
        assert_eq!(hi, [micro(2.0), micro(1.5), micro(2.5)]);
    }

    // Value: protects=a surface that is not closed is COUNTED, never passed off as valid;
    // fails_when=an open box (lid missing) reports 0 defects; why_new=new; seam=defects.
    #[test]
    fn an_open_surface_has_defects() {
        let mut open = box_mesh([0.0; 3], [1.0; 3]);
        open.tris.truncate(10); // drop the +x face
        assert_eq!(PrintMesh::new(&open).unwrap().defects(), 4);
        let mut flipped = box_mesh([0.0; 3], [1.0; 3]);
        flipped.tris[0].swap(1, 2); // one triangle wound inward
        assert!(PrintMesh::new(&flipped).unwrap().defects() > 0);
    }

    // Value: protects=degenerate input is a clean Err, never a panic or an empty object;
    // fails_when=an out-of-range index or NaN reaches the writer; why_new=new.
    #[test]
    fn a_malformed_mesh_is_refused() {
        assert!(PrintMesh::new(&TriMesh::default()).is_err());
        let mut bad = box_mesh([0.0; 3], [1.0; 3]);
        bad.tris[0][0] = 999;
        assert!(PrintMesh::new(&bad).is_err());
        let mut nan = box_mesh([0.0; 3], [1.0; 3]);
        nan.positions[0][2] = f64::NAN;
        assert!(PrintMesh::new(&nan).is_err());
    }

    #[test]
    fn lengths_are_written_as_exact_decimals() {
        assert_eq!(micro(0), "0");
        assert_eq!(micro(-1_500_000), "-1.5");
        assert_eq!(micro(12_000_001), "12.000001");
        assert_eq!(micro(-7), "-0.000007");
        assert_eq!(mm(2.5), "2.5");
        assert_eq!(xml_escape("a<b>&\"c'"), "a&lt;b&gt;&amp;&quot;c&apos;");
    }

    // Value: protects=every copy of every print is placed and none overlaps another on load;
    // fails_when=a copy is dropped, two copies share space, or the order is not deterministic;
    // why_new=new; seam=layout.
    #[test]
    fn every_copy_is_laid_out_apart_from_every_other() {
        let big = PrintMesh::new(&box_mesh([0.0; 3], [60.0, 40.0, 10.0])).unwrap();
        let small = PrintMesh::new(&box_mesh([0.0; 3], [8.0, 8.0, 30.0])).unwrap();
        let objects = [
            PrintObject {
                name: "small",
                mesh: &small,
                count: 7,
            },
            PrintObject {
                name: "big",
                mesh: &big,
                count: 2,
            },
        ];
        let placed = layout(&objects);
        assert_eq!(placed.len(), 9);
        assert_eq!(placed.iter().filter(|p| p.0 == 0).count(), 7);
        let rect = |&(i, x, y): &(usize, f64, f64)| {
            let s = [&small, &big][i].size;
            [
                x - s[0] / 2.0,
                y - s[1] / 2.0,
                x + s[0] / 2.0,
                y + s[1] / 2.0,
            ]
        };
        for (a, pa) in placed.iter().enumerate() {
            let ra = rect(pa);
            assert!(ra[0] >= -1e-9 && ra[1] >= -1e-9, "starts at the origin");
            for pb in &placed[a + 1..] {
                let rb = rect(pb);
                let apart = ra[2] + GAP_MM <= rb[0] + 1e-9
                    || rb[2] + GAP_MM <= ra[0] + 1e-9
                    || ra[3] + GAP_MM <= rb[1] + 1e-9
                    || rb[3] + GAP_MM <= ra[1] + 1e-9;
                assert!(apart, "copies overlap: {ra:?} {rb:?}");
            }
        }
        assert_eq!(placed, layout(&objects), "deterministic");
    }

    // Value: protects=the package is a readable OPC/3MF archive — content types, the root
    // relationship, the model with one object per print and one build item per copy — and its
    // bytes are deterministic; fails_when=a ZIP header / CRC is wrong (slicers refuse the
    // file), an entry is missing, or copies are not items of one object; why_new=new;
    // seam=package / zip.
    #[test]
    fn the_package_holds_each_print_once_with_an_item_per_copy() {
        let pin = PrintMesh::new(&box_mesh([0.0; 3], [4.0, 4.0, 20.0])).unwrap();
        let plate = PrintMesh::new(&box_mesh([0.0; 3], [50.0, 30.0, 3.0])).unwrap();
        let objects = [
            PrintObject {
                name: "pin & <plate>",
                mesh: &pin,
                count: 3,
            },
            PrintObject {
                name: "plate",
                mesh: &plate,
                count: 1,
            },
        ];
        let bytes = package("rig", &objects).unwrap();
        assert_eq!(bytes, package("rig", &objects).unwrap(), "deterministic");
        let entries = unzip(&bytes);
        let names: Vec<&str> = entries.iter().map(|(n, _)| n.as_str()).collect();
        assert_eq!(
            names,
            ["[Content_Types].xml", "_rels/.rels", "3D/3dmodel.model"]
        );
        let text = |k: usize| String::from_utf8(entries[k].1.clone()).unwrap();
        assert!(text(0).contains("Extension=\"model\""));
        assert!(text(1).contains("Target=\"/3D/3dmodel.model\""));
        let model = text(2);
        assert!(model.contains("unit=\"millimeter\""));
        assert!(model.contains("<metadata name=\"Title\">rig</metadata>"));
        assert!(model.contains("name=\"pin &amp; &lt;plate&gt;\""));
        assert_eq!(model.matches("<object ").count(), 2);
        assert_eq!(model.matches("<vertex ").count(), 16);
        assert_eq!(model.matches("<triangle ").count(), 24);
        assert_eq!(model.matches("<item objectid=\"1\"").count(), 3);
        assert_eq!(model.matches("<item objectid=\"2\"").count(), 1);
    }

    // Value: protects=an existing 3MF is recognized as datum's only by its own Application
    // metadata, so a slicer project saved into the file is never mistaken for it;
    // fails_when=any ZIP / any 3MF counts as datum's (a project is overwritten), datum's own
    // file is not recognized (every re-export refused), or a malformed archive panics;
    // why_new=the export's 3MF ownership check is new; seam=written_by_datum.
    #[test]
    fn only_a_3mf_datum_wrote_counts_as_datums() {
        let pin = PrintMesh::new(&box_mesh([0.0; 3], [4.0, 4.0, 20.0])).unwrap();
        let objects = [PrintObject {
            name: "pin",
            mesh: &pin,
            count: 1,
        }];
        let ours = package("rig", &objects).unwrap();
        assert!(written_by_datum(&ours));
        // The same package re-saved by a slicer: its model names the slicer.
        let theirs = model_xml("rig", &objects).replace(
            APPLICATION,
            "<metadata name=\"Application\">BambuStudio-02.01</metadata>",
        );
        let project = zip(&[
            ("[Content_Types].xml", CONTENT_TYPES.as_bytes()),
            ("_rels/.rels", RELS.as_bytes()),
            (MODEL_ENTRY, theirs.as_bytes()),
        ])
        .unwrap();
        assert!(!written_by_datum(&project));
        // A tool that keeps datum's Application line but adds its own parts (settings, plates)
        // made it a project: not datum's either.
        let kept = model_xml("rig", &objects);
        let kept = zip(&[
            ("[Content_Types].xml", CONTENT_TYPES.as_bytes()),
            ("_rels/.rels", RELS.as_bytes()),
            (MODEL_ENTRY, kept.as_bytes()),
            ("Metadata/project_settings.config", b"{}".as_slice()),
        ])
        .unwrap();
        assert!(!written_by_datum(&kept));
        // A title longer than the 64 KiB the check reads does not hide datum's own line.
        let long = "x".repeat(70_000);
        assert!(written_by_datum(&package(&long, &objects).unwrap()));
        // Without its Application line it is not datum's, even with the marker's text (escaped)
        // in its title.
        let bare = model_xml(APPLICATION, &objects).replace(&format!(" {APPLICATION}\n"), "");
        let bare = zip(&[
            ("[Content_Types].xml", CONTENT_TYPES.as_bytes()),
            ("_rels/.rels", RELS.as_bytes()),
            (MODEL_ENTRY, bare.as_bytes()),
        ])
        .unwrap();
        assert!(!written_by_datum(&bare));
        // Not a ZIP, truncated, empty: not datum's, and no panic.
        assert!(!written_by_datum(b"solid stl"));
        assert!(!written_by_datum(&ours[..ours.len() / 2]));
        assert!(!written_by_datum(&ours[ours.len() - 30..]));
        assert!(!written_by_datum(&[]));
    }
}
