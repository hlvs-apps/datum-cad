//! STL files, read: triangles, each a plane face.
//!
//! The kernel has a reader that passes over what it cannot read. Here a file that ends too early, or holds anything
//! else, is an error: nobody would see that a part of the body is missing.

use std::collections::HashMap;

use occt_brepbuilder::make_shape_on_mesh;
use occt_gp::Pnt;
use occt_parallel::work;
use occt_topo::poly::Triangulation;
use occt_topo::Shape;

use crate::error::{fail, Answer};

type Triangle = [[f64; 3]; 3];

/// The plane faces of an STL file. They share their edges, and are no solid. A triangle that is a line to the kernel's
/// tolerance has no face: a file that holds nothing else is read, and its body has no extent.
pub(crate) fn read(bytes: &[u8]) -> Answer<Shape> {
    crate::error::allow_for_bytes(bytes.len());
    let mesh = joined(&triangles(bytes)?);
    match make_shape_on_mesh(&mesh)? {
        Some(faces) => Ok(faces.into()),
        _ => fail!(whole "STL read failed: the file holds no triangle"),
    }
}

/// The triangles of a binary or a text file.
fn triangles(bytes: &[u8]) -> Answer<Vec<Triangle>> {
    // A binary file may begin like a text, with the word `solid`. Only its length tells for certain.
    let is_binary = block(bytes).is_some_and(|(_, rest)| rest.is_empty())
        || !bytes
            .windows(5)
            .any(|word| word.eq_ignore_ascii_case(b"facet"));
    if is_binary {
        binary(bytes)
    } else {
        text(bytes)
    }
}

/// The records of the first binary block, and what comes behind them. Nothing where the file ends before.
fn block(bytes: &[u8]) -> Option<(&[u8], &[u8])> {
    let (head, rest) = bytes.split_at_checked(84)?;
    let count = u32::from_le_bytes(head[80..].try_into().ok()?);
    rest.split_at_checked(usize::try_from(count).ok()?.checked_mul(50)?)
}

fn binary(mut bytes: &[u8]) -> Answer<Vec<Triangle>> {
    let mut out = Vec::new();
    // Some files are several of them, one behind the other.
    while !bytes.trim_ascii().is_empty() {
        work::tick();
        let Some((records, rest)) = block(bytes) else {
            fail!(whole "STL read failed: the file ends before the last of its triangles");
        };
        for record in records.as_chunks::<50>().0 {
            work::tick();
            // (The first three numbers are the normal, which the corners tell better.)
            let number = |k: usize| {
                let at = 12 + 4 * k;
                f32::from_le_bytes([record[at], record[at + 1], record[at + 2], record[at + 3]])
            };
            let corner = |c: usize| std::array::from_fn(|k| f64::from(number(3 * c + k)));
            out.push(sound([corner(0), corner(1), corner(2)])?);
        }
        bytes = rest;
    }
    Ok(out)
}

/// `solid name`, then for each triangle `facet normal x y z`, `outer loop`, three times `vertex x y z`, `endloop` and
/// `endfacet`, then `endsolid name`: a line for each. There may be several solids.
fn text(bytes: &[u8]) -> Answer<Vec<Triangle>> {
    let mut out = Vec::new();
    let mut corners: Option<Vec<[f64; 3]>> = None;
    let mut ended = false;
    for (number, line) in (1..).zip(bytes.split(|b| *b == b'\n')) {
        work::tick();
        let line = String::from_utf8_lossy(line);
        let mut words = line.split_whitespace();
        let Some(first) = words.next() else {
            continue;
        };
        ended = false;
        match (first.to_ascii_lowercase().as_str(), &mut corners) {
            ("facet", None) => corners = Some(Vec::new()),
            ("outer" | "endloop", Some(_)) => {}
            ("vertex", Some(corners)) => {
                let place: Vec<f64> = words.filter_map(|w| w.parse().ok()).collect();
                let Ok(place) = <[f64; 3]>::try_from(place) else {
                    fail!(whole "STL read failed: line {number} is no corner of a triangle");
                };
                corners.push(place);
            }
            ("endfacet", Some(three)) => {
                let Ok(triangle) = Triangle::try_from(std::mem::take(three)) else {
                    fail!(whole "STL read failed: the facet that ends in line {number} is no triangle");
                };
                out.push(sound(triangle)?);
                corners = None;
            }
            ("solid", None) => {}
            ("endsolid", None) => ended = true,
            // (Whatever the first line says is the name.)
            _ if number == 1 => {}
            _ => fail!(whole "STL read failed: line {number} does not belong there"),
        }
    }
    if !ended {
        fail!(whole "STL read failed: the file ends before its last solid does");
    }
    Ok(out)
}

fn sound(triangle: Triangle) -> Answer<Triangle> {
    if !triangle.iter().flatten().all(|x| x.is_finite()) {
        fail!(whole "STL read failed: a corner of a triangle has a coordinate that is no number");
    }
    Ok(triangle)
}

/// The triangles with one corner for all that lie in one place.
fn joined(triangles: &[Triangle]) -> Triangulation {
    let mut mesh = Triangulation::default();
    // (Asked for one place only.)
    let mut there: HashMap<[u32; 3], usize> = HashMap::new();
    for triangle in triangles {
        work::tick();
        let corners = triangle.map(|p| {
            // (0 and -0 are one place.)
            let place = p.map(|x| (x as f32 + 0.0).to_bits());
            *there.entry(place).or_insert_with(|| {
                mesh.nodes.push(Pnt::new(p[0], p[1], p[2]));
                mesh.nodes.len()
            })
        });
        let [a, b, c] = corners;
        if a != b && b != c && c != a {
            mesh.triangles.push(corners);
        }
    }
    mesh
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The corners and faces of a cube with sides of 2 mm.
    fn cube() -> Vec<Triangle> {
        let corner = |k: usize| [k & 1, (k >> 1) & 1, k >> 2].map(|x| 2.0 * x as f64);
        let sides = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let halves = |[a, b, c, d]: [usize; 4]| [[a, b, c], [a, c, d]];
        let all = sides.into_iter().flat_map(halves);
        all.map(|t| t.map(corner)).collect()
    }

    fn as_text(triangles: &[Triangle]) -> String {
        let vertex = |p: &[f64; 3]| format!("      vertex {:e} {:e} {:e}\n", p[0], p[1], p[2]);
        let facet = |t: &Triangle| {
            let corners: String = t.iter().map(vertex).collect();
            format!("  facet normal 0 0 0\n    outer loop\n{corners}    endloop\n  endfacet\n")
        };
        let facets: String = triangles.iter().map(facet).collect();
        format!("solid facet of a cube\n{facets}endsolid\n")
    }

    fn as_binary(head: &[u8], triangles: &[Triangle]) -> Vec<u8> {
        let mut out = head.to_vec();
        out.resize(80, b' ');
        out.extend((triangles.len() as u32).to_le_bytes());
        for t in triangles {
            work::tick();
            out.extend([0; 12]);
            t.iter()
                .flatten()
                .for_each(|x| out.extend((*x as f32).to_le_bytes()));
            out.extend([0; 2]);
        }
        out
    }

    #[test]
    fn a_text_and_a_binary_file_hold_the_same_triangles() {
        let cube = cube();
        for bytes in [
            as_text(&cube).into_bytes(),
            as_binary(b"solid facet", &cube),
        ] {
            assert_eq!(triangles(&bytes).unwrap(), cube);
        }
        // Two solids in one file.
        for bytes in [as_text(&cube).into_bytes(), as_binary(b"", &cube)] {
            assert_eq!(triangles(&bytes.repeat(2)).unwrap().len(), 24);
        }
        let upper = as_text(&cube).to_uppercase();
        assert_eq!(triangles(upper.as_bytes()).unwrap(), cube);
    }

    #[test]
    fn faces_share_their_corners_and_edges() {
        let mesh = joined(&cube());
        assert_eq!((mesh.nodes.len(), mesh.triangles.len()), (8, 12));
        // 0 and -0 are one place.
        let flat = [[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let up = [[1.0, 0.0, 0.0], [-0.0, 0.0, 0.0], [0.0, 0.0, -1.0]];
        assert_eq!(joined(&[flat, up]).nodes.len(), 4);
    }

    #[test]
    fn a_file_that_is_cut_or_damaged_is_an_error() {
        let cube = cube();
        let text = as_text(&cube);
        for end in (1..text.len() - "endsolid\n".len()).step_by(7) {
            work::tick();
            assert!(triangles(&text.as_bytes()[..end]).is_err(), "cut at {end}");
        }
        let binary = as_binary(b"", &cube);
        for end in 1..binary.len() {
            work::tick();
            assert!(read(&binary[..end]).is_err(), "cut at {end}");
        }
        assert!(triangles(&[binary.clone(), b"more".to_vec()].concat()).is_err());
        let nan = text.replacen("2e0", "nan", 1);
        for wrong in [
            text.replacen("endfacet", "endfact", 1),
            text.replacen("2e0", "2e0x", 1),
            text.replacen("2e0", "", 1),
            text.replacen("facet normal", "facette", 1),
            nan,
        ] {
            assert!(triangles(wrong.as_bytes()).is_err(), "{wrong}");
        }
        for nothing in [&b""[..], b"solid\nendsolid\n", b"solid\n"] {
            assert!(read(nothing).is_err());
        }
    }

    #[test]
    fn a_triangle_that_is_as_flat_as_a_line_is_read_and_has_no_face() {
        let sliver = [[50.0, 0.0, 0.0], [1050.0, 0.0, 0.0], [550.0, 3e-6, 0.0]];
        let body = read(as_text(&[sliver]).as_bytes()).unwrap();
        assert_eq!(body.nb_children(), 0);
    }
}
