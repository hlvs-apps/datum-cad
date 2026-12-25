//! STEP files whose references run in a circle: each ends with an error. Nothing walks round for ever, and no walk goes
//! as deep as the stack.

#![cfg(feature = "kernel")]

use std::collections::BTreeMap;

use datum_kernel::{new_ctx, Digests, OcctCtx, UniquePtr};

fn ctx() -> UniquePtr<OcctCtx> {
    new_ctx(Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    })
}

/// The statements of a file by their number.
struct File {
    head: String,
    statements: BTreeMap<usize, String>,
    next: usize,
}

impl File {
    fn read(path: &std::path::Path) -> File {
        let text = std::fs::read_to_string(path).unwrap();
        let (head, data) = text.split_once("\nDATA;\n").unwrap();
        let data = &data[..data.find("ENDSEC;").unwrap()];
        let statements: BTreeMap<usize, String> = data
            .split(";\n")
            .filter_map(|s| {
                let (n, what) = s.trim().strip_prefix('#')?.split_once('=')?;
                Some((n.trim().parse().ok()?, what.split_whitespace().collect()))
            })
            .collect();
        let next = statements.keys().max().unwrap() + 1;
        File {
            head: head.to_string(),
            statements,
            next,
        }
    }

    fn all(&self, entity: &str) -> Vec<usize> {
        let start = format!("{entity}(");
        let is = |(_, s): &(&usize, &String)| {
            s.starts_with(&start) || s.contains(&format!("){entity}("))
        };
        self.statements.iter().filter(is).map(|(&n, _)| n).collect()
    }

    fn first(&self, entity: &str) -> usize {
        *self
            .all(entity)
            .first()
            .unwrap_or_else(|| panic!("no {entity}"))
    }

    fn set(&mut self, n: usize, what: String) {
        self.statements.insert(n, what);
    }

    fn add(&mut self, what: String) -> usize {
        self.next += 1;
        self.set(self.next, what);
        self.next
    }

    /// The numbers that a statement names.
    fn refs(&self, n: usize) -> Vec<usize> {
        let digits = |s: &str| {
            s.chars()
                .take_while(char::is_ascii_digit)
                .collect::<String>()
        };
        let after = self.statements[&n].split('#').skip(1);
        after.filter_map(|s| digits(s).parse().ok()).collect()
    }

    /// Every `#from` in the statement `n` becomes `#to`.
    fn rename(&mut self, n: usize, from: usize, to: usize) {
        let mut parts = self.statements[&n].split('#');
        let mut out = parts.next().unwrap().to_string();
        for part in parts {
            let digits = part.chars().take_while(char::is_ascii_digit).count();
            let old: usize = part[..digits].parse().unwrap();
            let new = if old == from { to } else { old };
            out += &format!("#{new}{}", &part[digits..]);
        }
        self.set(n, out);
    }

    fn write(&self, path: &std::path::Path) -> Vec<u8> {
        let mut text = format!("{}\nDATA;\n", self.head);
        for (n, what) in &self.statements {
            text += &format!("#{n} = {what};\n");
        }
        text += "ENDSEC;\nEND-ISO-10303-21;\n";
        std::fs::write(path, &text).unwrap();
        text.into_bytes()
    }
}

/// One circle: what is changed in the file of a box, or in that of an assembly of two boxes.
type Circle = (&'static str, bool, fn(&mut File));

/// The statement of `entity` is replaced by one that names itself.
fn own(f: &mut File, entity: &str, what: fn(usize) -> String) {
    let n = f.first(entity);
    f.set(n, what(n));
}

const CIRCLES: [Circle; 12] = [
    ("a shell that names itself", false, |f| {
        own(f, "CLOSED_SHELL", |n| format!("CLOSED_SHELL('',(#{n}))"));
    }),
    ("an oriented shell of itself", false, |f| {
        own(f, "CLOSED_SHELL", |n| {
            format!("ORIENTED_CLOSED_SHELL('',*,#{n},.T.)")
        });
    }),
    ("an oriented edge of itself", false, |f| {
        for n in f.all("ORIENTED_EDGE") {
            f.set(n, format!("ORIENTED_EDGE('',*,*,#{n},.T.)"));
        }
    }),
    ("a trimmed curve of itself", false, |f| {
        for n in f.all("LINE") {
            let trims = "(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(1.)),.T.,.PARAMETER.";
            f.set(n, format!("TRIMMED_CURVE('',#{n},{trims})"));
        }
    }),
    ("two curves that are each the other's basis", false, |f| {
        let lines = f.all("LINE");
        for (k, &n) in lines.iter().enumerate() {
            let other = lines[k ^ 1];
            f.set(n, format!("OFFSET_CURVE_3D('',#{other},1.,.F.,$)"));
        }
    }),
    ("an offset surface of itself", false, |f| {
        for n in f.all("PLANE") {
            f.set(n, format!("OFFSET_SURFACE('',#{n},1.,.F.)"));
        }
    }),
    ("a trimmed surface of itself", false, |f| {
        for n in f.all("PLANE") {
            f.set(
                n,
                format!("RECTANGULAR_TRIMMED_SURFACE('',#{n},0.,1.,0.,1.,.T.,.T.)"),
            );
        }
    }),
    ("a placement in a circle", false, |f| {
        for n in f.all("AXIS2_PLACEMENT_3D") {
            f.set(n, format!("AXIS2_PLACEMENT_3D('',#{n},#{n},#{n})"));
        }
    }),
    (
        "a mapped item of the representation that holds it",
        false,
        |f| {
            let shape = f.first("ADVANCED_BREP_SHAPE_REPRESENTATION");
            let (axis, solid) = (
                f.first("AXIS2_PLACEMENT_3D"),
                f.first("MANIFOLD_SOLID_BREP"),
            );
            let map = f.add(format!("REPRESENTATION_MAP(#{axis},#{shape})"));
            let item = f.add(format!("MAPPED_ITEM('',#{map},#{axis})"));
            f.rename(shape, solid, item);
        },
    ),
    ("an assembly that is a part of itself", true, |f| {
        for n in f.all("NEXT_ASSEMBLY_USAGE_OCCURRENCE") {
            let [top, part] = f.refs(n)[..] else { panic!() };
            f.rename(n, part, top);
        }
    }),
    (
        "two products that are each a part of the other",
        true,
        |f| {
            // Every usage is there a second time, the other way round, with its placement.
            for usage in f.all("NEXT_ASSEMBLY_USAGE_OCCURRENCE") {
                let [top, part] = f.refs(usage)[..] else {
                    panic!()
                };
                let back = f.add(f.statements[&usage].clone());
                f.rename(back, top, usize::MAX);
                f.rename(back, part, top);
                f.rename(back, usize::MAX, part);
                let of = |f: &File, entity: &str, named: usize| {
                    f.all(entity)
                        .into_iter()
                        .find(|&n| f.refs(n).contains(&named))
                        .unwrap()
                };
                let shape = of(f, "PRODUCT_DEFINITION_SHAPE", usage);
                let context = of(f, "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION", shape);
                let relation = f.refs(context)[0];
                let relation_back = f.add(f.statements[&relation].clone());
                let [a, b] = f.refs(relation)[..2] else {
                    panic!()
                };
                f.rename(relation_back, a, usize::MAX);
                f.rename(relation_back, b, a);
                f.rename(relation_back, usize::MAX, b);
                let shape_back = f.add(f.statements[&shape].clone());
                f.rename(shape_back, usage, back);
                f.add(format!(
                    "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{relation_back},#{shape_back})"
                ));
            }
        },
    ),
    (
        "representations that hold nothing but each other",
        false,
        |f| {
            let shape = f.first("ADVANCED_BREP_SHAPE_REPRESENTATION");
            let context = *f.refs(shape).last().unwrap();
            let axis = f.first("AXIS2_PLACEMENT_3D");
            let other = f.add(format!("SHAPE_REPRESENTATION('',(#{axis}),#{context})"));
            f.set(
                shape,
                format!("SHAPE_REPRESENTATION('',(#{axis}),#{context})"),
            );
            for (a, b) in [(shape, other), (other, shape)] {
                f.add(format!(
                    "SHAPE_REPRESENTATION_RELATIONSHIP('','',#{a},#{b})"
                ));
            }
        },
    ),
];

#[test]
fn references_that_run_in_a_circle_end_with_an_error() {
    let dir = std::env::temp_dir().join(format!("datum_kernel_circles_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("circle.step");
    let name = path.to_str().unwrap();
    let mut c = ctx();
    let one = c.pin_mut().box3(10.0, 10.0, 10.0).unwrap();
    let two = c.pin_mut().box3(5.0, 5.0, 5.0).unwrap();
    let two = c.pin_mut().translate(two, 20.0, 0.0, 0.0).unwrap();
    let mut good = Vec::new();
    for assembly in [false, true] {
        if assembly {
            let rgb = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0];
            let written = c
                .pin_mut()
                .write_step_assembly(&[one, two], "a\nb", &rgb, "top", name);
            written.unwrap();
        } else {
            c.pin_mut().write_step(one, name).unwrap();
        }
        good.push(std::fs::read(&path).unwrap());
    }
    let mut wrong = Vec::new();
    for (what, assembly, change) in CIRCLES {
        std::fs::write(&path, &good[usize::from(assembly)]).unwrap();
        // What is changed reads well as it was.
        c.pin_mut()
            .import_step(name, &good[usize::from(assembly)])
            .unwrap();
        let mut file = File::read(&path);
        change(&mut file);
        let bytes = file.write(&path);
        eprintln!("CIRCLE {what}");
        match c.pin_mut().import_step(name, &bytes) {
            Ok(_) => wrong.push(what),
            Err(e) => eprintln!("  {}", e.what()),
        }
    }
    std::fs::remove_file(&path).unwrap();
    std::fs::remove_dir(&dir).unwrap();
    assert!(wrong.is_empty(), "read without an error: {wrong:?}");
}
