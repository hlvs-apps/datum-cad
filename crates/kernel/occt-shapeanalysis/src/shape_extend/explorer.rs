// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeExtend_Explorer: lists and compounds of shapes.

use crate::prelude::*;

/// CompoundFromSeq.
pub fn compound_from_seq(seq: &[Shape]) -> Compound {
    let c = Builder.make_compound();
    for s in seq {
        let _ = Builder.add(&c, s);
    }
    c
}

/// SeqFromCompound: the members; with `expcomp` those of compounds inside too.
pub fn seq_from_compound(comp: &Shape, expcomp: bool) -> Vec<Shape> {
    fn fill(list: &mut Vec<Shape>, comp: &Shape, expcomp: bool) {
        for sub in TIter::of(comp) {
            if sub.shape_type() == ShapeEnum::Compound && expcomp {
                fill(list, &sub, expcomp);
            } else {
                list.push(sub);
            }
        }
    }
    let mut list = Vec::new();
    if comp.is_null() {
        return list;
    }
    if comp.shape_type() != ShapeEnum::Compound {
        return vec![comp.clone()];
    }
    fill(&mut list, comp, expcomp);
    list
}

/// ShapeType: the type of what a compound holds, when it is of one kind.
pub fn shape_type(shape: &Shape, compound: bool) -> ShapeEnum {
    if shape.is_null() {
        return ShapeEnum::Shape;
    }
    let res = shape.shape_type();
    if !compound || res != ShapeEnum::Compound {
        return res;
    }
    let mut res = ShapeEnum::Shape;
    for sh in TIter::of(shape) {
        if sh.is_null() {
            continue;
        }
        let mut typ = sh.shape_type();
        if typ == ShapeEnum::Compound {
            typ = shape_type(&sh, compound);
        }
        use ShapeEnum::{Edge, Face, Shell, Wire};
        match (res, typ) {
            (ShapeEnum::Shape, _) | (Edge, Wire) | (Face, Shell) => res = typ,
            (Wire, Edge) | (Shell, Face) => {}
            _ if res != typ => return ShapeEnum::Compound,
            _ => {}
        }
    }
    res
}

/// SortedCompound: only the members of one type; edges become wires and faces shells when those are asked for.
pub fn sorted_compound(shape: &Shape, ty: ShapeEnum, explore: bool, compound: bool) -> Shape {
    if shape.is_null() {
        return shape.clone();
    }
    let b = Builder;
    let typ = shape.shape_type();
    let mut nb = 0;
    let mut sh = Shape::default();
    let c = b.make_compound();
    let done = |nb: i32, sh: Shape| match nb {
        0 => Shape::default(),
        1 => sh,
        _ => c.as_shape().clone(),
    };
    if typ == ShapeEnum::Compound || typ == ShapeEnum::CompSolid {
        for it in TIter::of(shape) {
            let sh0 = sorted_compound(&it, ty, explore, compound);
            if sh0.is_null() {
                continue;
            }
            sh = sh0;
            if sh.shape_type() == ShapeEnum::Compound && !compound {
                for it2 in TIter::of(&sh.clone()) {
                    nb += 1;
                    sh = it2;
                    let _ = b.add(&c, &sh);
                }
            } else {
                nb += 1;
                let _ = b.add(&c, &sh);
            }
        }
        return done(nb, sh);
    }
    if typ == ty {
        return shape.clone();
    }
    if typ == ShapeEnum::Edge && ty == ShapeEnum::Wire {
        let w = b.make_wire();
        let _ = b.add(&w, shape);
        return w.into_shape();
    }
    if typ == ShapeEnum::Face && ty == ShapeEnum::Shell {
        let s = b.make_shell();
        let _ = b.add(&s, shape);
        return s.into_shape();
    }
    if !explore {
        return Shape::default();
    }
    if typ == ShapeEnum::Solid && compound {
        for it in TIter::of(shape) {
            let sh0 = sorted_compound(&it, ty, explore, compound);
            if sh0.is_null() {
                continue;
            }
            sh = sh0;
            nb += 1;
            let _ = b.add(&c, &sh);
        }
        return done(nb, sh);
    }
    for x in Explorer::find(shape, ty) {
        nb += 1;
        sh = x;
        let _ = b.add(&c, &sh);
    }
    done(nb, sh)
}

/// DispatchList: the shapes sorted by type, at the index `ShapeEnum as usize` (vertices .. compounds).
pub fn dispatch_list(list: &[Shape]) -> [Vec<Shape>; 8] {
    let mut out: [Vec<Shape>; 8] = Default::default();
    for sh in list.iter().filter(|s| !s.is_null()) {
        if let Some(l) = out.get_mut(sh.shape_type() as usize) {
            l.push(sh.clone());
        }
    }
    out
}
