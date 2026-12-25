// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgo_Image.{hxx,cxx}`: links between a shape and the shapes made from it.

use occt_topo::{DataMapOfShape, Explorer, MapOfShape, Shape, ShapeEnum};

use crate::error::{Error, Result};

/// `BRepAlgo_Image`: stores the link between a shape and its images.
#[derive(Clone, Default)]
pub struct Image {
    roots: Vec<Shape>,
    up: DataMapOfShape<Shape>,
    down: DataMapOfShape<Vec<Shape>>,
}

impl Image {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_root(&mut self, s: &Shape) {
        self.roots.push(s.clone());
    }

    /// Links `new_s` as image of `old_s`, which must not have one.
    pub fn bind(&mut self, old_s: &Shape, new_s: &Shape) -> Result<()> {
        if self.down.is_bound(old_s) {
            return Err(Error::Construction("BRepAlgo_Image::Bind"));
        }
        self.down.bind(old_s, vec![new_s.clone()]);
        self.up.bind(new_s, old_s.clone());
        Ok(())
    }

    /// Links all of `l` as images of `old_s`, which must not have one.
    pub fn bind_list(&mut self, old_s: &Shape, l: &[Shape]) -> Result<()> {
        if self.has_image(old_s) {
            return Err(Error::Construction("BRepAlgo_Image::Bind"));
        }
        for s in l {
            if !self.has_image(old_s) {
                self.bind(old_s, s)?;
            } else {
                self.add(old_s, s)?;
            }
        }
        Ok(())
    }

    pub fn clear(&mut self) {
        self.roots.clear();
        self.up.clear();
        self.down.clear();
    }

    /// Adds `new_s` to the images of `old_s`, which must have one.
    pub fn add(&mut self, old_s: &Shape, new_s: &Shape) -> Result<()> {
        let l = self.down.change_seek(old_s).ok_or(Error::Construction("BRepAlgo_Image::Add"))?;
        l.push(new_s.clone());
        self.up.bind(new_s, old_s.clone());
        Ok(())
    }

    /// Adds all of `l` to the images of `old_s`, which must have one.
    pub fn add_list(&mut self, old_s: &Shape, l: &[Shape]) -> Result<()> {
        for s in l {
            self.add(old_s, s)?;
        }
        Ok(())
    }

    /// Removes the image `s`.
    pub fn remove(&mut self, s: &Shape) -> Result<()> {
        let old_s = self.up.seek(s).cloned().ok_or(Error::Construction("BRepAlgo_Image::Remove"))?;
        let l = self.down.change_find(&old_s)?;
        if let Some(i) = l.iter().position(|x| x.is_same(s)) {
            l.remove(i);
        }
        if l.is_empty() {
            self.down.unbind(&old_s);
        }
        self.up.unbind(s);
        Ok(())
    }

    pub fn roots(&self) -> &[Shape] {
        &self.roots
    }

    pub fn is_image(&self, s: &Shape) -> bool {
        self.up.is_bound(s)
    }

    /// The shape `s` was made from.
    pub fn image_from(&self, s: &Shape) -> Result<&Shape> {
        self.up.seek(s).ok_or(Error::Construction("BRepAlgo_Image::ImageFrom"))
    }

    /// The shape at the beginning of the chain that ends in `s`.
    pub fn root(&self, s: &Shape) -> Result<&Shape> {
        let first = self.up.seek(s).ok_or(Error::Construction("BRepAlgo_Image::FirstImageFrom"))?;
        let mut s1 = first;
        let mut s2 = s;
        if s1.is_same(s2) {
            return Ok(first);
        }
        // A chain has no more links than the map has entries.
        for _ in 0..=self.up.extent() {
            let Some(s3) = self.up.seek(s1) else {
                break;
            };
            s2 = s1;
            s1 = s3;
            if s1.is_same(s2) {
                break;
            }
        }
        Ok(self.up.find(s2)?)
    }

    pub fn has_image(&self, s: &Shape) -> bool {
        self.down.is_bound(s)
    }

    /// The images of `s`, or `s` alone when it has none.
    pub fn image(&self, s: &Shape) -> Vec<Shape> {
        self.down.seek(s).cloned().unwrap_or_else(|| vec![s.clone()])
    }

    /// Appends the images of the images ... of `s` to `l`, or `s` itself when it has none.
    pub fn last_image(&self, s: &Shape, l: &mut Vec<Shape>) {
        self.last_image_within(s, l, self.down.extent());
    }

    /// `links`: how many links may still follow. A chain has no more of them than the map has entries, unless it runs
    /// in a circle.
    fn last_image_within(&self, s: &Shape, l: &mut Vec<Shape>, links: usize) {
        match self.down.seek(s) {
            None => l.push(s.clone()),
            Some(images) => {
                for x in images {
                    if x.is_same(s) {
                        l.push(s.clone());
                    } else if links > 0 {
                        self.last_image_within(x, l, links - 1);
                    }
                }
            }
        }
    }

    /// Keeps only the links between roots and last images.
    pub fn compact(&mut self) -> Result<()> {
        let mut m: DataMapOfShape<Vec<Shape>> = DataMapOfShape::new();
        for s in &self.roots {
            let mut li = Vec::new();
            if self.has_image(s) {
                self.last_image(s, &mut li);
            }
            m.bind(s, li);
        }
        self.up.clear();
        self.down.clear();
        for s in self.roots.clone() {
            if let Some(li) = m.seek(&s) {
                self.bind_list(&s, li)?;
            }
        }
        Ok(())
    }

    /// Deletes the images of type `shape_type` that are not in `s`. `compact` must be called before.
    pub fn filter(&mut self, s: &Shape, shape_type: ShapeEnum) -> Result<()> {
        let mut m = MapOfShape::new();
        for x in Explorer::find(s, shape_type) {
            m.add(&x);
        }
        while let Some(x) = self.up.keys().iter().find(|k| k.shape_type() == shape_type && !m.contains(k)).cloned() {
            occt_parallel::tick();
            self.remove(&x)?;
        }
        Ok(())
    }

    /// Removes `root` from the roots, with its images.
    pub fn remove_root(&mut self, root: &Shape) {
        let Some(i) = self.roots.iter().position(|r| root.is_same(r)) else {
            return;
        };
        self.roots.remove(i);
        if let Some(images) = self.down.seek(root) {
            for s in images {
                if self.up.seek(s).is_some_and(|old| old.is_same(root)) {
                    self.up.unbind(s);
                }
            }
            self.down.unbind(root);
        }
    }

    /// Makes the images of `old_root` images of `new_root` and removes `old_root`.
    pub fn replace_root(&mut self, old_root: &Shape, new_root: &Shape) -> Result<()> {
        if !self.has_image(old_root) {
            return Ok(());
        }
        let l = self.image(old_root);
        if self.has_image(new_root) {
            self.add_list(new_root, &l)?;
        } else {
            self.bind_list(new_root, &l)?;
        }
        self.set_root(new_root);
        self.remove_root(old_root);
        Ok(())
    }
}
