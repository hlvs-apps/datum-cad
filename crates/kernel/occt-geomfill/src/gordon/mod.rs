// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomFill_Gordon and GeomFill_NetworkSurface: a surface through a network of curves.

mod network_surface;
mod preparation;
mod surface;

pub use network_surface::{network_surface, Network, NetworkStatus};
pub use surface::{ApproximationMode, BuildReport, BuildStage, Gordon, GordonStatus};

/// A table of values, one row after the other (NCollection_Array2).
#[derive(Clone, Debug, PartialEq)]
pub struct Grid<T> {
    columns: usize,
    values: Vec<T>,
}

impl<T: Clone> Grid<T> {
    pub fn new(rows: usize, columns: usize, value: T) -> Self {
        Grid { columns, values: vec![value; rows * columns] }
    }

    /// The values row by row; a last row that is not full is left out.
    pub fn from_rows(columns: usize, mut values: Vec<T>) -> Self {
        values.truncate(values.len() - values.len() % columns.max(1));
        Grid { columns, values }
    }

    /// (rows, columns)
    pub fn size(&self) -> (usize, usize) {
        (self.values.len() / self.columns.max(1), self.columns)
    }

    pub fn values(&self) -> &[T] {
        &self.values
    }

    pub fn rows(&self) -> Vec<Vec<T>> {
        self.values.chunks(self.columns.max(1)).map(|r| r.to_vec()).collect()
    }

    pub fn transposed(&self) -> Self {
        let (rows, columns) = self.size();
        let values = (0..columns).flat_map(|c| (0..rows).map(move |r| (r, c))).map(|(r, c)| self.values[r * columns + c].clone()).collect();
        Grid { columns: rows, values }
    }
}

impl<T> std::ops::Index<(usize, usize)> for Grid<T> {
    type Output = T;
    fn index(&self, (row, column): (usize, usize)) -> &T {
        &self.values[row * self.columns + column]
    }
}

impl<T> std::ops::IndexMut<(usize, usize)> for Grid<T> {
    fn index_mut(&mut self, (row, column): (usize, usize)) -> &mut T {
        &mut self.values[row * self.columns + column]
    }
}

/// The mean of each column.
fn column_means(g: &Grid<f64>) -> Vec<f64> {
    let (rows, columns) = g.size();
    (0..columns).map(|c| (0..rows).fold(0.0, |sum, r| sum + g[(r, c)]) / rows as f64).collect()
}

/// The mean of each row.
fn row_means(g: &Grid<f64>) -> Vec<f64> {
    let (rows, columns) = g.size();
    (0..rows).map(|r| (0..columns).fold(0.0, |sum, c| sum + g[(r, c)]) / columns as f64).collect()
}
