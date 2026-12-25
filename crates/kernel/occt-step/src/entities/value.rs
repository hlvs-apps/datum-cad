// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the fields of the entities are made of, besides numbers and handles.

/// A string of a file, or `None` where the handle to it is null in C++. The empty string is not null.
pub type Text = Option<Box<str>>;

/// `new TCollection_HAsciiString`.
pub fn text(s: impl Into<Box<str>>) -> Text {
    Some(s.into())
}

/// `StepData_Logical`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Logical {
    #[default]
    False,
    True,
    Unknown,
}

impl From<bool> for Logical {
    fn from(b: bool) -> Self {
        if b {
            Self::True
        } else {
            Self::False
        }
    }
}

/// An enumeration with a word for each value: the `RWStep*` namespaces with `ConvertToString` and `ConvertToEnum`.
pub trait EnumText: Copy + Default {
    /// The name of the enumeration in messages.
    const NAME: &'static str;
    /// With its points: `.UNSPECIFIED.`.
    fn text(self) -> &'static str;
    fn from_text(text: &str) -> Option<Self>;
}

/// The coordinates of a point or a direction: up to three, all three kept.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Coords {
    nb: u8,
    pub xyz: [f64; 3],
}

impl Coords {
    /// `Init2D`.
    pub fn new2d(x: f64, y: f64) -> Self {
        Self { nb: 2, xyz: [x, y, 0.] }
    }

    /// `Init3D`.
    pub fn new3d(x: f64, y: f64, z: f64) -> Self {
        Self { nb: 3, xyz: [x, y, z] }
    }

    /// `NbCoordinates`.
    #[allow(clippy::len_without_is_empty)]
    pub fn len(&self) -> usize {
        self.nb.into()
    }

    pub fn as_slice(&self) -> &[f64] {
        &self.xyz[..self.len()]
    }
}

/// `NCollection_HArray2`: rows of equal length, counted from 0.
#[derive(Clone, Debug, PartialEq)]
pub struct Grid<T> {
    columns: usize,
    data: Vec<T>,
}

impl<T> Default for Grid<T> {
    fn default() -> Self {
        Self { columns: 0, data: Vec::new() }
    }
}

impl<T> Grid<T> {
    /// `data` row by row. What is left over beyond the last full row is cut off.
    pub fn new(columns: usize, mut data: Vec<T>) -> Self {
        let rows = data.len().checked_div(columns).unwrap_or(0);
        data.truncate(rows * columns);
        Self { columns, data }
    }

    pub fn nb_rows(&self) -> usize {
        self.data.len().checked_div(self.columns).unwrap_or(0)
    }

    pub fn nb_columns(&self) -> usize {
        self.columns
    }

    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    pub fn get(&self, row: usize, column: usize) -> Option<&T> {
        (column < self.columns).then(|| self.data.get(row * self.columns + column)).flatten()
    }

    pub fn rows(&self) -> std::slice::ChunksExact<'_, T> {
        self.data.chunks_exact(self.columns.max(1))
    }

    /// Row by row.
    pub fn iter(&self) -> std::slice::Iter<'_, T> {
        self.data.iter()
    }

    pub fn iter_mut(&mut self) -> std::slice::IterMut<'_, T> {
        self.data.iter_mut()
    }
}

/// `StepVisual_DirectionCountSelect`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DirectionCount {
    U(i32),
    V(i32),
}

/// `StepVisual_BoxCharacteristicSelect`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BoxCharacteristic {
    Height(f64),
    Width(f64),
    SlantAngle(f64),
    RotateAngle(f64),
}
