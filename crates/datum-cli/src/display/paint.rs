//! The picture an agent gets: one flat colour per thing, thin black lines between faces,
//! white background.

use std::collections::BTreeMap;

pub(super) type Rgb = [u8; 3];

/// Colours with the names people and vision models give them, the easiest to tell apart
/// first. White is the background and black the lines, so neither is here.
pub(super) const PALETTE: [(&str, Rgb); 14] = [
    ("red", [224, 32, 32]),
    ("blue", [32, 80, 232]),
    ("green", [32, 152, 48]),
    ("yellow", [252, 220, 32]),
    ("orange", [252, 128, 16]),
    ("purple", [120, 40, 176]),
    ("cyan", [64, 208, 236]),
    ("pink", [252, 160, 200]),
    ("brown", [128, 76, 32]),
    ("magenta", [236, 32, 200]),
    ("lime", [168, 236, 48]),
    ("navy", [16, 24, 104]),
    ("teal", [0, 124, 124]),
    ("gray", [144, 144, 144]),
];

pub(super) const BACKGROUND: Rgb = [255, 255, 255];
pub(super) const LINE: Rgb = [0, 0, 0];
/// A pixel that shows no face.
pub(super) const NOTHING: u32 = u32::MAX;
/// Lines between the faces of one thing keep this distance, pixels.
const LINE_GAP: usize = 6;
/// A line inside something picked needs so many pixels of that on both sides.
const LINE_ROOM: usize = 3;

pub(super) fn hex(c: Rgb) -> String {
    format!("#{:02x}{:02x}{:02x}", c[0], c[1], c[2])
}

pub(crate) struct Canvas {
    pub width: u32,
    pub height: u32,
    rgb: Vec<u8>,
}

impl Canvas {
    pub(super) fn new(width: u32, height: u32) -> Self {
        Canvas {
            width,
            height,
            rgb: vec![255; width as usize * height as usize * 3],
        }
    }

    /// Outside the canvas nothing happens.
    pub(super) fn put(&mut self, x: usize, y: usize, c: Rgb) {
        if x >= self.width as usize {
            return;
        }
        let i = (y * self.width as usize + x) * 3;
        if let Some(p) = self.rgb.get_mut(i..i + 3) {
            p.copy_from_slice(&c);
        }
    }

    #[cfg(test)]
    pub(super) fn hex_at(&self, x: usize, y: usize) -> String {
        let i = (y * self.width as usize + x) * 3;
        hex([self.rgb[i], self.rgb[i + 1], self.rgb[i + 2]])
    }

    /// Colour `area` (x, y, width, height). `shown` says for every pixel of the canvas which
    /// face it shows, `owner` whom a face belongs to (nobody: background) and `color` what
    /// colour that has. Returns how many pixels have each owner's colour.
    ///
    /// What is `picked` may be a pixel wide and must be seen all the same: the line around it
    /// is drawn beside it.
    pub(super) fn faces<O: Ord + Copy>(
        &mut self,
        [left, top, width, height]: [usize; 4],
        shown: &[u32],
        owner: impl Fn(u32) -> Option<O>,
        color: impl Fn(O) -> Rgb,
        picked: impl Fn(O) -> bool,
    ) -> BTreeMap<O, u64> {
        let across = self.width as usize;
        let face_at = |x: usize, y: usize| shown[y * across + x];
        let (right, bottom) = (left + width, top + height);
        let mut pixels: BTreeMap<O, u64> = BTreeMap::new();
        // Where the last line inside a thing was drawn, per column and in this row.
        let mut above = vec![0; width];
        for y in top..bottom {
            let mut before = 0;
            for x in left..right {
                let face = face_at(x, y);
                let next = [
                    (x + 1 < right).then(|| face_at(x + 1, y)),
                    (y + 1 < bottom).then(|| face_at(x, y + 1)),
                ];
                let here = owner(face);
                let pick = here.is_some_and(&picked);
                let outline = !pick && {
                    let last = [
                        (x > left).then(|| face_at(x - 1, y)),
                        (y > top).then(|| face_at(x, y - 1)),
                    ];
                    (next.into_iter().flatten()).any(|n| owner(n) != here)
                        || (last.into_iter().flatten()).any(|n| owner(n).is_some_and(&picked))
                };
                let room = |at: usize, from: usize, to: usize, along: &dyn Fn(usize) -> u32| {
                    at >= from + LINE_ROOM
                        && at + LINE_ROOM < to
                        && (at - LINE_ROOM..=at + LINE_ROOM).all(|i| owner(along(i)) == here)
                };
                let column = &mut above[x - left];
                // A tooth flank of fifty facets would be black with a line at each.
                let between = |i: usize| next[i].is_some_and(|n| n != face);
                let inner_x = between(0)
                    && x >= before + LINE_GAP
                    && (!pick || room(x, left, right, &|x| face_at(x, y)));
                let inner_y = between(1)
                    && y >= *column + LINE_GAP
                    && (!pick || room(y, top, bottom, &|y| face_at(x, y)));
                if inner_x {
                    before = x;
                }
                if inner_y {
                    *column = y;
                }
                if outline || inner_x || inner_y {
                    self.put(x, y, LINE);
                } else if let Some(o) = owner(face) {
                    *pixels.entry(o).or_default() += 1;
                    self.put(x, y, color(o));
                }
            }
        }
        pixels
    }

    /// A line around everything `inside`, thick enough to stand out from the borders of faces, on
    /// the pixels beside it that are `free` for that.
    pub(super) fn outline(&mut self, inside: &[bool], free: impl Fn(usize) -> bool) {
        const WIDE: usize = 3;
        let (width, height) = (self.width as usize, self.height as usize);
        for at in (0..inside.len()).filter(|at| inside[*at]) {
            let (x, y) = (at % width, at / width);
            for y in y.saturating_sub(WIDE)..(y + WIDE + 1).min(height) {
                for x in x.saturating_sub(WIDE)..(x + WIDE + 1).min(width) {
                    let beside = y * width + x;
                    if !inside[beside] && free(beside) {
                        self.put(x, y, LINE);
                    }
                }
            }
        }
    }

    /// As a compressed PNG. The encoder in `datum_core::draw_png` stores pixels as they are,
    /// 6 MB for such a picture; an agent receives this one as text.
    pub(crate) fn png(&self) -> std::io::Result<Vec<u8>> {
        use std::io::Write;
        fn chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
            out.extend_from_slice(&(data.len() as u32).to_be_bytes());
            let body = out.len();
            out.extend_from_slice(kind);
            out.extend_from_slice(data);
            let mut crc = flate2::Crc::new();
            crc.update(&out[body..]);
            out.extend_from_slice(&crc.sum().to_be_bytes());
        }
        let mut pixels =
            flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
        for row in self.rgb.chunks_exact(self.width as usize * 3) {
            pixels.write_all(&[0])?;
            pixels.write_all(row)?;
        }
        let mut head = Vec::new();
        head.extend_from_slice(&self.width.to_be_bytes());
        head.extend_from_slice(&self.height.to_be_bytes());
        // 8 bits per channel, RGB, and the only compression, filter and interlace there is.
        head.extend_from_slice(&[8, 2, 0, 0, 0]);
        let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
        chunk(&mut out, b"IHDR", &head);
        chunk(&mut out, b"IDAT", &pixels.finish()?);
        chunk(&mut out, b"IEND", &[]);
        Ok(out)
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;

    /// CIE L*a*b* of an sRGB colour, where distance is how different two colours look.
    fn lab(c: Rgb) -> [f64; 3] {
        let [r, g, b] = c.map(|v| {
            let v = f64::from(v) / 255.0;
            if v <= 0.04045 {
                v / 12.92
            } else {
                ((v + 0.055) / 1.055).powf(2.4)
            }
        });
        let f = |t: f64| {
            if t > 0.008856 {
                t.cbrt()
            } else {
                7.787 * t + 16.0 / 116.0
            }
        };
        let x = f((0.4124 * r + 0.3576 * g + 0.1805 * b) / 0.95047);
        let y = f(0.2126 * r + 0.7152 * g + 0.0722 * b);
        let z = f((0.0193 * r + 0.1192 * g + 0.9505 * b) / 1.08883);
        [116.0 * y - 16.0, 500.0 * (x - y), 200.0 * (y - z)]
    }

    /// Every two colours of one picture, the background and the lines among them, must look
    /// different.
    pub fn look_different(colors: &[(&str, Rgb)]) {
        let mut all = colors.to_vec();
        all.extend([("white", BACKGROUND), ("black", LINE)]);
        for (i, (a, ca)) in all.iter().enumerate() {
            for (b, cb) in &all[i + 1..] {
                let (p, q) = (lab(*ca), lab(*cb));
                let d = (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f64>().sqrt();
                assert!(d > 25.0, "{a} and {b} are only {d:.0} apart");
            }
        }
    }

    #[test]
    fn every_two_colours_look_different() {
        look_different(&PALETTE);
    }

    /// A picture of digits: a face each, where 1 to 4 belong to the pick and 0 is nothing.
    fn drawn(picture: &[&str]) -> Vec<String> {
        let width = picture[0].len();
        let shown: Vec<u32> = (picture.iter().flat_map(|row| row.bytes()))
            .map(|b| match b - b'0' {
                0 => NOTHING,
                face => face.into(),
            })
            .collect();
        let mut canvas = Canvas::new(width as u32, picture.len() as u32);
        let owner = |face| (face != NOTHING).then_some(face <= 4);
        let color = |pick| if pick { PALETTE[0].1 } else { PALETTE[1].1 };
        let area = [0, 0, width, picture.len()];
        canvas.faces(area, &shown, owner, color, |pick| pick);
        let sign = |x, y| match canvas.hex_at(x, y).as_str() {
            "#000000" => '|',
            "#ffffff" => ' ',
            "#e02020" => 'P',
            _ => '.',
        };
        (0..picture.len())
            .map(|y| (0..width).map(|x| sign(x, y)).collect())
            .collect()
    }

    /// What is beside a pick has the line between them, on whichever side that is.
    #[test]
    fn no_border_takes_a_pixel_of_a_pick_from_it() {
        assert_eq!(
            drawn(&["7777777", "7771177", "7777777", "7771000", "0000000"]),
            ["...||..", "..|PP|.", "...||||", "|||P|  ", "   |   "]
        );
    }

    /// A picked part would be a flat patch without its own edges, a thin one is nothing but edges.
    #[test]
    fn a_pick_has_lines_of_its_own_where_there_is_room() {
        assert_eq!(drawn(&["71111111222227"]), ["|PPPPPP|PPPPP|"]);
        assert_eq!(drawn(&["71111111227777"]), ["|PPPPPPPPP|..."]);
    }
}
