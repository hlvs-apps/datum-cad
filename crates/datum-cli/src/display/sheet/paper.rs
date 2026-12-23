//! An exploded view on paper: how large it is drawn, where the part list, the balloons and the
//! title block go, and how large the sheet is. Pure: what is drawn comes from the caller.

use std::collections::BTreeSet;

use datum_core::draw::{
    text_width, title_block, CircleP, LayoutSection, LineP, RectP, SectionKind, SheetLayout, TextP,
    EDGE_WIDTH, FRAME_WIDTH, MARGIN, SHEET_H, SHEET_W, TITLE_H,
};
use datum_core::geom::{quantize, EdgeKind};

use super::balloons::{self, Balloon, Field, Leads, CLEAR};
use super::plane::{along, around, length, line_meets_rect, Line, Outline, Point, Rect};

/// The view as the kernel projects it, mm, y up.
#[derive(Clone, Debug, Default)]
pub(super) struct Picture {
    pub bodies: Vec<Shown>,
    /// What one sees of the ways of the parts to their seats.
    pub ways: Vec<Line>,
    /// The part list, number 1 first.
    pub rows: Vec<Row>,
}

/// A body of the view.
#[derive(Clone, Debug, Default)]
pub(super) struct Shown {
    /// Its row in the list, and which of the pieces of that row it is part of; `None` for
    /// reference geometry.
    pub piece: Option<(usize, usize)>,
    /// What one sees of it.
    pub seen: Vec<Line>,
    /// What others hide.
    pub hidden: Vec<Line>,
}

#[derive(Clone, Debug, Default)]
pub(super) struct Row {
    pub name: String,
    pub count: usize,
}

/// A body shows itself when one sees so much of its lines, of the way round the box it is in. All
/// of a body in the open are never less than two thirds of it.
const SHOWS: f64 = 0.3;

/// And of this much, the end of a shank behind a plate, one can still tell that it is there.
const PEEPS: f64 = 0.1;

impl Shown {
    fn shows(&self, share: f64) -> bool {
        let points = |lines: &[Line]| lines.concat();
        let all = [points(&self.seen), points(&self.hidden)].concat();
        let Some(box_) = around(&all) else {
            return false;
        };
        let seen: f64 = self.seen.iter().map(|l| length(*l)).sum();
        seen > share * 2.0 * (box_.w + box_.h)
    }
}

impl Picture {
    /// How many pieces of each row show themselves.
    #[cfg(test)]
    pub fn seen(&self) -> Vec<usize> {
        self.showing(SHOWS)
    }

    /// How many of each one sees anything of: the others are hidden.
    pub fn told(&self) -> Vec<usize> {
        self.showing(PEEPS)
    }

    fn showing(&self, share: f64) -> Vec<usize> {
        let seen = self.bodies.iter().filter(|b| b.shows(share));
        let seen: BTreeSet<(usize, usize)> = seen.filter_map(|b| b.piece).collect();
        let of = |row: usize| seen.iter().filter(|(r, _)| *r == row).count();
        (0..self.rows.len()).map(of).collect()
    }

    /// What the number of each row points at: what shows itself, and where nothing of it does, what
    /// peeps out.
    pub fn pointed_at(&self) -> Vec<bool> {
        let whole = self.showing(SHOWS);
        let share = |row: usize| if whole[row] > 0 { SHOWS } else { PEEPS };
        let of = |b: &Shown| b.piece.is_some_and(|(row, _)| b.shows(share(row)));
        self.bodies.iter().map(of).collect()
    }
}

/// The size of the numbers and of the list, mm.
const TEXT: f64 = 3.5;
/// From one line of a row to the next, and what a row has around them.
const LINE: f64 = 4.8;
const PAD: f64 = 1.4;

/// The thin lines: ways to the seats, lines of the balloons and of the list.
const THIN: f64 = 0.18;

/// What is shorter than this on paper is less than a dot of a printer, and a fifth of the width of
/// a line.
const FINE: f64 = 0.05;

/// The most sizes that are tried, each twice as large as the one before.
const SIZES: usize = 12;

/// A part that is drawn smaller than this is hard to tell; then a larger sheet is taken, unless
/// that has been done [`LARGER`] times.
const SMALL: f64 = 4.0;
const LARGER: usize = 1;

/// The size from which on a balloon with no place left near its part goes further off: a longer
/// line is better than paper larger than A0.
const LARGEST: usize = 4;

/// Put the picture on the smallest sheet that has room for it. `title`: the rows of the title
/// block for a scale, an empty one is left out. `None`: there is no room on any.
pub(super) fn layout(picture: &Picture, title: impl Fn(f64) -> [String; 5]) -> Option<SheetLayout> {
    let radius = match picture.rows.len() {
        0..=99 => 4.0,
        _ => 5.3,
    };
    let notes = notes(picture);
    let mut size = (SHEET_W, SHEET_H);
    for step in 0..SIZES {
        // Then the next one of the same shape, as from A4 to A3.
        let this = size;
        size = (2.0 * size.1, size.0);
        let inner = Rect {
            x: MARGIN,
            y: MARGIN,
            w: this.0 - 2.0 * MARGIN,
            h: this.1 - 2.0 * MARGIN - TITLE_H,
        };
        let Some(placed) = fit(picture, &notes, inner, radius) else {
            continue;
        };
        if step < LARGER && placed.smallest(picture) < SMALL {
            continue;
        }
        let Some(balloons) = placed.balloons(picture, inner, radius, step) else {
            continue;
        };
        let mut sections = vec![placed.view(picture)];
        sections.extend(balloons.into_iter().map(|(n, b)| balloon(n, b, radius)));
        sections.push(placed.table.section(picture, &notes, placed.list));
        let room = inner.w - 6.0;
        let title = title(placed.scale).into_iter().filter(|r| !r.is_empty());
        sections.push(title_block(this, title.map(|row| cut_off(row, room))));
        return Some(SheetLayout {
            sheet_w: this.0,
            sheet_h: this.1,
            scale: placed.scale,
            sections,
        });
    }
    None
}

/// What the list says of parts one does not see.
fn notes(picture: &Picture) -> Vec<String> {
    let note = |(row, seen): (&Row, usize)| match row.count - seen.min(row.count) {
        0 => String::new(),
        _ if seen == 0 => " (hidden)".to_string(),
        hidden => format!(" ({hidden} of {} hidden)", row.count),
    };
    picture.rows.iter().zip(picture.told()).map(note).collect()
}

/// The picture and the list on a sheet.
struct Placed {
    scale: f64,
    /// Where the origin of the view is.
    origin: Point,
    outlines: Vec<Outline>,
    /// Which body each of them is.
    bodies: Vec<usize>,
    table: Table,
    list: Rect,
}

/// The largest scale at which the picture has room beside the list, with a ring of balloons
/// around it, over all forms and corners the list may have.
fn fit(picture: &Picture, notes: &[String], area: Rect, radius: f64) -> Option<Placed> {
    let ring = 2.0 * (radius + CLEAR);
    let (outlines, bodies): (Vec<Outline>, Vec<usize>) = (picture.bodies.iter().enumerate())
        .filter_map(|(i, b)| Some((Outline::of(b.seen.concat())?, i)))
        .unzip();
    let all: Vec<Point> = (outlines.iter())
        .flat_map(|o| {
            let Rect { x, y, w, h } = o.around;
            [(x, y), (x + w, y + h)]
        })
        .chain(picture.ways.concat())
        .collect();
    let whole = around(&all)?;
    let inner = area.grown(-ring);
    let most = (inner.w / whole.w.max(1e-6)).min(inner.h / whole.h.max(1e-6));
    let most = quantize(most);
    if !(most.is_finite() && most > 0.0) {
        return None;
    }

    let mut best: Option<Placed> = None;
    for wrap in [60, 40, 28, 20] {
        for columns in 1..=4 {
            let Some(table) = Table::new(picture, notes, wrap, columns, area.h) else {
                continue;
            };
            if table.w > area.w {
                continue;
            }
            for [right, below] in [[1.0, 0.0], [1.0, 1.0], [0.0, 0.0], [0.0, 1.0]] {
                let list = Rect {
                    x: area.x + right * (area.w - table.w),
                    y: area.y + below * (area.h - table.h),
                    w: table.w,
                    h: table.h,
                };
                let keep_off = list.grown(ring);
                let least = best.as_ref().map_or(0.0, |b| 1.02 * b.scale);
                let scales = (0..90).map(|i| quantize(most * 0.97f64.powi(i)));
                let found = scales.take_while(|s| *s > least).find_map(|scale| {
                    // Seen from the corner the list is in, the other end comes first.
                    let sides = [0.5, 1.0 - right, right];
                    let ups = [0.5, 1.0 - below, below];
                    let spots = sides.into_iter().flat_map(|x| ups.map(|y| (x, y)));
                    spots
                        .map(|(x, y)| {
                            let left = inner.x + x * (inner.w - whole.w * scale);
                            let top = inner.y + y * (inner.h - whole.h * scale);
                            // The view has y up.
                            let bottom = top + whole.h * scale;
                            (left - whole.x * scale, bottom + whole.y * scale)
                        })
                        .find(|origin| {
                            let to = |p: Point| on_paper(p, scale, *origin);
                            let meets =
                                |o: &Outline| o.map(to).is_some_and(|o| o.meets_rect(&keep_off));
                            let way = |w: &Line| line_meets_rect(w.map(to), &keep_off);
                            !outlines.iter().any(meets) && !picture.ways.iter().any(way)
                        })
                        .map(|origin| (scale, origin))
                });
                if let Some((scale, origin)) = found {
                    best = Some(Placed {
                        scale,
                        origin,
                        outlines: Vec::new(),
                        bodies: Vec::new(),
                        table: table.clone(),
                        list,
                    });
                }
            }
        }
    }
    best.map(|b| Placed {
        outlines: (outlines.iter())
            .filter_map(|o| o.map(|p| on_paper(p, b.scale, b.origin)))
            .collect(),
        bodies,
        ..b
    })
}

fn on_paper((x, y): Point, scale: f64, origin: Point) -> Point {
    (origin.0 + x * scale, origin.1 - y * scale)
}

impl Placed {
    fn to(&self, line: &Line) -> Line {
        line.map(|p| {
            let (x, y) = on_paper(p, self.scale, self.origin);
            (quantize(x), quantize(y))
        })
    }

    /// How large the smallest numbered part is drawn, mm.
    fn smallest(&self, picture: &Picture) -> f64 {
        let mut large: Vec<f64> = vec![f64::INFINITY; picture.rows.len()];
        for (o, body) in self.outlines.iter().zip(&self.bodies) {
            if let Some((row, _)) = picture.bodies[*body].piece {
                large[row] = large[row].min(o.around.w.max(o.around.h));
            }
        }
        large.into_iter().fold(f64::INFINITY, f64::min)
    }

    fn view(&self, picture: &Picture) -> LayoutSection {
        let bodies = picture.bodies.iter().flat_map(|b| {
            // The machine is what the sheet is about.
            let width = if b.piece.is_some() { EDGE_WIDTH } else { THIN };
            let seen = printed(b.seen.iter().map(|l| self.to(l)));
            seen.into_iter()
                .map(move |l| line(l, width, EdgeKind::Visible))
        });
        let ways = picture.ways.iter();
        let ways = ways.map(|l| line(self.to(l), THIN, EdgeKind::Hidden));
        LayoutSection {
            lines: bodies.chain(ways).collect(),
            ..section(SectionKind::Exploded)
        }
    }

    /// One for every row that has something to point at, with its number. `size`: of the sheet;
    /// the larger it is the more rings of balloons there may be around the parts.
    fn balloons(
        &self,
        picture: &Picture,
        area: Rect,
        radius: f64,
        size: usize,
    ) -> Option<Vec<(usize, Balloon)>> {
        let mut leads: Vec<Leads> = vec![Leads::new(); picture.rows.len()];
        let pointed_at = picture.pointed_at();
        for (at, i) in self.bodies.iter().enumerate() {
            let body = &picture.bodies[*i];
            if let Some((row, _)) = body.piece.filter(|_| pointed_at[*i]) {
                let lines = body.seen.iter().map(|l| self.to(l)).collect();
                leads[row].push((at, lines));
            }
        }
        let numbered = (1..).zip(leads).filter(|(_, l)| !l.is_empty());
        let (numbers, leads): (Vec<usize>, Vec<Leads>) = numbered.unzip();
        let ways: Vec<Line> = picture.ways.iter().map(|w| self.to(w)).collect();
        let field = Field {
            area,
            list: self.list,
            outlines: &self.outlines,
            ways: &ways,
            radius,
            anywhere: size >= LARGEST,
        };
        let placed = balloons::place(&field, &leads, size + 1)?;
        Some(numbers.into_iter().zip(placed).collect())
    }
}

fn section(kind: SectionKind) -> LayoutSection {
    LayoutSection {
        kind,
        shaded: None,
        placed: None,
        lines: Vec::new(),
        rects: Vec::new(),
        texts: Vec::new(),
        overlay: Vec::new(),
    }
}

fn line([a, b]: Line, width: f64, kind: EdgeKind) -> LineP {
    LineP {
        x1: quantize(a.0),
        y1: quantize(a.1),
        x2: quantize(b.0),
        y2: quantize(b.1),
        width,
        kind,
    }
}

fn text(x: f64, y: f64, content: String) -> TextP {
    TextP {
        x: quantize(x),
        y: quantize(y),
        size: TEXT,
        content,
    }
}

fn balloon(number: usize, at: Balloon, radius: f64) -> LayoutSection {
    const DOT: f64 = 0.8;
    let Balloon { at, end } = at;
    let rim = along([at, end], radius / length([at, end]).max(radius));
    let content = number.to_string();
    // The three writers set it in three widths; this is the middle of the middle one.
    let half = 0.39 * text_width(&content, TEXT);
    let circle = |(x, y): Point, r, width| CircleP {
        x: quantize(x),
        y: quantize(y),
        r,
        width,
    };
    LayoutSection {
        lines: vec![line([rim, end], THIN, EdgeKind::Visible)],
        texts: vec![text(at.0 - half, at.1 + 0.43 * TEXT, content)],
        ..section(SectionKind::Balloon {
            number,
            circle: circle(at, radius, Some(EDGE_WIDTH)),
            end: circle(end, DOT, None),
        })
    }
}

/// The part list in one form: in one block of rows or several beside each other.
#[derive(Clone, Debug)]
struct Table {
    /// The rows of each block, with the lines of their names.
    blocks: Vec<Vec<(usize, Vec<String>)>>,
    /// The left edges of the count and the name in a block, and the width of it.
    tabs: [f64; 2],
    block: f64,
    w: f64,
    h: f64,
}

const HEAD: [&str; 3] = ["No", "Qty", "Part"];

impl Table {
    /// `wrap`: the most letters of a name in one line. `None`: it is higher than `room`, or it
    /// has not enough rows for so many blocks.
    fn new(
        picture: &Picture,
        notes: &[String],
        wrap: usize,
        blocks: usize,
        room: f64,
    ) -> Option<Table> {
        let rows: Vec<Vec<String>> = (picture.rows.iter().zip(notes))
            .map(|(r, note)| wrapped(&format!("{}{note}", r.name), wrap))
            .collect();
        let wide = |texts: &mut dyn Iterator<Item = &str>| {
            let wide = texts.map(|t| text_width(t, TEXT)).fold(0.0, f64::max);
            wide + 2.0 * PAD
        };
        let last = rows.len().to_string();
        let counts: Vec<String> = picture.rows.iter().map(|r| r.count.to_string()).collect();
        let first = wide(&mut [HEAD[0], &last].into_iter());
        let second = wide(&mut counts.iter().map(String::as_str).chain([HEAD[1]]));
        let names = rows.iter().flatten().map(String::as_str);
        let third = wide(&mut names.chain([HEAD[2]]));
        let tabs = [first, first + second];
        let block = first + second + third;

        // As low as so many blocks can be.
        let heights: Vec<f64> = rows.iter().map(|r| high(r.len())).collect();
        let all: f64 = heights.iter().sum();
        let steps = (0..).map(|i| all / blocks as f64 + f64::from(i) * LINE);
        let mut rooms = steps.take_while(|h| high(1) + h <= room);
        let split = rooms.find_map(|h| {
            let mut out: Vec<Vec<usize>> = vec![Vec::new()];
            let mut used = 0.0;
            for (i, own) in heights.iter().enumerate() {
                if used + own > h + 1e-6 && used > 0.0 {
                    out.push(Vec::new());
                    used = 0.0;
                }
                used += own;
                out.last_mut()?.push(i);
            }
            (out.len() <= blocks).then_some(out)
        })?;
        if split.len() < blocks {
            return None;
        }
        let of = |b: &Vec<usize>| b.iter().map(|i| heights[*i]).sum::<f64>();
        let h = high(1) + split.iter().map(of).fold(0.0, f64::max);
        Some(Table {
            blocks: (split.into_iter())
                .map(|b| b.into_iter().map(|i| (i, rows[i].clone())).collect())
                .collect(),
            tabs,
            block,
            w: block * blocks as f64,
            h,
        })
        .filter(|t| t.h <= room)
    }

    fn section(&self, picture: &Picture, notes: &[String], at: Rect) -> LayoutSection {
        debug_assert_eq!(picture.rows.len(), notes.len());
        let mut out = section(SectionKind::PartList);
        let right_of = |x: f64, content: &str| x - PAD - text_width(content, TEXT);
        for (block, left) in self.blocks.iter().zip(0..) {
            let left = at.x + f64::from(left) * self.block;
            let [count, name] = self.tabs.map(|t| left + t);
            let end = left + self.block;
            out.rects.push(RectP {
                x: quantize(left),
                y: quantize(at.y),
                w: quantize(self.block),
                h: quantize(self.h),
                width: FRAME_WIDTH,
            });
            let mut top = at.y;
            let mut row = |cells: [&str; 2], names: &[String]| {
                let base = |i: usize| top + PAD + 0.93 * TEXT + i as f64 * LINE;
                out.texts
                    .push(text(right_of(count, cells[0]), base(0), cells[0].into()));
                out.texts
                    .push(text(right_of(name, cells[1]), base(0), cells[1].into()));
                for (i, line) in names.iter().enumerate() {
                    out.texts.push(text(name + PAD, base(i), line.clone()));
                }
                top += high(names.len());
                out.lines
                    .push(line([(left, top), (end, top)], THIN, EdgeKind::Visible));
            };
            row([HEAD[0], HEAD[1]], &[HEAD[2].to_string()]);
            for (i, names) in block {
                let count = picture.rows[*i].count.to_string();
                row([&(i + 1).to_string(), &count], names);
            }
        }
        out
    }
}

/// The height of a row with so many lines.
fn high(lines: usize) -> f64 {
    lines.max(1) as f64 * LINE + PAD
}

/// As much of a line of the title block as has `room`, mm.
fn cut_off(row: String, room: f64) -> String {
    let fits = |s: &str| text_width(s, TEXT) <= room;
    if fits(&row) {
        return row;
    }
    let mut out = row;
    while !out.is_empty() && !fits(&format!("{out}...")) {
        out.pop();
    }
    format!("{out}...")
}

/// The lines of a body as far as paper shows them. The kernel cuts every curve into as many pieces
/// however small it is drawn, and nearly all lines of a machine with threads are smaller than what
/// a printer can do: those go from one point of a grid to another, and each only once.
fn printed(lines: impl Iterator<Item = Line>) -> Vec<Line> {
    let mut out: Vec<Line> = Vec::new();
    let mut fine: BTreeSet<[(i64, i64); 2]> = BTreeSet::new();
    let mut tiny: Option<Line> = None;
    for l in lines {
        if length(l) >= FINE {
            out.push(l);
            continue;
        }
        let mut ends = l.map(|(x, y)| ((x / FINE).round() as i64, (y / FINE).round() as i64));
        ends.sort_unstable();
        if ends[0] == ends[1] {
            tiny.get_or_insert(l);
        } else {
            fine.insert(ends);
        }
    }
    let point = |(x, y): (i64, i64)| (x as f64 * FINE, y as f64 * FINE);
    out.extend(fine.into_iter().map(|l| l.map(point)));
    // A body smaller than that is still a dot.
    if out.is_empty() {
        out.extend(tiny);
    }
    out
}

/// The words in lines of so many letters at most; a longer word is broken.
fn wrapped(text: &str, most: usize) -> Vec<String> {
    let letters = |s: &str| s.chars().count();
    let mut out: Vec<String> = Vec::new();
    let mut line = String::new();
    for word in text.split_whitespace() {
        let mut word = word.to_string();
        loop {
            let gap = usize::from(!line.is_empty());
            let room = most.saturating_sub(letters(&line) + gap);
            // Of a word that is broken not two letters alone at the end of a line.
            let whole = letters(&word) <= room;
            if whole || (letters(&word) > most && room > 3) {
                line.push_str(&" ".repeat(gap));
                line.extend(word.chars().take(room));
                word = word.chars().skip(room).collect();
            }
            if whole {
                break;
            }
            out.push(std::mem::take(&mut line));
        }
    }
    out.push(line);
    out
}
