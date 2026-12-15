//! The arrow on the cut plane, with which the user moves it: where it stands, what a drag on it
//! does, what it looks like.
//!
//! It stands on the plane and points to the side that was cut away. Its sizes are points of the
//! screen, so it is as large at every zoom. The point of it that was grabbed stays under the
//! pointer, along the arrow: [`Rail`] says which place along the normal the pointer is at.
//!
//! Seen almost along the normal the arrow would shrink to a dot, and a hair's breadth on the
//! screen would be centimetres. From [`STEEP`] on it leans over until, seen exactly along the
//! normal, it lies upright in the picture and a drag moves the plane as far as it is long.

use egui::{
    vec2, Color32, CursorIcon, Key, Painter, PointerButton, Pos2, Rect, Shape, Stroke, Vec2,
};

use super::camera::View;
use super::math::*;
use super::model::Model;
use super::overlay;
use super::pick::Picker;
use super::{gizmo, Look, Viewport};

/// How long it is seen from the side, and at least.
const LONG: f64 = 82.0;
const SHORT: f64 = 50.0;
const HEAD: f32 = 25.0;
/// Half the width of the head, of the shaft, and the radius of the foot.
const HEAD_WIDTH: f32 = 10.0;
const SHAFT_WIDTH: f32 = 3.25;
const FOOT: f64 = 9.0;
/// It is grabbed this near to its middle line: 12 points beside the head, more beside the shaft.
const REACH: f64 = 22.0;
/// The sine of the angle between the normal and the line of sight, from which on it leans.
const STEEP: f64 = 0.26;
/// It leans the way it points when the model is turned from there as one mostly does: to look
/// from above, or down from the top. Only so far on the other side it leans the other way.
const TURN: f64 = 0.08;
/// The way of the pointer counts so much with Shift.
const FINE: f64 = 0.1;
/// A press and release that moved less than this is no drag.
const STILL: f32 = 3.0;

/// Where the app wants the arrow and what it says.
#[derive(Clone, Debug, PartialEq)]
pub struct CutArrow {
    /// It stands here, moved onto the plane along the normal.
    pub at: Option<[f64; 3]>,
    /// Without `at` it stands in the middle of the cut surface one sees: of the part this node
    /// belongs to, if the plane cuts that.
    pub node: Option<u32>,
    /// Another number means another cut. As long as it is the same the arrow keeps its place.
    pub cut: u64,
    pub reading: Reading,
}

/// What the plane's place is called: a coordinate, or the depth below a face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// The offset of the plane that is called 0.
    pub zero: f64,
    /// The number grows against the normal.
    pub backwards: bool,
    pub before: &'static str,
    pub after: &'static str,
}

impl Reading {
    pub fn value(&self, offset: f64) -> f64 {
        let v = offset - self.zero;
        if self.backwards {
            -v + 0.0
        } else {
            v
        }
    }

    /// `12.40 mm deep`, `X 30.00 mm`.
    pub fn text(&self, offset: f64) -> String {
        let number = format!("{:.2}", self.value(offset));
        let number = if number == "-0.00" { "0.00" } else { &number };
        format!("{}{number} mm{}", self.before, self.after)
    }
}

/// What the user does to the cut plane with the arrow.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pull {
    /// The offset [`Look::section`] is to have. This frame already shows it.
    pub offset: f64,
    pub step: PullStep,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PullStep {
    /// The user has hold of it, moving or not.
    Held,
    LetGo,
    /// Esc: the plane is back where it was.
    Back,
}

/// The line along the normal on which the arrow moves, as the screen shows it.
pub struct Rail {
    middle: [f64; 2],
    /// Which way it goes on the screen, of length 1.
    pub dir: [f64; 2],
    /// How long something along the normal looks, against how long it is.
    pub slope: f64,
    place: Place,
}

/// How a place along `dir`, in points from the middle of the view, becomes mm along the normal.
enum Place {
    /// `(t * k - a) / (b - t * grows)`: exact, also where the line goes into the depth.
    Exact {
        k: f64,
        grows: f64,
        a: f64,
        b: f64,
        /// Where the line vanishes in the distance, or nearly.
        end: Option<f64>,
    },
    Leaning {
        start: f64,
        mm: f64,
    },
}

impl Rail {
    /// Through `base` along the unit vector `normal`; `None` when `base` is behind the eye.
    pub fn new(view: &View, size: [f64; 2], base: Vec3, normal: Vec3) -> Option<Rail> {
        let k = view.mm_per_point(base, size);
        if k.is_nan() || k <= 1e-12 {
            return None;
        }
        let middle = size.map(|s| 0.5 * s);
        let flat = |v: Vec3| [dot(v, view.right), -dot(v, view.up)];
        let (from, step) = (flat(sub(base, view.target)), flat(normal));
        // Along the normal a point of the screen covers so much more, per mm.
        let grows = -view.spread() * dot(normal, view.back) / size[1].max(1.0);
        let at = from.map(|x| x / k);
        let seen: [f64; 2] = std::array::from_fn(|i| step[i] - at[i] * grows);
        let slope = seen[0].hypot(seen[1]).min(1.0);
        let along = |v: [f64; 2], dir: [f64; 2]| v[0] * dir[0] + v[1] * dir[1];
        if slope < STEEP {
            // Up or down, but never against where it points, or it would pass through nothing.
            let to_user = dot(normal, view.back) > 0.0;
            let down = to_user == (normal[2].abs() < 0.7);
            let way = if seen[1] > if down { -TURN } else { TURN } {
                1.0
            } else {
                -1.0
            };
            let lean = [seen[0], seen[1] + way * (1.0 - slope / STEEP)];
            let length = lean[0].hypot(lean[1]);
            let dir = lean.map(|x| x / length);
            return Some(Rail {
                middle,
                dir,
                slope,
                place: Place::Leaning {
                    start: along(at, dir),
                    mm: k / length,
                },
            });
        }
        let dir = seen.map(|x| x / seen[0].hypot(seen[1]));
        let (a, b, start) = (along(from, dir), along(step, dir), along(at, dir));
        let end = (grows.abs() > 1e-15).then(|| (b - 0.05 * (b - start * grows)) / grows);
        Some(Rail {
            middle,
            dir,
            slope,
            place: Place::Exact {
                k,
                grows,
                a,
                b,
                end: end.filter(|e| (e - start) * grows > 0.0),
            },
        })
    }

    /// How far along the normal from `base`, mm, the place of the line nearest to `pos` is.
    pub fn along(&self, pos: [f64; 2]) -> f64 {
        let t: f64 = (0..2)
            .map(|i| (pos[i] - self.middle[i]) * self.dir[i])
            .sum();
        match self.place {
            Place::Leaning { start, mm } => (t - start) * mm,
            Place::Exact {
                k,
                grows,
                a,
                b,
                end,
            } => {
                let t = match end {
                    Some(end) if grows > 0.0 => t.min(end),
                    Some(end) => t.max(end),
                    None => t,
                };
                (t * k - a) / (b - t * grows)
            }
        }
    }
}

/// Where the arrow may be: within `view`, and clear of what lies over it. In points from the
/// corner of the view.
pub struct Room {
    pub view: Rect,
    pub covered: Vec<Rect>,
}

impl Room {
    /// How far an arrow from `foot` along `way` has to move to be in there.
    fn shift(&self, foot: Vec2, way: Vec2) -> Vec2 {
        let around = |foot: Vec2| {
            Rect::from_two_pos(foot.to_pos2(), (foot + way).to_pos2()).expand(HEAD_WIDTH + 4.0)
        };
        let view = self.view.shrink(4.0);
        let into = |b: Rect| {
            let low = (view.min - b.min).max(Vec2::ZERO);
            let high = (view.max - b.max).min(Vec2::ZERO);
            low + high
        };
        // Also from very far away, where `f32` has no halves any more.
        let mut at = foot + into(around(foot));
        at += into(around(at));
        // To the nearest place clear of them all. Out from under one it may get under the next,
        // so every way out is followed some steps.
        let mut places = vec![at];
        for _ in 0..4 {
            let over = |at: Vec2| {
                let b = around(at);
                self.covered
                    .iter()
                    .find(|c| c.intersects(b))
                    .map(|c| (*c, b))
            };
            let away = |p: &Vec2| (*p - at).length();
            let clear = places.iter().filter(|p| over(**p).is_none());
            if let Some(p) = clear.min_by(|p, q| away(p).total_cmp(&away(q))) {
                return *p - foot;
            }
            let hair = 1.0;
            let out = |p: Vec2| {
                let ways = over(p).map(|(c, b)| {
                    [
                        vec2(0.0, c.max.y - b.min.y + hair),
                        vec2(c.min.x - b.max.x - hair, 0.0),
                        vec2(c.max.x - b.min.x + hair, 0.0),
                        vec2(0.0, c.min.y - b.max.y - hair),
                    ]
                });
                ways.into_iter().flatten().map(move |w| p + w)
            };
            let next = places.iter().flat_map(|p| out(*p));
            places = next.filter(|p| view.contains_rect(around(*p))).collect();
        }
        at - foot
    }
}

/// The arrow as it is on the screen, in points from the corner of the view.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arrow {
    /// The point in space its foot is drawn at; usually on the plane.
    pub base: Vec3,
    pub foot: [f64; 2],
    pub tip: [f64; 2],
}

impl Arrow {
    /// The arrow of the plane with unit normal `normal` through `on`. It stands at `on`, or with
    /// `room` at the nearest place there is in that.
    pub fn new(
        view: &View,
        size: [f64; 2],
        on: Vec3,
        normal: Vec3,
        room: Option<&Room>,
    ) -> Option<Arrow> {
        let seen = view.project(on, size);
        let (on, foot) = match (seen, room) {
            (Some(foot), _) => (on, foot),
            // Behind the eye: on the line of sight, and from there to the edge it is beyond.
            (None, Some(_)) => {
                let d = sub(on, view.target);
                let far = 1e4 / length(d).max(1e-9);
                let side = [dot(d, view.right), -dot(d, view.up)];
                let foot = std::array::from_fn(|i| 0.5 * size[i] + far * side[i]);
                (view.target, foot)
            }
            (None, None) => return None,
        };
        let rail = Rail::new(view, size, on, normal)?;
        let long = (LONG * rail.slope).max(SHORT);
        let way = rail.dir.map(|x| x * long);
        let shift = room.map_or(Vec2::ZERO, |r| r.shift(points(foot), points(way)));
        let moved = [foot[0] + f64::from(shift.x), foot[1] + f64::from(shift.y)];
        let base = if shift == Vec2::ZERO {
            on
        } else {
            below(view, size, moved, on, normal)
        };
        Some(Arrow {
            base,
            foot: moved,
            tip: std::array::from_fn(|i| moved[i] + way[i]),
        })
    }

    /// Whether a press there takes hold of it.
    pub fn grabs(&self, pos: [f64; 2]) -> bool {
        let d = [0, 1].map(|i| self.tip[i] - self.foot[i]);
        let w = [0, 1].map(|i| pos[i] - self.foot[i]);
        let t = ((w[0] * d[0] + w[1] * d[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0.0, 1.0);
        (w[0] - t * d[0]).hypot(w[1] - t * d[1]) <= REACH
    }

    /// The cursor that says which way it moves.
    fn cursor(&self) -> CursorIcon {
        let angle = (self.foot[1] - self.tip[1]).atan2(self.tip[0] - self.foot[0]);
        let eighths = (angle / std::f64::consts::FRAC_PI_4)
            .round()
            .rem_euclid(4.0);
        [
            CursorIcon::ResizeHorizontal,
            CursorIcon::ResizeNeSw,
            CursorIcon::ResizeVertical,
            CursorIcon::ResizeNwSe,
        ][eighths as usize % 4]
    }
}

fn points(p: [f64; 2]) -> Vec2 {
    vec2(p[0] as f32, p[1] as f32)
}

/// What of the plane through `on` is at a position of the view. Where the plane is seen from the
/// side: what is there as deep as `on`.
fn below(view: &View, size: [f64; 2], pos: [f64; 2], on: Vec3, normal: Vec3) -> Vec3 {
    let ray = view.ray(pos, size);
    let way = sub(on, ray.origin);
    let down = dot(ray.dir, normal);
    let t = dot(way, normal) / down;
    let sane = !view.perspective || (t > 0.0 && t < 20.0 * view.distance());
    if down.abs() > 0.05 && sane {
        return ray.at(t);
    }
    ray.at(dot(way, view.back) / dot(ray.dir, view.back))
}

/// Where the arrow stands when nothing else says so: in the middle of the cut surface one sees
/// in `room`, only that of `body` if it is there, and always on material.
fn middle_of_cut(picker: &Picker, room: Rect, body: Option<u32>) -> Option<Vec3> {
    const ACROSS: i32 = 40;
    const DOWN: i32 = 26;
    let section = picker.section?;
    let model = picker.model;
    let mut seen: Vec<([f64; 2], u32, Vec3)> = Vec::new();
    for row in 0..DOWN {
        for column in 0..ACROSS {
            let part = |i: i32, of: i32| (f64::from(i) + 0.5) / f64::from(of);
            let pos = [
                f64::from(room.min.x) + f64::from(room.width()) * part(column, ACROSS),
                f64::from(room.min.y) + f64::from(room.height()) * part(row, DOWN),
            ];
            let ray = picker.view.ray(pos, picker.size);
            if let Some(hit) = picker.surface(&ray).filter(|s| s.cut) {
                seen.push((pos, model.face_body[hit.face as usize], ray.at(hit.t)));
            }
        }
    }
    if seen.is_empty() {
        // Too thin for that: then somewhere on its outline.
        for body in &section.bodies {
            for line in &section.lines[body.lines.clone()] {
                let p = section.point([0, 1].map(|k| 0.5 * (line.a[k] + line.b[k])));
                let pos = picker.view.project(p, picker.size);
                if let Some(pos) = pos.filter(|p| room.contains(points(*p).to_pos2())) {
                    seen.push((pos, body.node, p));
                }
            }
        }
    }
    if seen.iter().any(|s| Some(s.1) == body) {
        seen.retain(|s| Some(s.1) == body);
    }
    let count = seen.len().max(1) as f64;
    let middle = [0, 1].map(|k| seen.iter().map(|s| s.0[k]).sum::<f64>() / count);
    // There itself, unless that is a hole or between two parts.
    let ray = picker.view.ray(middle, picker.size);
    if let Some(hit) = picker.surface(&ray).filter(|s| s.cut) {
        let of = model.face_body[hit.face as usize];
        if seen.iter().any(|s| s.1 == of) {
            return Some(ray.at(hit.t));
        }
    }
    let off = |s: &([f64; 2], u32, Vec3)| (s.0[0] - middle[0]).hypot(s.0[1] - middle[1]);
    seen.iter()
        .min_by(|a, b| off(a).total_cmp(&off(b)))
        .map(|s| s.2)
}

/// The middle of what `model` shows.
fn middle_of(model: &Model, shown: &[bool]) -> Vec3 {
    let mut all = Aabb::EMPTY;
    let faces = model.face_box.iter().zip(shown).filter(|(_, s)| **s);
    faces.for_each(|(b, _)| all.merge(b));
    if all.is_empty() {
        return [0.0; 3];
    }
    all.center()
}

/// The user has hold of the arrow.
pub(super) struct Held {
    /// The line it moves along goes through here.
    base: Vec3,
    /// The plane as it was, and as it was last reported.
    from: f64,
    offset: f64,
    normal: Vec3,
    /// How far it came, mm.
    moved: f64,
    press: Pos2,
    last: Pos2,
    drags: bool,
    /// Given up. Until the button is up nothing else may take this press for its own.
    over: bool,
}

/// What the widget keeps about the arrow.
#[derive(Default)]
pub(super) struct Stand {
    held: Option<Held>,
    /// Of which cut, and where.
    place: Option<(u64, Vec3)>,
    /// As it was drawn last.
    drawn: Option<Arrow>,
}

impl Stand {
    /// The pointer is busy with the arrow, so nothing else may react to it.
    pub fn held(&self) -> bool {
        self.held.is_some()
    }

    pub fn grabs(&self, pos: [f64; 2]) -> bool {
        self.drawn.is_some_and(|a| a.grabs(pos))
    }
}

impl Viewport {
    /// Take hold of the arrow, move the plane with it, let go. `response` is that of the whole
    /// view: the arrow is a place in it, so what lies over the view is over the arrow too.
    pub(super) fn pull(
        &mut self,
        ui: &egui::Ui,
        response: &egui::Response,
        rect: Rect,
        look: &Look,
    ) -> Option<Pull> {
        let size = [f64::from(rect.width()), f64::from(rect.height())];
        let at = |p: Pos2| [f64::from(p.x - rect.min.x), f64::from(p.y - rect.min.y)];
        let (pos, origin, down, shift, escape) = ui.input(|i| {
            (
                i.pointer.interact_pos(),
                i.pointer.press_origin(),
                i.pointer.primary_down(),
                i.modifiers.shift,
                i.key_pressed(Key::Escape),
            )
        });
        let section = look.section.filter(|_| look.arrow.is_some());

        if self.stand.held.is_none() {
            // Ctrl + the left button is the right one on a Mac.
            let mac = ui.ctx().os().is_mac();
            let pressed = ui.input(|i| {
                i.raw.events.iter().any(|e| {
                    matches!(e, egui::Event::PointerButton {
                        button: PointerButton::Primary,
                        pressed: true,
                        modifiers,
                        ..
                    } if !(mac && modifiers.ctrl))
                })
            });
            let arrow = self
                .stand
                .drawn
                .filter(|_| pressed && down && response.is_pointer_button_down_on())
                .filter(|_| self.drag.is_none())?;
            let press = origin.filter(|p| arrow.grabs(at(*p)))?;
            let plane = section?;
            let fitted = self.fitted && self.motion.is_none();
            self.stop();
            // It is the cut that is moved, not the camera.
            self.fitted = fitted;
            self.stand.held = Some(Held {
                base: arrow.base,
                from: plane.offset,
                offset: plane.offset,
                normal: plane.normal,
                moved: 0.0,
                press,
                last: press,
                drags: false,
                over: false,
            });
        }

        let held = self.stand.held.as_mut()?;
        let same = section.is_some_and(|s| s.normal == held.normal && s.offset == held.offset);
        if held.over || !same {
            // Given up, or the cut became another one meanwhile.
            held.over = true;
            if !down {
                self.stand.held = None;
                ui.ctx().request_repaint();
            }
            return None;
        }
        if escape {
            held.over = true;
            return Some(Pull {
                offset: held.from,
                step: PullStep::Back,
            });
        }
        let pos = pos.unwrap_or(held.last);
        held.drags |= (pos - held.press).length() > STILL;
        if held.drags && pos != held.last {
            let scale = length(held.normal);
            let normal = unit(held.normal)?;
            if let Some(rail) = Rail::new(&self.camera, size, held.base, normal) {
                let way = rail.along(at(pos)) - rail.along(at(held.last));
                held.moved += way * if shift { FINE } else { 1.0 };
                held.offset = held.from + held.moved * scale;
            }
            held.last = pos;
        }
        let pull = Pull {
            offset: held.offset,
            step: if down {
                PullStep::Held
            } else {
                PullStep::LetGo
            },
        };
        if !down {
            if let (true, Some(normal), Some(place)) =
                (held.drags, unit(held.normal), &mut self.stand.place)
            {
                // It stays where the user put it, also if it came from the edge of the view.
                place.1 = along(held.base, normal, held.moved);
            }
            self.stand.held = None;
            ui.ctx().request_repaint();
        }
        Some(pull)
    }

    /// Put the arrow where it belongs with this camera.
    pub(super) fn place_arrow(&mut self, ui: &egui::Ui, rect: Rect, size: [f64; 2], look: &Look) {
        self.stand.drawn = None;
        let Some((wanted, cut)) = look
            .arrow
            .as_ref()
            .zip(self.seen.as_ref().and_then(|s| s.shown.cut))
        else {
            self.stand.place = None;
            return;
        };
        let held = self.stand.held.as_ref().filter(|h| h.drags && !h.over);
        if let Some(h) = held {
            // Wherever the pointer takes it.
            let base = along(h.base, cut.normal, h.moved);
            self.stand.drawn = Arrow::new(&self.camera, size, base, cut.normal, None);
            return;
        }
        let local = Rect::from_min_size(Pos2::ZERO, rect.size());
        let kept = self.stand.place.filter(|(of, _)| *of == wanted.cut);
        let place = match (kept, wanted.at) {
            (Some((_, p)), _) | (None, Some(p)) => p,
            (None, None) => {
                // Where it will be seen once the camera has arrived.
                let goal = self.goal();
                let mut room = look.open(local);
                room.min.y += look.covered.top.min(0.5 * room.height());
                let found = self.picker(size).and_then(|p| {
                    let body = wanted.node.and_then(|n| p.model.node_body.get(n as usize));
                    let seen = Picker { view: &goal, ..p };
                    middle_of_cut(&seen, room.shrink(30.0), body.copied())
                });
                let all = || {
                    let seen = self.seen.as_ref()?;
                    Some(middle_of(self.model.as_ref()?, &seen.shown.faces))
                };
                found.or_else(all).unwrap_or(self.camera.target)
            }
        };
        self.stand.place = Some((wanted.cut, place));
        let on = along(place, cut.normal, -cut.height(place));

        let cards = ui.ctx().memory(|m| {
            let card =
                |l: &egui::LayerId| l.order == egui::Order::Middle && m.areas().is_visible(l);
            let cards = m.layer_ids().filter(card);
            cards.filter_map(|l| m.area_rect(l.id)).collect::<Vec<_>>()
        });
        let over = cards.into_iter().chain(gizmo::area(look.open(rect)));
        let room = Room {
            view: local,
            covered: over.map(|r| r.translate(-rect.min.to_vec2())).collect(),
        };
        self.stand.drawn = Arrow::new(&self.camera, size, on, cut.normal, Some(&room));
    }

    /// `hovered`: the pointer is on it.
    pub(super) fn paint_arrow(
        &self,
        painter: &Painter,
        rect: Rect,
        look: &Look,
        hovered: bool,
        dark: bool,
    ) {
        let (Some(arrow), Some(wanted), Some(plane)) =
            (&self.stand.drawn, &look.arrow, &look.section)
        else {
            return;
        };
        let held = self.stand.held.as_ref().is_some_and(|h| !h.over);
        if held || hovered {
            painter.ctx().set_cursor_icon(arrow.cursor());
        }
        let text = (held || hovered).then(|| wanted.reading.text(plane.offset));
        let normal = unit(plane.normal).unwrap_or([0.0, 0.0, 1.0]);
        paint(
            painter,
            rect,
            arrow,
            &self.camera,
            normal,
            held || hovered,
            dark,
        );
        if let Some(text) = text {
            label(painter, rect, arrow, text, dark);
        }
    }
}

fn paint(
    painter: &Painter,
    rect: Rect,
    arrow: &Arrow,
    view: &View,
    normal: Vec3,
    strong: bool,
    dark: bool,
) {
    // A deeper blue than that of a selection, and the rim keeps the two apart.
    let fill = if strong {
        Color32::from_rgb(82, 164, 255)
    } else {
        Color32::from_rgb(22, 96, 208)
    };
    let (rim, shade) = (
        Color32::WHITE,
        Color32::from_black_alpha(if dark { 140 } else { 90 }),
    );
    let place = |p: [f64; 2]| rect.min + points(p);
    let (foot, tip) = (place(arrow.foot), place(arrow.tip));
    let dir = (tip - foot).normalized();
    let side = dir.rot90();
    let neck = tip - dir * HEAD;

    // A disc on the plane, so one sees what it stands on. Seen from the side it is a line.
    let (u, v) = plane_axes(normal);
    let disc: Vec<Pos2> = (0..32)
        .map(|i| {
            let (s, c) = (f64::from(i) / 32.0 * std::f64::consts::TAU).sin_cos();
            let p = add(scale(u, c * FOOT), scale(v, s * FOOT));
            foot + points([dot(p, view.right), -dot(p, view.up)])
        })
        .collect();
    let plate = |grown: f32, color| {
        painter.add(Shape::convex_polygon(
            disc.clone(),
            color,
            Stroke::new(2.0 * grown + 1.0, color),
        ));
    };

    let head = |grown: f32| {
        // Grown by as much on every side.
        let w = HEAD_WIDTH + grown * 1.5;
        let (front, back) = (grown * 2.6, grown);
        vec![
            tip + dir * front,
            neck - dir * back + side * w,
            neck - dir * back - side * w,
        ]
    };
    let shaft = |width: f32, color| {
        painter.line_segment([foot, neck], Stroke::new(2.0 * width, color));
    };
    // From the outside in: a thin shade for light grounds, a white rim for dark and blue ones.
    for (grown, color) in [(2.75, shade), (1.75, rim), (0.0, fill)] {
        plate(grown, color);
        shaft(SHAFT_WIDTH + grown, color);
        painter.add(Shape::convex_polygon(head(grown), color, Stroke::NONE));
    }
}

/// Where the plane is, beside the arrow and never under the pointer that is on it.
fn label(painter: &Painter, rect: Rect, arrow: &Arrow, text: String, dark: bool) {
    let place = |p: [f64; 2]| rect.min + points(p);
    let (foot, tip) = (place(arrow.foot), place(arrow.tip));
    let middle = foot + (tip - foot) * 0.6;
    let text = overlay::Label::new(painter, text, dark);
    let size = text.size();
    let side = (tip - foot).normalized().rot90();
    let right = if side.x < 0.0 { -side } else { side };
    let off = 0.5 * ((right.x * size.x).abs() + (right.y * size.y).abs()) + 20.0;
    let free = painter.clip_rect().shrink(4.0);
    let there = |way: Vec2| Rect::from_center_size(middle + way * off, size);
    let beside = [there(right), there(-right)]
        .into_iter()
        .find(|b| free.contains_rect(*b))
        .unwrap_or(there(right));
    text.paint(painter, overlay::within(beside, free), None);
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;
    use std::sync::Arc as Shared;

    use datum_view_proto::SectionPlane;

    use super::super::demo::{self, Builder};
    use super::super::model::Shown;
    use super::super::section::Section;
    use super::*;

    const SIZE: [f64; 2] = [800.0, 600.0];

    fn view(from: Vec3, height: f64, perspective: bool) -> View {
        View {
            target: [3.0, -2.0, 7.0],
            height,
            perspective,
            ..View::default()
        }
        .looking_from(from)
    }

    const NORMALS: [Vec3; 4] = [
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
        [0.6, -0.8, 0.0],
        [-0.48, 0.6, 0.64],
    ];

    /// From where a point of the line is seen, also from beside it, comes back how far it is.
    #[test]
    fn a_place_on_the_screen_is_a_place_along_the_normal() {
        let mut steep = 0;
        for perspective in [false, true] {
            for from in [[1.0, -1.0, 1.0], [0.2, -1.0, 0.1], [-1.0, 0.3, -2.0]] {
                for normal in NORMALS {
                    let v = view(from, 90.0, perspective);
                    let base = [10.0, -20.0, 15.0];
                    let rail = Rail::new(&v, SIZE, base, normal).unwrap();
                    if rail.slope < STEEP {
                        steep += 1;
                        continue;
                    }
                    for way in [-30.0, -1.5, 0.0, 0.01, 4.0, 45.0] {
                        let p = v.project(along(base, normal, way), SIZE).unwrap();
                        for off in [0.0, -7.0, 60.0] {
                            let beside = [p[0] - rail.dir[1] * off, p[1] + rail.dir[0] * off];
                            let back = rail.along(beside);
                            assert!(
                                (back - way).abs() < 1e-9 * (1.0 + way.abs()) + 1e-9,
                                "{from:?} {normal:?} {way} {off}: {back}"
                            );
                        }
                    }
                }
            }
        }
        assert!(steep < 6);
    }

    /// Turning the model from the side to straight along the normal: a point on the screen is
    /// never worth much more than it is at [`STEEP`], changes without a jump, and in the end is as
    /// long as it looks, upwards.
    #[test]
    fn the_steeper_it_is_seen_the_more_it_leans() {
        let normal = [0.0, 0.0, 1.0];
        for perspective in [false, true] {
            for azimuth in [0.0_f64, 1.0, 4.0] {
                let mut before: Option<f64> = None;
                for i in 0..=900 {
                    let tilt = (f64::from(i) / 10.0).to_radians();
                    let from = [
                        tilt.cos() * azimuth.sin(),
                        -tilt.cos() * azimuth.cos(),
                        tilt.sin(),
                    ];
                    let v = view(from, 60.0, perspective);
                    let rail = Rail::new(&v, SIZE, v.target, normal).unwrap();
                    let mm = 60.0 / SIZE[1];
                    let on = [0, 1].map(|k| 0.5 * SIZE[k] + rail.dir[k]);
                    let worth = rail.along(on) / mm;
                    assert!((0.99..1.02 / STEEP).contains(&worth), "{tilt}: {worth}");
                    if let Some(b) = before {
                        assert!((worth / b - 1.0).abs() < 0.06, "{tilt}: {b} {worth}");
                    }
                    before = Some(worth);
                    assert!(rail.dir[1] < 1e-9, "it points up: {:?}", rail.dir);
                    if i == 900 {
                        assert!((worth - 1.0).abs() < 1e-2 && rail.dir[1] < -0.999);
                    }
                }
            }
        }
    }

    /// From the front, to look from above or a little from below: it does not turn around, and it
    /// does in no place where one would see it jump the whole way for nothing.
    #[test]
    fn from_the_front_it_keeps_its_direction() {
        for (normal, down) in [([0.0, -1.0, 0.0], 1.0), ([0.0, 1.0, 0.0], -1.0)] {
            for perspective in [false, true] {
                for i in -40..=900 {
                    let tilt = (f64::from(i) / 10.0).to_radians();
                    let v = view([0.0, -tilt.cos(), tilt.sin()], 60.0, perspective);
                    let rail = Rail::new(&v, SIZE, v.target, normal).unwrap();
                    assert!(rail.dir[1] * down > 0.999, "{normal:?} {i}: {:?}", rail.dir);
                    let on = [0, 1].map(|k| 0.5 * SIZE[k] + rail.dir[k]);
                    let worth = rail.along(on) * SIZE[1] / 60.0;
                    assert!((0.99..1.02 / STEEP).contains(&worth), "{i}: {worth}");
                }
            }
        }
    }

    /// Where the line runs into the distance a pointer beyond its vanishing point must not send
    /// the plane anywhere odd: further along is never less far.
    #[test]
    fn beyond_the_vanishing_point_the_plane_stays_in_front() {
        let v = view([1.0, -1.0, 1.0], 60.0, true);
        for normal in NORMALS {
            let rail = Rail::new(&v, SIZE, v.target, normal).unwrap();
            let mut before = f64::NEG_INFINITY;
            for i in -4000..4000 {
                let t = f64::from(i) * 2.0;
                let at = rail.along([0, 1].map(|k| 0.5 * SIZE[k] + t * rail.dir[k]));
                assert!(
                    at.is_finite() && at >= before,
                    "{normal:?} {t}: {before} {at}"
                );
                before = at;
            }
        }
        let behind = along(v.eye(), v.back, 1.0);
        assert!(Rail::new(&v, SIZE, behind, NORMALS[0]).is_none());
    }

    #[test]
    fn it_is_as_large_at_every_zoom() {
        let length = |a: &Arrow| (a.tip[0] - a.foot[0]).hypot(a.tip[1] - a.foot[1]);
        for perspective in [false, true] {
            for height in [0.01, 3.0, 800.0, 1e6] {
                let v = view([1.0, -0.2, 0.3], height, perspective);
                let new = |normal| Arrow::new(&v, SIZE, v.target, normal, None).unwrap();
                let side = length(&new([0.0, 1.0, 0.0]));
                assert!((0.95 * LONG..=LONG).contains(&side), "{height}: {side}");
                // Nearly end on it keeps a size one can grab.
                assert_eq!(length(&new(v.back)).round(), SHORT);
            }
        }
    }

    /// Wherever its place is, also far outside or behind the eye: the arrow is in the view, not
    /// under the tools, and stands on the plane.
    #[test]
    fn it_is_always_within_reach() {
        let tools = Rect::from_min_max(Pos2::new(200.0, 8.0), Pos2::new(640.0, 100.0));
        let cube = Rect::from_min_max(Pos2::new(660.0, 4.0), Pos2::new(796.0, 134.0));
        let window = Rect::from_min_size(Pos2::ZERO, vec2(800.0, 600.0));
        let room = Room {
            view: window,
            covered: vec![tools, cube],
        };
        let mut moved = 0;
        for perspective in [false, true] {
            let v = view([1.0, -1.0, 0.8], 60.0, perspective);
            for normal in NORMALS {
                for i in 0..400 {
                    // Points all around, up to a thousand times as far as one sees.
                    let a = f64::from(i) * 2.4;
                    let far = 1.02_f64.powi(i) * 0.5;
                    let (s, c) = a.sin_cos();
                    let on = add(v.target, [far * c, far * s, far * (0.7 * a).sin()]);
                    let a = Arrow::new(&v, SIZE, on, normal, Some(&room)).unwrap();
                    let around =
                        Rect::from_two_pos(points(a.foot).to_pos2(), points(a.tip).to_pos2());
                    assert!(window.contains_rect(around), "{normal:?} {i}: {around}");
                    assert!(!around.intersects(tools) && !around.intersects(cube));
                    // Drawn where its base is, so a drag begins there.
                    let seen = v.project(a.base, SIZE).unwrap();
                    assert!((seen[0] - a.foot[0]).hypot(seen[1] - a.foot[1]) < 1e-3);
                    moved += i32::from(a.base != on);
                    let free = Arrow::new(&v, SIZE, on, normal, None);
                    if a.base == on {
                        assert_eq!(free, Some(a));
                    }
                }
            }
        }
        assert!((500..3000).contains(&moved), "{moved}");
    }

    /// Two blocks 20 wide, the right one with a smaller one hidden in it, cut at half height.
    fn middle(hidden: &[u32], room: Rect, from: Vec3, part: Option<u32>) -> Vec3 {
        let mut b = Builder::default();
        b.block("left", [-50.0, -10.0, 0.0], [-30.0, 10.0, 20.0]);
        b.block("right", [10.0, -10.0, 0.0], [50.0, 10.0, 20.0]);
        let model = Model::new(Shared::new(b.finish("")));
        let plane = SectionPlane {
            normal: [0.0, 0.0, 1.0],
            offset: 10.0,
        };
        let hidden: BTreeSet<u32> = hidden.iter().copied().collect();
        let shown = Shown::new(&model, &hidden, Some(&plane));
        let section = Section::new(&model, &shown);
        let v = View {
            target: [0.0, 0.0, 10.0],
            height: 120.0,
            ..View::default()
        }
        .looking_from(from);
        let picker = Picker {
            model: &model,
            shown: &shown,
            section: section.as_ref(),
            view: &v,
            size: SIZE,
        };
        middle_of_cut(&picker, room, part).unwrap()
    }

    #[test]
    fn without_a_click_it_stands_in_the_middle_of_the_cut_one_sees() {
        let all = Rect::from_min_size(Pos2::ZERO, vec2(800.0, 600.0));
        let above = [0.0, 0.0, 1.0];
        let close = |p: Vec3, q: Vec3, by: f64| assert!(length(sub(p, q)) < by, "{p:?} {q:?}");
        // Of both together it would be in the gap: the nearest material to that.
        let p = middle(&[], all, above, None);
        assert!(p[0] > 9.9 && p[0] < 15.0 && p[1].abs() < 3.0, "{p:?}");
        close(middle(&[], all, above, Some(0)), [-40.0, 0.0, 10.0], 3.0);
        close(middle(&[], all, above, Some(1)), [30.0, 0.0, 10.0], 3.0);
        close(middle(&[0], all, above, Some(0)), [30.0, 0.0, 10.0], 3.0);
        // Only a part of it is in the picture: the right half, up to x = 30.
        let room = Rect::from_min_max(all.min, Pos2::new(550.0, 600.0));
        close(middle(&[0], room, above, None), [20.0, 0.0, 10.0], 3.0);
        // From the side it is a line, and from below one sees none of it.
        for from in [[0.0, -1.0, 0.0], [0.3, -0.3, -1.0]] {
            let p = middle(&[], all, from, Some(1));
            assert!((p[2] - 10.0).abs() < 1e-3 && p[0] >= 9.9, "{p:?}");
        }
    }

    #[test]
    fn a_machine_is_cut_somewhere_on_material() {
        let model = Model::new(Shared::new(demo::machine()));
        let plane = SectionPlane {
            normal: [1.0, 0.0, 0.0],
            offset: 0.0,
        };
        let shown = Shown::new(&model, &BTreeSet::new(), Some(&plane));
        let section = Section::new(&model, &shown);
        let v = view([1.0, -1.0, 1.0], 200.0, false);
        let picker = Picker {
            model: &model,
            shown: &shown,
            section: section.as_ref(),
            view: &v,
            size: SIZE,
        };
        let all = Rect::from_min_size(Pos2::ZERO, vec2(800.0, 600.0));
        let p = middle_of_cut(&picker, all, None).unwrap();
        assert!(section.as_ref().unwrap().at(p).is_some(), "{p:?}");
    }

    #[test]
    fn the_number_is_said_in_words() {
        let reading = |zero, backwards, before, after| Reading {
            zero,
            backwards,
            before,
            after,
        };
        let x = reading(0.0, false, "X ", "");
        assert_eq!(x.text(-173.7249), "X -173.72 mm");
        assert_eq!(x.text(-0.001), "X 0.00 mm");
        let deep = reading(20.0, true, "", " deep");
        assert_eq!(deep.text(7.6), "12.40 mm deep");
        assert_eq!(deep.text(20.0), "0.00 mm deep");
    }
}
