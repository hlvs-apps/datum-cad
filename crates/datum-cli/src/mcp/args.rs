//! What the tools take. The field docs are the descriptions the agent reads in the JSON
//! schema, so they are written for it.

use datum_view_proto::{Camera, ColorBy, NamedView, SectionPlane};
use rmcp::schemars::{self, JsonSchema};
use serde::Deserialize;

#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct OpenArgs {
    /// The `.datum` file or module folder to show. Best an absolute path; a relative one
    /// counts from the folder this server was started in.
    pub design: String,
    /// Leave out to show what `fn main` emits, with the parameters of the whole design in the
    /// user's panel. A part function (`bracket` or `alias::bracket`) shows that part alone,
    /// with its own parameters.
    #[serde(default)]
    pub function: Option<String>,
    /// How the user should see it first, as in the `layout` tool.
    #[serde(default)]
    pub layout: Option<LayoutArgs>,
}

#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct NoArgs {}

#[derive(Clone, Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LayoutArgs {
    /// Hide these, with everything in them. Not together with `only`.
    #[serde(default)]
    pub hide: Vec<String>,
    /// Show only these parts, hide all others. Not together with `hide`.
    #[serde(default)]
    pub only: Vec<String>,
    /// Mark these so that the user sees them at once.
    #[serde(default)]
    pub highlight: Vec<String>,
    /// Look from this side. Leave out `view`, `frame` and `camera` to leave the user's
    /// camera where it is.
    #[serde(default)]
    pub view: Option<View>,
    /// Fill the picture with these; empty: with everything visible. Without `view`: seen
    /// from `iso`.
    #[serde(default)]
    pub frame: Vec<String>,
    /// An exact camera. Not together with `view` or `frame`.
    #[serde(default)]
    pub camera: Option<CameraArgs>,
    /// What the colours tell apart; `part` when left out.
    #[serde(default)]
    pub color_by: Option<Color>,
    /// Cut the model open with this plane.
    #[serde(default)]
    pub section: Option<PlaneArg>,
    /// Pull the parts of an assembly apart, from 0 (assembled) to 1 (all apart). Not together
    /// with `step` or `section`.
    #[serde(default)]
    pub explode: Option<f64>,
    /// With `explode`: what comes apart; `parts` when left out.
    #[serde(default)]
    pub explode_by: Option<ExplodeBy>,
    /// Show this step of the mounting, counted from 1 as the viewer's Mounting card lists them:
    /// what is in after it, without the parts that come later. Not together with `explode` or
    /// `section`.
    #[serde(default)]
    pub step: Option<i64>,
    /// With `step`: of which assembly, when the design emits several.
    #[serde(default)]
    pub step_of: Option<String>,
}

#[derive(Clone, Copy, Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ExplodeBy {
    /// Every part and bolt at once.
    Parts,
    /// Up to 0.5 the groups the source makes, each in one piece; from there on they open.
    Groups,
}

#[derive(Clone, Copy, Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum View {
    /// From front, right and above.
    Iso,
    /// From -Y.
    Front,
    /// From +Y.
    Back,
    /// From -X.
    Left,
    /// From +X.
    Right,
    /// From +Z.
    Top,
    /// From -Z.
    Bottom,
}

/// Where the iso view stands, seen from the model: in front, right and above.
const ISO: [f64; 3] = [1.0, -1.0, 1.0];

impl View {
    /// Where the camera stands, seen from the model.
    fn side(self) -> [f64; 3] {
        match self {
            View::Iso => ISO,
            View::Front => [0.0, -1.0, 0.0],
            View::Back => [0.0, 1.0, 0.0],
            View::Left => [-1.0, 0.0, 0.0],
            View::Right => [1.0, 0.0, 0.0],
            View::Top => [0.0, 0.0, 1.0],
            View::Bottom => [0.0, 0.0, -1.0],
        }
    }
}

impl LayoutArgs {
    pub fn cut(&self) -> Result<Option<SectionPlane>, String> {
        let side = match (&self.camera, self.view) {
            (Some(c), _) => [0, 1, 2].map(|i| c.eye[i] - c.target[i]),
            (None, view) => view.unwrap_or(View::Iso).side(),
        };
        self.section.as_ref().map(|s| s.plane(side)).transpose()
    }
}

impl RenderArgs {
    pub fn cut(&self) -> Result<Option<SectionPlane>, String> {
        let side = self.view.unwrap_or(View::Iso).side();
        self.section.as_ref().map(|s| s.plane(side)).transpose()
    }
}

impl From<View> for NamedView {
    fn from(v: View) -> Self {
        match v {
            View::Iso => NamedView::Iso,
            View::Front => NamedView::Front,
            View::Back => NamedView::Back,
            View::Left => NamedView::Left,
            View::Right => NamedView::Right,
            View::Top => NamedView::Top,
            View::Bottom => NamedView::Bottom,
        }
    }
}

#[derive(Clone, Copy, Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Color {
    /// A colour per part.
    Part,
    /// A colour per construction step (each bore, each block of a part).
    Feature,
    /// One neutral colour.
    Plain,
}

impl From<Color> for ColorBy {
    fn from(c: Color) -> Self {
        match c {
            Color::Part => ColorBy::Part,
            Color::Feature => ColorBy::Feature,
            Color::Plain => ColorBy::Plain,
        }
    }
}

#[derive(Clone, Copy, Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraArgs {
    /// Where the camera is, mm.
    pub eye: [f64; 3],
    /// What it looks at, mm.
    pub target: [f64; 3],
    /// Which direction is up in the picture; +Z when left out.
    #[serde(default)]
    pub up: Option<[f64; 3]>,
    /// The height of the picture at the target, mm.
    pub height: f64,
    /// `false` (the default): parallel projection.
    #[serde(default)]
    pub perspective: bool,
}

impl CameraArgs {
    pub fn camera(&self) -> Result<Camera, String> {
        let up = self.up.unwrap_or([0.0, 0.0, 1.0]);
        let dir = [0, 1, 2].map(|i| self.target[i] - self.eye[i]);
        let finite = [self.eye, self.target, up]
            .iter()
            .flatten()
            .all(|x| x.is_finite());
        if !finite || !(self.height.is_finite() && self.height > 0.0) {
            return Err(
                "camera: every number must be finite and height greater than 0 mm".to_string(),
            );
        }
        let cross = [
            dir[1] * up[2] - dir[2] * up[1],
            dir[2] * up[0] - dir[0] * up[2],
            dir[0] * up[1] - dir[1] * up[0],
        ];
        if norm(cross) <= 1e-9 * norm(dir).max(1.0) {
            return Err(
                "camera: eye and target must differ, and `up` must not point along the line \
                 between them (looking straight down, give up = [0, 1, 0])"
                    .to_string(),
            );
        }
        Ok(Camera {
            eye: self.eye,
            target: self.target,
            up,
            height: self.height,
            perspective: self.perspective,
        })
    }
}

/// A cutting plane: `"z=12.5"` (or x, y), or any plane as its normal and offset.
#[derive(Clone, Debug, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum PlaneArg {
    /// `x=…`, `y=…` or `z=…` in mm. What is on the camera's side of it is cut away, so that the
    /// cut can be seen: above z with the `top` view, below it with `bottom`. Without a camera
    /// in the call: as for `iso`, so right of x, in front of y, above z.
    Axis(String),
    /// The plane `normal · p = offset`; the side the normal points to is cut away, wherever
    /// the camera is. To remove what is BELOW z = 12.5: normal [0, 0, -1], offset -12.5.
    Exact { normal: [f64; 3], offset: f64 },
}

impl PlaneArg {
    /// The plane with a unit normal, which for an axis plane points to `side`.
    pub fn plane(&self, side: [f64; 3]) -> Result<SectionPlane, String> {
        match self {
            PlaneArg::Axis(text) => {
                let spec = datum_core::draw::parse_section_spec(text).map_err(|_| {
                    format!(
                        "`{text}` is not a plane: write x=…, y=… or z=… in mm (`z=12.5`), or \
                         {{\"normal\": [nx, ny, nz], \"offset\": d}}"
                    )
                })?;
                use datum_core::draw::SectionAxis::{X, Y, Z};
                let i = match spec.axis {
                    X => 0,
                    Y => 1,
                    Z => 2,
                };
                // A camera looking along the plane sees neither side better.
                let along = side[i].abs() <= 1e-6 * norm(side);
                let sign = if along { ISO[i] } else { side[i].signum() };
                let mut normal = [0.0; 3];
                normal[i] = sign;
                Ok(SectionPlane {
                    normal,
                    offset: sign * spec.offset,
                })
            }
            PlaneArg::Exact { normal, offset } => {
                let n = norm(*normal);
                if !n.is_finite() || n < 1e-9 || !offset.is_finite() {
                    return Err(
                        "the plane needs a normal that is not zero and a finite offset".to_string(),
                    );
                }
                Ok(SectionPlane {
                    normal: normal.map(|x| x / n),
                    offset: offset / n,
                })
            }
        }
    }
}

#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct InboxArgs {
    /// How long to wait for a message when there is none, in seconds; 50 when left out, at
    /// most 1500. 0 only looks.
    #[serde(default)]
    pub wait_seconds: Option<f64>,
    /// Only when a `<channel>` event from this server gave you one.
    #[serde(default)]
    pub push_code: Option<String>,
}

#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ReplyArgs {
    /// The number the message came with.
    pub message_id: u64,
    /// What the user reads under their message: what you changed, or your question.
    pub text: String,
}

#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct UserViewArgs {
    /// The number the message came with.
    pub message_id: u64,
    /// `false` (the default): only the parts the user selected something in. `true`:
    /// everything they saw, to see where the selected things are in the whole; what they had
    /// hidden stays hidden.
    #[serde(default)]
    pub others: bool,
    /// The first picture you want, counted from 1. Only for a message about more things than
    /// one answer has pictures: the answer says which are left.
    #[serde(default)]
    pub first: Option<usize>,
}

#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LookupArgs {
    /// The point in the design's coordinates, mm: [x, y, z].
    pub point: PointArg,
}

#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MeasureArgs {
    /// What to measure, or from where.
    pub a: TargetArg,
    /// To where. Leave out for the size of `a` itself (diameter, length, area, volume, box).
    #[serde(default)]
    pub b: Option<TargetArg>,
}

#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SectionArgs {
    pub plane: PlaneArg,
}

#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RenderArgs {
    /// One view; left out: top, iso, front and right together in one picture.
    #[serde(default)]
    pub view: Option<View>,
    /// What has a colour of its own; `part` when left out.
    #[serde(default)]
    pub color_by: RenderColor,
    /// Draw only these parts; empty: all, also those the user has hidden.
    #[serde(default)]
    pub parts: Vec<String>,
    /// Cut the model open with this plane first.
    #[serde(default)]
    pub section: Option<PlaneArg>,
}

#[derive(Clone, Copy, Debug, Default, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum RenderColor {
    /// Every part.
    #[default]
    Part,
    /// Every construction step (each bore, each block of a part).
    Feature,
}

/// One of: a part name (`2101_kopf`), a construction step's name (`bore_hole`), a source
/// line (`kopf.datum:42`), an id from an earlier answer (`face:12@3`, `edge:4@3`,
/// `node:7@3`), or a point ([x, y, z]).
#[derive(Clone, Debug, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum TargetArg {
    Point([f64; 3]),
    Named(String),
}

/// [x, y, z] in mm.
#[derive(Clone, Debug, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum PointArg {
    Point([f64; 3]),
    Text(String),
}

impl PointArg {
    pub fn point(&self) -> Result<[f64; 3], String> {
        match self {
            PointArg::Point(p) => Some(*p),
            PointArg::Text(t) => parse_point(t),
        }
        .filter(|p| p.iter().all(|x| x.is_finite()))
        .ok_or_else(|| "the point must be three numbers in mm: [x, y, z]".to_string())
    }
}

/// `10, 0, 5.5`, with or without brackets: some clients send arrays as text.
pub fn parse_point(text: &str) -> Option<[f64; 3]> {
    let inner = text.trim().trim_start_matches(['[', '(']);
    let inner = inner.trim_end_matches([']', ')']);
    let mut numbers = inner.split(',').map(|x| x.trim().parse::<f64>().ok());
    let point = [numbers.next()??, numbers.next()??, numbers.next()??];
    numbers.next().is_none().then_some(point)
}

pub fn norm(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_plane_is_an_axis_or_a_normal_of_any_length() {
        let axis = PlaneArg::Axis("z=12.5mm".into()).plane(ISO).unwrap();
        assert_eq!((axis.normal, axis.offset), ([0.0, 0.0, 1.0], 12.5));
        // 2z = 25 is the same plane.
        let scaled = PlaneArg::Exact {
            normal: [0.0, 0.0, 2.0],
            offset: 25.0,
        };
        assert_eq!(scaled.plane(ISO).unwrap(), axis);
        assert!(PlaneArg::Axis("5".into()).plane(ISO).is_err());
        let zero = PlaneArg::Exact {
            normal: [0.0; 3],
            offset: 1.0,
        };
        assert!(zero.plane(ISO).is_err());
    }

    /// Cutting away the far side would show nothing of the cut.
    #[test]
    fn an_axis_plane_takes_the_side_of_the_camera_away() {
        let cut = |view, plane: &str| {
            let section = Some(PlaneArg::Axis(plane.into()));
            let args = RenderArgs {
                view,
                section,
                ..RenderArgs::default()
            };
            let p = args.cut().unwrap().unwrap();
            (p.normal, p.offset)
        };
        assert_eq!(cut(Some(View::Front), "y=5"), ([0.0, -1.0, 0.0], -5.0));
        assert_eq!(cut(Some(View::Back), "y=5"), ([0.0, 1.0, 0.0], 5.0));
        assert_eq!(cut(None, "y=5"), ([0.0, -1.0, 0.0], -5.0));
        assert_eq!(cut(Some(View::Front), "z=5"), ([0.0, 0.0, 1.0], 5.0));
    }

    #[test]
    fn a_camera_that_shows_nothing_is_refused() {
        let camera = |eye, up, height| {
            CameraArgs {
                eye,
                target: [0.0; 3],
                up,
                height,
                perspective: false,
            }
            .camera()
        };
        assert!(camera([0.0, -100.0, 0.0], None, 50.0).is_ok());
        // Straight down needs another `up` than +Z.
        assert!(camera([0.0, 0.0, 100.0], None, 50.0).is_err());
        assert!(camera([0.0, 0.0, 100.0], Some([0.0, 1.0, 0.0]), 50.0).is_ok());
        assert!(camera([0.0; 3], None, 50.0).is_err());
        assert!(camera([0.0, -100.0, 0.0], None, 0.0).is_err());
    }

    #[test]
    fn points_arrive_as_arrays_or_as_text() {
        assert_eq!(parse_point("[10, 0,5.5]"), Some([10.0, 0.0, 5.5]));
        assert_eq!(parse_point("1,2"), None);
        assert_eq!(parse_point("1,2,3,4"), None);
        assert_eq!(parse_point("2101_kopf"), None);
    }
}
