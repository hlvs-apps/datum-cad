// The 3D view. Keeps to what WebGL2 can do: one uniform block, state in small integer
// textures read in the vertex shader, no storage buffers, no sample shading.
//
// Positions come in scene coordinates and are first made relative to `origin` (near the
// camera's target), which keeps f32 exact enough at every zoom.

struct Frame {
    clip: mat4x4<f32>,
    // Unit axes of the picture. w: near distance.
    right: vec4<f32>,
    // w: how far edges are lifted towards the viewer, px.
    up: vec4<f32>,
    // Towards the viewer. w: mm per px and mm of depth; 0 when orthographic.
    back: vec4<f32>,
    // w: mm per px when orthographic.
    origin: vec4<f32>,
    // Relative to origin. w: distance between hatch lines, mm.
    eye: vec4<f32>,
    // Picture size in px. z: px per point. w: 1 when something is marked.
    size: vec4<f32>,
    // Plane normal, w: its offset relative to origin.
    cut: vec4<f32>,
    // x: 1 with a cut plane, y: what counts as on it (mm), z: 1 for a stale scene, w: 1 when
    // some body is not in its place.
    flags: vec4<f32>,
    edge: vec4<f32>,
    selected: vec4<f32>,
    marked: vec4<f32>,
    hovered: vec4<f32>,
    moving: vec4<f32>,
    // w: how much the light is spread, up to 1, where all sides are lit alike.
    top: vec4<f32>,
    bottom: vec4<f32>,
    // The axes of the grid. w: where its origin is along them, relative to origin.
    grid_u: vec4<f32>,
    grid_v: vec4<f32>,
    // w: its offset relative to origin.
    grid_normal: vec4<f32>,
    // Where some line across u and some line across v is, and the distance between two. w: 1
    // when it goes over a face in the same place, -1 when the face goes over it.
    grid_steps: vec4<f32>,
    // The sines of the angles between which it fades at the edge, the depths between which it
    // fades at the horizon.
    grid_fade: vec4<f32>,
    grid_ink: vec4<f32>,
    // The lines along u and v through the origin.
    grid_x: vec4<f32>,
    grid_y: vec4<f32>,
}

@group(0) @binding(0) var<uniform> frame: Frame;
// Per face / edge: colour, and flags in the last channel.
@group(0) @binding(1) var face_state: texture_2d<u32>;
@group(0) @binding(2) var edge_state: texture_2d<u32>;
// Per face / edge: which body it is of.
@group(0) @binding(3) var face_body: texture_2d<u32>;
@group(0) @binding(4) var edge_body: texture_2d<u32>;
// Two per body: how it is turned (a quaternion), then how far it is shifted, and 1 when it is not
// in its place.
@group(0) @binding(5) var poses: texture_2d<f32>;

const HIDDEN: u32 = 1u;
const SELECTED: u32 = 2u;
const HOVERED: u32 = 4u;
const MARKED: u32 = 8u;
const SMOOTH: u32 = 16u;
const MOVING: u32 = 32u;
// Only for edges.
const OUTLINE: u32 = 64u;
const NO_BODY: u32 = 0xffffffffu;
// Only for caps, which are never hidden.
const FLIP: u32 = 1u;
const STATE_WIDTH: u32 = 2048u;

// Outside of the picture whatever the camera: the triangle vanishes.
const GONE: vec4<f32> = vec4<f32>(2.0, 2.0, 2.0, 1.0);

fn slot(i: u32) -> vec2<i32> {
    return vec2<i32>(i32(i % STATE_WIDTH), i32(i / STATE_WIDTH));
}

struct Pose {
    turn: vec4<f32>,
    shift: vec4<f32>,
}

fn pose_of(body: u32) -> Pose {
    if body == NO_BODY {
        return Pose(vec4<f32>(0.0, 0.0, 0.0, 1.0), vec4<f32>(0.0));
    }
    return Pose(
        textureLoad(poses, slot(2u * body), 0),
        textureLoad(poses, slot(2u * body + 1u), 0),
    );
}

fn turned(pose: Pose, v: vec3<f32>) -> vec3<f32> {
    let q = pose.turn.xyz;
    return v + 2.0 * cross(q, cross(q, v) + pose.turn.w * v);
}

// What is in its place goes on untouched, to the last bit.
fn placed(pose: Pose, p: vec3<f32>) -> vec3<f32> {
    if pose.shift.w == 0.0 {
        return p;
    }
    return turned(pose, p) + pose.shift.xyz;
}

fn facing_as(pose: Pose, normal: vec3<f32>) -> vec3<f32> {
    if pose.shift.w == 0.0 {
        return normal;
    }
    return turned(pose, normal);
}

fn has(flags: u32, bit: u32) -> f32 {
    return select(0.0, 1.0, (flags & bit) != 0u);
}

fn rgb(state: vec4<u32>) -> vec3<f32> {
    return vec3<f32>(state.rgb) / 255.0;
}

// A stale scene loses its colours, not its marks.
fn maybe_grey(c: vec3<f32>) -> vec3<f32> {
    let grey = vec3<f32>(dot(c, vec3<f32>(0.299, 0.587, 0.114)));
    let pale = mix(grey, 0.5 * (frame.top.rgb + frame.bottom.rgb), 0.35);
    return mix(c, pale, frame.flags.z);
}

fn height_over_cut(rel: vec3<f32>) -> f32 {
    return dot(frame.cut.xyz, rel) - frame.cut.w;
}

// The same rule as Cut::removes.
fn cut_away(rel: vec3<f32>, outward: vec3<f32>) -> bool {
    if frame.flags.x == 0.0 {
        return false;
    }
    let h = height_over_cut(rel);
    let eps = frame.flags.y;
    return h > eps || (h > -eps && dot(outward, frame.cut.xyz) < -0.999);
}

// ---------------------------------------------------------------------------
// Faces
// ---------------------------------------------------------------------------

struct FaceOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) rel: vec3<f32>,
    @location(1) normal: vec3<f32>,
    // The same at all three corners, so plain interpolation leaves them alone.
    @location(2) color: vec3<f32>,
    // Selected, marked, hovered, moving.
    @location(3) marks: vec4<f32>,
}

fn marks_of(flags: u32) -> vec4<f32> {
    return vec4<f32>(
        has(flags, SELECTED),
        has(flags, MARKED),
        has(flags, HOVERED),
        has(flags, MOVING),
    );
}

fn face_vertex(at: vec3<f32>, outward: vec4<f32>, face: u32, only_marked: bool) -> FaceOut {
    let state = textureLoad(face_state, slot(face), 0);
    var position = at;
    var normal = outward.xyz;
    if frame.flags.w != 0.0 {
        let pose = pose_of(textureLoad(face_body, slot(face), 0).r);
        position = placed(pose, at);
        normal = facing_as(pose, normal);
    }
    var out: FaceOut;
    out.rel = position - frame.origin.xyz;
    out.normal = normal;
    out.color = rgb(state);
    out.marks = marks_of(state.a);
    out.clip = frame.clip * vec4<f32>(out.rel, 1.0);
    let idle = (state.a & (SELECTED | MARKED | HOVERED | MOVING)) == 0u;
    if (state.a & HIDDEN) != 0u || (only_marked && idle) {
        out.clip = GONE;
    }
    return out;
}

@vertex
fn vs_face(
    @location(0) position: vec3<f32>,
    @location(1) normal: vec4<f32>,
    @location(2) face: u32,
) -> FaceOut {
    return face_vertex(position, normal, face, false);
}

@vertex
fn vs_mask(
    @location(0) position: vec3<f32>,
    @location(1) normal: vec4<f32>,
    @location(2) face: u32,
) -> FaceOut {
    return face_vertex(position, normal, face, true);
}

// Two lights fixed to the camera, the key one over the viewer's left shoulder. The three
// sides of a box seen from a corner get three clearly different tones.
fn shade(normal: vec3<f32>) -> f32 {
    let n = normalize(vec3<f32>(
        dot(normal, frame.right.xyz),
        dot(normal, frame.up.xyz),
        dot(normal, frame.back.xyz),
    ));
    let key = max(dot(n, vec3<f32>(-0.438, 0.613, 0.657)), 0.0);
    let fill = max(dot(n, vec3<f32>(0.838, 0.157, 0.524)), 0.0);
    let light = 0.50 + 0.45 * key + 0.14 * fill;
    if frame.top.w == 0.0 {
        return light;
    }
    return mix(light, 1.0, frame.top.w);
}

fn tint(color: vec3<f32>, marks: vec4<f32>) -> vec3<f32> {
    // Lightly: the part that moves keeps the colour one knows it by.
    var c = mix(color, frame.moving.rgb, 0.30 * marks.w);
    c = mix(c, frame.hovered.rgb, 0.30 * marks.z);
    c = mix(c, frame.marked.rgb, 0.62 * marks.y * (1.0 - marks.x));
    return mix(c, frame.selected.rgb, 0.78 * marks.x);
}

@fragment
fn fs_face(in: FaceOut, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    let outward = normalize(in.normal);
    if cut_away(in.rel, outward) {
        discard;
    }
    let base = tint(maybe_grey(in.color), in.marks);
    if !front {
        // The inside of a part, seen through a hidden face.
        return vec4<f32>(base * 0.45 * shade(-outward), 1.0);
    }
    let light = shade(outward);
    // What exceeds the colour itself goes towards white, so tops look lit, not flat.
    let over = max(light - 0.94, 0.0);
    return vec4<f32>(base * min(light, 1.0) + vec3<f32>(over), 1.0);
}

// The colour as it is, for a picture whose pixels are looked up in a list. Its texture holds whole
// numbers, so nothing is rounded.
@fragment
fn fs_face_flat(in: FaceOut) -> @location(0) vec4<u32> {
    if cut_away(in.rel, normalize(in.normal)) {
        discard;
    }
    return whole(in.color);
}

fn whole(color: vec3<f32>) -> vec4<u32> {
    return vec4<u32>(vec3<u32>(round(color * 255.0)), 255u);
}

@fragment
fn fs_mask(in: FaceOut) -> @location(0) vec4<f32> {
    if cut_away(in.rel, normalize(in.normal)) {
        discard;
    }
    return in.marks;
}

// ---------------------------------------------------------------------------
// Edges: each piece is a quad of constant width on the screen
// ---------------------------------------------------------------------------

struct LineOut {
    @builtin(position) clip: vec4<f32>,
    // Position along and across the piece, px.
    @location(0) at: vec2<f32>,
    // Its length and half its width, px.
    @location(1) span: vec2<f32>,
    @location(2) color: vec4<f32>,
}

fn depth_of(rel: vec3<f32>) -> f32 {
    return dot(frame.eye.xyz - rel, frame.back.xyz);
}

// Towards the viewer, without moving on the screen, so the edge wins against its own faces.
fn lift(rel: vec3<f32>) -> vec3<f32> {
    if frame.back.w > 0.0 {
        let mm = frame.up.w * frame.back.w * max(depth_of(rel), 0.0);
        return rel + normalize(frame.eye.xyz - rel) * mm;
    }
    return rel + frame.back.xyz * frame.up.w * frame.origin.w;
}

fn line(
    vertex: u32,
    a_in: vec3<f32>,
    b_in: vec3<f32>,
    width: f32,
    color: vec4<f32>,
    round: bool,
) -> LineOut {
    var out: LineOut;
    out.clip = GONE;
    out.color = color;
    var a = a_in - frame.origin.xyz;
    var b = b_in - frame.origin.xyz;
    if frame.flags.x != 0.0 {
        let ha = height_over_cut(a);
        let hb = height_over_cut(b);
        let eps = frame.flags.y;
        if ha > eps && hb > eps {
            return out;
        }
        if ha > eps {
            a = mix(a, b, ha / (ha - hb));
        } else if hb > eps {
            b = mix(b, a, hb / (hb - ha));
        }
    }
    a = lift(a);
    b = lift(b);
    if frame.back.w > 0.0 {
        let near = frame.right.w * 1.01;
        let da = depth_of(a);
        let db = depth_of(b);
        if da < near && db < near {
            return out;
        }
        if da < near {
            a = mix(a, b, (near - da) / (db - da));
        } else if db < near {
            b = mix(b, a, (near - db) / (da - db));
        }
    }
    let ca = frame.clip * vec4<f32>(a, 1.0);
    let cb = frame.clip * vec4<f32>(b, 1.0);
    let half_size = 0.5 * frame.size.xy;
    let pa = ca.xy / ca.w * half_size;
    let pb = cb.xy / cb.w * half_size;
    let d = pb - pa;
    let len = length(d);
    var dir = vec2<f32>(1.0, 0.0);
    if len > 1e-3 {
        dir = d / len;
    }
    let half_width = 0.5 * width * frame.size.z;
    let reach = half_width + 1.0;
    let beyond = select(0.0, reach, round);
    let x = select(-beyond, len + beyond, (vertex & 1u) == 1u);
    let y = select(-reach, reach, vertex >= 2u);
    let p = pa + dir * x + vec2<f32>(-dir.y, dir.x) * y;
    let z = mix(ca.z / ca.w, cb.z / cb.w, clamp(x / max(len, 1e-3), 0.0, 1.0));
    // Already divided by w: everything below is even on the screen.
    out.clip = vec4<f32>(p / half_size, z, 1.0);
    out.at = vec2<f32>(x, y);
    out.span = vec2<f32>(len, half_width);
    return out;
}

@vertex
fn vs_edge(
    @builtin(vertex_index) vertex: u32,
    @location(0) a_in: vec3<f32>,
    @location(1) b_in: vec3<f32>,
    @location(2) edge: u32,
    @location(3) room: f32,
) -> LineOut {
    let state = textureLoad(edge_state, slot(edge), 0);
    if (state.a & HIDDEN) != 0u {
        var out: LineOut;
        out.clip = GONE;
        return out;
    }
    var a = a_in;
    var b = b_in;
    if frame.flags.w != 0.0 {
        let pose = pose_of(textureLoad(edge_body, slot(edge), 0).r);
        a = placed(pose, a);
        b = placed(pose, b);
    }
    // Lines that stand closer than a few points melt into a black patch that hides the
    // colours, so they get fainter there. Never invisible: both edges of a narrow chamfer
    // together are what one sees of the corner of a box.
    var mm = frame.origin.w;
    if frame.back.w > 0.0 {
        mm = frame.back.w * max(depth_of(0.5 * (a + b) - frame.origin.xyz), 0.0);
    }
    let points = room / max(mm * frame.size.z, 1e-9);
    var clear = mix(0.3, 1.0, smoothstep(2.0, 7.0, points));
    if (state.a & OUTLINE) != 0u {
        clear = 1.0;
    } else if (state.a & SMOOTH) != 0u {
        // See-through and without round ends, which would show as dots where they overlap.
        return line(vertex, a, b, 1.0, vec4<f32>(frame.edge.rgb, 0.22 * clear), false);
    }
    let color = vec4<f32>(frame.edge.rgb, frame.edge.a * clear);
    return line(vertex, a, b, 1.25, color, clear > 0.99);
}

fn facing(rel: vec3<f32>, normal: vec3<f32>) -> f32 {
    if frame.back.w > 0.0 {
        return dot(normalize(frame.eye.xyz - rel), normal);
    }
    return dot(frame.back.xyz, normal);
}

// Where a curved surface turns away from the viewer: the normals are interpolated over the
// triangle, so the line runs smoothly across the facets instead of along their edges.
@vertex
fn vs_silhouette(
    @builtin(vertex_index) vertex: u32,
    @location(0) p0_in: vec3<f32>,
    @location(1) p1_in: vec3<f32>,
    @location(2) p2_in: vec3<f32>,
    @location(3) n0_in: vec4<f32>,
    @location(4) n1_in: vec4<f32>,
    @location(5) n2_in: vec4<f32>,
    @location(6) face: u32,
) -> LineOut {
    var out: LineOut;
    out.clip = GONE;
    var p0 = p0_in;
    var p1 = p1_in;
    var p2 = p2_in;
    var n0 = n0_in.xyz;
    var n1 = n1_in.xyz;
    var n2 = n2_in.xyz;
    if frame.flags.w != 0.0 {
        let pose = pose_of(textureLoad(face_body, slot(face), 0).r);
        p0 = placed(pose, p0);
        p1 = placed(pose, p1);
        p2 = placed(pose, p2);
        n0 = facing_as(pose, n0);
        n1 = facing_as(pose, n1);
        n2 = facing_as(pose, n2);
    }
    let g0 = facing(p0 - frame.origin.xyz, n0);
    let g1 = facing(p1 - frame.origin.xyz, n1);
    let g2 = facing(p2 - frame.origin.xyz, n2);
    // All but edge on, like a bore seen along its axis: its edge is there already.
    if max(abs(g0), max(abs(g1), abs(g2))) < 2e-3 {
        return out;
    }
    let s0 = g0 >= 0.0;
    let s1 = g1 >= 0.0;
    let s2 = g2 >= 0.0;
    if s0 == s1 && s1 == s2 {
        return out;
    }
    if (textureLoad(face_state, slot(face), 0).a & HIDDEN) != 0u {
        return out;
    }
    // From the corner that is alone on its side to the two others.
    var a: vec3<f32>;
    var b: vec3<f32>;
    if s1 == s2 {
        a = mix(p0, p1, g0 / (g0 - g1));
        b = mix(p0, p2, g0 / (g0 - g2));
    } else if s0 == s2 {
        a = mix(p1, p0, g1 / (g1 - g0));
        b = mix(p1, p2, g1 / (g1 - g2));
    } else {
        a = mix(p2, p0, g2 / (g2 - g0));
        b = mix(p2, p1, g2 / (g2 - g1));
    }
    return line(vertex, a, b, 1.25, frame.edge, true);
}

// The outline of a cap.
@vertex
fn vs_outline(
    @builtin(vertex_index) vertex: u32,
    @location(0) a: vec3<f32>,
    @location(1) b: vec3<f32>,
    @location(2) edge: u32,
) -> LineOut {
    return line(vertex, a, b, 1.7, frame.edge, true);
}

@vertex
fn vs_marked_edge(
    @builtin(vertex_index) vertex: u32,
    @location(0) a_in: vec3<f32>,
    @location(1) b_in: vec3<f32>,
    @location(2) edge: u32,
) -> LineOut {
    var a = a_in;
    var b = b_in;
    if frame.flags.w != 0.0 {
        let pose = pose_of(textureLoad(edge_body, slot(edge), 0).r);
        a = placed(pose, a);
        b = placed(pose, b);
    }
    let flags = textureLoad(edge_state, slot(edge), 0).a;
    if (flags & SELECTED) != 0u {
        return line(vertex, a, b, 3.6, vec4<f32>(frame.selected.rgb, 1.0), true);
    }
    return line(vertex, a, b, 3.0, vec4<f32>(frame.hovered.rgb, 1.0), true);
}

// Distance beyond the ends of the piece.
fn line_past(in: LineOut) -> f32 {
    return max(max(-in.at.x, in.at.x - in.span.x), 0.0);
}

fn line_cover(in: LineOut) -> f32 {
    let past = line_past(in);
    if past > 0.0 {
        // The round end only closes the notch to the next piece. Without a soft border:
        // blended twice, that would show as a dot at every joint.
        return clamp(2.0 * (in.span.y - length(vec2<f32>(past, in.at.y))), 0.0, 1.0);
    }
    return clamp(in.span.y + 0.5 - abs(in.at.y), 0.0, 1.0);
}

@fragment
fn fs_line(in: LineOut) -> @location(0) vec4<f32> {
    let a = in.color.a * line_cover(in);
    return vec4<f32>(in.color.rgb * a, a);
}

// The part of a marked edge that lies behind material.
@fragment
fn fs_line_behind(in: LineOut) -> @location(0) vec4<f32> {
    // See-through, so the pieces must not overlap.
    let a = select(0.45 * in.color.a * line_cover(in), 0.0, line_past(in) > 0.0);
    return vec4<f32>(in.color.rgb * a, a);
}

// ---------------------------------------------------------------------------
// Caps
// ---------------------------------------------------------------------------

struct CapOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec3<f32>,
    // Across the hatch lines, in units of their distance.
    @location(1) across: f32,
}

@vertex
fn vs_cap(
    @location(0) position: vec3<f32>,
    // a: flags; FLIP turns the hatch the other way.
    @location(1) color: vec4<f32>,
    // Position in the plane, mm.
    @location(2) plane: vec2<f32>,
) -> CapOut {
    var out: CapOut;
    let rel = position - frame.origin.xyz;
    out.clip = frame.clip * vec4<f32>(rel, 1.0);
    let flags = u32(round(color.a * 255.0));
    out.color = tint(maybe_grey(color.rgb), marks_of(flags));
    let v = select(plane.y, -plane.y, (flags & FLIP) != 0u);
    out.across = (plane.x + v) * 0.70710678 / frame.eye.w;
    return out;
}

@fragment
fn fs_cap(in: CapOut) -> @location(0) vec4<f32> {
    let per_px = max(fwidth(in.across), 1e-6);
    let off = abs(fract(in.across) - 0.5) / per_px;
    // Fade out where the lines would run together.
    let strength = clamp((1.0 / per_px - 2.5) / 2.0, 0.0, 1.0);
    let hatch = strength * clamp(0.5 * frame.size.z + 0.5 - off, 0.0, 1.0);
    return vec4<f32>(in.color * mix(0.86, 0.56, hatch), 1.0);
}

@fragment
fn fs_cap_flat(in: CapOut) -> @location(0) vec4<u32> {
    return whole(in.color);
}

// ---------------------------------------------------------------------------
// The grid: for every pixel where the line of sight meets the plane
// ---------------------------------------------------------------------------

// How much of a pixel the lines at the whole numbers cover, of a coordinate that grows by `per`
// from one pixel to the next. Where they would run together they fade.
fn ruled(at: vec2<f32>, per: vec2<f32>, width: f32) -> f32 {
    let apart = 1.0 / max(per, vec2<f32>(1e-9));
    let off = abs(fract(at - 0.5) - 0.5) * apart;
    let cover = clamp(vec2<f32>(0.5 * width * frame.size.z + 0.5) - off, vec2<f32>(0.0), vec2<f32>(1.0));
    let clear = smoothstep(vec2<f32>(2.5), vec2<f32>(8.0), apart / frame.size.z);
    return max(cover.x * clear.x, cover.y * clear.y);
}

struct GridOut {
    @location(0) color: vec4<f32>,
    @builtin(frag_depth) depth: f32,
}

@fragment
fn fs_grid(@builtin(position) at: vec4<f32>) -> GridOut {
    let x = at.x - 0.5 * frame.size.x;
    let y = 0.5 * frame.size.y - at.y;
    let perspective = frame.back.w > 0.0;
    var start = frame.eye.xyz;
    var dir = -frame.back.xyz;
    let aside = frame.right.xyz * x + frame.up.xyz * y;
    if perspective {
        dir = normalize(dir + aside * frame.back.w);
    } else {
        start += aside * frame.origin.w;
    }
    let down = dot(dir, frame.grid_normal.xyz);
    let t = (frame.grid_normal.w - dot(start, frame.grid_normal.xyz)) / down;
    let p = start + dir * t;
    let along = vec2<f32>(dot(p, frame.grid_u.xyz), dot(p, frame.grid_v.xyz));
    let per = max(fwidth(along), vec2<f32>(1e-12));
    let deep = depth_of(p);

    let step = frame.grid_steps.z;
    let lines = (along - frame.grid_steps.xy) / step;
    let fine = ruled(lines, per / step, 1.0);
    let thick = ruled(0.1 * lines, 0.1 * per / step, 1.25);
    var alpha = max(fine, 2.1 * thick) * frame.grid_ink.a;
    var color = frame.grid_ink.rgb;
    // The line along u is where v is 0.
    let off = abs(along - vec2<f32>(frame.grid_u.w, frame.grid_v.w)) / per;
    let axes = clamp(vec2<f32>(0.75 * frame.size.z + 0.5) - off.yx, vec2<f32>(0.0), vec2<f32>(1.0));
    color = mix(color, frame.grid_y.rgb, axes.y);
    alpha = mix(alpha, frame.grid_y.a, axes.y);
    color = mix(color, frame.grid_x.rgb, axes.x);
    alpha = mix(alpha, frame.grid_x.a, axes.x);

    alpha *= smoothstep(frame.grid_fade.x, frame.grid_fade.y, abs(down));
    alpha *= 1.0 - smoothstep(frame.grid_fade.z, frame.grid_fade.w, deep);
    if (perspective && t <= 0.0) || !(alpha > 0.002) {
        discard;
    }

    // A hair towards the viewer, or away from them: which of the two a face in the same place
    // and the grid are drawn must not be left to rounding.
    var mm = frame.origin.w;
    if perspective {
        mm = frame.back.w * max(deep, 0.0);
    }
    let clip = frame.clip * vec4<f32>(p - dir * mm * frame.grid_steps.w, 1.0);
    var out: GridOut;
    out.color = vec4<f32>(color * alpha, alpha);
    // What lies before or behind all of the model is there all the same.
    out.depth = clamp(clip.z / clip.w, 0.0, 1.0);
    return out;
}

// ---------------------------------------------------------------------------
// Background and marks
// ---------------------------------------------------------------------------

@group(1) @binding(0) var scene_color: texture_2d<f32>;
@group(1) @binding(1) var mask: texture_2d<f32>;

@vertex
fn vs_full(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    let x = select(-1.0, 3.0, i == 1u);
    let y = select(-1.0, 3.0, i == 2u);
    return vec4<f32>(x, y, 0.0, 1.0);
}

fn mask_at(p: vec2<i32>) -> vec4<f32> {
    let last = vec2<i32>(textureDimensions(mask)) - vec2<i32>(1, 1);
    return textureLoad(mask, clamp(p, vec2<i32>(0, 0), last), 0);
}

@fragment
fn fs_compose(@builtin(position) at: vec4<f32>) -> @location(0) vec4<f32> {
    let p = vec2<i32>(at.xy);
    let scene = textureLoad(scene_color, p, 0);
    var c = mix(frame.top.rgb, frame.bottom.rgb, at.y / frame.size.y);
    // A fixed pattern of less than one step of 8 bits, so the gradient shows no bands.
    let noise = fract(52.9829189 * fract(dot(at.xy, vec2<f32>(0.06711056, 0.00583715))));
    c += vec3<f32>((noise - 0.5) / 255.0);
    if all(frame.top.rgb == frame.bottom.rgb) {
        c = frame.top.rgb;
    }
    c = scene.rgb + c * (1.0 - scene.a);
    if frame.size.w > 0.0 {
        let inside = mask_at(p);
        // The widest mask value around, on two rings: an outline of that radius.
        var around = inside;
        let r = 2.0 * frame.size.z;
        for (var i = 0; i < 12; i++) {
            let angle = f32(i) * 0.5235988;
            let d = vec2<f32>(cos(angle), sin(angle));
            around = max(around, mask_at(vec2<i32>(floor(at.xy + d * r))));
            around = max(around, mask_at(vec2<i32>(floor(at.xy + d * r * 0.5))));
        }
        let line = clamp(around - inside, vec4<f32>(0.0), vec4<f32>(1.0));
        // Selected things shine through whatever is in front of them.
        c = mix(c, frame.selected.rgb, 0.44 * inside.x);
        c = mix(c, frame.marked.rgb, 0.28 * inside.y * (1.0 - inside.x));
        c = mix(c, frame.moving.rgb, 0.18 * inside.w * (1.0 - max(inside.x, inside.y)));
        c = mix(c, frame.moving.rgb, 0.95 * line.w);
        c = mix(c, frame.hovered.rgb, 0.55 * line.z);
        c = mix(c, frame.marked.rgb, 0.95 * line.y);
        c = mix(c, frame.selected.rgb, line.x);
    }
    return vec4<f32>(c, 1.0);
}
