//! Streaming spruce and birch. Each root belongs to one world-space cell.
//! The leaf maps and distant silhouettes are generated once on startup.
use crate::mesh::{Mesh, Vertex};
use crate::site::{CABIN, TANK};
use crate::terrain::{base, green, noise, Terrain};
use glam::{vec2, vec3, Mat4, Quat, Vec2, Vec3, Vec4Swizzles};
use std::f32::consts::TAU;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fall {
    pub direction: Vec2,
    pub shift: Vec2,
    pub angle: f32,
    pub speed: f32,
}

impl Fall {
    fn start(direction: Vec2, speed: f32) -> Self {
        Self {
            direction,
            shift: Vec2::ZERO,
            angle: 0.,
            speed: (0.32 + speed * 0.26).min(2.),
        }
    }

    fn rotation(self) -> Quat {
        Quat::from_axis_angle(vec3(self.direction.y, 0., -self.direction.x), self.angle)
    }
}

pub struct Anchor {
    key: [i32; 2],
    fall: Option<Fall>,
    pos: Vec2,
    natural: f32,
    level: f32,
}
impl Anchor {
    // Soil added at the foot buries the trunk. If the surface is cut
    // below the roots, the tree follows the exposed lower surface.
    fn new(pos: Vec2, world: &Terrain) -> Self {
        let key = (pos / CELL).floor().as_ivec2().to_array();
        let fall = world.fallen.get(&key).copied();
        let pos = pos + fall.map_or(Vec2::ZERO, |f| f.shift);
        // A loose log rides over fill. A rooted tree remains buried in it.
        let natural = if fall.is_some_and(|f| f.shift != Vec2::ZERO) {
            f32::INFINITY
        } else {
            base(pos.x, pos.y)
        };
        Self {
            key,
            fall,
            pos,
            natural,
            level: natural.min(world.height(pos)),
        }
    }
    pub fn tipped(&self) -> bool {
        self.fall.is_some()
    }
    pub fn fall_changed(&self, world: &Terrain) -> bool {
        self.fall.as_ref() != world.fallen.get(&self.key)
    }
    pub fn displaced(&self, world: &Terrain) -> bool {
        (self.level - self.natural.min(world.height(self.pos))).abs() > 0.075
    }
}
pub struct Tile {
    pub anchors: Vec<Anchor>,
    pub center: Vec3,
    pub near: Mesh,
    pub far: Mesh,
}

const Y: Vec3 = Vec3::Y;
pub const LOD_DISTANCE: f32 = 51.;
const GOLDEN_ANGLE: f32 = 2.3999631;
const TEX: usize = 512;
const BARK: f32 = 10.;
const STEM: f32 = 11.;
const DIGGABLE_GRASS: f32 = 11.5;
const SPRAY: f32 = 12.;
const TREE: f32 = 16.;

struct Random(u32);
impl Random {
    fn unit(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        (self.0 >> 8) as f32 * (1. / 16_777_216.)
    }
    fn between(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * self.unit()
    }
}

fn radial(a: f32) -> Vec3 {
    let (s, c) = a.sin_cos();
    vec3(c, 0., s)
}

fn vertex(pos: Vec3, normal: Vec3, color: Vec3, material: f32) -> Vertex {
    Vertex {
        pos,
        normal,
        color,
        material,
    }
}

// For the two cutout materials we only need the horizontal lighting
// direction. This leaves normal.z and the fractional material ID for UV.
fn leaf(pos: Vec3, outward: Vec3, color: Vec3, material: f32, uv: Vec2) -> Vertex {
    vertex(
        pos,
        vec3(outward.x, outward.z, uv.y),
        color,
        material + uv.x,
    )
}

fn quad(m: &mut Mesh, a: u32, b: u32, c: u32, d: u32) {
    m.indices.extend_from_slice(&[a, b, c, a, c, d]);
}

fn limb(
    m: &mut Mesh,
    from: Vec3,
    to: Vec3,
    radii: [f32; 2],
    color: Vec3,
    material: f32,
    sides: u32,
) {
    let (x, z) = (to - from).normalize().any_orthonormal_pair();
    let first = m.vertices.len() as u32;
    for i in 0..sides {
        let (s, c) = (i as f32 * TAU / sides as f32).sin_cos();
        let n = x * c + z * s;
        m.vertices
            .push(vertex(from + n * radii[0], n, color, material));
        m.vertices
            .push(vertex(to + n * radii[1], n, color, material));
        let j = first + 2 * i;
        let k = first + 2 * ((i + 1) % sides);
        quad(m, j, k, k + 1, j + 1);
    }
}

/// A branch is folded along the rachis and bent at its midpoint. Its tips
/// catch more light than the centre, where adjacent whorls overlap.
fn spray(
    m: &mut Mesh,
    root: Vec3,
    out: Vec3,
    (reach, rise): (f32, f32),
    tint: Vec3,
    birch: bool,
    rng: &mut Random,
) {
    let first = m.vertices.len() as u32;
    let width = reach
        * if birch {
            rng.between(0.51, 0.73)
        } else {
            rng.between(0.38, 0.56)
        };
    let twist = rng.between(-0.81, 0.81);
    let across = out.cross(Y) + Y * twist;
    let bend = rng.between(-0.14, 0.14);
    let droop = width * if birch { 0.52 } else { 0.83 };
    let (lo, hi) = if birch { (311., 511.) } else { (1., 303.) };
    for (row, u) in [0., 0.54, 1.].into_iter().enumerate() {
        let middle = row == 1;
        let bow = if middle {
            if birch {
                0.13
            } else {
                -0.085
            }
        } else {
            0.
        };
        let stem =
            root + out * reach * u + Y * (rise * u + bow * reach) + across * reach * (bend * u * u);
        for side in [-1_f32, 0., 1.] {
            let p =
                stem + (across * side * width - Y * (side.abs() * droop)) * [0.35, 1., 0.81][row];
            let n = out + across * side * 0.52;
            let uv = vec2(
                (2. + 507. * u) / 512.,
                (lo + (hi - lo) * (side * 0.5 + 0.5)) / 512.,
            );
            let color = tint * ([0.60, 0.92, 1.19][row] - 0.055 * side.abs());
            m.vertices.push(leaf(p, n, color, SPRAY, uv));
        }
    }
    for offset in [0, 1, 3, 4] {
        let i = first + offset;
        quad(m, i, i + 1, i + 4, i + 3);
    }
}

// Two spruce habits (a broad, open-grown crown and a narrow forest crown)
// and one birch. Width is the ratio of crown radius to tree height.
struct Tree {
    kind: usize,
    foot: Vec3,
    height: f32,
    radius: f32,
    width: f32,
    tint: Vec3,
    lean: Vec3,
}
impl Tree {
    // The butt pivots about the root collar. Roll it onto the side of
    // the trunk, keeping the support height identical in both LODs.
    fn pivot(&self, fall: Fall) -> Vec3 {
        self.foot + Y * ((0.07 + self.radius * 1.32) * fall.angle.sin())
    }

    fn touches(&self, world: &Terrain, fall: Fall) -> bool {
        let pivot = self.pivot(fall);
        let axis = fall.rotation() * (Y * self.height + self.lean);
        // Follow the tapered trunk, not a horizontal plane at root level.
        // Leave the short embedded root collar free to turn in its socket.
        (2..=24).any(|i| {
            let t = i as f32 / 24.;
            let p = pivot + axis * t;
            let radius = self.radius * (1.05 - t);
            p.y - radius <= world.height(vec2(p.x, p.z))
        })
    }

    fn tip(&self, vertices: &mut [Vertex], fall: Fall) {
        let rotation = fall.rotation();
        let pivot = self.pivot(fall);
        for v in vertices {
            v.pos = pivot + rotation * (v.pos - self.foot);
            if v.material >= SPRAY {
                // Leave UV.y in normal.z. For tipped foliage, the x band
                // records which hemisphere the rotated lighting normal uses.
                let n = rotation * vec3(v.normal.x, 0.67, v.normal.y).normalize();
                v.normal.x = n.x + if n.y < 0. { 8. } else { 4. };
                v.normal.y = n.z;
            } else {
                v.normal = rotation * v.normal;
            }
        }
    }

    fn atlas_half_width(&self) -> f32 {
        self.width * self.height * if self.kind == 2 { 1.70 } else { 1.43 }
    }

    fn build(&self, m: &mut Mesh, rng: &mut Random, tipped: bool) {
        let h = self.height;
        let birch = self.kind == 2;
        let bark = if birch {
            vec3(0.67, 0.65, 0.59)
        } else {
            vec3(0.32, 0.31, 0.275)
        };
        let mat = if birch { STEM } else { BARK };
        let r = self.radius;
        let crown = [0.135, 0.225, 0.25][self.kind] + rng.between(-0.043, 0.046);
        let axis = Y * h + self.lean;
        let center = |t: f32| self.foot + axis * t;
        let tip_radius = if birch { 0.0007 } else { 0.0003 };
        limb(
            m,
            center(if tipped { -0.003 } else { -0.075 }),
            center(0.065),
            [r * if tipped { 1.32 } else { 1.67 }, r],
            bark * 0.65,
            mat,
            7,
        );
        // The previously buried end becomes visible as the trunk tips.
        if tipped {
            let end = m.vertices.len() as u32;
            let normal = -axis.normalize();
            for offset in 0..7 {
                let p = m.vertices[(end - 14 + 2 * offset) as usize].pos;
                m.vertices
                    .push(vertex(p, normal, vec3(0.65, 0.48, 0.29), STEM));
            }
            for i in 1..6 {
                m.indices.extend_from_slice(&[end, end + i + 1, end + i]);
            }
        }
        limb(
            m,
            center(0.065),
            center(0.995),
            [r, h * tip_radius],
            bark,
            mat,
            7,
        );
        let start = rng.between(0., TAU);
        if birch {
            // Thin dark patches of lenticels break up the pale trunk.
            for i in 0..25 {
                let t = rng.between(0.055, 0.69);
                let d = radial(start + i as f32 * GOLDEN_ANGLE);
                let axis = d.cross(Y);
                let patch = center(t) + d * r * (1.16 - t);
                let a = axis * r * rng.between(0.18, 0.9);
                let b = Y * r * rng.between(0.12, 0.43);
                let j = m.vertices.len() as u32;
                let c = vec3(0.21, 0.18, 0.15);
                for p in [patch - a, patch + a, patch + b] {
                    m.vertices.push(vertex(p, d, c, mat));
                }
                m.indices.extend_from_slice(&[j, j + 1, j + 2]);
            }
            // Each bough has a split crown with hanging outer sprays.
            for i in 0..28 {
                let t = i as f32 / 28.;
                let d = radial(start + i as f32 * GOLDEN_ANGLE + rng.between(-0.25, 0.25));
                let p = center(crown + t * (0.939 - crown));
                let len = h * self.width * (1. - t.powf(2.9)).sqrt() * rng.between(0.79, 1.12);
                let q = p + d * len * 0.40 + Y * len * rng.between(0.40, 0.93);
                limb(
                    m,
                    p,
                    q,
                    [r * 0.38, r * 0.064],
                    vec3(0.32, 0.28, 0.21),
                    mat,
                    3,
                );
                for yaw in [-1.52_f32, -0.57, 0.32, 1.18] {
                    let (s, c) = (yaw + rng.between(-0.26, 0.26)).sin_cos();
                    let heading = d * c + d.cross(Y) * s;
                    let reach = len * rng.between(0.71, 1.11);
                    let rise = reach * (rng.between(-0.74, 0.32) + t * 0.56);
                    let tint = self.tint * (0.85 + t * 0.28) * rng.between(0.82, 1.10);
                    spray(m, q, heading, (reach, rise), tint, true, rng);
                }
            }
        } else {
            // The dead stubs below a spruce's crown tilt down under snow.
            for i in 0..10 {
                let p = center(crown * rng.between(0.27, 0.99));
                let d = radial(start + i as f32 * GOLDEN_ANGLE);
                let q = p + (d - Y * 0.52) * h * rng.between(0.026, 0.068);
                limb(m, p, q, [r * 0.19, r * 0.018], bark * 0.73, mat, 3);
            }
            let tiers = (h + 3.3).clamp(8., 22.) as u32;
            for i in 0..tiers {
                let t = 1. - (1. - i as f32 / tiers as f32).powf(1.33);
                let y = crown + t * (0.998 - crown);
                let count = if t > 0.82 {
                    4
                } else if rng.unit() > 0.45 {
                    5
                } else {
                    6
                };
                let phase = start + i as f32 * GOLDEN_ANGLE;
                let extent = h * self.width * (1. - t).powf(0.54) * rng.between(0.90, 1.10);
                for k in 0..count {
                    let d =
                        radial(phase + (k as f32 + rng.between(-0.22, 0.22)) * TAU / count as f32);
                    let p = center(y + rng.between(-0.022, 0.022) * (1. - 0.51 * t));
                    let len = extent * rng.between(0.73, 1.16);
                    let rise = len * (-0.34 + 0.69 * t * t + rng.between(-0.25, 0.22));
                    let tint = self.tint * (0.79 + 0.39 * t) * rng.between(0.87, 1.11);
                    spray(m, p, d, (len, rise), tint, false, rng);
                }
            }
        }
    }

    fn distant(&self, m: &mut Mesh, angle: f32) {
        // The three silhouettes are baked from the same material and mesh
        // functions below. Each plane is mirrored as you move behind it.
        let half = self.atlas_half_width();
        let u = (self.kind as f32 * 170. + 85.) / 512.;
        let v0 = self.foot - Y * (0.054 * self.height);
        let v1 = self.foot + Y * (1.063 * self.height) + self.lean;
        for k in 0..3 {
            let dir = radial(angle + TAU * k as f32 / 3.);
            let i = m.vertices.len() as u32;
            for (p, v) in [(v0, 0.997), (v1, 0.003)] {
                for side in [-1_f32, 1.] {
                    let uv = vec2(u + side * (83.5 / 512.), v);
                    m.vertices.push(leaf(
                        p + dir * (side * half),
                        dir * side,
                        self.tint,
                        TREE,
                        uv,
                    ));
                }
            }
            quad(m, i, i + 1, i + 3, i + 2);
        }
    }
}

fn clear_map() -> Vec<u8> {
    // Keep transparent texels at the average leaf colour for mip filtering.
    [214, 215, 211, 0].repeat(TEX * TEX)
}

/// Anti-aliased, round-ended stroke for shoots, needles and stems.
fn stroke(map: &mut [u8], start: Vec2, end: Vec2, radius: f32, tint: Vec3, clip: [i32; 2]) {
    let d = end - start;
    let inv = 1. / d.length_squared().max(0.0001);
    let r = radius + 0.5;
    let a = (start.min(end) - Vec2::splat(r)).floor().as_ivec2();
    let b = (start.max(end) + Vec2::splat(r)).ceil().as_ivec2();
    let rgb = (255. * tint).as_uvec3().min(glam::UVec3::splat(255));
    for y in a.y.max(clip[0])..=b.y.min(clip[1]) {
        for x in a.x.max(3)..=b.x.min(508) {
            let diff = vec2(x as f32, y as f32) - start;
            let dist = (diff - d * (diff.dot(d) * inv).clamp(0., 1.)).length_squared();
            if dist < r * r {
                let i = ((y as usize) * TEX + x as usize) * 4;
                let alpha = ((r - dist.sqrt()) * 255.) as u8;
                if alpha >= map[i + 3] {
                    map[i..i + 4].copy_from_slice(&[rgb.x as u8, rgb.y as u8, rgb.z as u8, alpha]);
                }
            }
        }
    }
}

fn branch_map() -> Vec<u8> {
    let mut map = clear_map();
    let mut rng = Random(327431);
    for birch in [false, true] {
        let rows = if birch { [314, 508] } else { [4, 300] };
        let half = (rows[1] - rows[0]) as f32 * 0.5;
        let y = rows[0] as f32 + half;
        let mid = |t: f32| vec2(3. + 494. * t, y + (t * 11.).sin() * 4.);
        let twig = vec3(0.68, 0.54, 0.39);
        for step in 0..50 {
            let t = step as f32 * 0.02;
            stroke(&mut map, mid(t), mid(t + 0.02), 4. - 3. * t, twig, rows);
        }
        let count = if birch { 8 } else { 11 };
        for side in [-1_f32, 1.] {
            for i in 0..count {
                let t = (i as f32 + rng.unit() * 0.72) / (count as f32 + 0.8);
                let from = mid(t);
                // Keep the side twigs irregular, with clear space at the
                // edge of the UV island even under minification.
                let len = (1. - t * t).sqrt() * rng.between(0.58, if birch { 0.78 } else { 0.88 });
                let d = vec2((425. * (1. - t)).min(130. * len), side * half * len);
                let pt = |u: f32| from + d * u + vec2(-21., side * 6.) * u * (1. - u) * 3.;
                let mut prev = from;
                let tips = if birch { 6 } else { 11 };
                for k in 1..=tips {
                    let u = k as f32 / tips as f32;
                    let point = pt(u);
                    stroke(&mut map, prev, point, 2.4 - 1.42 * u, twig, rows);
                    prev = point;
                    let hand = if k % 2 == 0 { 1. } else { -1. };
                    let axis = d.normalize();
                    let heading = (axis + axis.perp() * hand * rng.between(0.46, 1.63)).normalize();
                    let length = (1.28 - u * 0.94) * rng.between(11., 35.);
                    let bud = point + heading * length;
                    let light = (0.57 + 0.39 * u + 0.20 * t) * rng.between(0.69, 1.28);
                    let shade = vec3(light, light, light * rng.between(0.85, 1.08));
                    stroke(
                        &mut map,
                        point,
                        bud,
                        if birch { 0.85 } else { 1.38 },
                        shade * 0.80,
                        rows,
                    );
                    if birch {
                        for k in 0..4 {
                            let b = point.lerp(bud, (k as f32 + 1.) / 4.);
                            let (sin, cos) = rng.between(-1.85, 1.85).sin_cos();
                            let axis = vec2(cos, sin);
                            let tip = b + axis * rng.between(3., 9.);
                            let color = shade * rng.between(0.74, 1.22);
                            stroke(&mut map, b, tip, rng.between(2.4, 4.65), color, rows);
                            stroke(&mut map, b, tip + axis * 4., 1.4, color * 1.04, rows);
                        }
                    } else {
                        for k in 0..11 {
                            let b = point.lerp(bud, k as f32 / 11.);
                            let side = if k % 2 == 0 { 1. } else { -1. };
                            let tip = b
                                + heading * rng.between(2., 8.)
                                + heading.perp() * (side * rng.between(2., 7.));
                            stroke(
                                &mut map,
                                b,
                                tip,
                                rng.between(0.68, 1.44),
                                shade * rng.between(0.78, 1.17),
                                rows,
                            );
                        }
                    }
                }
            }
        }
    }
    map
}

/// Bake the three canonical trees into one atlas with an orthographic
/// projection. The twig alpha mask is evaluated before the depth write.
fn silhouettes(branches: &[u8]) -> Vec<u8> {
    let mut map = clear_map();
    let mut depth = vec![-f32::INFINITY; TEX * TEX];
    let mut rng = Random(982149);
    for kind in 0..3 {
        let tree = Tree {
            kind,
            foot: Vec3::ZERO,
            height: 17.,
            radius: 17. * rng.between(0.0061, 0.0097),
            width: [0.18, 0.139, 0.187][kind],
            tint: Vec3::ONE,
            lean: Vec3::ZERO,
        };
        let mut m = Mesh::default();
        tree.build(&mut m, &mut rng, false);
        let x0 = kind as i32 * 170;
        let proj = |p: Vec3| {
            vec2(
                (x0 + 85) as f32 + 83.5 * p.x / tree.atlas_half_width(),
                1.5 + 509. * (1.063 - p.y / tree.height) / 1.117,
            )
        };
        for tri in m.indices.as_chunks::<3>().0 {
            let [a, b, c] = [tri[0], tri[1], tri[2]].map(|i| m.vertices[i as usize]);
            let [p, q, r] = [a, b, c].map(|v| proj(v.pos));
            let area = (q - p).perp_dot(r - p);
            if area.abs() < 0.0001 {
                continue;
            }
            let min = p.min(q).min(r).floor().as_ivec2();
            let max = p.max(q).max(r).ceil().as_ivec2();
            for y in min.y.max(2)..=max.y.min(509) {
                for x in min.x.max(x0 + 3)..=max.x.min(x0 + 166) {
                    let uv = vec2(x as f32, y as f32) - p;
                    let u = uv.perp_dot(r - p) / area;
                    let v = (q - p).perp_dot(uv) / area;
                    let w = 1. - u - v;
                    if u.min(v).min(w) < 0. {
                        continue;
                    }
                    let i = y as usize * TEX + x as usize;
                    let z = a.pos.z * w + b.pos.z * u + c.pos.z * v;
                    if z <= depth[i] {
                        continue;
                    }
                    let mut color = a.color * w + b.color * u + c.color * v;
                    if a.material >= SPRAY {
                        let tc = |t: Vertex| vec2(t.material - SPRAY, t.normal.z);
                        let uv = (tc(a) * w + tc(b) * u + tc(c) * v) * TEX as f32;
                        let sample = (uv.y as usize * TEX + uv.x as usize) * 4;
                        if branches[sample + 3] < 84 {
                            continue;
                        }
                        color *= branches[sample] as f32 / 255.;
                    } else {
                        // Distant tree vertices supply the whole crown's tint.
                        // Balance the trunk against that green multiplier.
                        color *= vec3(2.42, 1.73, 2.65);
                    }
                    depth[i] = z;
                    let rgb = color * 255.;
                    map[4 * i..4 * i + 4].copy_from_slice(&[
                        rgb.x as u8,
                        rgb.y as u8,
                        rgb.z as u8,
                        255,
                    ]);
                }
            }
        }
    }
    map
}

pub fn textures() -> [Vec<u8>; 2] {
    let branches = branch_map();
    let trees = silhouettes(&branches);
    [branches, trees]
}

fn understory(m: &mut Mesh, foot: Vec3, light: f32, rng: &mut Random) {
    // All blades share one bend and the dynamic ground-displacement material.
    let theta = rng.between(0., TAU);
    let mat = DIGGABLE_GRASS;
    let dry = rng.unit() < 0.245;
    let hue = if dry {
        vec3(0.71, 0.61, 0.36)
    } else {
        vec3(0.44, 0.50, 0.19)
    };
    let height = rng.between(0.28, 0.66) * (if dry { 1.22 } else { 1. });
    let tint = hue * light * rng.between(0.76, 1.17);
    for i in 0..6 {
        let d = radial(theta + i as f32 * GOLDEN_ANGLE);
        let width = rng.between(0.009, 0.023);
        let side = d.cross(Y) * width;
        let outward = d * rng.between(0.14, 0.74);
        let start = foot + d * rng.between(0.015, 0.15);
        let h = height * rng.between(0.71, 1.23);
        let bend = start + (outward * 0.25 + Y * 0.63) * h;
        let tip = start + (outward + Y) * h;
        let normal = (Y + d * 0.68).normalize();
        let idx = m.vertices.len() as u32;
        for (p, s) in [
            (start - side, 0.36),
            (start + side, 0.36),
            (bend + side * 0.69, 0.91),
            (bend - side * 0.69, 0.91),
        ] {
            m.vertices.push(vertex(p, normal, tint * s, mat));
        }
        quad(m, idx, idx + 1, idx + 2, idx + 3);
        let last = idx + 2;
        m.vertices.push(vertex(tip, normal, tint * 1.15, mat));
        m.indices.extend_from_slice(&[last, last + 1, last + 2]);
    }
}

fn distance_to_site(x: f32, z: f32) -> f32 {
    let p = vec2(x, z);
    p.distance(CABIN).min(p.distance(TANK))
}

// The root lattice is aligned with tile boundaries at 24*t ± 12 metres.
// Hash the entire signed cell coordinates, independently of mesh creation
// order and LOD. In particular there is no 16-tile repeat or origin window.
pub const TILE_SIZE: f32 = 24.;
const SIDE: i64 = 6;
pub(crate) const CELL: f32 = TILE_SIZE / SIDE as f32;
const MAX_TRUNK: f32 = 0.36;
fn seed(x: i64, z: i64, salt: u64) -> Random {
    let mut bits = (x as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15)
        ^ (z as u64).wrapping_mul(0xd1b5_4a32_d192_ed03)
        ^ salt;
    bits = (bits ^ (bits >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    bits = (bits ^ (bits >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    Random((((bits ^ (bits >> 31)) >> 32) as u32).max(1))
}

fn candidate(ix: i64, iz: i64) -> (Vec2, Random) {
    let mut rng = seed(ix, iz, 0xad83_c524_529c_7529);
    let point = vec2(ix as f32, iz as f32) * CELL
        + vec2(
            rng.between(0.27, CELL - 0.27),
            rng.between(0.27, CELL - 0.27),
        );
    (point, rng)
}

// Keep the collision query independent of ground-height evaluation, branch
// geometry and atlas selection. An unloaded tile has exactly the same roots.
struct Root {
    p: Vec2,
    kind: usize,
    height: f32,
    radius: f32,
    rng: Random,
}
impl Root {
    fn sample(p: Vec2, mut rng: Random) -> Option<Self> {
        let [x, z] = p.to_array();
        if p.length_squared() < 14. * 14.
            || distance_to_site(x, z) < 4.6
            || ((-115.0..-13.0).contains(&x) && (z + 6.6).abs() < 4.2)
            || green(x, z) < 0.65
        {
            return None;
        }
        let patch = noise(0.055 * x - 35., 0.055 * z + 45.);
        if rng.unit() > 0.33 + 0.58 * patch {
            return None;
        }
        let kind = if rng.unit() < 0.085 + 0.42 * (1. - patch).powi(2) {
            2
        } else if rng.unit() < 0.53 {
            0
        } else {
            1
        };
        let age = if rng.unit() < 0.18 {
            rng.between(0.24, 0.63)
        } else {
            rng.between(0.73, 1.13)
        };
        let height = age * (15.7 + 6.6 * patch) * if kind == 2 { 0.86 } else { 1. };
        let radius = height * rng.between(0.0061, 0.0097);
        Some(Self {
            p,
            kind,
            height,
            radius,
            rng,
        })
    }
    fn ground_radius(&self) -> f32 {
        // Linear taper from 1.67r at -7.5% height to r at +6.5%.
        // foot.y is seven centimetres below the undisturbed ground.
        let t = (0.075 + 0.07 / self.height) / 0.14;
        self.radius * (1.67 - 0.67 * t)
    }
    fn geometry(self, world: &Terrain) -> (Tree, Random, Anchor) {
        let Self {
            p,
            kind,
            height,
            radius,
            mut rng,
        } = self;
        let width = [0.178, 0.14, 0.19][kind] * rng.between(0.84, 1.16);
        let hue = if kind == 2 {
            vec3(0.49, 0.575, 0.255)
        } else {
            vec3(0.28, 0.37, 0.216).lerp(vec3(0.375, 0.438, 0.20), rng.unit())
        };
        let anchor = Anchor::new(p, world);
        let mut tree = Tree {
            kind,
            foot: vec3(anchor.pos.x, anchor.level - 0.07, anchor.pos.y),
            height,
            radius,
            width,
            tint: hue * rng.between(0.81, 1.13),
            lean: radial(rng.between(0., TAU)) * height * rng.between(0.003, 0.049),
        };
        if let Some(fall) = anchor.fall.filter(|f| f.shift != Vec2::ZERO) {
            // Once loose, a trunk can rock on a bank away from its butt.
            // Raise the entire stem rather than rotating it through a steep
            // angle to correct a tiny penetration near the former hinge.
            let (height, _) = tree.support(world, fall);
            tree.foot.y += height - tree.pivot(fall).y;
        }
        (tree, rng, anchor)
    }
    fn render(self, tile: &mut Tile, near: bool, world: &Terrain) {
        let (tree, mut rng, anchor) = self.geometry(world);
        let far = tile.far.vertices.len();
        let detailed = tile.near.vertices.len();
        tree.distant(&mut tile.far, rng.between(0., TAU));
        if near {
            tree.build(&mut tile.near, &mut rng, anchor.fall.is_some());
        }
        if let Some(fall) = anchor.fall {
            tree.tip(&mut tile.far.vertices[far..], fall);
            tree.tip(&mut tile.near.vertices[detailed..], fall);
        }
        tile.anchors.push(anchor);
    }
}

/// Circle against tree trunks. Usually only one to four 4 m cells overlap.
/// A cheap jittered-position test rejects most cells before habitat sampling.
fn contacts(pos: Vec2, radius: f32, mut accept: impl FnMut([i32; 2], &Root) -> bool) -> bool {
    debug_assert!(pos.is_finite() && radius.is_finite() && radius >= 0.);
    let span = radius + MAX_TRUNK;
    let range = |v: f32| ((v - span) / CELL).floor() as i64..=((v + span) / CELL).floor() as i64;
    for iz in range(pos.y) {
        for ix in range(pos.x) {
            let (p, rng) = candidate(ix, iz);
            let d2 = p.distance_squared(pos);
            if d2 <= span * span
                && Root::sample(p, rng).is_some_and(|tree| {
                    d2 <= (radius + tree.ground_radius()).powi(2)
                        && accept([ix as i32, iz as i32], &tree)
                })
            {
                return true;
            }
        }
    }
    false
}

pub fn standing(world: &Terrain, pos: Vec2, radius: f32) -> bool {
    contacts(pos, radius, |key, _| !world.fallen.contains_key(&key))
}

pub fn strike(world: &mut Terrain, center: Vec2, radius: f32, direction: Vec2, speed: f32) -> bool {
    let Some(direction) = direction.try_normalize() else {
        return false;
    };
    if speed <= 0. || !speed.is_finite() {
        return false;
    }
    let mut hit = false;
    contacts(center, radius, |key, root| {
        // A crawler moving away from a stem must not pull it along.
        let normal = (root.p - center).try_normalize().unwrap_or(direction);
        let closing = speed * direction.dot(normal);
        if closing > 0. {
            world.fallen.entry(key).or_insert_with(|| {
                hit = true;
                Fall::start(normal, closing)
            });
        }
        false
    });
    hit
}

// A stem caught on the back of the blade can swing into the nearest
// track. Deflect the fall along the tangent on the contacted side.
fn clear_tracks(root: &Root, blade: Vec2, machine: Vec2, normal: Vec2) -> Vec2 {
    let front = (blade - machine).normalize_or_zero();
    let track = machine + front * crate::machine::AXLE;
    let offset = root.p - track;
    let distance = offset.length();
    let clearance = 1.65 + root.ground_radius();
    if offset.dot(normal) >= 0. || offset.perp_dot(normal).abs() >= clearance {
        return normal;
    }
    let out = offset / distance;
    let side = front.perp_dot(offset).signum();
    let sine = (clearance / distance).min(1.);
    (out.perp() * (side * sine) - out * (1. - sine * sine).sqrt()).normalize()
}

/// Sweep one continuous edge. The component of travel into the trunk sets
/// the impulse, including when yaw moves opposite corners in opposite ways.
pub fn strike_blade(world: &mut Terrain, old: Mat4, end: Mat4, machine: Vec2, dt: f32) -> bool {
    if dt <= 0. || old == end {
        return false;
    }
    let half = crate::dozer::WIDTH * 0.5;
    let before = old.w_axis.xz();
    let after = end.w_axis.xz();
    let old_span = old.z_axis.xz();
    let new_span = end.z_axis.xz();
    let at = |p: Vec2, center: Vec2, span: Vec2| {
        ((p - center).dot(span) / span.length_squared()).clamp(-half, half)
    };
    let mut hit = false;
    contacts(after, half + 0.04, |key, root| {
        if world.fallen.contains_key(&key) {
            return false;
        }
        let z = at(root.p, after, new_span);
        let q = after + new_span * z;
        let delta = q - (before + old_span * z);
        let previous = before + old_span * at(root.p, before, old_span);
        let Some(normal) = (root.p - previous).try_normalize() else {
            return false;
        };
        let closing = delta.dot(normal);
        if closing <= dt * 0.01
            || closing > 0.65
            || q.distance_squared(root.p) > (root.ground_radius() + 0.04).powi(2)
        {
            return false;
        }
        let base = world.height(root.p);
        let edge = end.w_axis.y + end.z_axis.y * z;
        if edge + end.y_axis.y * crate::dozer::FACE <= base || edge >= base + root.height {
            return false;
        }
        let direction = clear_tracks(root, after, machine, normal);
        world
            .fallen
            .insert(key, Fall::start(direction, closing / dt));
        hit = true;
        false
    });
    hit
}

// Keep the stem within the extra draw and shadow margin of its root tile.
pub(crate) const MAX_SHIFT: f32 = 12.;

impl Tree {
    // Lowest supporting line under a tapered log with its centre of mass
    // near the lower third. Two contacts share its weight, so a change of
    // level at the butt need not lever the crown up by the full stem length.
    fn support(&self, world: &Terrain, fall: Fall) -> (f32, f32) {
        let axis = fall.rotation() * (Y * self.height + self.lean);
        let mut height = f32::NEG_INFINITY;
        let mut bed = [0.; 25];
        for (i, h) in bed.iter_mut().enumerate() {
            let t = i as f32 / 24.;
            let p = self.foot + axis * t;
            let radius = self.radius * if i == 0 { 1.32 } else { 1.05 - t };
            *h = world.height(vec2(p.x, p.z)) + radius;
            height = height.max(*h - t * axis.y);
        }
        // Every pair spanning the centre sets a lower bound on its height.
        // The highest such bound gives the supporting slope, without
        // searching for a potentially different hillside on each frame.
        let mut centre = f32::NEG_INFINITY;
        let mut rise = axis.y;
        for (i, &left) in bed[..8].iter().enumerate() {
            for (j, &right) in bed.iter().enumerate().skip(8) {
                let slope = (right - left) / (j - i) as f32;
                let bound = left + (7.5 - i as f32) * slope;
                if bound > centre {
                    centre = bound;
                    rise = slope * 24.;
                }
            }
        }
        (height + 0.0002, axis.y - rise)
    }

    fn settle(&self, world: &Terrain, fall: &mut Fall, travel: f32) {
        let (_, error) = self.support(world, *fall);
        // Friction holds against millimetre changes. Limit rotation by
        // actual sliding distance, independent of simulation frame rate.
        if error.abs() > 0.004 {
            let limit = travel * 2.;
            fall.angle = (fall.angle + error.clamp(-limit, limit) / self.height)
                .clamp(0., std::f32::consts::PI);
        }
    }

    fn blade_push(&self, fall: Fall, old: Mat4, end: Mat4) -> Vec2 {
        let a = old.inverse();
        let b = end.inverse();
        let axis = fall.rotation() * (Y * self.height + self.lean);
        let pivot = self.pivot(fall);
        let count = (self.height / 0.06).ceil() as usize;
        // The same side must lead along the whole stem. A log spanning
        // the edge cannot be pulled back by its opposite end on reversal.
        let butt = a.transform_point3(pivot);
        let shaft = a.transform_vector3(axis);
        let station = if shaft.z.abs() > crate::dozer::WIDTH {
            (-butt.z / shaft.z).clamp(0., 1.)
        } else {
            0.3125
        };
        let side = (butt.x + shaft.x * station).signum();
        let mut travel = 0_f32;
        // Test a tapered line against the swept rectangle in blade space.
        // Each stem receives only the deepest correction, never one per point.
        for i in 0..=count {
            let t = 0.995 * i as f32 / count as f32;
            let point = pivot + axis * t;
            let before = a.transform_point3(point);
            let after = b.transform_point3(point);
            let dx = before.x - after.x;
            if dx * side <= 0.0001 || before.x * side < 0. {
                continue;
            }
            let radius = self.radius
                * if t < 0.065 {
                    1.32 - 0.32 * t / 0.065
                } else {
                    1. - 0.95 * (t - 0.065) / 0.93
                };
            let dy = after.y - after.y.clamp(0., crate::dozer::FACE);
            let dz = (after.z.abs() - crate::dozer::WIDTH * 0.5).max(0.);
            let radius2 = radius * radius - dy * dy - dz * dz;
            if radius2 <= 0. {
                continue;
            }
            let depth = radius2.sqrt() - after.x * dx.signum();
            let step = depth.min(dx.abs());
            if step > travel.abs() {
                travel = dx.signum() * step;
            }
        }
        end.x_axis.xz().normalize_or_zero() * travel
    }
}

pub fn push_logs(world: &mut Terrain, old: Mat4, end: Mat4) {
    if world.fallen.is_empty() || old == end {
        return;
    }
    // A discontinuous change of pose is not a cutting stroke.
    let half = 0.5 * crate::dozer::WIDTH;
    let sweep = [-half, half].map(|z| {
        ((end.w_axis - old.w_axis) + (end.z_axis - old.z_axis) * z)
            .xz()
            .length()
    });
    let stroke = sweep[0].max(sweep[1]);
    if !(1e-5..=0.65).contains(&stroke) {
        return;
    }
    let mut updates = Vec::new();
    for (&key, &fall) in &world.fallen {
        if fall.speed > 0. {
            continue;
        }
        let (p, rng) = candidate(i64::from(key[0]), i64::from(key[1]));
        let d = (p + fall.shift).distance(end.w_axis.xz());
        if d > 30. {
            continue;
        }
        let Some(root) = Root::sample(p, rng) else {
            continue;
        };
        if d > root.height * 1.01 + half + stroke + MAX_TRUNK {
            continue;
        }
        let (mut tree, _, _) = root.geometry(world);
        let movement = tree.blade_push(fall, old, end).clamp_length_max(stroke);
        if movement == Vec2::ZERO {
            continue;
        }
        let shift = (fall.shift + movement).clamp_length_max(MAX_SHIFT);
        let mut shifted = Fall { shift, ..fall };
        let pos = p + shift;
        tree.foot = vec3(pos.x, world.height(pos) - 0.07, pos.y);
        tree.settle(world, &mut shifted, shift.distance(fall.shift));
        updates.push((key, shifted));
    }
    world.fallen.extend(updates);
}

pub fn advance(world: &mut Terrain, dt: f32) {
    if dt <= 0. {
        return;
    }
    let active: Vec<_> = world
        .fallen
        .iter()
        .filter(|(_, f)| f.speed > 0.)
        .map(|(&key, &f)| (key, f))
        .collect();
    for (key, mut fall) in active {
        let (p, rng) = candidate(i64::from(key[0]), i64::from(key[1]));
        let Some(root) = Root::sample(p, rng) else {
            continue;
        };
        let (tree, _, _) = root.geometry(world);
        let mut left = dt;
        while left > 0. && fall.speed > 0. {
            let step = left.min(1. / 60.);
            left -= step;
            // Torque about a hinge at the base of a uniform rod.
            fall.speed = (fall.speed + 1.5 * 9.81 / tree.height * fall.angle.sin() * step).min(10.);
            let mut low = fall.angle;
            fall.angle = (fall.angle + step * fall.speed).min(std::f32::consts::PI);
            if tree.touches(world, fall) || fall.angle >= std::f32::consts::PI {
                let mut high = fall.angle;
                for _ in 0..8 {
                    fall.angle = 0.5 * (low + high);
                    if tree.touches(world, fall) {
                        high = fall.angle;
                    } else {
                        low = fall.angle;
                    }
                }
                fall.angle = low;
                fall.speed = 0.;
            }
        }
        world.fallen.insert(key, fall);
    }
}

fn roots(tx: i32, tz: i32) -> impl Iterator<Item = Root> {
    let first = |t: i32| i64::from(t) * SIDE - SIDE / 2;
    let (a, b) = (first(tx), first(tz));
    (b..b + SIDE).flat_map(move |iz| {
        (a..a + SIDE).filter_map(move |ix| {
            let (p, rng) = candidate(ix, iz);
            Root::sample(p, rng)
        })
    })
}

/// Build just one tile. The distant mesh is always present for reflections
/// and for the hand-off when a tile moves out of the near ring.
pub fn tile(tx: i32, tz: i32, near: bool, world: &Terrain) -> Tile {
    let x = tx as f32 * TILE_SIZE;
    let z = tz as f32 * TILE_SIZE;
    let mut tile = Tile {
        anchors: Vec::new(),
        center: vec3(x, base(x, z), z),
        near: Mesh::default(),
        far: Mesh::default(),
    };
    tile.far.vertices.reserve(24 * 12);
    tile.far.indices.reserve(24 * 18);
    for tree in roots(tx, tz) {
        tree.render(&mut tile, near, world);
    }
    if near {
        let mut rng = seed(i64::from(tx), i64::from(tz), 0x6ab5_7984_1400_c3e1);
        for _ in 0..500 {
            let x = x + rng.between(-12., 12.);
            let z = z + rng.between(-12., 12.);
            let density = green(x, z);
            if density < 0.25 || distance_to_site(x, z) < 2.7 {
                continue;
            }
            let patch = noise(0.31 * x, 0.31 * z);
            if rng.unit() > 0.26 + 0.83 * patch {
                continue;
            }
            let light = 1.12 - 0.31 * density + 0.16 * patch;
            let count = if patch > 0.68 { 2 } else { 1 };
            for j in 0..count {
                let spread = if j == 0 {
                    Vec3::ZERO
                } else {
                    radial(rng.between(0., TAU)) * rng.between(0.16, 0.43)
                };
                let x = x + spread.x;
                let z = z + spread.z;
                let foot = vec3(x, base(x, z) - 0.14, z);
                understory(&mut tile.near, foot, light, &mut rng);
            }
        }
    }
    tile
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn foliage_cutouts_have_transparent_margins_and_opaque_pixels() {
        let maps = textures();
        for map in &maps {
            assert_eq!(map.len(), TEX * TEX * 4);
            assert!(map.as_chunks::<4>().0.iter().any(|p| p[3] == 255));
            for row in map.as_chunks::<{ TEX * 4 }>().0 {
                assert_eq!(row[3], 0);
                assert_eq!(row[TEX * 4 - 1], 0);
            }
        }
        // Check the 8x8 mip footprint. If neighbouring sprays merge here,
        // a distant spruce looks like a stack of opaque folded rectangles.
        let mut visible = 0;
        for y in (0..TEX).step_by(8) {
            for x in (0..TEX).step_by(8) {
                let mut alpha = 0;
                for dy in 0..8 {
                    for dx in 0..8 {
                        alpha += maps[0][4 * ((y + dy) * TEX + x + dx) + 3] as u32;
                    }
                }
                if alpha as f32 >= 0.32 * 255. * 64. {
                    visible += 1;
                }
            }
        }
        let coverage = visible as f32 / (TEX / 8).pow(2) as f32;
        assert!((0.23..0.51).contains(&coverage));
    }

    #[test]
    fn excavated_tree_bases_follow_the_same_grid_at_both_lods() {
        let mut world = Terrain::new();
        let tile_pos = (-2, 1);
        let (x, z) = tile_pos;
        let before = tile(x, z, true, &world);
        let root = before.anchors.first().unwrap();
        world.follow(root.pos);
        let idx = ((root.pos - world.origin) / crate::terrain::STEP)
            .floor()
            .as_ivec2();
        let n = crate::terrain::N;
        let i = n / 2 + n * (n / 2);
        let start = (i as i32 + idx.x + idx.y * n as i32) as usize;
        for j in [start, start + 1, start + n, start + n + 1] {
            world.cells[j][0] -= 1.4;
        }
        assert!(root.displaced(&world));
        let after = tile(x, z, true, &world);
        assert!(after.anchors[0].level < root.level - 1.3);
        for (a, b) in [(&before.far, &after.far), (&before.near, &after.near)] {
            let d = a.vertices[0].pos - b.vertices[0].pos;
            assert!(d.y > 1.3 && d.x == 0. && d.z == 0.);
        }
        world.follow(Vec2::ZERO);
        assert!(!after.anchors[0].displaced(&world));
    }
    #[test]
    fn streamed_tiles_match_at_both_lods_and_after_eviction() {
        let world = Terrain::new();
        let mut trees = 0;
        let mut grass = false;
        for (x, z) in [
            (0, 0),
            (-2, 1),
            (57, -63),
            (-431, 179),
            (1801, 617),
            (-2220, -737),
        ] {
            let distant = tile(x, z, false, &world);
            let close = tile(x, z, true, &world);
            let reloaded = tile(x, z, true, &world);
            assert!(distant.near.indices.is_empty());
            assert_eq!(close.center, distant.center);
            assert_eq!(close.center.x, x as f32 * TILE_SIZE);
            assert_eq!(close.center.z, z as f32 * TILE_SIZE);
            for (a, b) in [(&distant.far, &close.far), (&close.near, &reloaded.near)] {
                assert_eq!(a.indices, b.indices);
                assert_eq!(
                    bytemuck::cast_slice::<Vertex, u8>(&a.vertices),
                    bytemuck::cast_slice::<Vertex, u8>(&b.vertices)
                );
                assert!(a.indices.iter().all(|i| (*i as usize) < a.vertices.len()));
                assert!(a
                    .vertices
                    .iter()
                    .all(|v| v.pos.is_finite() && v.normal.is_finite()));
            }
            assert!(close.far.indices.len() / 3 <= 36 * 6);
            assert!(close.near.indices.len() / 3 < 60_000);
            grass |= close
                .near
                .vertices
                .iter()
                .any(|v| v.material == DIGGABLE_GRASS);
            if x.abs() > 7 {
                trees += close.far.vertices.len() / 12;
            }
        }
        assert!(trees > 0 && grass);
        assert_ne!(seed(0, 0, 1).0, seed(16, -1, 1).0);
    }

    #[test]
    fn reverse_stroke_clears_the_track_on_the_contacted_side() {
        // Recorded approach at the yard edge, cell [3,1], tick 109.
        let mut world = Terrain::new();
        let (p, rng) = candidate(3, 1);
        let root = Root::sample(p, rng).unwrap();
        let yaw = -2.559_157_6;
        let front = Vec2::from_angle(-yaw);
        let across = front.perp();
        let radius = root.ground_radius();
        let level = world.height(p);
        for side in [-1., 1.] {
            world.fallen.clear();
            let blade = |gap: f32| {
                let centre = p + front * (radius + gap) - across * (1.512 * side);
                Mat4::from_translation(vec3(centre.x, level, centre.y)) * Mat4::from_rotation_y(yaw)
            };
            let old = blade(0.055);
            let end = blade(0.025);
            let machine = end.w_axis.xz() - front * 3.96;
            assert!(!strike_blade(&mut world, end, old, machine, 1. / 60.));
            assert!(!world.fallen.contains_key(&[3, 1]));
            assert!(strike_blade(&mut world, old, end, machine, 1. / 60.));
            let f = world.fallen[&[3, 1]];
            assert!(f.direction.dot(front) < 0.);
            assert!(f.direction.dot(across) * side > 0.);
            let track = machine + front * crate::machine::AXLE;
            assert!((p - track).perp_dot(f.direction).abs() >= 1.65 + radius - 0.001);
            for _ in 0..15 {
                strike_blade(&mut world, end, old, machine, 1. / 60.);
                assert_eq!(world.fallen[&[3, 1]], f);
            }
        }
    }

    #[test]
    fn receding_track_and_tangential_blade_do_not_fell_the_stem() {
        let mut world = Terrain::new();
        let (p, _) = candidate(3, 1);
        strike(&mut world, p - Vec2::X, 1.65, -Vec2::X, 1.);
        let at = vec3(p.x - 0.02, world.height(p), p.y);
        let a = Mat4::from_translation(at);
        let b = Mat4::from_translation(at + Vec3::Z * 0.03);
        strike_blade(&mut world, a, b, p - Vec2::X * 4., 1. / 60.);
        assert!(!world.fallen.contains_key(&[3, 1]));
        let c = Mat4::from_translation(at + Vec3::X * 0.01);
        strike_blade(&mut world, a, c, p - Vec2::X * 4., 1. / 60.);
        assert!(world.fallen[&[3, 1]].direction.dot(Vec2::X) > 0.999);
    }

    #[test]
    fn only_a_crossing_blade_pushes_a_downed_trunk() {
        let mut world = Terrain::new();
        let first = roots(-2, 1).next().unwrap();
        let p = first.p;
        world.follow(p);
        assert!(strike(&mut world, p, 0., Vec2::Y, 1.));
        advance(&mut world, 5.);
        let (tree, _, anchor) = first.geometry(&world);
        let fall = world.fallen[&anchor.key];
        assert_eq!(fall.speed, 0.);
        let at = tree.pivot(fall);
        let old = Mat4::from_translation(at - Vec3::X * (1.32 * tree.radius + 0.02));
        let end = Mat4::from_translation(Vec3::X * 0.08) * old;
        let high = Mat4::from_translation(Y * 4.);
        let behind = Mat4::from_translation(-Vec3::Z * 5.);
        push_logs(&mut world, end, end);
        push_logs(
            &mut world,
            old,
            Mat4::from_translation(-Vec3::X * 0.08) * old,
        );
        push_logs(&mut world, high * old, high * end);
        push_logs(&mut world, behind * old, behind * end);
        assert_eq!(world.fallen[&anchor.key], fall);
        push_logs(&mut world, old, end);
        let shifted = world.fallen[&anchor.key];
        assert!(shifted.shift.x > 0.05 && shifted.shift.x <= 0.081);
        assert_eq!(shifted.shift.y, 0.);
        let (log, _, updated) = roots(-2, 1).next().unwrap().geometry(&world);
        assert_eq!(updated.pos, p + shifted.shift);
        assert!(anchor.fall_changed(&world));
        assert!(!log.touches(&world, shifted));
        let (support, _) = log.support(&world, shifted);
        assert!((log.pivot(shifted).y - support).abs() < 0.0001);
        assert!(
            (shifted.angle - fall.angle).abs() * log.height <= 2. * shifted.shift.length() + 0.0001
        );
        push_logs(&mut world, end, end);
        assert_eq!(world.fallen[&anchor.key], shifted);
    }

    #[test]
    fn falling_tree_stops_on_the_land_and_stays_down_at_both_lods() {
        let mut world = Terrain::new();
        let before = tile(-2, 1, true, &world);
        let root = &before.anchors[0];
        let p = root.pos;
        world.follow(p);
        assert!(standing(&world, p, 0.));
        assert!(!strike(&mut world, p, 0., Vec2::X, 0.));
        assert!(strike(&mut world, p, 0., Vec2::X, 1.8));
        assert!(root.fall_changed(&world));
        assert!(!standing(&world, p, 0.));
        assert!(!strike(&mut world, p, 0., -Vec2::X, 2.));
        for _ in 0..480 {
            advance(&mut world, 1. / 60.);
        }
        let fall = world.fallen[&root.key];
        assert_eq!(fall.speed, 0.);
        assert!(fall.angle > 0.65 && fall.angle < 2.5);
        let (tree, _, _) = roots(-2, 1).next().unwrap().geometry(&world);
        assert!(!tree.touches(&world, fall));
        assert!(tree.touches(
            &world,
            Fall {
                angle: fall.angle + 0.005,
                ..fall
            }
        ));
        world.follow(Vec2::ZERO);
        world.follow(p);
        let after = tile(-2, 1, true, &world);
        assert_eq!(world.fallen[&root.key], fall);
        assert!(!after.anchors[0].fall_changed(&world));
        assert!(after.anchors.iter().skip(1).all(|a| !a.tipped()));
        for (m, top) in [(&after.near, 22), (&after.far, 2)] {
            let axis = m.vertices[top].pos - m.vertices[0].pos;
            assert!(axis.x > tree.height * 0.45);
            assert!(m
                .vertices
                .iter()
                .all(|v| v.pos.is_finite() && v.normal.is_finite()));
        }
        let distant = tile(-2, 1, false, &world);
        assert_eq!(distant.far.vertices[2].pos, after.far.vertices[2].pos);
    }

    #[test]
    fn collisions_match_visible_trunks_including_tile_seams() {
        let world = Terrain::new();
        assert!(!standing(&world, Vec2::ZERO, 12.));
        let mut checked = 0;
        let mut across = false;
        for (tx, tz) in [
            (-1, 0),
            (1, 1),
            (-28, -10),
            (237, 312),
            (-439, 9),
            (28, -17),
        ] {
            let tile = tile(tx, tz, false, &world);
            let cards = tile.far.vertices.as_chunks::<12>().0;
            assert_eq!(cards.len(), roots(tx, tz).count());
            for (root, card) in roots(tx, tz).zip(cards) {
                let foot = (card[0].pos + card[1].pos) * 0.5;
                let p = vec2(foot.x, foot.z);
                assert!(p.distance(root.p) < 0.002);
                assert!(root.p.length() >= 14.);
                assert!(distance_to_site(root.p.x, root.p.y) >= 4.6);
                assert!(root.ground_radius() < MAX_TRUNK);
                assert!(standing(&world, p, 0.));
                let gap = 12. - (root.p.x - tile.center.x).abs();
                if gap < 2. {
                    let side = (root.p.x - tile.center.x).signum();
                    assert!(standing(
                        &world,
                        root.p + Vec2::X * side * (gap + 0.025),
                        gap
                    ));
                    across = true;
                }
                checked += 1;
            }
        }
        assert!(checked > 0 && across);
    }
}
